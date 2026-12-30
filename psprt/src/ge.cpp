// SPDX-License-Identifier: GPL-3.0-or-later
// Software GE, part 1: queue, command interpreter, vertex decoding and transformation (see psprt/ge.hpp). Rasterization is in ge_raster.cpp.
#include "psprt/ge.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <cstdlib>

#include "psprt/cpu.hpp"
#include "psprt/machine.hpp"
#include "psprt/profile.hpp"
#include "detmath.hpp"

namespace psprt {

Ge::Ge(Machine& m) : m_(m) {}

u8* Ge::mem(u32 a, u32 len) const { return m_.host_ptr(a, len); }

float Ge::fl(u32 idx) const {
  const u32 b = reg_[idx] << 8;
  float f;
  std::memcpy(&f, &b, 4);
  return f;
}

u32 Ge::rel_addr(u32 data) const { return base_ + (data & 0x00ffffffu) + offset_addr_; }

// ---- Queue ----------------------------------------------------------------------------------------------------------------------------
u32 Ge::enqueue(u32 list, u32 stall, u32 cbid, u32 arg, bool head) {
  (void)arg;
  List l;
  l.id = next_id_++;
  l.cb = static_cast<int>(cbid);
  l.start = l.pc = list;
  l.stall = stall;
  l.state = kQueued;
  const int id = l.id;
  if (head) {
    // In front of every list that has not started; a list already drawing or stalled keeps its place.
    auto it = queue_.begin();
    while (it != queue_.end() && it->state >= kDrawing) ++it;
    queue_.insert(it, std::move(l));
  } else {
    queue_.push_back(std::move(l));
  }
  run();
  deliver_events();
  return static_cast<u32>(id);
}

s32 Ge::update_stall(u32 id, u32 stall) {
  for (auto& l : queue_) {
    if (static_cast<u32>(l.id) == id) {
      l.stall = stall;
      run();
      deliver_events();
      return 0;
    }
  }
  return 0;  // already complete
}

s32 Ge::list_status(u32 id) const {
  for (const auto& l : queue_)
    if (static_cast<u32>(l.id) == id) return l.state;
  return kDone;
}

int Ge::draw_status() const { return queue_.empty() ? kDone : queue_.front().state; }

void Ge::cancel_all() { queue_.clear(); }

u32 Ge::set_callback(u32 signal_func, u32 signal_arg, u32 finish_func, u32 finish_arg) {
  const GeCallbackData d{signal_func, signal_arg, finish_func, finish_arg};
  for (size_t i = 0; i < cbs_.size(); i++) {
    if (!cb_used_[i]) {
      cbs_[i] = d;
      cb_used_[i] = true;
      return static_cast<u32>(i);
    }
  }
  cbs_.push_back(d);
  cb_used_.push_back(true);
  return static_cast<u32>(cbs_.size() - 1);
}

bool Ge::unset_callback(u32 id) {
  if (id >= cbs_.size() || !cb_used_[id]) return false;
  cb_used_[id] = false;
  return true;
}

// Runs the guest callbacks of the FINISH / SIGNAL commands executed by the last run(), in interrupt context. A callback may queue lists again.
void Ge::deliver_events() {
  if (events_.empty()) return;
  std::vector<GeEvent> ev;
  ev.swap(events_);
  for (const GeEvent& e : ev) {
    if (e.cb < 0 || static_cast<size_t>(e.cb) >= cbs_.size() || !cb_used_[e.cb]) continue;
    const GeCallbackData& d = cbs_[e.cb];
    const u32 fn = e.finish ? d.finish_func : d.signal_func, arg = e.finish ? d.finish_arg : d.signal_arg;
    if (!fn) continue;
    Machine& m = m_;
    const bool saved_i = m.in_interrupt, saved_d = m.intr_disabled;
    m.in_interrupt = true;
    m.intr_cpu->r[29] = m.intr_stack + 0x8000 - 0x180;
    m.call_guest(*m.intr_cpu, fn, e.value, arg, e.list, 0);
    m.in_interrupt = saved_i;
    m.intr_disabled = saved_d;
  }
}

void Ge::signal_event(bool finish, const List& l, u32 value) { events_.push_back({finish, l.cb, value & 0xffff, static_cast<u32>(l.id)}); }

void Ge::run() {
  prof::Scope stage(prof::kGeList);
  if (sc_ > 1)
    for (Hi& h : hi_) hi_reconcile(h);  // what the CPU wrote into a shown buffer since the last list
  u64 budget = 100000000;
  while (!queue_.empty()) {
    List& l = queue_.front();
    l.state = kDrawing;
    bool done = false;
    while (true) {
      if (l.stall && ((l.pc ^ l.stall) & 0x3fffffffu) == 0) {
        l.state = kStalled;
        return;
      }
      if (budget-- == 0) {
        std::fprintf(stderr, "ge: command budget exhausted in list %08x, aborted\n", l.start);
        done = true;
        break;
      }
      const u8* p = mem(l.pc, 4);
      if (!p) {
        std::fprintf(stderr, "ge: list %08x runs out of memory at %08x\n", l.start, l.pc);
        done = true;
        break;
      }
      const u32 w = detail::load<u32>(p);
      l.pc += 4;
      const u32 op = w >> 24, data = w & 0x00ffffffu;
      if (op == 0x0c) {  // END
        if (prev_was_signal_) {
          prev_was_signal_ = false;
          const u32 sig = prev_signal_ & 0xffff, beh = (prev_signal_ >> 16) & 0xff;
          const u32 target = ((sig << 16) | (data & 0xffff)) & ~3u;
          switch (beh) {
            case 1: case 2: case 3: signal_event(false, l, sig); break;
            case 0x10: l.pc = target; break;
            case 0x11: if (l.calls.size() < 32) l.calls.push_back(l.pc); l.pc = target; break;
            case 0x12: if (!l.calls.empty()) { l.pc = l.calls.back(); l.calls.pop_back(); } break;
            case 0x13: l.pc = (target + base_ + offset_addr_) & ~3u; break;
            case 0x14: if (l.calls.size() < 32) l.calls.push_back(l.pc); l.pc = (target + base_ + offset_addr_) & ~3u; break;
            case 0x15: l.pc = (target + origin_) & ~3u; break;
            case 0x16: if (l.calls.size() < 32) l.calls.push_back(l.pc); l.pc = (target + origin_) & ~3u; break;
            default: break;
          }
          continue;
        }
        done = true;
        break;
      }
      reg_[op] = data;
      prev_was_signal_ = prev_was_signal_ && op == 0x0c;
      exec(l, op, data);
    }
    if (done) queue_.erase(queue_.begin());
  }
}

// ---- Commands -------------------------------------------------------------------------------------------------------------------------
void Ge::exec(List& l, u32 op, u32 data) {
  auto fdata = [&] {
    const u32 b = data << 8;
    float f;
    std::memcpy(&f, &b, 4);
    return f;
  };
  ++command_counts[op];
  switch (op) {
    case 0x01: vaddr_ = rel_addr(data); break;
    case 0x02: iaddr_ = rel_addr(data); break;
    case 0x04: prim(data); break;
    case 0x05: case 0x06:
      if (++features[op == 5 ? "bezier patch (not drawn)" : "spline patch (not drawn)"] == 1) std::fprintf(stderr, "ge: %s skipped\n", op == 5 ? "BEZIER" : "SPLINE");
      break;
    case 0x08: l.pc = rel_addr(data) & ~3u; break;
    case 0x0a:
      if (l.calls.size() < 32) l.calls.push_back(l.pc);
      l.pc = rel_addr(data) & ~3u;
      break;
    case 0x0b:
      if (!l.calls.empty()) {
        l.pc = l.calls.back();
        l.calls.pop_back();
      }
      break;
    case 0x0e:
      prev_was_signal_ = true;
      prev_signal_ = data;
      break;
    case 0x0f: signal_event(true, l, data); break;
    case 0x10: base_ = (data & 0x00ff0000u) << 8; break;
    case 0x13: offset_addr_ = data << 8; break;
    case 0x14: origin_ = l.pc - 4; break;
    case 0x2a: bone_i_ = data & 0x7f; break;
    case 0x2b: if (bone_i_ < 96) bone_[bone_i_++] = fdata(); break;
    case 0x3a: world_i_ = data & 15; break;
    case 0x3b: if (world_i_ < 12) world_[world_i_++] = fdata(); break;
    case 0x3c: view_i_ = data & 15; break;
    case 0x3d: if (view_i_ < 12) view_[view_i_++] = fdata(); break;
    case 0x3e: proj_i_ = data & 15; break;
    case 0x3f: if (proj_i_ < 16) proj_[proj_i_++] = fdata(); break;
    case 0x40: tgen_i_ = data & 15; break;
    case 0x41: if (tgen_i_ < 12) tgen_[tgen_i_++] = fdata(); break;
    case 0xc4: load_clut(); break;
    case 0xea: transfer(); break;
    default: break;
  }
}

void Ge::load_clut() {
  const u32 addr = (reg_[0xb0] & 0x00ffffffu) | ((reg_[0xb1] & 0x000f0000u) << 8);
  const u32 n = std::min<u32>((reg_[0xc4] & 0x3f) * 32, 1024);
  if (n == 0) return;
  const u8* p = mem(addr, n);
  if (p) {
    std::memcpy(clut_raw_, p, n);
    clut_ok_ = false;
  }
}

void Ge::transfer() {
  const u32 src = (reg_[0xb2] & 0x00ffffffu) | ((reg_[0xb3] & 0x00ff0000u) << 8), sw = reg_[0xb3] & 0x7ff;
  const u32 dst = (reg_[0xb4] & 0x00ffffffu) | ((reg_[0xb5] & 0x00ff0000u) << 8), dw = reg_[0xb5] & 0x7ff;
  const u32 sx = reg_[0xeb] & 0x3ff, sy = (reg_[0xeb] >> 10) & 0x3ff, dx = reg_[0xec] & 0x3ff, dy = (reg_[0xec] >> 10) & 0x3ff;
  const u32 w = (reg_[0xee] & 0x3ff) + 1, h = ((reg_[0xee] >> 10) & 0x3ff) + 1, bpp = (reg_[0xea] & 1) ? 4 : 2;
  for (u32 y = 0; y < h; y++) {
    const u8* s = mem(src + ((sy + y) * sw + sx) * bpp, w * bpp);
    u8* d = mem(dst + ((dy + y) * dw + dx) * bpp, w * bpp);
    if (!s || !d) return;
    std::memmove(d, s, w * bpp);
  }
  if (sc_ > 1)  // a copy of a buffer inside the destination took none of this: the guest's pixels replace its own there
    for (Hi& h : hi_) hi_reconcile(h);
}

// ---- Vertices -------------------------------------------------------------------------------------------------------------------------
namespace {

inline int esize(int fmt) { return fmt == 3 ? 4 : fmt; }  // 1 -> 1 byte, 2 -> 2 bytes, 3 -> float

inline float comp(const u8* p, int fmt, bool is_signed, float scale8, float scale16) {
  switch (fmt) {
    case 1: return (is_signed ? static_cast<float>(static_cast<s8>(*p)) : static_cast<float>(*p)) * scale8;
    case 2: {
      const u16 v = detail::load<u16>(p);
      return (is_signed ? static_cast<float>(static_cast<s16>(v)) : static_cast<float>(v)) * scale16;
    }
    default: return detail::load<float>(p);
  }
}

inline void mul43(const float* m, const float* v, float* o) {  // 4x3 matrix (columns of three), point
  o[0] = m[0] * v[0] + m[3] * v[1] + m[6] * v[2] + m[9];
  o[1] = m[1] * v[0] + m[4] * v[1] + m[7] * v[2] + m[10];
  o[2] = m[2] * v[0] + m[5] * v[1] + m[8] * v[2] + m[11];
}
inline void mul33(const float* m, const float* v, float* o) {  // direction
  o[0] = m[0] * v[0] + m[3] * v[1] + m[6] * v[2];
  o[1] = m[1] * v[0] + m[4] * v[1] + m[7] * v[2];
  o[2] = m[2] * v[0] + m[5] * v[1] + m[8] * v[2];
}

inline float clamp01(float f) { return f < 0 ? 0 : f > 1 ? 1 : f; }

}  // namespace

void Ge::prim(u32 data) {
  const u32 vt = reg_[0x12], count = data & 0xffff, type = (data >> 16) & 7;
  ++prims;
  static const char* const trace_env = std::getenv("PSPRT_GE_TRACE");
  if (trace_env && m_.frames_shown >= static_cast<u64>(std::strtoull(trace_env, nullptr, 10)))
    std::fprintf(stderr, "[ge] f%llu prim type %u count %u vtype %06x fb %08x/%u z %08x tex %u@%08x fmt %u size %02x blend %u/%08x atest %u/%08x ztest %u clear %u vaddr %08x clutfmt %06x texmode %x func %06x filter %x mask %06x/%02x sten %u/%06x/%06x ctest %u/%x/%06x/%06x\n",
                 static_cast<unsigned long long>(m_.frames_shown), type, count, vt, kVramBase | (reg_[0x9c] & 0x1fffffu), reg_[0xd2] & 3, kVramBase | (reg_[0x9e] & 0x1fffffu), reg_[0x1e] & 1,
                 (reg_[0xa0] & 0xffffff) | ((reg_[0xa8] & 0xf0000) << 8), reg_[0xc3] & 15, reg_[0xb8] & 0xffff, reg_[0x21] & 1, reg_[0xdf], reg_[0x22] & 1, reg_[0xdb], reg_[0x23] & 1, reg_[0xd3] & 1,
                 vaddr_, reg_[0xc5], reg_[0xc2], reg_[0xc9], reg_[0xc6], reg_[0xe8], reg_[0xe9], reg_[0x24] & 1, reg_[0xdc], reg_[0xdd], reg_[0x27] & 1, reg_[0xd8], reg_[0xd9], reg_[0xda]);
  VLayout& L = vl_;
  L = VLayout();
  L.tfmt = vt & 3;
  L.cfmt = (vt >> 2) & 7;
  L.nfmt = (vt >> 5) & 3;
  L.pfmt = (vt >> 7) & 3;
  L.wfmt = (vt >> 9) & 3;
  const int idx = (vt >> 11) & 3;
  L.nw = L.wfmt ? static_cast<int>((vt >> 14) & 7) + 1 : 0;
  const int morph = static_cast<int>((vt >> 18) & 7) + 1;
  L.through = (vt >> 23) & 1;
  int off = 0, maxal = 1;
  auto place = [&](int align, int size) {
    off = (off + align - 1) & ~(align - 1);
    const int o = off;
    off += size;
    maxal = std::max(maxal, align);
    return o;
  };
  if (L.wfmt) L.wo = place(esize(L.wfmt), L.nw * esize(L.wfmt));
  if (L.tfmt) L.to = place(esize(L.tfmt), 2 * esize(L.tfmt));
  if (L.cfmt) L.co = L.cfmt == 7 ? place(4, 4) : place(2, 2);
  if (L.nfmt) L.no = place(esize(L.nfmt), 3 * esize(L.nfmt));
  if (L.pfmt) L.po = place(esize(L.pfmt), 3 * esize(L.pfmt));
  L.size = ((off + maxal - 1) & ~(maxal - 1)) * morph;
  if (!L.pfmt || count == 0 || L.size == 0) return;
  if (type > 6) return;
  char key[96];
  if (!L.through) {
    if (reg_[0x17] & 1) {
      std::snprintf(key, sizeof key, "lighting lights %u%u%u%u types %u%u%u%u", reg_[0x18] & 1, reg_[0x19] & 1, reg_[0x1a] & 1, reg_[0x1b] & 1, (reg_[0x5f] >> 8) & 3,
                    (reg_[0x60] >> 8) & 3, (reg_[0x61] >> 8) & 3, (reg_[0x62] >> 8) & 3);
      ++features[key];
    }
    if (reg_[0x1f] & 1) ++features["fog"];
  }
  if (reg_[0x24] & 1) {
    std::snprintf(key, sizeof key, "stencil test func %u ref %02x mask %02x ops %u/%u/%u", reg_[0xdc] & 7, (reg_[0xdc] >> 8) & 0xff, (reg_[0xdc] >> 16) & 0xff, reg_[0xdd] & 7,
                  (reg_[0xdd] >> 8) & 7, (reg_[0xdd] >> 16) & 7);
    ++features[key];
  }
  if ((reg_[0x1e] & 1) && (reg_[0xc3] & 15) >= 8 && (reg_[0xc3] & 15) <= 10) ++features["DXT texture"];
  if (morph > 1) ++features["morph"];
  if (L.wfmt) ++features["skinning"];
  if (idx) ++features["indexed vertices"];

  const int isz = idx == 1 ? 1 : idx == 2 ? 2 : idx == 3 ? 4 : 0;
  const u8* ib = nullptr;
  if (isz) {
    ib = mem(iaddr_, count * isz);
    if (!ib) return;
  }
  // The vertices may be anywhere in the index range: bound the memory needed.
  std::vector<Vtx> verts(count);
  {
    prof::Scope vertex_stage(prof::kGeVertex);
    if (!isz) {
      const u8* vb = mem(vaddr_, count * L.size);
      if (!vb) return;
      for (u32 i = 0; i < count; i++) decode_vertex(vb + i * L.size, verts[i]);
      vaddr_ += count * L.size;
    } else {
      for (u32 i = 0; i < count; i++) {
        const u32 ix = isz == 1 ? ib[i] : isz == 2 ? detail::load<u16>(ib + 2 * i) : detail::load<u32>(ib + 4 * i);
        const u8* vp = mem(vaddr_ + ix * L.size, L.size);
        if (!vp) return;
        decode_vertex(vp, verts[i]);
      }
      iaddr_ += count * isz;
    }
  }
  if (trace_env && m_.frames_shown >= static_cast<u64>(std::strtoull(trace_env, nullptr, 10))) {
    std::fprintf(stderr, "[ge]   shade %u fixA %06x fixB %06x:", reg_[0x50] & 1, reg_[0xe0], reg_[0xe1]);
    for (u32 i = 0; i < count && i < 4; i++) std::fprintf(stderr, " (%g,%g,%g c %.0f/%.0f/%.0f/%.0f uv %g,%g)", verts[i].x, verts[i].y, verts[i].z, verts[i].c[0], verts[i].c[1], verts[i].c[2], verts[i].c[3], verts[i].u, verts[i].v);
    std::fprintf(stderr, "\n");
  }
  if (!setup_target()) return;
  if (!setup_tex()) return;
  Hi* h = nullptr;
  std::vector<Vtx> hv;
  if (sc_ > 1) {
    h = hi_for(t_);
    if (h) hv = verts;  // draw() turns the vertices into screen space in place
  }
  hi_cur_ = h;
  draw(static_cast<int>(type), verts.data(), static_cast<int>(count));
  if (h) {
    if (hi_budget_ns_ < 0) {
      const char* e = std::getenv("PSPRT_HI_BUDGET_MS");
      hi_budget_ns_ = (e ? std::atoll(e) : 8) * 1000000ll;
    }
    if (hi_picture_ != m_.frames_shown) {
      hi_picture_ = m_.frames_shown;
      hi_spent_ns_ = 0;
    }
    if (hi_budget_ns_ == 0 || hi_spent_ns_ < hi_budget_ns_) {
      const auto t0 = std::chrono::steady_clock::now();
      hi_pass(static_cast<int>(type), hv, static_cast<int>(count));
      hi_sync_ref(*h);
      hi_spent_ns_ += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count();
    } else {
      ++hi_skipped_;
      h->dx0 = h->dx1 = h->dy0 = h->dy1 = 0;  // not brought up to date on purpose: the reconcile sees the difference and copies the 1x pixels
    }
  }
  hi_cur_ = nullptr;
}

void Ge::sync(Ar& ar) {
  ar.tag(0x47453031);
  ar(reg_)(world_)(view_)(proj_)(tgen_)(bone_)(world_i_)(view_i_)(proj_i_)(tgen_i_)(bone_i_)(base_)(offset_addr_)(origin_)(vaddr_)(iaddr_)(clut_raw_)(prev_signal_)(prev_was_signal_);
  ar(next_id_);
  u32 n = static_cast<u32>(queue_.size());
  ar(n);
  if (!ar.saving()) queue_.assign(n, List{});
  for (List& l : queue_) ar(l.id)(l.cb)(l.start)(l.pc)(l.stall)(l.calls)(l.state);
  std::vector<GeEvent> events = events_;
  ar(events);
  events_ = events;
  ar(cbs_);
  std::vector<u8> used(cb_used_.begin(), cb_used_.end());
  ar(used);
  cb_used_.assign(used.begin(), used.end());
  std::vector<DispBuf> displays = displays_;
  ar(displays);
  displays_ = displays;
  if (!ar.saving()) {  // derived: made again
    clut_ok_ = false;
    clut_dec_fmt_ = -1;
    hi_.clear();
    hi_cur_ = nullptr;
  }
}

// ---- Internal resolution ----------------------------------------------------------------------------------------------------------------
namespace {
constexpr int kShownRows = 272, kShownCols = 480;
inline int bytes_per_pixel(int fmt) { return fmt == 3 ? 4 : 2; }
}  // namespace

void Ge::set_scale(int n) {
  n = std::clamp(n, 1, 4);
  if (n == sc_) return;
  sc_ = n;
  hi_.clear();  // made again, from the guest's buffers, the first time each is drawn
  hi_cur_ = nullptr;
}

void Ge::note_display(u32 addr, u32 linesize, u32 format) {
  addr &= 0x1fffffffu;
  for (DispBuf& d : displays_)
    if (d.addr == addr) {
      d.stride = static_cast<int>(linesize);
      d.fmt = static_cast<int>(format & 3);
      return;
    }
  if (displays_.size() >= 4) displays_.erase(displays_.begin());
  displays_.push_back({addr, static_cast<int>(linesize), static_cast<int>(format & 3)});
}

Ge::Hi* Ge::hi_for(const Target& T) {
  const u32 addr = T.fb_addr & 0x1fffffffu;
  const DispBuf* d = nullptr;
  for (const DispBuf& e : displays_)
    if (e.addr == addr) d = &e;
  if (!d || d->fmt != T.fmt || d->stride != T.fb_stride || T.fb_stride < kShownCols) return nullptr;
  for (Hi& h : hi_)
    if (h.addr == addr) {
      if (h.stride == T.fb_stride && h.fmt == T.fmt) return &h;
      h = Hi{};  // the buffer changed shape: start over
      h.addr = addr;
      h.stride = T.fb_stride;
      h.fmt = T.fmt;
      const size_t bytes = static_cast<size_t>(h.stride) * sc_ * kShownRows * sc_ * bytes_per_pixel(h.fmt);
      h.fb.assign(bytes, 0);
      h.ref.assign(static_cast<size_t>(h.stride) * kShownRows * bytes_per_pixel(h.fmt), 0);
      hi_replicate(h, 0, 0, h.stride, kShownRows);
      return &h;
    }
  const size_t rows_bytes = static_cast<size_t>(T.fb_stride) * kShownRows * bytes_per_pixel(T.fmt);
  if (!mem(T.fb_addr, static_cast<u32>(rows_bytes))) return nullptr;
  Hi h;
  h.addr = addr;
  h.stride = T.fb_stride;
  h.fmt = T.fmt;
  h.fb.assign(rows_bytes * static_cast<size_t>(sc_) * static_cast<size_t>(sc_), 0);
  h.ref.assign(rows_bytes, 0);
  hi_.push_back(std::move(h));
  hi_replicate(hi_.back(), 0, 0, hi_.back().stride, kShownRows);
  return &hi_.back();
}

// The guest's pixels of the box, repeated sc x sc times in the copy; `ref` takes them too.
void Ge::hi_replicate(Hi& h, int x0, int y0, int x1, int y1) {
  const int bpp = bytes_per_pixel(h.fmt), S = sc_;
  const u8* guest = mem(h.addr, static_cast<u32>(static_cast<size_t>(h.stride) * kShownRows * bpp));
  if (!guest) return;
  const size_t hw = static_cast<size_t>(h.stride) * S;
  for (int y = y0; y < y1; ++y)
    for (int j = 0; j < S; ++j) {
      u8* row = h.fb.data() + (static_cast<size_t>(y) * S + j) * hw * bpp;
      for (int x = x0; x < x1; ++x) {
        const u8* px = guest + (static_cast<size_t>(y) * h.stride + x) * bpp;
        for (int i = 0; i < S; ++i) std::memcpy(row + (static_cast<size_t>(x) * S + i) * bpp, px, bpp);
      }
    }
  for (int y = y0; y < y1; ++y) std::memcpy(h.ref.data() + (static_cast<size_t>(y) * h.stride + x0) * bpp, guest + (static_cast<size_t>(y) * h.stride + x0) * bpp, static_cast<size_t>(x1 - x0) * bpp);
}

void Ge::note_dirty(float x0, float y0, float x1, float y1) {
  Hi& h = *hi_cur_;
  const int ax = std::max(0, static_cast<int>(std::floor(x0))), ay = std::max(0, static_cast<int>(std::floor(y0)));
  const int bx = std::min(h.stride, static_cast<int>(std::ceil(x1)) + 1), by = std::min(kShownRows, static_cast<int>(std::ceil(y1)) + 1);
  if (ax >= bx || ay >= by) return;
  if (h.dx1 <= h.dx0 || h.dy1 <= h.dy0) {
    h.dx0 = ax; h.dy0 = ay; h.dx1 = bx; h.dy1 = by;
  } else {
    h.dx0 = std::min(h.dx0, ax); h.dy0 = std::min(h.dy0, ay); h.dx1 = std::max(h.dx1, bx); h.dy1 = std::max(h.dy1, by);
  }
}

// After a primitive: `ref` takes what the GE left in the guest's buffer where it drew.
void Ge::hi_sync_ref(Hi& h) {
  if (h.dx1 <= h.dx0 || h.dy1 <= h.dy0) return;
  const int bpp = bytes_per_pixel(h.fmt);
  const u8* guest = mem(h.addr, static_cast<u32>(static_cast<size_t>(h.stride) * kShownRows * bpp));
  if (guest)
    for (int y = h.dy0; y < h.dy1; ++y)
      std::memcpy(h.ref.data() + (static_cast<size_t>(y) * h.stride + h.dx0) * bpp, guest + (static_cast<size_t>(y) * h.stride + h.dx0) * bpp, static_cast<size_t>(h.dx1 - h.dx0) * bpp);
  h.dx0 = h.dx1 = h.dy0 = h.dy1 = 0;
}

// Pixels of the guest's buffer that differ from what the GE left there were written by something else: they are copied into the hi-res picture.
void Ge::hi_reconcile(Hi& h) {
  const int bpp = bytes_per_pixel(h.fmt), S = sc_;
  const u8* guest = mem(h.addr, static_cast<u32>(static_cast<size_t>(h.stride) * kShownRows * bpp));
  if (!guest) return;
  const size_t hw = static_cast<size_t>(h.stride) * S;
  for (int y = 0; y < kShownRows; ++y) {
    const u8* g = guest + static_cast<size_t>(y) * h.stride * bpp;
    u8* r = h.ref.data() + static_cast<size_t>(y) * h.stride * bpp;
    if (std::memcmp(g, r, static_cast<size_t>(kShownCols) * bpp) == 0) continue;
    for (int x = 0; x < kShownCols; ++x) {
      if (std::memcmp(g + static_cast<size_t>(x) * bpp, r + static_cast<size_t>(x) * bpp, bpp) == 0) continue;
      for (int j = 0; j < S; ++j)
        for (int i = 0; i < S; ++i) std::memcpy(h.fb.data() + ((static_cast<size_t>(y) * S + j) * hw + static_cast<size_t>(x) * S + i) * bpp, g + static_cast<size_t>(x) * bpp, bpp);
      std::memcpy(r + static_cast<size_t>(x) * bpp, g + static_cast<size_t>(x) * bpp, bpp);
    }
  }
}

// The primitive again on the copy of its buffer, its depth buffer included.
void Ge::hi_pass(int type, std::vector<Vtx>& verts, int n) {
  Hi* h = hi_cur_;
  if (!h) return;
  const Target saved = t_;
  const int S = sc_;
  // The depth buffer's copy follows the depth buffer the draw names.
  if (saved.zb && (saved.ztest || saved.clear_depth)) {
    if (h->zaddr != saved.zb_addr || h->zstride != saved.z_stride || h->z.empty()) {
      h->zaddr = saved.zb_addr;
      h->zstride = saved.z_stride;
      h->z.assign(static_cast<size_t>(saved.z_stride) * S * kShownRows * S * 2, 0);
      for (int y = 0; y < kShownRows; ++y)
        for (int j = 0; j < S; ++j)
          for (int x = 0; x < saved.z_stride; ++x) {
            const u8* px = saved.zb + (static_cast<size_t>(y) * saved.z_stride + x) * 2;
            for (int i = 0; i < S; ++i) std::memcpy(h->z.data() + ((static_cast<size_t>(y) * S + j) * saved.z_stride * S + static_cast<size_t>(x) * S + i) * 2, px, 2);
          }
    }
    t_.zb = h->z.data();
    t_.z_stride = saved.z_stride * S;
  } else {
    t_.zb = nullptr;
    t_.ztest = t_.zwrite = false;
    t_.clear_depth = false;
  }
  t_.fb = h->fb.data();
  t_.fb_stride = saved.fb_stride * S;
  t_.sx1 = saved.sx1 * S;
  t_.sy1 = saved.sy1 * S;
  t_.sx2 = std::min(saved.sx2, h->stride) * S;
  t_.sy2 = std::min(saved.sy2, kShownRows) * S;
  hs_ = S;
  hi_cur_ = nullptr;  // the copy's own draw records nothing
  draw(type, verts.data(), n);
  hi_cur_ = h;
  hs_ = 1;
  t_ = saved;
}

bool Ge::hires_frame(u32 addr, u32 linesize, u32 format, std::vector<u32>& rgba, int& w, int& h) {
  addr &= 0x1fffffffu;
  Hi* hi = nullptr;
  for (Hi& e : hi_)
    if (e.addr == addr && e.stride == static_cast<int>(linesize) && e.fmt == static_cast<int>(format & 3)) hi = &e;
  if (!hi) return false;
  hi_reconcile(*hi);
  const int S = sc_;
  w = kShownCols * S;
  h = kShownRows * S;
  rgba.resize(static_cast<size_t>(w) * h);
  const size_t hw = static_cast<size_t>(hi->stride) * S;
  const int bpp = bytes_per_pixel(hi->fmt);
  auto x5 = [](u32 v) { return (v << 3) | (v >> 2); };
  auto x6 = [](u32 v) { return (v << 2) | (v >> 4); };
  for (int y = 0; y < h; ++y) {
    const u8* row = hi->fb.data() + static_cast<size_t>(y) * hw * bpp;
    u32* out = &rgba[static_cast<size_t>(y) * w];
    switch (hi->fmt) {
      case 0:
        for (int x = 0; x < w; ++x) { const u32 v = detail::load<u16>(row + 2 * x); out[x] = 0xff000000u | (x5(v >> 11) << 16) | (x6((v >> 5) & 63) << 8) | x5(v & 31); }
        break;
      case 1:
        for (int x = 0; x < w; ++x) { const u32 v = detail::load<u16>(row + 2 * x); out[x] = 0xff000000u | (x5((v >> 10) & 31) << 16) | (x5((v >> 5) & 31) << 8) | x5(v & 31); }
        break;
      case 2:
        for (int x = 0; x < w; ++x) { const u32 v = detail::load<u16>(row + 2 * x); out[x] = 0xff000000u | (((v >> 8) & 15) * 17u << 16) | (((v >> 4) & 15) * 17u << 8) | ((v & 15) * 17u); }
        break;
      default:
        for (int x = 0; x < w; ++x) out[x] = 0xff000000u | (detail::load<u32>(row + 4 * x) & 0x00ffffffu);
        break;
    }
  }
  return true;
}

void Ge::decode_vertex(const u8* p, Vtx& o) const {
  o.sc[0] = o.sc[1] = o.sc[2] = 0;
  const VLayout& L = vl_;
  float w[8] = {};
  for (int i = 0; i < L.nw && i < 8; i++) w[i] = comp(p + L.wo + i * esize(L.wfmt), L.wfmt, false, 1.0f / 128, 1.0f / 32768);
  float uv[2] = {0, 0};
  if (L.tfmt) {
    const int es = esize(L.tfmt);
    for (int i = 0; i < 2; i++) uv[i] = comp(p + L.to + i * es, L.tfmt, false, L.through ? 1.0f : 1.0f / 128, L.through ? 1.0f : 1.0f / 32768);
  }
  float col[4] = {};
  bool hascol = L.cfmt != 0;
  if (hascol) {
    if (L.cfmt == 7) {
      for (int i = 0; i < 4; i++) col[i] = p[L.co + i];
    } else {
      const u32 v = detail::load<u16>(p + L.co);
      auto x5 = [](u32 b) { return static_cast<float>((b << 3) | (b >> 2)); };
      if (L.cfmt == 4) {
        col[0] = x5(v & 31);
        col[1] = static_cast<float>(((v >> 5) & 63) << 2 | ((v >> 5) & 63) >> 4);
        col[2] = x5(v >> 11);
        col[3] = 255;
      } else if (L.cfmt == 5) {
        col[0] = x5(v & 31);
        col[1] = x5((v >> 5) & 31);
        col[2] = x5((v >> 10) & 31);
        col[3] = (v & 0x8000) ? 255.f : 0.f;
      } else {
        for (int i = 0; i < 4; i++) col[i] = static_cast<float>(((v >> (4 * i)) & 15) * 17);
      }
    }
  }
  float n[3] = {0, 0, 1};
  if (L.nfmt) {
    const int es = esize(L.nfmt);
    for (int i = 0; i < 3; i++) n[i] = comp(p + L.no + i * es, L.nfmt, true, 1.0f / 128, 1.0f / 32768);
  }
  float pos[3];
  {
    const int es = esize(L.pfmt);
    // Through mode: x and y are signed 16-bit (the game scrolls sprites over the top/left edge with wrapped values), z is unsigned.
    for (int i = 0; i < 3; i++)
      pos[i] = comp(p + L.po + i * es, L.pfmt, L.through ? (i < 2 && L.pfmt == 2) : true, L.through ? 1.0f : 1.0f / 128, L.through ? 1.0f : 1.0f / 32768);
  }

  if (!hascol) {
    // Without vertex colours the fragment colour is the material ambient colour and alpha (sceGuAmbientColor: commands 0x55 and 0x58).
    col[0] = static_cast<float>(reg_[0x55] & 0xff);
    col[1] = static_cast<float>((reg_[0x55] >> 8) & 0xff);
    col[2] = static_cast<float>((reg_[0x55] >> 16) & 0xff);
    col[3] = static_cast<float>(reg_[0x58] & 0xff);
  }

  if (L.through) {
    o.x = pos[0];
    o.y = pos[1];
    o.z = std::min(std::max(pos[2], 0.0f), 65535.0f);
    o.iw = 1;
    o.u = uv[0];
    o.v = uv[1];
    std::memcpy(o.c, col, sizeof col);
    o.fog = 1;
    return;
  }

  // 3D: skinning, world, lighting, view, projection.
  float mp[3] = {pos[0], pos[1], pos[2]}, mn[3] = {n[0], n[1], n[2]};
  if (L.nw > 0) {
    float sp[3] = {0, 0, 0}, sn[3] = {0, 0, 0};
    for (int i = 0; i < L.nw && i < 8; i++) {
      if (w[i] == 0) continue;
      float t[3];
      mul43(bone_ + 12 * i, pos, t);
      for (int k = 0; k < 3; k++) sp[k] += w[i] * t[k];
      mul33(bone_ + 12 * i, n, t);
      for (int k = 0; k < 3; k++) sn[k] += w[i] * t[k];
    }
    std::memcpy(mp, sp, sizeof sp);
    std::memcpy(mn, sn, sizeof sn);
  }
  float wp[3], wn[3];
  mul43(world_, mp, wp);
  mul33(world_, mn, wn);

  if (reg_[0x17] & 1) {
    float nn[3] = {wn[0], wn[1], wn[2]};
    float len = std::sqrt(nn[0] * nn[0] + nn[1] * nn[1] + nn[2] * nn[2]);
    if (len > 0) for (float& f : nn) f /= len;
    if (reg_[0x51] & 1) for (float& f : nn) f = -f;
    auto rgb = [&](u32 r, float* out) {
      out[0] = (reg_[r] & 0xff) / 255.f;
      out[1] = ((reg_[r] >> 8) & 0xff) / 255.f;
      out[2] = ((reg_[r] >> 16) & 0xff) / 255.f;
    };
    const u32 mu = reg_[0x53] & 7;
    float amb_m[3], dif_m[3], emi[3], scene[3];
    float vc[3] = {col[0] / 255.f, col[1] / 255.f, col[2] / 255.f};
    rgb(0x55, amb_m);
    rgb(0x56, dif_m);
    rgb(0x54, emi);
    rgb(0x5c, scene);
    if (hascol && (mu & 1)) std::memcpy(amb_m, vc, sizeof vc);
    if (hascol && (mu & 2)) std::memcpy(dif_m, vc, sizeof vc);
    float res[3], spec[3] = {0, 0, 0}, spec_m[3];
    rgb(0x57, spec_m);
    if (hascol && (mu & 4)) std::memcpy(spec_m, vc, sizeof vc);
    for (int k = 0; k < 3; k++) res[k] = emi[k] + scene[k] * amb_m[k];
    // The light equations follow the hardware as PPSSPP's software renderer (verified against a PSP) has them: GPU/Software/Lighting.cpp.
    const float spec_exp = fl(0x5b);  // the material's specular power
    for (int i = 0; i < 4; i++) {
      if (!(reg_[0x18 + i] & 1)) continue;
      const u32 kind = reg_[0x5f + i] & 3;  // 0 ambient and diffuse, 1 also specular, 2 diffuse raised to the material's specular power
      const int type = (reg_[0x5f + i] >> 8) & 3;
      float lp[3] = {fl(0x63 + 3 * i), fl(0x64 + 3 * i), fl(0x65 + 3 * i)};
      float L3[3];
      float att = 1;
      if (type == 0) {
        std::memcpy(L3, lp, sizeof lp);
        const float ll = std::sqrt(L3[0] * L3[0] + L3[1] * L3[1] + L3[2] * L3[2]);
        if (ll > 0) for (float& f : L3) f /= ll;
      } else {
        for (int k = 0; k < 3; k++) L3[k] = lp[k] - wp[k];
        const float d2 = L3[0] * L3[0] + L3[1] * L3[1] + L3[2] * L3[2];
        const float d = std::sqrt(d2);
        if (d > 0) {
          for (float& f : L3) f /= d;
        } else {
          L3[0] = L3[1] = 0;
          L3[2] = 1;
        }
        const float den = fl(0x7b + 3 * i) + fl(0x7c + 3 * i) * d + fl(0x7d + 3 * i) * d2;  // the quadratic term takes the squared length
        att = den > 0 ? std::min(1.0f / den, 1.0f) : 0.0f;
      }
      if (type == 2) {
        // The spot direction register points the way the light shines; its dot with the unit vector to the light (the cone's axis seen from the vertex) is compared with the cut-off.
        float d3[3] = {fl(0x6f + 3 * i), fl(0x70 + 3 * i), fl(0x71 + 3 * i)};
        const float dl = std::sqrt(d3[0] * d3[0] + d3[1] * d3[1] + d3[2] * d3[2]);
        const float cosang = dl > 0 ? (L3[0] * d3[0] + L3[1] * d3[1] + L3[2] * d3[2]) / dl : 0;
        if (cosang < fl(0x8b + i)) att = 0;
        else att *= detmath::powf(std::max(cosang, 0.0f), fl(0x87 + i));
      }
      float ndl_raw = nn[0] * L3[0] + nn[1] * L3[1] + nn[2] * L3[2];
      float ndl = std::max(ndl_raw, 0.0f);
      if (kind == 2) ndl = detmath::powf(ndl, spec_exp);
      float la[3], ld[3];
      rgb(0x8f + 3 * i, la);
      rgb(0x90 + 3 * i, ld);
      for (int k = 0; k < 3; k++) res[k] += att * (la[k] * amb_m[k] + ld[k] * dif_m[k] * ndl);
      if (kind == 1 && ndl_raw >= 0) {  // diffuse and specular component: half vector between the light and the eye looking down +z (a zero sum is the eye itself)
        float h[3] = {L3[0], L3[1], L3[2] + 1};
        const float hl = std::sqrt(h[0] * h[0] + h[1] * h[1] + h[2] * h[2]);
        if (hl > 0) for (float& f : h) f /= hl;
        else h[2] = 1;
        const float ndh = std::max(nn[0] * h[0] + nn[1] * h[1] + nn[2] * h[2], 0.0f);
        const float sp = detmath::powf(ndh, spec_exp);
        float ls[3];
        rgb(0x91 + 3 * i, ls);
        for (int k = 0; k < 3; k++) spec[k] += att * ls[k] * spec_m[k] * sp;
      }
    }
    if (reg_[0x5e] & 1) {  // separate specular colour: added after the texture function
      for (int k = 0; k < 3; k++) o.sc[k] = clamp01(spec[k]) * 255.f;
    } else {
      for (int k = 0; k < 3; k++) res[k] += spec[k];
    }
    for (int k = 0; k < 3; k++) col[k] = clamp01(res[k]) * 255.f;
    // The alpha is the material ambient alpha (the vertex alpha when it supplies the ambient colour) times the scene ambient alpha.
    col[3] = clamp01(((hascol && (mu & 1)) ? col[3] : static_cast<float>(reg_[0x58] & 0xff)) / 255.f * static_cast<float>(reg_[0x5d] & 0xff) / 255.f) * 255.f;
  }

  // Texture coordinates.
  if (L.tfmt || (reg_[0xc0] & 3) == 1) {
    const u32 mode = reg_[0xc0] & 3;
    if (mode == 1) {
      float in[3];
      switch ((reg_[0xc0] >> 8) & 3) {
        case 0: std::memcpy(in, pos, sizeof in); break;
        case 1: in[0] = uv[0]; in[1] = uv[1]; in[2] = 0; break;
        default: {
          std::memcpy(in, n, sizeof in);
          if (((reg_[0xc0] >> 8) & 3) == 2) {
            const float len = std::sqrt(in[0] * in[0] + in[1] * in[1] + in[2] * in[2]);
            if (len > 0) for (float& f : in) f /= len;
          }
        }
      }
      float t[3];
      mul43(tgen_, in, t);
      o.u = t[0];
      o.v = t[1];
    } else {
      o.u = uv[0] * fl(0x48) + fl(0x4a);
      o.v = uv[1] * fl(0x49) + fl(0x4b);
    }
  } else {
    o.u = o.v = 0;
  }

  float vp[3];
  mul43(view_, wp, vp);
  const float* P = proj_;
  o.x = P[0] * vp[0] + P[4] * vp[1] + P[8] * vp[2] + P[12];
  o.y = P[1] * vp[0] + P[5] * vp[1] + P[9] * vp[2] + P[13];
  o.z = P[2] * vp[0] + P[6] * vp[1] + P[10] * vp[2] + P[14];
  o.iw = P[3] * vp[0] + P[7] * vp[1] + P[11] * vp[2] + P[15];  // clip w until to_screen
  std::memcpy(o.c, col, sizeof col);
  // Fog: linear in the view space z (negative in front of the eye, so the factor is 1 at the near end and 0 at the end distance): (z + end) * slope, clamped.
  o.fog = (reg_[0x1f] & 1) ? clamp01((vp[2] + fl(0xcd)) * fl(0xce)) : 1.0f;
}

// Clip space -> screen space (viewport, offset); iw becomes 1/w, texture coordinates are premultiplied by it.
void Ge::to_screen(Vtx& v) const {
  const float w = v.iw, iw = 1.0f / w;
  v.x = v.x * iw * fl(0x42) + fl(0x45) - static_cast<float>(reg_[0x4c] & 0xffff) / 16.0f;
  v.y = v.y * iw * fl(0x43) + fl(0x46) - static_cast<float>(reg_[0x4d] & 0xffff) / 16.0f;
  v.z = std::min(std::max(v.z * iw * fl(0x44) + fl(0x47), 0.0f), 65535.0f);
  v.iw = iw;
  v.u *= iw;
  v.v *= iw;
}

}  // namespace psprt

