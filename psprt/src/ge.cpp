// SPDX-License-Identifier: GPL-3.0-or-later
// GE display list interpreter and software rasteriser. Command numbers and argument layouts follow the public PSP SDK headers (pspge.h, pspgu.h)
// and the hardware documentation.
#include "psprt/ge.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "psprt/machine.hpp"

namespace psprt {

namespace {

enum Cmd : u32 {
  NOP = 0x00, VADDR = 0x01, IADDR = 0x02, PRIM = 0x04, BEZIER = 0x05, SPLINE = 0x06, BBOX = 0x07, JUMP = 0x08, BJUMP = 0x09, CALL = 0x0a, RET = 0x0b, END = 0x0c,
  SIGNAL = 0x0e, FINISH = 0x0f, BASE = 0x10, VERTEXTYPE = 0x12, OFFSETADDR = 0x13, ORIGIN = 0x14,
  TEXTUREMAPENABLE = 0x1e, ALPHABLENDENABLE = 0x21, ALPHATESTENABLE = 0x22, ZTESTENABLE = 0x23, CULLFACEENABLE = 0x1d, COLORTESTENABLE = 0x27,
  BONEMATRIXNUMBER = 0x2a, BONEMATRIXDATA = 0x2b,
  WORLDMATRIXNUMBER = 0x3a, WORLDMATRIXDATA = 0x3b, VIEWMATRIXNUMBER = 0x3c, VIEWMATRIXDATA = 0x3d, PROJMATRIXNUMBER = 0x3e, PROJMATRIXDATA = 0x3f,
  TGENMATRIXNUMBER = 0x40, TGENMATRIXDATA = 0x41, VIEWPORTXSCALE = 0x42, VIEWPORTYSCALE = 0x43, VIEWPORTZSCALE = 0x44, VIEWPORTXCENTER = 0x45,
  VIEWPORTYCENTER = 0x46, VIEWPORTZCENTER = 0x47, TEXSCALEU = 0x48, TEXSCALEV = 0x49, TEXOFFSETU = 0x4a, TEXOFFSETV = 0x4b, OFFSETX = 0x4c, OFFSETY = 0x4d,
  MATERIALAMBIENT = 0x55, MATERIALALPHA = 0x58, CULL = 0x9b, FRAMEBUFPTR = 0x9c, FRAMEBUFWIDTH = 0x9d, ZBUFPTR = 0x9e, ZBUFWIDTH = 0x9f,
  TEXADDR0 = 0xa0, TEXBUFWIDTH0 = 0xa8, CLUTADDR = 0xb0, CLUTADDRUPPER = 0xb1, TRANSFERSRC = 0xb2, TRANSFERSRCW = 0xb3, TRANSFERDST = 0xb4, TRANSFERDSTW = 0xb5,
  TEXSIZE0 = 0xb8, TEXMAPMODE = 0xc0, TEXMODE = 0xc2, TEXFORMAT = 0xc3, LOADCLUT = 0xc4, CLUTFORMAT = 0xc5, TEXFILTER = 0xc6, TEXWRAP = 0xc7, TEXFUNC = 0xc9,
  TEXENVCOLOR = 0xca, TEXFLUSH = 0xcb, TEXSYNC = 0xcc, FRAMEBUFPIXFORMAT = 0xd2, CLEARMODE = 0xd3, SCISSOR1 = 0xd4, SCISSOR2 = 0xd5, MINZ = 0xd6, MAXZ = 0xd7,
  COLORTEST = 0xd8, COLORREF = 0xd9, COLORTESTMASK = 0xda, ALPHATEST = 0xdb, STENCILTEST = 0xdc, STENCILOP = 0xdd, ZTEST = 0xde, BLENDMODE = 0xdf,
  BLENDFIXEDA = 0xe0, BLENDFIXEDB = 0xe1, ZWRITEDISABLE = 0xe7, MASKRGB = 0xe8, MASKALPHA = 0xe9, TRANSFERSTART = 0xea, TRANSFERSRCPOS = 0xeb,
  TRANSFERDSTPOS = 0xec, TRANSFERSIZE = 0xee,
};

inline u32 rd32(const u8* p) { u32 v; std::memcpy(&v, p, 4); return v; }
inline u16 rd16(const u8* p) { u16 v; std::memcpy(&v, p, 2); return v; }
inline float rdf(const u8* p) { float v; std::memcpy(&v, p, 4); return v; }

u32 expand565(u16 v) { const u32 r = v & 31, g = (v >> 5) & 63, b = (v >> 11) & 31; return 0xff000000u | ((b * 255 / 31) << 16) | ((g * 255 / 63) << 8) | (r * 255 / 31); }
u32 expand5551(u16 v) { const u32 r = v & 31, g = (v >> 5) & 31, b = (v >> 10) & 31, a = (v >> 15) & 1; return (a ? 0xff000000u : 0) | ((b * 255 / 31) << 16) | ((g * 255 / 31) << 8) | (r * 255 / 31); }
u32 expand4444(u16 v) { const u32 r = v & 15, g = (v >> 4) & 15, b = (v >> 8) & 15, a = (v >> 12) & 15; return ((a * 17) << 24) | ((b * 17) << 16) | ((g * 17) << 8) | (r * 17); }
u16 pack565(u32 c) { return static_cast<u16>(((c & 255) * 31 / 255) | ((((c >> 8) & 255) * 63 / 255) << 5) | ((((c >> 16) & 255) * 31 / 255) << 11)); }
u16 pack5551(u32 c) { return static_cast<u16>(((c & 255) * 31 / 255) | ((((c >> 8) & 255) * 31 / 255) << 5) | ((((c >> 16) & 255) * 31 / 255) << 10) | (((c >> 24) & 255) >= 128 ? 0x8000 : 0)); }
u16 pack4444(u32 c) { return static_cast<u16>(((c & 255) >> 4) | ((((c >> 8) & 255) >> 4) << 4) | ((((c >> 16) & 255) >> 4) << 8) | ((((c >> 24) & 255) >> 4) << 12)); }

bool compare(u32 func, u32 a, u32 b) {  // 0 never, 1 always, 2 equal, 3 notequal, 4 less, 5 lequal, 6 greater, 7 gequal
  switch (func & 7) {
    case 0: return false;
    case 1: return true;
    case 2: return a == b;
    case 3: return a != b;
    case 4: return a < b;
    case 5: return a <= b;
    case 6: return a > b;
    default: return a >= b;
  }
}

}  // namespace

Ge::Ge(Machine& m) : m_(m) {
  proj_[0] = proj_[5] = proj_[10] = proj_[15] = 1;
  world_[0] = world_[4] = world_[8] = 1;
  view_[0] = view_[4] = view_[8] = 1;
  tgen_[0] = tgen_[4] = tgen_[8] = 1;
  clut_.assign(1024, 0);
}

float Ge::fget(u32 arg) const {
  const u32 bits = arg << 8;
  float f;
  std::memcpy(&f, &bits, 4);
  return f;
}

u8* Ge::mem(u32 addr, u32 len) const { return m_.host_ptr(addr, len); }

// The draw and depth buffer pointers name VRAM: with no address byte given (pspgu passes offsets) the buffer lies at the start of VRAM plus the offset.
u32 Ge::fb_addr() const {
  const u32 a = (reg_[FRAMEBUFPTR] & 0x00ffffffu) | ((reg_[FRAMEBUFWIDTH] & 0xff0000u) << 8);
  return a & 0xff000000u ? a : a | kVramBase;
}
u32 Ge::zb_addr() const {
  const u32 a = (reg_[ZBUFPTR] & 0x00ffffffu) | ((reg_[ZBUFWIDTH] & 0xff0000u) << 8);
  return a & 0xff000000u ? a : a | kVramBase;
}

// ---- Lists -------------------------------------------------------------------------------------------------------------------------
u32 Ge::enqueue(u32 list_addr, u32 stall, u32 cbid, u32 arg, bool head) {
  (void)head;
  GeList l;
  l.id = next_list_++;
  l.start = l.pc = list_addr & 0x0fffffffu;
  l.stall = stall ? (stall & 0x0fffffffu) : 0;
  l.cbid = cbid;
  l.arg = arg;
  const u32 id = l.id;
  lists_[id] = l;
  run(lists_[id]);
  return id;
}

s32 Ge::update_stall(u32 id, u32 stall) {
  const auto it = lists_.find(id);
  if (it == lists_.end()) return kErrBadId;
  it->second.stall = stall ? (stall & 0x0fffffffu) : 0;
  if (!it->second.done) run(it->second);
  return 0;
}

s32 Ge::list_status(u32 id) const {
  const auto it = lists_.find(id);
  if (it == lists_.end()) return 0;
  return it->second.done ? 0 : 1;
}

u32 Ge::set_callback(u32 signal_func, u32 signal_arg, u32 finish_func, u32 finish_arg) {
  Callback cb;
  cb.signal_func = signal_func;
  cb.signal_arg = signal_arg;
  cb.finish_func = finish_func;
  cb.finish_arg = finish_arg;
  const u32 id = next_cb_++;
  callbacks_[id] = cb;
  return id;
}

bool Ge::unset_callback(u32 id) { return callbacks_.erase(id) != 0; }

void Ge::fire(u32 func, u32 id, u32 arg) {
  if (!func) return;
  Machine& m = m_;
  const bool saved_i = m.in_interrupt, saved_d = m.intr_disabled;
  m.in_interrupt = true;
  m.intr_cpu->r[29] = m.intr_stack + 0x8000 - 0x180;
  m.call_guest(*m.intr_cpu, func, id, arg);
  m.in_interrupt = saved_i;
  m.intr_disabled = saved_d;
}

void Ge::run(GeList& l) {
  for (u64 guard = 0; !l.done && guard < 100000000ull; ++guard) {
    if (l.stall && l.pc == l.stall) return;
    const u8* p = mem(l.pc, 4);
    if (!p) {
      std::fprintf(stderr, "psprt: GE list pc 0x%08x is not memory\n", l.pc);
      l.done = true;
      return;
    }
    const u32 cmd = rd32(p);
    l.pc += 4;
    exec(l, cmd >> 24, cmd & 0x00ffffffu);
  }
}

void Ge::exec(GeList& l, u32 op, u32 arg) {
  ++command_counts[op];
  reg_[op] = arg;
  auto addr_of = [&](u32 a) { return ((reg_[BASE] & 0x00ff0000u) << 8 | (a & 0x00ffffffu)) + (reg_[OFFSETADDR] << 8); };
  switch (op) {
    case NOP: case BASE: case VERTEXTYPE: case ORIGIN: case OFFSETADDR: break;
    case VADDR: vaddr_ = addr_of(arg); break;
    case IADDR: iaddr_ = addr_of(arg); break;
    case PRIM: prim((arg >> 16) & 7, arg & 0xffff); break;
    case JUMP: l.pc = addr_of(arg) & ~3u; break;
    case CALL: l.call_stack.push_back(l.pc); l.pc = addr_of(arg) & ~3u; break;
    case RET:
      if (!l.call_stack.empty()) { l.pc = l.call_stack.back(); l.call_stack.pop_back(); }
      break;
    case END: l.done = true; break;
    case FINISH: {
      const auto cb = callbacks_.find(l.cbid);
      if (cb != callbacks_.end()) fire(cb->second.finish_func, l.id, cb->second.finish_arg);
      break;
    }
    case SIGNAL: {
      const auto cb = callbacks_.find(l.cbid);
      if (cb != callbacks_.end() && cb->second.signal_func) fire(cb->second.signal_func, l.id, cb->second.signal_arg);
      break;
    }
    case WORLDMATRIXNUMBER: world_idx_ = arg & 15; break;
    case WORLDMATRIXDATA: if (world_idx_ < 12) world_[world_idx_++] = fget(arg); break;
    case VIEWMATRIXNUMBER: view_idx_ = arg & 15; break;
    case VIEWMATRIXDATA: if (view_idx_ < 12) view_[view_idx_++] = fget(arg); break;
    case PROJMATRIXNUMBER: proj_idx_ = arg & 31; break;
    case PROJMATRIXDATA: if (proj_idx_ < 16) proj_[proj_idx_++] = fget(arg); break;
    case TGENMATRIXNUMBER: tgen_idx_ = arg & 15; break;
    case TGENMATRIXDATA: if (tgen_idx_ < 12) tgen_[tgen_idx_++] = fget(arg); break;
    case BONEMATRIXNUMBER: bone_idx_ = arg & 127; break;
    case BONEMATRIXDATA:
      if (bone_idx_ < 96) bone_[bone_idx_ / 12][bone_idx_ % 12] = fget(arg);
      ++bone_idx_;
      break;
    case LOADCLUT: load_clut(); break;
    case TRANSFERSTART: block_transfer(); break;
    case TEXFLUSH: case TEXSYNC: break;
    default: break;
  }
}

// ---- CLUT and block transfer -------------------------------------------------------------------------------------------------------
// LOADCLUT copies the palette as the game wrote it; the entries are interpreted with the CLUTFORMAT that is current when a texel is sampled.
void Ge::load_clut() {
  const u32 addr = (reg_[CLUTADDR] & 0x00ffffffu) | ((reg_[CLUTADDRUPPER] & 0x00ff0000u) << 8);
  const u32 blocks = reg_[LOADCLUT] & 0x3f;
  const u32 bytes = std::min<u32>(blocks * 32, static_cast<u32>(clut_.size() * 4));
  const u8* p = mem(addr, bytes);
  if (!p) return;
  std::fill(clut_.begin(), clut_.end(), 0u);
  std::memcpy(clut_.data(), p, bytes);
}

u32 Ge::clut_entry(u32 index) const {
  const u32 fmt = reg_[CLUTFORMAT] & 3;
  if (fmt == 3) return clut_[index & 1023];
  const u16 v = static_cast<u16>(clut_[(index & 2047) >> 1] >> (16 * (index & 1)));
  return fmt == 0 ? expand565(v) : fmt == 1 ? expand5551(v) : expand4444(v);
}

void Ge::block_transfer() {
  const u32 src = (reg_[TRANSFERSRC] & 0x00ffffffu) | ((reg_[TRANSFERSRCW] & 0x00ff0000u) << 8);
  const u32 dst = (reg_[TRANSFERDST] & 0x00ffffffu) | ((reg_[TRANSFERDSTW] & 0x00ff0000u) << 8);
  const u32 sw = reg_[TRANSFERSRCW] & 0x7ff, dw = reg_[TRANSFERDSTW] & 0x7ff;
  const u32 sx = reg_[TRANSFERSRCPOS] & 0x3ff, sy = (reg_[TRANSFERSRCPOS] >> 10) & 0x3ff;
  const u32 dx = reg_[TRANSFERDSTPOS] & 0x3ff, dy = (reg_[TRANSFERDSTPOS] >> 10) & 0x3ff;
  const u32 w = (reg_[TRANSFERSIZE] & 0x3ff) + 1, h = ((reg_[TRANSFERSIZE] >> 10) & 0x3ff) + 1;
  const u32 bpp = (reg_[TRANSFERSTART] & 1) ? 4 : 2;
  for (u32 y = 0; y < h; ++y) {
    const u8* s = mem(src + ((sy + y) * sw + sx) * bpp, w * bpp);
    u8* d = mem(dst + ((dy + y) * dw + dx) * bpp, w * bpp);
    if (!s || !d) break;
    std::memmove(d, s, w * bpp);
  }
}

// ---- Vertices ----------------------------------------------------------------------------------------------------------------------
namespace {
struct VType {
  u32 tex, col, nrm, pos, wgt, idx, nweights, nmorph;
  bool through;
};
VType decode_type(u32 t) {
  VType v;
  v.tex = t & 3;
  v.col = (t >> 2) & 7;
  v.nrm = (t >> 5) & 3;
  v.pos = (t >> 7) & 3;
  v.wgt = (t >> 9) & 3;
  v.idx = (t >> 11) & 3;
  v.nweights = v.wgt ? ((t >> 14) & 7) + 1 : 0;
  v.nmorph = ((t >> 18) & 7) + 1;
  v.through = (t >> 23) & 1;
  return v;
}
u32 comp_size(u32 fmt) { return fmt == 3 ? 4 : fmt; }  // 0 none, 1 8 bit, 2 16 bit, 3 float
u32 col_size(u32 f) { return f == 7 ? 4 : f >= 4 ? 2 : 0; }
u32 align(u32 a, u32 n) { return (a + n - 1) & ~(n - 1); }

u32 vertex_size(const VType& v, u32* off_tex = nullptr, u32* off_col = nullptr, u32* off_nrm = nullptr, u32* off_pos = nullptr) {
  u32 o = 0, maxa = 1;
  auto place = [&](u32 size, u32 count, u32* out) {
    if (!size) return;
    o = align(o, size);
    maxa = std::max(maxa, size);
    if (out) *out = o;
    o += size * count;
  };
  place(comp_size(v.wgt), v.nweights, nullptr);
  place(comp_size(v.tex), 2, off_tex);
  place(col_size(v.col), 1, off_col);
  place(comp_size(v.nrm), 3, off_nrm);
  place(comp_size(v.pos), 3, off_pos);
  return align(o, maxa);
}
}  // namespace

bool Ge::read_vertex(u32 addr, Vertex& out, bool&) {
  const VType t = decode_type(reg_[VERTEXTYPE]);
  u32 ot = 0, oc = 0, on = 0, op = 0;
  const u32 size = vertex_size(t, &ot, &oc, &on, &op);
  const u8* p = mem(addr, size * t.nmorph);
  if (!p) return false;
  float pos[3] = {0, 0, 0};
  switch (t.pos) {
    case 1: for (int i = 0; i < 3; ++i) pos[i] = t.through ? static_cast<float>(static_cast<s8>(p[op + i])) : static_cast<s8>(p[op + i]) / 127.0f; break;
    case 2: for (int i = 0; i < 3; ++i) { const s16 v = static_cast<s16>(rd16(p + op + 2 * i)); pos[i] = t.through ? (i == 2 ? static_cast<float>(static_cast<u16>(v)) : static_cast<float>(v)) : v / 32767.0f; } break;
    case 3: for (int i = 0; i < 3; ++i) pos[i] = rdf(p + op + 4 * i); break;
    default: break;
  }
  out.u = out.v = 0;
  switch (t.tex) {
    case 1: out.u = p[ot]; out.v = p[ot + 1]; if (!t.through) { out.u /= 128.0f; out.v /= 128.0f; } break;
    case 2: out.u = rd16(p + ot); out.v = rd16(p + ot + 2); if (!t.through) { out.u /= 32768.0f; out.v /= 32768.0f; } break;
    case 3: out.u = rdf(p + ot); out.v = rdf(p + ot + 4); break;
    default: break;
  }
  switch (t.col) {
    case 4: out.color = expand565(rd16(p + oc)); break;
    case 5: out.color = expand5551(rd16(p + oc)); break;
    case 6: out.color = expand4444(rd16(p + oc)); break;
    case 7: out.color = rd32(p + oc); break;
    default: {
      const u32 amb = reg_[MATERIALAMBIENT] & 0xffffff, al = reg_[MATERIALALPHA] & 0xff;
      out.color = amb | (al << 24);
      break;
    }
  }
  if (t.through) {
    out.x = pos[0];
    out.y = pos[1];
    out.z = pos[2];
    out.w = 1;
    return true;
  }
  // transform: world, view, projection, viewport
  float x = pos[0], y = pos[1], z = pos[2];
  auto xf = [](const float* mtx, float a, float b, float c, float& ox, float& oy, float& oz) {
    ox = mtx[0] * a + mtx[3] * b + mtx[6] * c + mtx[9];
    oy = mtx[1] * a + mtx[4] * b + mtx[7] * c + mtx[10];
    oz = mtx[2] * a + mtx[5] * b + mtx[8] * c + mtx[11];
  };
  float wx, wy, wz, vx, vy, vz;
  xf(world_, x, y, z, wx, wy, wz);
  xf(view_, wx, wy, wz, vx, vy, vz);
  const float* P = proj_;
  const float cx = P[0] * vx + P[4] * vy + P[8] * vz + P[12];
  const float cy = P[1] * vx + P[5] * vy + P[9] * vz + P[13];
  const float cz = P[2] * vx + P[6] * vy + P[10] * vz + P[14];
  const float cw = P[3] * vx + P[7] * vy + P[11] * vz + P[15];
  const float iw = cw != 0 ? 1.0f / cw : 0;
  out.x = fget(reg_[VIEWPORTXCENTER]) + cx * iw * fget(reg_[VIEWPORTXSCALE]) - static_cast<float>(reg_[OFFSETX] & 0xffff) / 16.0f;
  out.y = fget(reg_[VIEWPORTYCENTER]) + cy * iw * fget(reg_[VIEWPORTYSCALE]) - static_cast<float>(reg_[OFFSETY] & 0xffff) / 16.0f;
  out.z = fget(reg_[VIEWPORTZCENTER]) + cz * iw * fget(reg_[VIEWPORTZSCALE]);
  out.w = iw;
  out.u = out.u * fget(reg_[TEXSCALEU]) + fget(reg_[TEXOFFSETU]);
  out.v = out.v * fget(reg_[TEXSCALEV]) + fget(reg_[TEXOFFSETV]);
  return true;
}

void Ge::prim(u32 type, u32 count) {
  ++prims;
  static const bool trace = std::getenv("PSPRT_GE_TRACE") != nullptr;
  if (trace && m_.frames_shown >= static_cast<u64>(std::strtoull(std::getenv("PSPRT_GE_TRACE"), nullptr, 10))) {
    std::fprintf(stderr, "[ge] f%llu prim type %u count %u vtype %06x fb %08x fmt %u z %08x tex %u@%08x fmt %u size %02x blend %u/%08x atest %u/%08x ztest %u clear %u vaddr %08x clutfmt %06x texmode %x func %06x filter %x\n",
                 static_cast<unsigned long long>(m_.frames_shown), type, count, reg_[VERTEXTYPE], fb_addr(), reg_[FRAMEBUFPIXFORMAT] & 3, zb_addr(), reg_[TEXTUREMAPENABLE] & 1,
                 (reg_[TEXADDR0] & 0xffffff) | ((reg_[TEXBUFWIDTH0] & 0xf0000) << 8), reg_[TEXFORMAT] & 15, reg_[TEXSIZE0] & 0xffff, reg_[ALPHABLENDENABLE] & 1, reg_[BLENDMODE],
                 reg_[ALPHATESTENABLE] & 1, reg_[ALPHATEST], reg_[ZTESTENABLE] & 1, reg_[CLEARMODE] & 1, vaddr_, reg_[CLUTFORMAT], reg_[TEXMODE], reg_[TEXFUNC], reg_[TEXFILTER]);
  }
  const VType t = decode_type(reg_[VERTEXTYPE]);
  const u32 size = vertex_size(t) * t.nmorph;
  if (!vaddr_ || !size) return;
  std::vector<Vertex> verts(count);
  for (u32 i = 0; i < count; ++i) {
    u32 index = i;
    if (t.idx) {
      const u8* ip = mem(iaddr_ + i * (t.idx == 1 ? 1 : 2), t.idx == 1 ? 1 : 2);
      if (!ip) return;
      index = t.idx == 1 ? *ip : rd16(ip);
    }
    bool ok = true;
    if (!read_vertex(vaddr_ + index * size, verts[i], ok)) return;
  }
  if (trace && type == 6 && count >= 2 && m_.frames_shown >= static_cast<u64>(std::strtoull(std::getenv("PSPRT_GE_TRACE"), nullptr, 10)))
    std::fprintf(stderr, "[ge]   sprite (%g,%g)-(%g,%g) uv (%g,%g)-(%g,%g) color %08x/%08x alpha-mat %02x clut %08x %08x %08x %08x %08x %08x\n", verts[0].x, verts[0].y, verts[1].x, verts[1].y,
                 verts[0].u, verts[0].v, verts[1].u, verts[1].v, verts[0].color, verts[1].color, reg_[MATERIALALPHA] & 0xff, clut_[0], clut_[1], clut_[2], clut_[3], clut_[4], clut_[5]);
  switch (type) {
    case 0: for (u32 i = 0; i < count; ++i) draw_point(verts[i]); break;
    case 1: for (u32 i = 0; i + 1 < count; i += 2) draw_line(verts[i], verts[i + 1]); break;
    case 2: for (u32 i = 0; i + 1 < count; ++i) draw_line(verts[i], verts[i + 1]); break;
    case 3: for (u32 i = 0; i + 2 < count; i += 3) draw_triangle(verts[i], verts[i + 1], verts[i + 2]); break;
    case 4: for (u32 i = 0; i + 2 < count; ++i) { if (i & 1) draw_triangle(verts[i + 1], verts[i], verts[i + 2]); else draw_triangle(verts[i], verts[i + 1], verts[i + 2]); } break;
    case 5: for (u32 i = 1; i + 1 < count; ++i) draw_triangle(verts[0], verts[i], verts[i + 1]); break;
    case 6: for (u32 i = 0; i + 1 < count; i += 2) draw_sprite(verts[i], verts[i + 1]); break;
    default: break;
  }
}

// ---- Textures ----------------------------------------------------------------------------------------------------------------------
u32 Ge::texel(int x, int y) const {
  const u32 w = 1u << (reg_[TEXSIZE0] & 15), h = 1u << ((reg_[TEXSIZE0] >> 8) & 15);
  const u32 wrap = reg_[TEXWRAP];
  if (wrap & 1) x = ((x % static_cast<int>(w)) + w) % w; else x = std::clamp(x, 0, static_cast<int>(w) - 1);
  if (wrap & 0x100) y = ((y % static_cast<int>(h)) + h) % h; else y = std::clamp(y, 0, static_cast<int>(h) - 1);
  const u32 addr = (reg_[TEXADDR0] & 0x00ffffffu) | ((reg_[TEXBUFWIDTH0] & 0x000f0000u) << 8);
  const u32 stride = reg_[TEXBUFWIDTH0] & 0x7ff;
  const u32 fmt = reg_[TEXFORMAT] & 15;
  const bool swizzled = reg_[TEXMODE] & 1;
  u32 bits = 0;  // bits per texel
  switch (fmt) {
    case 0: case 1: case 2: case 6: bits = 16; break;
    case 3: case 7: bits = 32; break;
    case 4: bits = 4; break;
    case 5: bits = 8; break;
    default: bits = 0; break;
  }
  if (!bits) return 0xffff00ffu;  // DXT: not implemented
  const u32 row_bytes = stride * bits / 8;
  u32 byte_off;
  if (swizzled) {
    const u32 xb = static_cast<u32>(x) * bits / 8;
    byte_off = ((static_cast<u32>(y) / 8) * (row_bytes / 16) + xb / 16) * 128 + (static_cast<u32>(y) % 8) * 16 + (xb % 16);
  } else {
    byte_off = static_cast<u32>(y) * row_bytes + static_cast<u32>(x) * bits / 8;
  }
  const u8* p = mem(addr + byte_off, 4);
  if (!p) return 0;
  auto from_clut = [&](u32 idx) {
    const u32 cf = reg_[CLUTFORMAT];
    const u32 shift = (cf >> 2) & 31, mask = (cf >> 8) & 255, start = (cf >> 16) & 31;
    return clut_entry(((idx >> shift) & mask) | (start << 4));
  };
  switch (fmt) {
    case 0: return expand565(rd16(p));
    case 1: return expand5551(rd16(p));
    case 2: return expand4444(rd16(p));
    case 3: return rd32(p);
    case 4: return from_clut((x & 1) ? (p[0] >> 4) : (p[0] & 15));
    case 5: return from_clut(p[0]);
    case 6: return from_clut(rd16(p));
    default: return from_clut(rd32(p));
  }
}

u32 Ge::sample_texture(float u, float v) const {
  const u32 w = 1u << (reg_[TEXSIZE0] & 15), h = 1u << ((reg_[TEXSIZE0] >> 8) & 15);
  const bool through = (reg_[VERTEXTYPE] >> 23) & 1;
  const float fu = through ? u : u * static_cast<float>(w), fv = through ? v : v * static_cast<float>(h);
  if ((reg_[TEXFILTER] & 0xff) == 0 || (reg_[TEXFILTER] & 0xff) == 2 || (reg_[TEXFILTER] & 0xff) == 4) {  // nearest (also the mipmap nearest modes)
    return texel(static_cast<int>(std::floor(fu)), static_cast<int>(std::floor(fv)));
  }
  // bilinear
  const float x = fu - 0.5f, y = fv - 0.5f;
  const int x0 = static_cast<int>(std::floor(x)), y0 = static_cast<int>(std::floor(y));
  const float ax = x - x0, ay = y - y0;
  const u32 c00 = texel(x0, y0), c10 = texel(x0 + 1, y0), c01 = texel(x0, y0 + 1), c11 = texel(x0 + 1, y0 + 1);
  u32 out = 0;
  for (int s = 0; s < 32; s += 8) {
    const float a = (c00 >> s & 255) * (1 - ax) + (c10 >> s & 255) * ax;
    const float b = (c01 >> s & 255) * (1 - ax) + (c11 >> s & 255) * ax;
    out |= static_cast<u32>(std::clamp(a * (1 - ay) + b * ay + 0.5f, 0.0f, 255.0f)) << s;
  }
  return out;
}

// ---- Pixels ------------------------------------------------------------------------------------------------------------------------
// `color` is the interpolated vertex color (0xAABBGGRR). Returns whether the pixel was written.
bool Ge::plot(int x, int y, float z, u32 color, float u, float v, u32 vertex_color, bool textured) {
  (void)vertex_color;
  const u32 sc1 = reg_[SCISSOR1], sc2 = reg_[SCISSOR2];
  const int sx0 = sc1 & 0x3ff, sy0 = (sc1 >> 10) & 0x3ff, sx1 = sc2 & 0x3ff, sy1 = (sc2 >> 10) & 0x3ff;
  if (x < sx0 || x > sx1 || y < sy0 || y > sy1) return false;
  const u32 fmt = reg_[FRAMEBUFPIXFORMAT] & 3;
  const u32 stride = reg_[FRAMEBUFWIDTH] & 0x7ff;
  const u32 bpp = fmt == 3 ? 4 : 2;
  u8* fp = mem(fb_addr() + (static_cast<u32>(y) * stride + static_cast<u32>(x)) * bpp, bpp);
  if (!fp) return false;
  const bool clear = reg_[CLEARMODE] & 1;
  const u32 zv = static_cast<u32>(std::clamp(z, 0.0f, 65535.0f));
  if (clear) {
    const u32 flags = (reg_[CLEARMODE] >> 8) & 7;
    if (flags & 1) {
      const u32 mask_rgb = ~reg_[MASKRGB] & 0xffffff, mask_a = (reg_[MASKALPHA] & 0xff) ? 0 : 0xff;
      u32 old = 0;
      switch (fmt) { case 0: old = expand565(rd16(fp)); break; case 1: old = expand5551(rd16(fp)); break; case 2: old = expand4444(rd16(fp)); break; default: old = rd32(fp); }
      u32 nc = (color & (mask_rgb | (mask_a << 24) | (flags & 2 ? 0xff000000u : 0))) | (old & ~(mask_rgb | ((flags & 2) ? 0xff000000u : 0)));
      if (!(flags & 2)) nc = (nc & 0x00ffffffu) | (old & 0xff000000u);
      switch (fmt) { case 0: { const u16 w = pack565(nc); std::memcpy(fp, &w, 2); break; } case 1: { const u16 w = pack5551(nc); std::memcpy(fp, &w, 2); break; } case 2: { const u16 w = pack4444(nc); std::memcpy(fp, &w, 2); break; } default: std::memcpy(fp, &nc, 4); }
    }
    if (flags & 4) {
      if (u8* zp = mem(zb_addr() + (static_cast<u32>(y) * (reg_[ZBUFWIDTH] & 0x7ff) + static_cast<u32>(x)) * 2, 2)) {
        const u16 w = static_cast<u16>(zv);
        std::memcpy(zp, &w, 2);
      }
    }
    return true;
  }
  u32 src = color;
  if (textured && (reg_[TEXTUREMAPENABLE] & 1)) {
    const u32 t = sample_texture(u, v);
    const u32 func = reg_[TEXFUNC] & 7;
    const bool use_alpha = (reg_[TEXFUNC] >> 8) & 1;
    const bool doubled = (reg_[TEXFUNC] >> 16) & 1;
    u32 r = t & 255, g = (t >> 8) & 255, b = (t >> 16) & 255, a = use_alpha ? t >> 24 : 255;
    const u32 cr = color & 255, cg = (color >> 8) & 255, cb = (color >> 16) & 255, ca = color >> 24;
    switch (func) {
      case 0: r = r * cr / 255; g = g * cg / 255; b = b * cb / 255; a = use_alpha ? a * ca / 255 : ca; break;           // modulate
      case 1: if (!use_alpha) a = ca; break;                                                                         // decal (the texture replaces the color)
      case 2: {                                                                                                      // blend with the environment color
        const u32 env = reg_[TEXENVCOLOR];
        r = (r * cr + (env & 255) * (255 - cr)) / 255;
        g = (g * cg + ((env >> 8) & 255) * (255 - cg)) / 255;
        b = (b * cb + ((env >> 16) & 255) * (255 - cb)) / 255;
        a = use_alpha ? a * ca / 255 : ca;
        break;
      }
      case 3: if (!use_alpha) a = ca; break;                                                                         // replace
      default: r = std::min(255u, r + cr); g = std::min(255u, g + cg); b = std::min(255u, b + cb); a = use_alpha ? a * ca / 255 : ca; break;  // add
    }
    if (doubled) { r = std::min(255u, r * 2); g = std::min(255u, g * 2); b = std::min(255u, b * 2); }
    src = (a << 24) | (b << 16) | (g << 8) | r;
  }
  if ((reg_[ALPHATESTENABLE] & 1)) {
    const u32 at = reg_[ALPHATEST];
    if (!compare(at & 7, (src >> 24) & (at >> 16 & 255), (at >> 8) & 255 & (at >> 16 & 255))) return false;
  }
  u16* zp = nullptr;
  if (reg_[ZTESTENABLE] & 1) {
    zp = reinterpret_cast<u16*>(mem(zb_addr() + (static_cast<u32>(y) * (reg_[ZBUFWIDTH] & 0x7ff) + static_cast<u32>(x)) * 2, 2));
    if (zp) {
      u16 old;
      std::memcpy(&old, zp, 2);
      if (!compare(reg_[ZTEST] & 7, zv, old)) return false;
    }
  }
  u32 dst = 0;
  switch (fmt) { case 0: dst = expand565(rd16(fp)); break; case 1: dst = expand5551(rd16(fp)); break; case 2: dst = expand4444(rd16(fp)); break; default: dst = rd32(fp); }
  u32 out = src;
  if (reg_[ALPHABLENDENABLE] & 1) {
    const u32 bm = reg_[BLENDMODE];
    const u32 sf = bm & 15, df = (bm >> 4) & 15, eq = (bm >> 8) & 7;
    auto factor = [&](u32 f, bool is_src, int ch) -> float {  // ch: 0..2 colour channel, 3 alpha
      const float sa = ((src >> 24) & 255) / 255.0f, da = ((dst >> 24) & 255) / 255.0f;
      const float sc = ((src >> (8 * ch)) & 255) / 255.0f, dc = ((dst >> (8 * ch)) & 255) / 255.0f;
      switch (f) {
        case 0: return is_src ? dc : sc;
        case 1: return 1 - (is_src ? dc : sc);
        case 2: return sa;
        case 3: return 1 - sa;
        case 4: return da;
        case 5: return 1 - da;
        case 6: return std::min(1.0f, 2 * sa);
        case 7: return std::max(0.0f, 1 - 2 * sa);
        case 8: return std::min(1.0f, 2 * da);
        case 9: return std::max(0.0f, 1 - 2 * da);
        default: return (((is_src ? reg_[BLENDFIXEDA] : reg_[BLENDFIXEDB]) >> (8 * (ch == 3 ? 0 : ch))) & 255) / 255.0f;
      }
    };
    u32 res = 0;
    for (int ch = 0; ch < 3; ++ch) {
      const float s = ((src >> (8 * ch)) & 255) / 255.0f, d = ((dst >> (8 * ch)) & 255) / 255.0f;
      const float fs = factor(sf, true, ch), fd = factor(df, false, ch);
      float r;
      switch (eq) {
        case 0: r = s * fs + d * fd; break;
        case 1: r = s * fs - d * fd; break;
        case 2: r = d * fd - s * fs; break;
        case 3: r = std::min(s, d); break;
        case 4: r = std::max(s, d); break;
        default: r = std::fabs(s * fs - d * fd); break;
      }
      res |= static_cast<u32>(std::clamp(r, 0.0f, 1.0f) * 255.0f + 0.5f) << (8 * ch);
    }
    out = res | (src & 0xff000000u);
  }
  // masks: a set bit in MASKRGB keeps the old bit
  const u32 keep = reg_[MASKRGB] & 0xffffff;
  out = (out & ~keep) | (dst & keep);
  switch (fmt) {
    case 0: { const u16 w = pack565(out); std::memcpy(fp, &w, 2); break; }
    case 1: { const u16 w = pack5551(out); std::memcpy(fp, &w, 2); break; }
    case 2: { const u16 w = pack4444(out); std::memcpy(fp, &w, 2); break; }
    default: std::memcpy(fp, &out, 4);
  }
  if (zp && !(reg_[ZWRITEDISABLE] & 1)) {
    const u16 w = static_cast<u16>(zv);
    std::memcpy(zp, &w, 2);
  }
  return true;
}

// ---- Primitives --------------------------------------------------------------------------------------------------------------------
namespace {
u32 lerp_color(u32 c0, u32 c1, u32 c2, float l0, float l1, float l2) {
  u32 out = 0;
  for (int s = 0; s < 32; s += 8) {
    const float v = ((c0 >> s) & 255) * l0 + ((c1 >> s) & 255) * l1 + ((c2 >> s) & 255) * l2;
    out |= static_cast<u32>(std::clamp(v + 0.5f, 0.0f, 255.0f)) << s;
  }
  return out;
}
}  // namespace

void Ge::draw_triangle(const Vertex& a, const Vertex& b, const Vertex& c) {
  ++triangles;
  const bool through = (reg_[VERTEXTYPE] >> 23) & 1;
  const bool clear = reg_[CLEARMODE] & 1;
  const float area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
  if (area == 0) return;
  if (!through && !clear && (reg_[CULLFACEENABLE] & 1)) {
    if (reg_[CULL] & 1 ? area < 0 : area > 0) return;
  }
  if (clear) {  // a clear is drawn as a sprite spanning two corners
    draw_sprite(a, c);
    return;
  }
  const int minx = static_cast<int>(std::floor(std::min({a.x, b.x, c.x}))), maxx = static_cast<int>(std::ceil(std::max({a.x, b.x, c.x})));
  const int miny = static_cast<int>(std::floor(std::min({a.y, b.y, c.y}))), maxy = static_cast<int>(std::ceil(std::max({a.y, b.y, c.y})));
  const bool flat = ((reg_[0x50] & 1) == 0) && false;
  (void)flat;
  const bool textured = (reg_[TEXTUREMAPENABLE] & 1) != 0 && (decode_type(reg_[VERTEXTYPE]).tex != 0);
  const int x0 = std::max(minx, 0), x1 = std::min(maxx, 1023), y0 = std::max(miny, 0), y1 = std::min(maxy, 1023);
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      const float px = x + 0.5f, py = y + 0.5f;
      float l0 = ((b.x - px) * (c.y - py) - (c.x - px) * (b.y - py)) / area;
      float l1 = ((c.x - px) * (a.y - py) - (a.x - px) * (c.y - py)) / area;
      float l2 = 1 - l0 - l1;
      if (l0 < 0 || l1 < 0 || l2 < 0) continue;
      float u, v, z = l0 * a.z + l1 * b.z + l2 * c.z;
      if (!through) {
        const float w0 = l0 * a.w, w1 = l1 * b.w, w2 = l2 * c.w, ws = w0 + w1 + w2;
        if (ws == 0) continue;
        u = (w0 * a.u + w1 * b.u + w2 * c.u) / ws;
        v = (w0 * a.v + w1 * b.v + w2 * c.v) / ws;
      } else {
        u = l0 * a.u + l1 * b.u + l2 * c.u;
        v = l0 * a.v + l1 * b.v + l2 * c.v;
      }
      const u32 col = (reg_[0x50] & 1) ? lerp_color(a.color, b.color, c.color, l0, l1, l2) : c.color;  // flat shading uses the last vertex
      plot(x, y, z, col, u, v, col, textured);
    }
  }
}

void Ge::draw_sprite(const Vertex& a, const Vertex& b) {
  ++sprites;
  const bool clear = reg_[CLEARMODE] & 1;
  const bool textured = (reg_[TEXTUREMAPENABLE] & 1) != 0 && (decode_type(reg_[VERTEXTYPE]).tex != 0);
  const float lx = std::min(a.x, b.x), rx = std::max(a.x, b.x), ty = std::min(a.y, b.y), by = std::max(a.y, b.y);
  const int x0 = static_cast<int>(std::floor(lx)), x1 = static_cast<int>(std::ceil(rx)), y0 = static_cast<int>(std::floor(ty)), y1 = static_cast<int>(std::ceil(by));
  const float dx = b.x - a.x, dy = b.y - a.y;
  const float z = b.z;
  for (int y = std::max(y0, 0); y < std::min(y1, 1024); ++y) {
    for (int x = std::max(x0, 0); x < std::min(x1, 1024); ++x) {
      const float fx = dx != 0 ? (x + 0.5f - a.x) / dx : 0, fy = dy != 0 ? (y + 0.5f - a.y) / dy : 0;
      const float u = a.u + (b.u - a.u) * fx, v = a.v + (b.v - a.v) * fy;
      plot(x, y, z, b.color, u, v, b.color, textured);
    }
  }
}

void Ge::draw_line(const Vertex& a, const Vertex& b) {
  const int n = static_cast<int>(std::max(std::fabs(b.x - a.x), std::fabs(b.y - a.y)));
  for (int i = 0; i <= n; ++i) {
    const float t = n ? static_cast<float>(i) / n : 0;
    plot(static_cast<int>(a.x + (b.x - a.x) * t), static_cast<int>(a.y + (b.y - a.y) * t), a.z + (b.z - a.z) * t, b.color, 0, 0, b.color, false);
  }
}

void Ge::draw_point(const Vertex& a) { plot(static_cast<int>(a.x), static_cast<int>(a.y), a.z, a.color, 0, 0, a.color, false); }

}  // namespace psprt
