// SPDX-License-Identifier: GPL-3.0-or-later
// VIF1: register file, VIF code decoder (word granular state machine: codes and their data may be split anywhere), UNPACK, MPG,
// DIRECT and microprogram start. See vif.hpp for the contract.
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <exception>
#include <mutex>
#include <thread>

#include "ps2rt/thread_name.hpp"
#include "vif1_impl.hpp"

namespace ps2rt {

bool set_vu1_engine(const std::string& name) {
  if (name != "jit" && name != "fast" && name != "interp") return false;
  vu1::set_default_engine(name == "jit" ? vu1::Engine::Jit : name == "fast" ? vu1::Engine::Fast : vu1::Engine::Interp);
  return true;
}

Vif1::Impl::Impl(Memory& m, GifSink* s, std::unique_ptr<GifSink> own) : mem(m), owned(std::move(own)), sink(s) { vu.sink = s; }

namespace {
// The feeder may be this many words of commands ahead of the thread (about 16 MiB) before it waits.
constexpr std::size_t kMaxQueuedWords = 4u << 20;
}  // namespace

void Vif1::Impl::emit_vec(u32 daddr, u32 lanes, const u32 v[4]) {
  if (vec_open == ~std::size_t(0)) {
    vec_open = stage.size();
    stage.push_back(kVec << 24);
  }
  ++stage[vec_open];
  stage.push_back((daddr << 4) | lanes);
  stage.insert(stage.end(), v, v + 4);
}

void Vif1::Impl::emit_words(u32 kind, u32 count, const u32* head, std::size_t nhead, const void* data, std::size_t data_words) {
  vec_open = ~std::size_t(0);
  stage.push_back((kind << 24) | count);
  stage.insert(stage.end(), head, head + nhead);
  if (data_words) {
    const std::size_t at = stage.size();
    stage.resize(at + data_words);
    std::memcpy(stage.data() + at, data, data_words * 4);
  }
}

void Vif1::Impl::submit_direct(const u8* p, std::size_t qwords) {
  if (!async) {
    sink->submit(2, p, qwords);
    return;
  }
  emit_words(kDirect, static_cast<u32>(qwords), nullptr, 0, p, qwords * 4);
}

void Vif1::Impl::execute(const u32* w, std::size_t n) {
  for (std::size_t i = 0; i < n;) {
    const u32 hdr = w[i++], kind = hdr >> 24, count = hdr & 0xFFFFFF;
    switch (kind) {
      case kVec:
        for (u32 r = 0; r < count; ++r, i += 5) apply_vec(w[i] >> 4, w[i] & 15, w + i + 1);
        break;
      case kMpg: {
        const u32 first = w[i++];
        for (u32 k = 0; k < count; ++k) std::memcpy(vu.micro + ((first + k) & 0xFFF) * 4, w + i + k, 4);
        i += count;
        break;
      }
      case kDirect:
        sink->submit(2, reinterpret_cast<const u8*>(w + i), count);
        i += 4 * std::size_t(count);
        break;
      case kPath3:
        sink->submit(3, reinterpret_cast<const u8*>(w + i), count);
        i += 4 * std::size_t(count);
        break;
      case kRun:
        vu.top = w[i + 1];
        vu.itop = w[i + 2];
        run_vu(w[i] == kTpc ? vu.tpc : w[i]);
        i += 3;
        break;
      default: return;  // cannot happen: the commands are made here
    }
  }
}

namespace {
using Due = std::vector<std::pair<std::uint64_t, std::vector<Gif::Event>>>;

// Waits (lock held) until the thread has finished batch `upto`; an error it met is thrown here, on the program's thread.
void wait_done(VifQueue& q, std::unique_lock<std::mutex>& lk, std::uint64_t upto) {
  if (q.done < upto && !q.error) {
    ++q.waits;
    q.cv_idle.wait(lk, [&] { return q.done >= upto || q.error; });
  }
  if (q.error) std::rethrow_exception(q.error);
}

// Takes the GS events of the batches up to `upto` (lock held; they are applied after it is released, in order).
void take_events(VifQueue& q, std::uint64_t upto, Due& due) {
  while (!q.events.empty() && q.events.front().first <= upto) {
    due.push_back(std::move(q.events.front()));
    q.events.pop_front();
  }
  q.released = std::max(q.released, upto);
}
}  // namespace

void Vif1::Impl::post() {
  vec_open = ~std::size_t(0);
  VifQueue& q = *async;
  std::unique_lock<std::mutex> lk(q.mu);
  if (q.error) std::rethrow_exception(q.error);
  if (!stage.empty()) {
    if (q.queued_words >= kMaxQueuedWords) {
      ++q.stalls;
      q.cv_space.wait(lk, [&] { return q.queued_words < kMaxQueuedWords; });
    }
    q.queued_words += stage.size();
    q.commands += stage.size();
    q.batches.push_back(std::move(stage));
    ++q.posted;
    const bool wake = q.idle.exchange(false);
    stage.clear();
    stage.reserve(1024);
    if (wake) {
      lk.unlock();
      q.cv_work.notify_one();
      lk.lock();
    }
  }
  // The program stays at a fixed distance from the thread: what batches older than that did to the GS is applied now, whatever the
  // thread's speed (it is waited for when it is behind).
  if (q.posted <= q.released + Vif1::kEventLag) return;
  const std::uint64_t upto = q.posted - Vif1::kEventLag;
  wait_done(q, lk, upto);
  Due due;
  take_events(q, upto, due);
  lk.unlock();
  for (auto& d : due)
    for (const Gif::Event& e : d.second) gif->apply_event(e);
}

void Vif1::Impl::worker() {
  name_this_thread("ps2-vu1");
  VifQueue& q = *async;
  std::vector<Gif::Event> found;
  Gif::capture_events(&found);
  std::unique_lock<std::mutex> lk(q.mu);
  for (;;) {
    q.cv_work.wait(lk, [&] { return q.stop || !q.batches.empty(); });
    if (q.batches.empty()) return;
    std::vector<u32> batch = std::move(q.batches.front());
    q.batches.pop_front();
    q.queued_words -= batch.size();
    const bool failed = q.error != nullptr;
    q.cv_space.notify_all();
    lk.unlock();
    std::exception_ptr err;
    if (!failed) {
      try {
        execute(batch.data(), batch.size());
      } catch (...) {
        err = std::current_exception();
      }
    }
    lk.lock();
    ++q.done;
    if (err && !q.error) q.error = err;
    if (!found.empty()) {
      q.events.emplace_back(q.done, std::move(found));
      found.clear();
    }
    if (q.batches.empty()) q.idle = true;
    q.cv_idle.notify_all();
  }
}

bool Vif1::enable_async(Gif& g) {
  Impl& s = *impl_;
  if (s.async) return true;
  if (!g.pipelined()) return false;
  s.gif = &g;
  s.async.reset(new VifQueue);
  Impl* ip = impl_;
  s.async->thread = std::thread([ip] { ip->worker(); });
  s.async->thread_id = s.async->thread.get_id();
  g.set_upstream_wait([ip] {
    VifQueue& q = *ip->async;
    if (std::this_thread::get_id() == q.thread_id) return;
    std::unique_lock<std::mutex> lk(q.mu);
    const std::uint64_t target = q.posted;
    if (q.done < target && !q.error) q.cv_idle.wait(lk, [&] { return q.done >= target || q.error; });
  });
  return true;
}

bool Vif1::sync() {
  Impl& s = *impl_;
  if (!s.async) return false;
  VifQueue& q = *s.async;
  std::unique_lock<std::mutex> lk(q.mu);
  const std::uint64_t target = q.posted;
  if (q.released >= target && !q.error) return false;
  wait_done(q, lk, target);
  Due due;
  take_events(q, target, due);
  lk.unlock();
  for (auto& d : due)
    for (const Gif::Event& e : d.second) s.gif->apply_event(e);
  return true;
}

std::string Vif1::async_stats() const {
  const Impl& s = *impl_;
  if (!s.async) return std::string();
  VifQueue& q = *s.async;
  std::lock_guard<std::mutex> g(q.mu);
  char b[200];
  std::snprintf(b, sizeof b, "VU1 thread: %llu batches, %.1f M command words, the program waited %llu times for it (%llu for room)", static_cast<unsigned long long>(q.posted),
                static_cast<double>(q.commands) * 1e-6, static_cast<unsigned long long>(q.waits), static_cast<unsigned long long>(q.stalls));
  return b;
}

bool Vif1::start_capture(const std::string& path, std::uint64_t max_runs) {
  sync();  // the thread is idle: it does not touch `cap` while it is being set up
  impl_->cap.reset(new replay::Vu1Writer(path));
  if (!impl_->cap->ok()) impl_->cap.reset();
  impl_->cap_max = max_runs;
  impl_->cap_done = 0;
  return impl_->cap != nullptr;
}

Vif1::Vif1(Memory& mem, GifSink& sink) : impl_(new Impl(mem, &sink, nullptr)) {}

Vif1::~Vif1() {
  Impl& s = *impl_;
  if (s.async) {
    VifQueue& q = *s.async;
    s.gif->set_upstream_wait(nullptr);
    {
      std::lock_guard<std::mutex> g(q.mu);
      q.stop = true;
    }
    q.cv_work.notify_all();  // the thread runs what is queued and ends
    q.thread.join();
  }
  delete impl_;
}

namespace {
inline u32 load(const u8* p) { u32 v; std::memcpy(&v, p, 4); return v; }
}  // namespace

void Vif1::Impl::reset() {
  st = St::Code;
  data_started = false;
  queue.clear();
  qoff = 0;
  qhave = 0;
  stat = 0;
  num = 0;
  code = 0;
}

void Vif1::Impl::finish() {
  st = St::Code;
  data_started = false;
  num = 0;
  if ((code >> 31) && !(err & 1)) {
    stat |= kInt | kVis;
    irq_pending = true;
  }  // I bit: interrupt and stall until FBRST.STC (unless masked by ERR.MII)
}

namespace {
// Forwards to the real sink and hashes the packets (path, size and data), for the record of a run.
struct HashSink : GifSink {
  GifSink* next;
  std::uint64_t h = replay::kFnvBasis;
  std::uint32_t n = 0;
  explicit HashSink(GifSink* s) : next(s) {}
  void submit(int path, const std::uint8_t* data, std::size_t qwords) override {
    const std::uint32_t head[2] = {static_cast<std::uint32_t>(path), static_cast<std::uint32_t>(qwords)};
    h = replay::fnv(h, head, sizeof head);
    h = replay::fnv(h, data, qwords * 16);
    ++n;
    if (next) next->submit(path, data, qwords);
  }
};
}  // namespace

void Vif1::Impl::run_vu(u32 addr) {
  if (!cap) {
    vu.run(addr);
    return;
  }
  replay::Vu1Record rec;
  rec.start = addr & 0x7FF;
  vu.save_regs(rec.regs);
  rec.data.assign(vu.data, vu.data + vu1::kDataBytes);
  rec.micro.assign(vu.micro, vu.micro + vu1::kMicroBytes);
  HashSink hs(vu.sink);
  vu.sink = &hs;
  try {
    vu.run(addr);
  } catch (...) {
    vu.sink = hs.next;
    throw;
  }
  vu.sink = hs.next;
  rec.state_hash = vu.state_hash();
  rec.packet_hash = hs.h;
  rec.packets = hs.n;
  cap->write(rec);
  if (cap_max && ++cap_done >= cap_max) cap.reset();
}

void Vif1::Impl::start_vu(u32 addr) {
  top = tops;
  itop = itops;
  stat ^= kDbf;
  tops = (base + ((stat & kDbf) ? ofst : 0)) & 0x3FF;
  if (async) {
    const u32 head[3] = {addr, top, itop};
    emit_words(kRun, 0, head, 3, nullptr, 0);
    return;
  }
  vu.top = top;
  vu.itop = itop;
  run_vu(addr);
}

void Vif1::Impl::decode(u32 w) {
  code = w;
  cmd = (w >> 24) & 0x7F;
  imm = w & 0xFFFF;
  const u32 n8 = (w >> 16) & 0xFF;
  data_started = false;
  if (cmd >= 0x60) {  // UNPACK
    up_fmt = cmd & 0xF;
    if ((up_fmt & 3) == 3 && up_fmt != 15) {
      char b[96];
      std::snprintf(b, sizeof b, "VIF1: invalid UNPACK format 0x%x in code 0x%08x", up_fmt, w);
      throw Fault(b);
    }
    up_mask = (cmd & 0x10) != 0;
    up_usn = (imm >> 14) & 1;
    up_base = ((imm & 0x3FF) + (((imm >> 15) & 1) ? tops : 0)) & 0x3FF;
    up_num = n8 ? n8 : 256;
    begin_unpack();
    return;
  }
  switch (cmd) {
    case 0x00: break;
    case 0x01: cycle_reg = imm; break;
    case 0x02: ofst = imm & 0x3FF; stat &= ~kDbf; tops = base; break;
    case 0x03: base = imm & 0x3FF; break;
    case 0x04: itops = imm & 0x3FF; break;
    case 0x05: mode = imm & 3; break;
    case 0x06:
      path3 = ((imm >> 15) & 1) != 0;
      if (!path3) release_path3(false);
      break;
    case 0x07: mark = imm; stat |= kMrk; break;
    case 0x10: case 0x11: case 0x13: break;  // FLUSHE / FLUSH / FLUSHA: everything is synchronous
    case 0x14: case 0x15: start_vu(imm & 0x7FF); break;  // MSCAL / MSCALF
    case 0x17: start_vu(async ? kTpc : vu.tpc); break;                  // MSCNT
    case 0x20: st = St::Mask; left = 1; return;
    case 0x30: st = St::Row; left = 4; return;
    case 0x31: st = St::Col; left = 4; return;
    case 0x4A:
      st = St::Mpg;
      left = (n8 ? n8 : 256) * 2;
      num = n8 ? n8 : 256;
      mpg_word = (imm * 2) & 0xFFF;
      return;
    case 0x50: case 0x51:
      st = St::Direct;
      left = imm ? imm : 0x10000;
      qhave = 0;
      return;
    default: {
      char b[96];
      std::snprintf(b, sizeof b, "VIF1: unknown VIF code 0x%08x", w);
      throw Fault(b);
    }
  }
  finish();
}

void Vif1::Impl::begin_unpack() {
  static const u32 kComp[4] = {1, 2, 3, 4};
  const u32 vn = up_fmt >> 2, vl = up_fmt & 3;
  up_size = up_fmt == 15 ? 2 : kComp[vn] * (vl == 0 ? 4 : (vl == 1 ? 2 : 1));
  up_cl = cycle_reg & 0xFF;
  up_wl = (cycle_reg >> 8) & 0xFF;
  if (up_wl == 0) up_wl = 256;
  up_done = 0;
  up_have = 0;
  if (up_cl >= up_wl) {
    up_elems = up_num;
  } else {
    up_elems = (up_num / up_wl) * up_cl + std::min(up_num % up_wl, up_cl);
  }
  up_words = (up_elems * up_size + 3) / 4;
  num = up_num;
  st = St::Unpack;
  drain_fills();
  if (up_words == 0) finish();
}

void Vif1::Impl::drain_fills() {
  static const u32 zero[4] = {0, 0, 0, 0};
  if (up_cl >= up_wl) return;
  while (up_done < up_num && (up_done % up_wl) >= up_cl) write_vec(zero);
}

void Vif1::Impl::write_vec(const u32 d[4]) {
  const u32 g = up_done / up_wl, c = up_done % up_wl;
  const u32 daddr = (up_cl >= up_wl ? up_base + g * up_cl + c : up_base + up_done) & 0x3FF;
  const u32 j = c < 3 ? c : 3;
  u32 out[4] = {0, 0, 0, 0}, lanes = 0;
  for (u32 f = 0; f < 4; ++f) {
    const u32 m = up_mask ? (mask >> (2 * f + 8 * j)) & 3 : 0;
    u32 v;
    if (m == 0) {
      v = d[f];
      if (mode == 1) v += row[f];
      else if (mode == 2) { v += row[f]; row[f] = v; }
    } else if (m == 1) {
      v = row[f];
    } else if (m == 2) {
      v = col[j];
    } else {
      continue;
    }
    out[f] = v;
    lanes |= 1u << f;
  }
  if (async) emit_vec(daddr, lanes, out);
  else apply_vec(daddr, lanes, out);
  ++up_done;
}

void Vif1::Impl::unpack_elem(const u8* s) {
  u32 d[4] = {0, 0, 0, 0};
  const u32 vn = up_fmt >> 2, vl = up_fmt & 3;
  if (up_fmt == 15) {
    u16 v;
    std::memcpy(&v, s, 2);
    d[0] = (v & 31u) << 3;
    d[1] = ((v >> 5) & 31u) << 3;
    d[2] = ((v >> 10) & 31u) << 3;
    d[3] = ((v >> 15) & 1u) << 7;
  } else {
    const u32 nc = vn + 1;
    for (u32 k = 0; k < nc; ++k) {
      u32 v;
      if (vl == 0) {
        v = load(s + 4 * k);
      } else if (vl == 1) {
        u16 h;
        std::memcpy(&h, s + 2 * k, 2);
        v = up_usn ? h : static_cast<u32>(static_cast<s32>(static_cast<s16>(h)));
      } else {
        v = up_usn ? s[k] : static_cast<u32>(static_cast<s32>(static_cast<s8>(s[k])));
      }
      d[k] = v;
    }
    if (vn == 0) d[1] = d[2] = d[3] = d[0];
  }
  --up_elems;
  write_vec(d);
  drain_fills();
}

std::size_t Vif1::Impl::step(const u8* p, std::size_t n) {
  switch (st) {
    case St::Code: decode(load(p)); return 1;
    case St::Mask: data_started = true; mask = load(p); finish(); return 1;
    case St::Row: case St::Col: {
      data_started = true;
      u32* r = st == St::Row ? row : col;
      const u32 k = std::min<std::size_t>(n, left);
      for (u32 i = 0; i < k; ++i) r[4 - left + i] = load(p + 4 * i);
      left -= k;
      if (left == 0) finish();
      return k;
    }
    case St::Mpg: {
      data_started = true;
      const u32 k = static_cast<u32>(std::min<std::size_t>(n, left));
      if (async) {
        emit_words(kMpg, k, &mpg_word, 1, p, k);
        mpg_word = (mpg_word + k) & 0xFFF;
      } else {
        for (u32 i = 0; i < k; ++i) {
          std::memcpy(vu.micro + mpg_word * 4, p + 4 * i, 4);
          mpg_word = (mpg_word + 1) & 0xFFF;
        }
      }
      left -= k;
      num = left / 2;
      if (left == 0) finish();
      return k;
    }
    case St::Direct: {
      data_started = true;
      std::size_t used;
      if (qhave == 0 && n >= 4) {
        const u32 k = static_cast<u32>(std::min<std::size_t>(n / 4, left));
        submit_direct(p, k);
        left -= k;
        used = 4u * k;
      } else {
        const u32 k = static_cast<u32>(std::min<std::size_t>(n, 4 - qhave));
        for (u32 i = 0; i < k; ++i) qbuf[qhave + i] = load(p + 4 * i);
        qhave += k;
        used = k;
        if (qhave == 4) {
          submit_direct(reinterpret_cast<const u8*>(qbuf), 1);
          qhave = 0;
          --left;
        }
      }
      if (left == 0) finish();
      return used;
    }
    case St::Unpack: {
      data_started = true;
      const u32 take = static_cast<u32>(std::min<std::size_t>(n, up_words));
      const std::size_t bytes = std::size_t(take) * 4;
      std::size_t pos = 0;
      while (up_elems > 0 && pos < bytes) {
        if (up_have == 0 && bytes - pos >= up_size) {
          unpack_elem(p + pos);
          pos += up_size;
        } else {
          const std::size_t t = std::min<std::size_t>(up_size - up_have, bytes - pos);
          std::memcpy(up_buf + up_have, p + pos, t);
          up_have += static_cast<u32>(t);
          pos += t;
          if (up_have == up_size) {
            unpack_elem(up_buf);
            up_have = 0;
          }
        }
      }
      up_words -= take;
      num = up_num - up_done;
      if (up_words == 0) finish();
      return take;
    }
  }
  return n;
}

std::size_t Vif1::Impl::run(const u8* p, std::size_t words) {
  std::size_t i = 0;
  while (i < words) {
    if (st == St::Code && stalled()) break;
    i += step(p + 4 * i, words - i);
  }
  return i;
}

void Vif1::Impl::drain() {
  while (qoff < queue.size()) {
    if (st == St::Code && stalled()) break;
    const std::size_t used = run(queue.data() + qoff, (queue.size() - qoff) / 4);
    if (used == 0) break;
    qoff += 4 * used;
  }
  if (qoff >= queue.size()) {
    queue.clear();
    qoff = 0;
  }
}

void Vif1::Impl::feed(const u8* p, std::size_t words) {
  if (words == 0) return;
  if (qoff < queue.size()) {
    queue.insert(queue.end(), p, p + 4 * words);
    drain();
    return;
  }
  const std::size_t used = run(p, words);
  if (used < words) queue.insert(queue.end(), p + 4 * used, p + 4 * words);
}

void Vif1::Impl::fbrst(u32 v) {
  if (v & 1) reset();
  if (v & 2) stat |= kVfs;
  if (v & 4) stat |= kVss;
  if (v & 8) stat &= ~(kVss | kVfs | kVis | kInt | kEr0 | kEr1);
  drain();
}

void Vif1::write(const std::uint8_t* data, std::size_t qwords) {
  impl_->feed(data, qwords * 4);
  if (impl_->async) impl_->post();
}
void Vif1::write_words(const std::uint8_t* data, std::size_t words) {
  impl_->feed(data, words);
  if (impl_->async) impl_->post();
}
bool Vif1::path3_masked() const { return impl_->path3; }
void Vif1::release_path3(bool all) {
  impl_->release_path3(all);
  if (impl_->async) impl_->post();
}
void Vif1::end_of_chain() {
  if (!impl_->path3 && impl_->sink->path3_held()) release_path3(true);
}

void Vif1::Impl::release_path3(bool all) {
  std::vector<u8> packet;
  if (!sink->take_path3(packet, all) || packet.empty()) return;
  const std::size_t qwords = packet.size() / 16;
  if (!async) {
    sink->submit(3, packet.data(), qwords);
    return;
  }
  emit_words(kPath3, static_cast<u32>(qwords), nullptr, 0, packet.data(), qwords * 4);
}

bool Vif1::take_interrupt() {
  const bool was = impl_->irq_pending;
  impl_->irq_pending = false;
  return was;
}
std::uint8_t* Vif1::vu1_micro() {
  sync();
  return impl_->vu.micro;
}
std::uint8_t* Vif1::vu1_data() {
  sync();
  return impl_->vu.data;
}

std::uint32_t Vif1::reg_read(std::uint32_t o) {
  Impl& s = *impl_;
  if (o >= 0x100 && o < 0x180) {
    const u32 k = (o - 0x100) >> 4;
    return k < 4 ? s.row[k] : s.col[k - 4];
  }
  switch (o) {
    case 0x00: return s.read_stat();
    case 0x20: return s.err;
    case 0x30: return s.mark;
    case 0x40: return s.cycle_reg;
    case 0x50: return s.mode;
    case 0x60: return s.num;
    case 0x70: return s.mask;
    case 0x80: return s.code;
    case 0x90: return s.itops;
    case 0xA0: return s.base;
    case 0xB0: return s.ofst;
    case 0xC0: return s.tops;
    case 0xD0: return s.itop;
    case 0xE0: return s.top;
    default: return 0;
  }
}

void Vif1::reg_write(std::uint32_t o, std::uint32_t v) {
  Impl& s = *impl_;
  if (o >= 0x100 && o < 0x180) {
    const u32 k = (o - 0x100) >> 4;
    (k < 4 ? s.row[k] : s.col[k - 4]) = v;
    return;
  }
  switch (o) {
    case 0x00: s.stat = (s.stat & ~Impl::kFdr) | (v & Impl::kFdr); break;
    case 0x10:
      s.fbrst(v);
      if (s.async) s.post();
      break;
    case 0x20: s.err = v & 7; break;
    case 0x30: s.mark = v & 0xFFFF; s.stat &= ~Impl::kMrk; break;
    case 0x40: s.cycle_reg = v & 0xFFFF; break;
    case 0x50: s.mode = v & 3; break;
    case 0x70: s.mask = v; break;
    default: break;  // the remaining registers are read-only for the EE
  }
}

}  // namespace ps2rt
