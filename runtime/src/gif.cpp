// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/gif.hpp"

#include "ps2rt/thread_name.hpp"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace ps2rt {

using u8 = std::uint8_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;

namespace {
thread_local std::vector<Gif::Event>* tl_events = nullptr;
}

void Gif::capture_events(std::vector<Event>* into) { tl_events = into; }

struct Gif::Impl {
  struct Path {
    u64 remaining = 0;   // data quadwords left in the current tag
    u32 nloop = 0;
    int flg = 0;
    int nreg = 0;
    u64 regs = 0;
    int ri = 0;          // current register descriptor index within a loop
    u64 rleft = 0;       // REGLIST: register slots left
  } path[3];
  Gs& gs;
  // Pipelined: the stream is turned into ops here, on the submitting thread, and `pending` goes to the worker; `q` mirrors RGBAQ.Q
  // as the stream leaves it (the packed RGBAQ format carries the Q written last), because the GS's own copy is behind.
  bool pipelined = false;
  u32 q = 0x3F800000u;
  std::vector<Gs::Op> pending;
  std::mutex smu;  // the producer's side (path state, pending): submit() on the EE thread, flush() on whichever thread asks

  explicit Impl(Gs& g) : gs(g) {}

  u32 cur_q() const { return pipelined ? q : gs.q(); }
  void reg(u8 r, u64 v) {
    if (!pipelined) { gs.write_reg(r, v); return; }
    if (r >= 0x60 && r <= 0x62) {
      if (tl_events) tl_events->push_back({r, v});
      else gs.write_event(r, v);
      return;
    }
    if (r == 0x01) q = static_cast<u32>(v >> 32);
    Gs::Op op;
    op.kind = Gs::Op::kReg;
    op.reg = r;
    op.a = v;
    pending.push_back(op);
  }
  void set_q(u32 bits) {
    if (!pipelined) { gs.set_q(bits); return; }
    q = bits;
    Gs::Op op;
    op.kind = Gs::Op::kSetQ;
    op.a = bits;
    pending.push_back(op);
  }
  void image(const u8* p) {
    if (!pipelined) { gs.write_image(p, 16); return; }
    Gs::Op op;
    op.kind = Gs::Op::kImage;
    std::memcpy(&op.a, p, 8);
    std::memcpy(&op.b, p + 8, 8);
    pending.push_back(op);
  }

  void packed(int r, u64 lo, u64 hi) {
    switch (r) {
      case 0x0: reg(0x00, lo & 0x7FF); break;
      case 0x1: reg(0x01, (lo & 0xFF) | ((lo >> 32) & 0xFF) << 8 | (hi & 0xFF) << 16 | ((hi >> 32) & 0xFF) << 24 | static_cast<u64>(cur_q()) << 32); break;
      case 0x2:
        reg(0x02, lo);
        set_q(static_cast<u32>(hi));
        break;
      case 0x3: reg(0x03, (lo & 0x3FFF) | ((lo >> 32) & 0x3FFF) << 16); break;
      case 0x4: case 0xC: {
        u64 v = (lo & 0xFFFF) | ((lo >> 32) & 0xFFFF) << 16 | ((hi >> 4) & 0xFFFFFF) << 32 | ((hi >> 36) & 0xFF) << 56;
        reg(((hi >> 47) & 1) || r == 0xC ? 0x0C : 0x04, v);
        break;
      }
      case 0x5: case 0xD: {
        u64 v = (lo & 0xFFFF) | ((lo >> 32) & 0xFFFF) << 16 | (hi & 0xFFFFFFFFull) << 32;
        reg(((hi >> 47) & 1) || r == 0xD ? 0x0D : 0x05, v);
        break;
      }
      case 0x6: case 0x7: case 0x8: case 0x9: reg(static_cast<u8>(r), lo); break;
      case 0xA: reg(0x0A, ((hi >> 36) & 0xFF) << 56); break;
      case 0xE: reg(static_cast<u8>(hi & 0xFF), lo); break;
      default: break;  // 0xB reserved, 0xF NOP
    }
  }

  void reglist(int r, u64 v) {
    switch (r) {
      case 0xB: case 0xE: case 0xF: break;
      default: reg(static_cast<u8>(r), v); break;
    }
  }

  void qword(int pi, const u8* p) {
    Path& s = path[pi];
    u64 lo, hi;
    std::memcpy(&lo, p, 8);
    std::memcpy(&hi, p + 8, 8);
    if (s.remaining == 0) {  // a GIF tag
      s.nloop = static_cast<u32>(lo & 0x7FFF);
      s.flg = static_cast<int>((lo >> 58) & 3);
      s.nreg = static_cast<int>(lo >> 60);
      if (s.nreg == 0) s.nreg = 16;
      s.regs = hi;
      s.ri = 0;
      if (s.flg == 0 && ((lo >> 46) & 1)) reg(0x00, (lo >> 47) & 0x7FF);
      if (s.nloop == 0) return;
      if (s.flg == 0) s.remaining = static_cast<u64>(s.nloop) * static_cast<u64>(s.nreg);
      else if (s.flg == 1) {
        s.rleft = static_cast<u64>(s.nloop) * static_cast<u64>(s.nreg);
        s.remaining = (s.rleft + 1) / 2;
      } else s.remaining = s.nloop;  // IMAGE (and the disabled FLG 3, which the hardware treats alike)
      return;
    }
    if (s.flg == 0) {
      int r = static_cast<int>((s.regs >> (s.ri * 4)) & 0xF);
      packed(r, lo, hi);
      if (++s.ri == s.nreg) s.ri = 0;
    } else if (s.flg == 1) {
      for (int k = 0; k < 2 && s.rleft > 0; ++k) {
        reglist(static_cast<int>((s.regs >> (s.ri * 4)) & 0xF), k == 0 ? lo : hi);
        if (++s.ri == s.nreg) s.ri = 0;
        --s.rleft;
      }
    } else {
      image(p);
    }
    --s.remaining;
  }
};

struct Gif::Worker {
  std::mutex mu;
  std::condition_variable cv_work, cv_space, cv_idle;
  std::deque<std::vector<Gs::Op>> queue;
  std::size_t queued_ops = 0;
  bool busy = false, stop = false;
  std::uint64_t ops_pushed = 0, small_batches = 0;  // statistics: ops handed over, batches of fewer than 32 ops
  std::uint64_t pushed = 0, finished = 0;  // batches handed over / drawn: flush() waits for the batches handed over before it, not for silence
  std::atomic<bool> idle{true};  // nothing queued and nothing running (read by the producer without the lock)
  std::thread thread;
};

namespace {
// The GS may fall this far behind (about a frame of a busy scene is a few hundred thousand ops) before the producer waits; the limit
// bounds memory and the lag between what the program has done and what is drawn, never what the program sees.
constexpr std::size_t kMaxQueuedOps = 1u << 20;
// Ops held back on the producer side until this many are there (or the GS is idle), so tiny submits do not each wake the worker.
constexpr std::size_t kHandOver = 256;
}  // namespace

Gif::Gif(Gs& gs, bool pipelined) : impl_(new Impl(gs)), gs_(&gs) {
  if (!pipelined) return;
  impl_->pipelined = true;
  impl_->q = gs.q();
  worker_ = new Worker;
  Worker* w = worker_;
  gs.set_drain([this] { flush(); });
  w->thread = std::thread([this, w] {
    name_this_thread("ps2-gs");
    std::unique_lock<std::mutex> lk(w->mu);
    for (;;) {
      w->cv_work.wait(lk, [&] { return w->stop || !w->queue.empty(); });
      if (w->queue.empty()) return;  // stopping
      std::vector<Gs::Op> ops = std::move(w->queue.front());
      w->queue.pop_front();
      w->queued_ops -= ops.size();
      w->busy = true;
      w->cv_space.notify_all();
      lk.unlock();
      gs_->execute(ops.data(), ops.size());
      lk.lock();
      w->busy = false;
      ++w->finished;
      if (w->queue.empty()) w->idle = true;
      w->cv_idle.notify_all();
    }
  });
}

Gif::~Gif() {
  if (worker_) {
    gs_->set_drain(nullptr);
    flush();
    {
      std::lock_guard<std::mutex> g(worker_->mu);
      worker_->stop = true;
    }
    worker_->cv_work.notify_all();
    worker_->thread.join();
    delete worker_;
  }
  delete impl_;
}

void Gif::apply_event(const Event& e) { gs_->write_event(e.reg, e.value); }

void Gif::hold_path3(const std::uint8_t* data, std::size_t qwords) {
  std::lock_guard<std::mutex> g(hold_.mu);
  hold_.bytes.insert(hold_.bytes.end(), data, data + qwords * 16);
}

bool Gif::path3_held() const {
  std::lock_guard<std::mutex> g(hold_.mu);
  return hold_.head < hold_.bytes.size();
}

bool Gif::take_path3(std::vector<std::uint8_t>& out, bool all) {
  std::lock_guard<std::mutex> g(hold_.mu);
  Hold& h = hold_;
  const std::size_t start = h.head;
  while (h.head < h.bytes.size()) {
    if (h.remain == 0) {  // at a GIF tag
      std::uint64_t tag;
      std::memcpy(&tag, h.bytes.data() + h.head, 8);
      const std::uint64_t nloop = tag & 0x7FFF, flg = (tag >> 58) & 3;
      std::uint64_t nreg = (tag >> 60) & 15;
      if (nreg == 0) nreg = 16;
      h.eop = ((tag >> 15) & 1) != 0;
      h.remain = flg == 0 ? nloop * nreg : flg == 1 ? (nloop * nreg + 1) / 2 : nloop;
      h.head += 16;
      if (h.remain == 0 && h.eop && !all) break;
      continue;
    }
    const std::size_t avail = (h.bytes.size() - h.head) / 16;
    const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(h.remain, avail));
    h.head += n * 16;
    h.remain -= n;
    if (h.remain == 0 && h.eop && !all) break;
  }
  if (h.head == start) return false;
  out.assign(h.bytes.begin() + static_cast<std::ptrdiff_t>(start), h.bytes.begin() + static_cast<std::ptrdiff_t>(h.head));
  if (h.head == h.bytes.size()) {
    h.bytes.clear();
    h.head = 0;
  } else if (h.head >= (1u << 22)) {
    h.bytes.erase(h.bytes.begin(), h.bytes.begin() + static_cast<std::ptrdiff_t>(h.head));
    h.head = 0;
  }
  return true;
}

void Gif::set_upstream_wait(std::function<void()> wait) { upstream_wait_ = std::move(wait); }

void Gif::submit(int path, const std::uint8_t* data, std::size_t qwords) {
  if (path < 1 || path > 3) return;
  if (path == 3 && upstream_wait_) upstream_wait_();
  if (!worker_) {
    for (std::size_t i = 0; i < qwords; ++i) impl_->qword(path - 1, data + i * 16);
    return;
  }
  std::lock_guard<std::mutex> g(impl_->smu);
  for (std::size_t i = 0; i < qwords; ++i) impl_->qword(path - 1, data + i * 16);
  if (impl_->pending.size() >= kHandOver || worker_->idle.load(std::memory_order_relaxed)) hand_over();
}

// Gives the worker what the stream produced so far. Called with impl_->smu held.
void Gif::hand_over() {
  Worker& w = *worker_;
  std::vector<Gs::Op>& pending = impl_->pending;
  if (pending.empty()) return;
  std::unique_lock<std::mutex> lk(w.mu);
  w.cv_space.wait(lk, [&] { return w.queued_ops < kMaxQueuedOps; });
  w.queued_ops += pending.size();
  w.ops_pushed += pending.size();
  if (pending.size() < 32) ++w.small_batches;
  w.queue.push_back(std::move(pending));
  ++w.pushed;
  w.idle = false;
  pending.clear();
  pending.reserve(kHandOver * 2);
  lk.unlock();
  w.cv_work.notify_one();
}

void Gif::flush() {
  if (!worker_) return;
  if (upstream_wait_) upstream_wait_();
  {
    std::lock_guard<std::mutex> g(impl_->smu);
    hand_over();
  }
  std::unique_lock<std::mutex> lk(worker_->mu);
  // A program that draws all the time (the GS is its limit) never leaves the queue empty: wait for what was handed over so far.
  const std::uint64_t target = worker_->pushed;
  worker_->cv_idle.wait(lk, [&] { return worker_->finished >= target; });
}

}  // namespace ps2rt

namespace ps2rt {
std::string Gif::stats() const {
  if (!worker_) return std::string();
  std::lock_guard<std::mutex> g(worker_->mu);
  char b[160];
  std::snprintf(b, sizeof b, "GIF: %llu batches handed to the GS thread, %.1f ops each on average, %llu of them under 32 ops", static_cast<unsigned long long>(worker_->pushed),
                worker_->pushed ? static_cast<double>(worker_->ops_pushed) / static_cast<double>(worker_->pushed) : 0.0, static_cast<unsigned long long>(worker_->small_batches));
  return b;
}
}  // namespace ps2rt
