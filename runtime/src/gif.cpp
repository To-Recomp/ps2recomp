// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/gif.hpp"

#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

namespace ps2rt {

using u8 = std::uint8_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;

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
  explicit Impl(Gs& g) : gs(g) {}

  void packed(int reg, u64 lo, u64 hi) {
    switch (reg) {
      case 0x0: gs.write_reg(0x00, lo & 0x7FF); break;
      case 0x1: gs.write_reg(0x01, (lo & 0xFF) | ((lo >> 32) & 0xFF) << 8 | (hi & 0xFF) << 16 | ((hi >> 32) & 0xFF) << 24 | static_cast<u64>(gs.q()) << 32); break;
      case 0x2:
        gs.write_reg(0x02, lo);
        gs.set_q(static_cast<u32>(hi));
        break;
      case 0x3: gs.write_reg(0x03, (lo & 0x3FFF) | ((lo >> 32) & 0x3FFF) << 16); break;
      case 0x4: case 0xC: {
        u64 v = (lo & 0xFFFF) | ((lo >> 32) & 0xFFFF) << 16 | ((hi >> 4) & 0xFFFFFF) << 32 | ((hi >> 36) & 0xFF) << 56;
        gs.write_reg(((hi >> 47) & 1) || reg == 0xC ? 0x0C : 0x04, v);
        break;
      }
      case 0x5: case 0xD: {
        u64 v = (lo & 0xFFFF) | ((lo >> 32) & 0xFFFF) << 16 | (hi & 0xFFFFFFFFull) << 32;
        gs.write_reg(((hi >> 47) & 1) || reg == 0xD ? 0x0D : 0x05, v);
        break;
      }
      case 0x6: case 0x7: case 0x8: case 0x9: gs.write_reg(static_cast<u8>(reg), lo); break;
      case 0xA: gs.write_reg(0x0A, ((hi >> 36) & 0xFF) << 56); break;
      case 0xE: gs.write_reg(static_cast<u8>(hi & 0xFF), lo); break;
      default: break;  // 0xB reserved, 0xF NOP
    }
  }

  void reglist(int reg, u64 v) {
    switch (reg) {
      case 0xB: case 0xE: case 0xF: break;
      default: gs.write_reg(static_cast<u8>(reg), v); break;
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
      if (s.flg == 0 && ((lo >> 46) & 1)) gs.write_reg(0x00, (lo >> 47) & 0x7FF);
      if (s.nloop == 0) return;
      if (s.flg == 0) s.remaining = static_cast<u64>(s.nloop) * static_cast<u64>(s.nreg);
      else if (s.flg == 1) {
        s.rleft = static_cast<u64>(s.nloop) * static_cast<u64>(s.nreg);
        s.remaining = (s.rleft + 1) / 2;
      } else s.remaining = s.nloop;  // IMAGE (and the disabled FLG 3, which the hardware treats alike)
      return;
    }
    if (s.flg == 0) {
      int reg = static_cast<int>((s.regs >> (s.ri * 4)) & 0xF);
      packed(reg, lo, hi);
      if (++s.ri == s.nreg) s.ri = 0;
    } else if (s.flg == 1) {
      for (int k = 0; k < 2 && s.rleft > 0; ++k) {
        reglist(static_cast<int>((s.regs >> (s.ri * 4)) & 0xF), k == 0 ? lo : hi);
        if (++s.ri == s.nreg) s.ri = 0;
        --s.rleft;
      }
    } else {
      gs.write_image(p, 16);
    }
    --s.remaining;
  }
};

namespace {
struct Chunk {
  int path;
  std::vector<u8> data;
};
}  // namespace

struct Gif::Worker {
  std::mutex mu;
  std::condition_variable cv_work, cv_space, cv_idle;
  std::deque<Chunk> queue;
  std::size_t queued_bytes = 0;
  bool busy = false, stop = false;
  std::function<void()> on_interrupt;
  std::thread thread;
};

Gif::Gif(Gs& gs, bool async) : impl_(new Impl(gs)), gs_(&gs) {
  if (!async) return;
  worker_ = new Worker;
  Worker* w = worker_;
  w->thread = std::thread([this, w] {
    std::unique_lock<std::mutex> lk(w->mu);
    for (;;) {
      w->cv_work.wait(lk, [&] { return w->stop || !w->queue.empty(); });
      if (w->queue.empty()) return;  // stopping
      Chunk c = std::move(w->queue.front());
      w->queue.pop_front();
      w->queued_bytes -= c.data.size();
      w->busy = true;
      w->cv_space.notify_all();
      lk.unlock();
      for (std::size_t i = 0; i + 16 <= c.data.size(); i += 16) impl_->qword(c.path - 1, c.data.data() + i);
      const bool irq = gs_->take_interrupt();
      completed_.fetch_add(1);
      lk.lock();
      w->busy = false;
      if (irq && w->on_interrupt) {
        auto fn = w->on_interrupt;
        lk.unlock();
        fn();
        lk.lock();
      }
      if (w->queue.empty()) w->cv_idle.notify_all();
    }
  });
}

Gif::~Gif() {
  if (worker_) {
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

void Gif::submit(int path, const std::uint8_t* data, std::size_t qwords) {
  if (path < 1 || path > 3) return;
  if (!worker_) {
    for (std::size_t i = 0; i < qwords; ++i) impl_->qword(path - 1, data + i * 16);
    return;
  }
  constexpr std::size_t kMaxQueued = 64u << 20;  // memory bound only: the DMA completion is what paces the program  // bytes the GS may fall behind by
  std::unique_lock<std::mutex> lk(worker_->mu);
  worker_->cv_space.wait(lk, [&] { return worker_->queued_bytes < kMaxQueued; });
  worker_->queue.push_back({path, std::vector<u8>(data, data + qwords * 16)});
  worker_->queued_bytes += qwords * 16;
  submitted_.fetch_add(1);
  lk.unlock();
  worker_->cv_work.notify_one();
}

std::uint64_t Gif::mark() const { return submitted_.load(); }
bool Gif::reached(std::uint64_t m) const { return !worker_ || completed_.load() >= m; }

void Gif::flush() {
  if (!worker_) return;
  std::unique_lock<std::mutex> lk(worker_->mu);
  worker_->cv_idle.wait(lk, [&] { return worker_->queue.empty() && !worker_->busy; });
}

void Gif::set_interrupt_callback(std::function<void()> fn) {
  if (!worker_) return;
  std::lock_guard<std::mutex> g(worker_->mu);
  worker_->on_interrupt = std::move(fn);
}

}  // namespace ps2rt
