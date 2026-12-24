// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Worker threads of the software GE: a large primitive's rows are split into bands that are drawn at the same time. The rows of a primitive are
// independent (a pixel reads and writes only its own place in the frame and depth buffer), so the picture is the same for every number of threads;
// only the order in which bands are drawn differs. PSPRT_GE_THREADS=n sets the number of worker threads (0: draw on the calling thread only); the
// default is min(4, hardware threads - 1).
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <type_traits>
#include <mutex>
#include <thread>
#include <vector>

namespace psprt {

class RowPool {
 public:
  static RowPool& instance() {
    static RowPool pool;
    return pool;
  }
  int workers() const { return static_cast<int>(threads_.size()); }

  // Calls fn(y0, y1) for consecutive bands of at most `band` rows covering [ya, yb): on the calling thread and the workers, in any order, and returns
  // when every band is done. Draws everything on the calling thread when there are no workers or another thread is using the pool.
  template <class F>
  void run(int ya, int yb, int band, F&& fn) {
    const int rows = yb - ya;
    if (rows <= 0) return;
    if (band < 1) band = 1;
    const int chunks = (rows + band - 1) / band;
    std::unique_lock<std::mutex> busy(use_, std::try_to_lock);
    if (threads_.empty() || chunks < 2 || !busy.owns_lock()) {
      fn(ya, yb);
      return;
    }
    Job job;
    job.thunk = [](void* ctx, int y0, int y1) { (*static_cast<std::remove_reference_t<F>*>(ctx))(y0, y1); };
    job.ctx = const_cast<void*>(static_cast<const void*>(&fn));
    job.ya = ya;
    job.yb = yb;
    job.band = band;
    job.chunks = chunks;
    pending_.store(chunks, std::memory_order_relaxed);
    {
      std::lock_guard<std::mutex> g(m_);
      job.gen = ++generation_;
      job_ = job;
      ticket_.store(static_cast<unsigned long long>(job.gen) << 32, std::memory_order_release);
      published_.store(job.gen, std::memory_order_release);
    }
    cv_.notify_all();
    work(job);
    for (int spin = 0; pending_.load(std::memory_order_acquire) != 0; ++spin)
      if (spin > 64) std::this_thread::yield();
  }

 private:
  struct Job {
    void (*thunk)(void*, int, int) = nullptr;
    void* ctx = nullptr;
    int ya = 0, yb = 0, band = 1, chunks = 0;
    unsigned gen = 0;
  };

  RowPool() {
    int n = 0;
    if (const char* e = std::getenv("PSPRT_GE_THREADS")) n = std::atoi(e);
    else {
      const int hw = static_cast<int>(std::thread::hardware_concurrency());
      n = hw - 1 < 4 ? hw - 1 : 4;
    }
    if (n < 0) n = 0;
    if (n > 16) n = 16;
    for (int i = 0; i < n; ++i) threads_.emplace_back([this] { loop(); });
  }
  ~RowPool() {
    {
      std::lock_guard<std::mutex> g(m_);
      quit_ = true;
    }
    cv_.notify_all();
    for (std::thread& t : threads_) t.join();
  }

  // Takes bands of the job until its tickets are used up. A ticket carries the job's generation, so a worker that comes late (after the caller has
  // returned, or when the next job has started) takes nothing from a job it did not read.
  void work(const Job& j) {
    const unsigned long long base = static_cast<unsigned long long>(j.gen) << 32;
    unsigned long long t = ticket_.load(std::memory_order_acquire);
    for (;;) {
      if ((t & ~0xffffffffull) != base || (t & 0xffffffffull) >= static_cast<unsigned long long>(j.chunks)) return;
      if (!ticket_.compare_exchange_weak(t, t + 1, std::memory_order_acq_rel, std::memory_order_acquire)) continue;
      const int y0 = j.ya + static_cast<int>(t & 0xffffffffull) * j.band;
      j.thunk(j.ctx, y0, y0 + j.band < j.yb ? y0 + j.band : j.yb);
      pending_.fetch_sub(1, std::memory_order_release);
      t = ticket_.load(std::memory_order_acquire);
    }
  }

  void loop() {
    unsigned seen = 0;
    for (;;) {
      // Spin a little before sleeping: the primitives of a picture follow each other closely.
      for (int spin = 0; spin < 300 && published_.load(std::memory_order_acquire) == seen; ++spin) std::this_thread::yield();
      Job j;
      {
        std::unique_lock<std::mutex> l(m_);
        cv_.wait(l, [&] { return quit_ || generation_ != seen; });
        if (quit_) return;
        seen = generation_;
        j = job_;
      }
      work(j);
    }
  }

  std::mutex use_, m_;
  std::condition_variable cv_;
  unsigned generation_ = 0;
  bool quit_ = false;
  std::vector<std::thread> threads_;
  Job job_;
  std::atomic<unsigned long long> ticket_{0};  // generation << 32 | index of the next band
  std::atomic<unsigned> published_{0};
  std::atomic<int> pending_{0};
};

}  // namespace psprt
