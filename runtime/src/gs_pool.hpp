// SPDX-License-Identifier: GPL-3.0-or-later
// A small pool of worker threads that splits the rows of a large primitive between cores. The GS thread calls run() and takes part
// in the work itself; run() returns when every chunk is done, so the caller's data stays valid for the workers.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace ps2rt {

class RowPool {
public:
  static RowPool& instance() {
    static RowPool pool;
    return pool;
  }

  // Number of threads that take part in a run (the caller included).
  std::size_t threads() const { return workers_.size() + 1; }

  // Calls fn(begin, end) for disjoint contiguous chunks that together cover [lo, hi). With `grain` the chunks are that many items
  // (units of work of very different cost want grain 1); without it the range is split in about two chunks per thread.
  void run(std::int64_t lo, std::int64_t hi, const std::function<void(std::int64_t, std::int64_t)>& fn, std::int64_t grain = 0) {
    const std::int64_t rows = hi - lo;
    if (rows <= 0) return;
    const std::int64_t parts = static_cast<std::int64_t>(workers_.size()) + 1;
    if (parts == 1 || (grain == 0 && rows < 2 * parts) || (grain > 0 && rows <= grain)) {
      fn(lo, hi);
      return;
    }
    const std::int64_t chunk = grain > 0 ? grain : (rows + parts * 2 - 1) / (parts * 2);
    std::unique_lock<std::mutex> lk(mu_);
    job_ = &fn;
    lo_ = lo;
    hi_ = hi;
    chunk_ = chunk;
    next_.store(0);
    chunks_ = (rows + chunk - 1) / chunk;
    done_ = 0;
    ++generation_;
    lk.unlock();
    cv_.notify_all();
    work();
    lk.lock();
    done_cv_.wait(lk, [&] { return done_ == chunks_; });
    job_ = nullptr;
  }

private:
  RowPool() {
    const unsigned hw = std::thread::hardware_concurrency();
    const unsigned n = hw > 2 ? std::min(hw - 1, 7u) : 0;
    for (unsigned i = 0; i < n; ++i) workers_.emplace_back([this] { loop(); });
  }
  ~RowPool() {
    {
      std::lock_guard<std::mutex> g(mu_);
      stop_ = true;
    }
    cv_.notify_all();
    for (auto& t : workers_) t.join();
  }

  void loop() {
    std::uint64_t seen = 0;
    for (;;) {
      {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait(lk, [&] { return stop_ || generation_ != seen; });
        if (stop_) return;
        seen = generation_;
      }
      work();
    }
  }

  void work() {
    for (;;) {
      const std::int64_t c = next_.fetch_add(1);
      if (c >= chunks_) return;
      const std::int64_t b = lo_ + c * chunk_, e = std::min(hi_, b + chunk_);
      (*job_)(b, e);
      std::lock_guard<std::mutex> g(mu_);
      if (++done_ == chunks_) done_cv_.notify_all();
    }
  }

  std::vector<std::thread> workers_;
  std::mutex mu_;
  std::condition_variable cv_, done_cv_;
  const std::function<void(std::int64_t, std::int64_t)>* job_ = nullptr;
  std::int64_t lo_ = 0, hi_ = 0, chunk_ = 1, chunks_ = 0, done_ = 0;
  std::atomic<std::int64_t> next_{0};
  std::uint64_t generation_ = 0;
  bool stop_ = false;
};

}  // namespace ps2rt
