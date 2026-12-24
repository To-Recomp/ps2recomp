// SPDX-License-Identifier: GPL-3.0-or-later
// A small pool of worker threads that splits the rows of a large primitive between cores. The GS thread calls run() and takes part
// in the work itself; run() returns when every chunk is done, so the caller's data stays valid for the workers.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "ps2rt/thread_name.hpp"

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
    // Each run has a Job of its own, which a worker holds on to while it takes chunks from it: a worker that wakes late (after the run
    // was finished by the others) finds the chunks of the old job gone and leaves it alone, instead of taking a chunk of the next run
    // by the counters the caller has just reset (which ran a chunk twice, or counted one too many and left the caller waiting for ever).
    auto job = std::make_shared<Job>();
    job->fn = &fn;
    job->lo = lo;
    job->hi = hi;
    job->chunk = chunk;
    job->chunks = (rows + chunk - 1) / chunk;
    {
      std::lock_guard<std::mutex> g(mu_);
      job_ = job;
      ++generation_;
    }
    cv_.notify_all();
    work(*job);
    std::unique_lock<std::mutex> lk(mu_);
    done_cv_.wait(lk, [&] { return job->done == job->chunks; });
    job_.reset();
  }

private:
  struct Job {
    const std::function<void(std::int64_t, std::int64_t)>* fn = nullptr;
    std::int64_t lo = 0, hi = 0, chunk = 1, chunks = 0;
    std::atomic<std::int64_t> next{0};  // the next chunk to take
    std::int64_t done = 0;              // chunks finished (guarded by RowPool::mu_)
  };

  RowPool() {
    const unsigned hw = std::thread::hardware_concurrency();
    const unsigned n = hw > 2 ? std::min(hw - 1, 7u) : 0;
    for (unsigned i = 0; i < n; ++i) workers_.emplace_back([this] { name_this_thread("ps2-gs-row"); loop(); });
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
      std::shared_ptr<Job> job;
      {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait(lk, [&] { return stop_ || generation_ != seen; });
        if (stop_) return;
        seen = generation_;
        job = job_;  // null when that run is over already
      }
      if (job) work(*job);
    }
  }

  void work(Job& j) {
    for (;;) {
      const std::int64_t c = j.next.fetch_add(1);
      if (c >= j.chunks) return;
      const std::int64_t b = j.lo + c * j.chunk, e = std::min(j.hi, b + j.chunk);
      (*j.fn)(b, e);
      std::lock_guard<std::mutex> g(mu_);
      if (++j.done == j.chunks) done_cv_.notify_all();
    }
  }

  std::vector<std::thread> workers_;
  std::mutex mu_;
  std::condition_variable cv_, done_cv_;
  std::shared_ptr<Job> job_;
  std::uint64_t generation_ = 0;
  bool stop_ = false;
};

}  // namespace ps2rt
