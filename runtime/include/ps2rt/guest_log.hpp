// SPDX-License-Identifier: GPL-3.0-or-later
// The program's own text output (printf over SIO, the kernel's debug print), kept as lines so a control thread can wait for one of them: a
// game that logs "loading map X" tells a driver where it is without a time or a memory address. Game agnostic.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <regex>
#include <string>

namespace ps2rt {

class GuestLog {
public:
  // Prints the line to stderr as "[ee] TEXT" ("[ee @ 12.345] TEXT" with times on: the program's time, to cut a recorded route at the lines the game
  // printed) and keeps it for waiters.
  void emit(const std::string& line, std::uint64_t now_ns) {
    if (times_) std::fprintf(stderr, "[ee @ %.3f] %s\n", static_cast<double>(now_ns) * 1e-9, line.c_str());
    else std::fprintf(stderr, "[ee] %s\n", line.c_str());
    add(line);
  }
  void show_times(bool on) { times_ = on; }

  // One line of output, without its newline. The last kMaxLines lines are kept; older ones are lost to a waiter that is further behind.
  void add(const std::string& line) {
    {
      std::lock_guard<std::mutex> g(mu_);
      lines_.push_back(line);
      if (lines_.size() > kMaxLines) {
        lines_.pop_front();
        ++first_;
      }
    }
    cv_.notify_all();
  }

  // The number of lines written so far: a cursor for wait() that skips everything printed before now.
  std::uint64_t count() {
    std::lock_guard<std::mutex> g(mu_);
    return first_ + lines_.size();
  }

  // Waits for a line, from number `cursor` on, that contains a match of `re`. Returns true with the line and the cursor moved past it, or
  // false (cursor at the end of what was seen) once `expired()` says so; `expired` is asked every few milliseconds, so it may read a clock
  // of the program that is not the wall clock.
  bool wait(const std::regex& re, std::uint64_t& cursor, const std::function<bool()>& expired, std::string& line) {
    std::unique_lock<std::mutex> lk(mu_);
    for (;;) {
      if (cursor < first_) cursor = first_;
      while (cursor < first_ + lines_.size()) {
        const std::string& l = lines_[static_cast<std::size_t>(cursor - first_)];
        ++cursor;
        if (std::regex_search(l, re)) {
          line = l;
          return true;
        }
      }
      if (expired && expired()) return false;
      cv_.wait_for(lk, std::chrono::milliseconds(5));
    }
  }

private:
  static constexpr std::size_t kMaxLines = 4096;
  std::mutex mu_;
  std::condition_variable cv_;
  std::deque<std::string> lines_;
  std::atomic<bool> times_{false};
  std::uint64_t first_ = 0;  // number of the oldest kept line
};

// The one log of the process; the SIO and kernel print paths write to it, the runner's control commands read it.
inline GuestLog& guest_log() {
  static GuestLog log;
  return log;
}

}  // namespace ps2rt
