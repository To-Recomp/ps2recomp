// SPDX-License-Identifier: GPL-3.0-or-later
// The hand-over of a save state action between the window's thread (the menu, the controls: they wait for the answer) and the machine's thread (which does it at
// a service point where the state is safe). It also holds the rules that keep a paused game still: a paused machine runs on for a pending action only while
// that can end in a state being taken or loaded, and for a bounded time; otherwise the action is refused at once and the pause stays.
#pragma once
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <string>

#include "ps2rt/state_file.hpp"

namespace ps2rt {

class StateJobs {
public:
  using Clock = std::function<std::chrono::steady_clock::time_point()>;
  struct Job {
    bool save = false, scripted = false;
    int slot = 1;
  };
  struct Answer {
    bool ok = false;
    StateMessage msg = StateMessage::NotNow;
  };
  // `run_on_budget`: how long a paused machine may run on for one action.
  explicit StateJobs(std::chrono::milliseconds run_on_budget = std::chrono::milliseconds(1000), Clock clock = [] { return std::chrono::steady_clock::now(); })
      : budget_(run_on_budget), clock_(std::move(clock)) {}

  // Window thread: posts the action and waits up to `wait` for the machine's answer (NotNow when there is none).
  Answer request(bool save, int slot, std::chrono::milliseconds wait);
  // Scripted (--save-state): posts and does not wait.
  void post_scripted(bool save, int slot);

  // Machine thread. True when an action waits.
  bool pending() const;
  // The action to do now, or false. `ready` says whether this action can be done at this service point (a save needs a safe one, a load does not).
  bool take(const std::function<bool(const Job&)>& ready, Job& out);
  void answer(bool ok, StateMessage msg);

  // The machine is paused (the menu is open) and an action waits: should it run on? Only when it can still succeed: a save that cannot be taken because
  // of something that will not pass (`save_hopeless`: a movie decoder is set up) is refused here, at once; any action is refused when it has waited for the
  // budget. A refused action leaves the machine paused. Never true without a pending action.
  bool run_on(bool save_hopeless);

private:
  mutable std::mutex mu_;
  std::condition_variable cv_;
  bool pending_ = false, done_ = false;
  Job job_;
  Answer answer_;
  std::chrono::steady_clock::time_point since_{};
  std::chrono::milliseconds budget_;
  Clock clock_;
};

}  // namespace ps2rt
