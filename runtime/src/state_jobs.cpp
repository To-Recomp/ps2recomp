// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/state_jobs.hpp"

namespace ps2rt {

StateJobs::Answer StateJobs::request(bool save, int slot, std::chrono::milliseconds wait) {
  std::unique_lock<std::mutex> lk(mu_);
  job_ = Job{save, false, slot};
  pending_ = true;
  done_ = false;
  since_ = clock_();
  if (!cv_.wait_for(lk, wait, [&] { return done_; })) {
    pending_ = false;
    return {false, StateMessage::NotNow};
  }
  return answer_;
}

void StateJobs::post_scripted(bool save, int slot) {
  std::lock_guard<std::mutex> g(mu_);
  job_ = Job{save, true, slot};
  pending_ = true;
  done_ = false;
  since_ = clock_();
}

bool StateJobs::pending() const {
  std::lock_guard<std::mutex> g(mu_);
  return pending_;
}

bool StateJobs::take(const std::function<bool(const Job&)>& ready, Job& out) {
  std::lock_guard<std::mutex> g(mu_);
  if (!pending_ || !ready(job_)) return false;
  out = job_;
  pending_ = false;
  return true;
}

void StateJobs::answer(bool ok, StateMessage msg) {
  {
    std::lock_guard<std::mutex> g(mu_);
    answer_ = {ok, msg};
    done_ = true;
  }
  cv_.notify_all();
}

bool StateJobs::run_on(bool save_hopeless) {
  {
    std::lock_guard<std::mutex> g(mu_);
    if (!pending_) return false;
    const bool expired = clock_() - since_ >= budget_;
    if (!(job_.save && save_hopeless) && !expired) return true;
    pending_ = false;
  }
  answer(false, StateMessage::NotNow);
  return false;
}

}  // namespace ps2rt
