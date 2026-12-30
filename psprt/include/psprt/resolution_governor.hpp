// SPDX-License-Identifier: GPL-3.0-or-later
// Keeps the game at full speed when the internal resolution asked for costs more than the host has: it follows the time the emulation needs per video frame
// and lowers the resolution used (never below 1x) until frames fit, then raises it again towards the one asked for when there is clear room. A host that
// is fast enough never notices it.
#pragma once
#include <algorithm>

namespace psprt {

class ResolutionGovernor {
 public:
  // `compute_ms`: the time of the frame that just ended without the wait for the sound device. Returns the resolution to draw the next frame at.
  int update(double compute_ms, int requested) {
    requested = std::max(1, std::min(4, requested));
    if (cap_ > requested) cap_ = requested;
    avg_ = 0.9 * avg_ + 0.1 * std::min(compute_ms, 40.0);  // one long frame (a state load, a movie starting) does not count for more than 40 ms
    // What a frame costs at another resolution, from the one it was measured at: a part that does not depend on the number of pixels and one that does.
    auto cost_at = [&](int r) {
      const double q = static_cast<double>(r) / static_cast<double>(cap_);
      return avg_ * (kFixed + (1.0 - kFixed) * q * q);
    };
    if (hold_ > 0) {
      --hold_;
    } else if (avg_ > kLower && cap_ > 1) {
      int r = cap_ - 1;
      while (r > 1 && cost_at(r) > kFits) --r;  // the highest resolution expected to fit
      avg_ = cost_at(r);                        // the average is rebuilt from the frames that follow
      cap_ = r;
      hold_ = 45;
    } else if (cap_ < requested && cost_at(cap_ + 1) < kRaise) {
      avg_ = cost_at(cap_ + 1);
      ++cap_;
      hold_ = 300;
    }
    return cap_;
  }
  int current() const { return cap_; }

 private:
  static constexpr double kLower = 13.0;  // ms: a video frame is 16.7
  static constexpr double kFits = 12.0;   // what a lower resolution should cost to be chosen
  static constexpr double kRaise = 10.0;  // what a higher one should cost for the resolution to go up
  static constexpr double kFixed = 0.4;
  double avg_ = 0;
  int cap_ = 4;
  int hold_ = 0;
};

}  // namespace psprt
