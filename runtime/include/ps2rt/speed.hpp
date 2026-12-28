// SPDX-License-Identifier: GPL-3.0-or-later
// Speed counter of a run: guest frames (vertical blanks) and guest seconds per wall second, over the last second for the window title
// and over the whole run for the final summary. Pure arithmetic on the numbers it is given (the runner passes the host clock, the
// kernel's clock and the vblank counter), so tests can feed it made-up time.
#pragma once

#include <cstdint>
#include <cstdio>
#include <string>

namespace ps2rt {

class SpeedMeter {
public:
  struct Sample {
    double wall_s = 0;       // host seconds since the run began
    double guest_s = 0;      // the machine's clock
    std::uint64_t vblanks = 0;    // guest frames so far
    std::uint64_t presented = 0;  // pictures shown by the window so far (headless: samples in which the GS was written)
  };

  // Rates between two samples.
  struct Rates {
    double guest_fps = 0;      // guest frames per wall second (60 is full speed on NTSC)
    double present_fps = 0;    // pictures shown per wall second
    double realtime = 0;       // guest seconds per wall second (1.0: as fast as the real machine)
    double wall_s = 0;
  };

  static Rates between(const Sample& a, const Sample& b) {
    Rates r;
    r.wall_s = b.wall_s - a.wall_s;
    if (r.wall_s <= 0) return r;
    r.guest_fps = static_cast<double>(b.vblanks - a.vblanks) / r.wall_s;
    r.present_fps = static_cast<double>(b.presented - a.presented) / r.wall_s;
    r.realtime = (b.guest_s - a.guest_s) / r.wall_s;
    return r;
  }

  // Feeds the newest sample. Returns true (and fills `rates`) once at least `period_s` of wall time has passed since the last report:
  // the window title is refreshed then.
  bool tick(const Sample& now, Rates* rates, double period_s = 1.0) {
    if (now.wall_s - last_.wall_s < period_s) return false;
    *rates = between(last_, now);
    last_ = now;
    return true;
  }

  // "name - 59.9 fps (guest), 58.0 shown, 1.00x"
  static std::string title(const std::string& name, const Rates& r) {
    char b[160];
    std::snprintf(b, sizeof b, " - %.1f fps, %.1f shown, %.2fx", r.guest_fps, r.present_fps, r.realtime);
    return name + b;
  }

  // The line printed at the end of a run (whole run: from the first sample, zeros, to `end`).
  static std::string summary(const Sample& end) {
    const Rates r = between(Sample{}, end);
    char b[320];
    std::snprintf(b, sizeof b, "speed: guest %.2f s in %.2f s of wall time = %.3fx real time; %llu guest frames (%.1f per wall second), %llu pictures shown (%.1f per wall second)\n", end.guest_s, end.wall_s, r.realtime,
                  static_cast<unsigned long long>(end.vblanks), r.guest_fps, static_cast<unsigned long long>(end.presented), r.present_fps);
    return b;
  }

private:
  Sample last_;
};

}  // namespace ps2rt
