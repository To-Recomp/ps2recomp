// SPDX-License-Identifier: GPL-3.0-or-later
// The resolution governor: frames that cost more than a video frame lower the internal resolution until they fit, a fast host keeps what was asked for,
// and the choice does not flip back and forth.
#include "psprt/resolution_governor.hpp"
#include "test_util.hpp"

using namespace psprt;

namespace {
struct Run { int final_res, changes; };

// A host that needs k * res^2 milliseconds per frame (the cost of the copies grows with the number of pixels).
Run run(double k, int requested, int frames) {
  ResolutionGovernor g;
  int res = requested, changes = 0;
  for (int i = 0; i < frames; ++i) {
    const int next = g.update(k * res * res, requested);
    changes += next != res;
    res = next;
  }
  return {res, changes};
}
}  // namespace

int main() {
  CHECK(run(0.5, 4, 3000).final_res == 4 && run(0.5, 4, 3000).changes == 0);  // 8 ms at 4x: fast enough, never touched
  const Run mid = run(3.0, 4, 3000);                                          // 12 ms at 2x, 27 ms at 3x
  CHECK(mid.final_res == 2 && mid.changes <= 3);
  CHECK(run(3.0, 4, 120).final_res <= 3);  // it does not take minutes to notice
  const Run slow = run(10.0, 4, 3000);  // not even 1x fits: it goes down to 1x and stays there
  CHECK(slow.final_res == 1 && slow.changes <= 4);
  CHECK(run(10.0, 4, 200).final_res == 1);
  CHECK(run(3.0, 1, 500).final_res == 1);  // 1x asked for: nothing to lower
  // a heavy scene passes (a swirl of 60 frames) and the resolution comes back
  ResolutionGovernor g;
  int res = 4;
  for (int i = 0; i < 400; ++i) res = g.update(6.0, 4);
  CHECK(res == 4);
  for (int i = 0; i < 90; ++i) res = g.update(40.0, 4);
  CHECK(res < 4);
  for (int i = 0; i < 1500; ++i) res = g.update(res * res * 0.6, 4);
  CHECK(res == 4);
  return g_failures ? 1 : 0;
}
