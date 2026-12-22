// SPDX-License-Identifier: GPL-3.0-or-later
// The runner's --script format: events, repetition, frames, overlap, refusal of a bad line. No game data.
#include <cstdio>
#include <string>

#include "ps2rt/input_script.hpp"

using ps2rt::InputScript;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

static constexpr unsigned bit(int b) { return 1u << b; }

static void test_press_and_repeat() {
  InputScript s;
  std::string err;
  CHECK(s.parse("# comment\n\npress START 60 0.3\nPress cross 100 0.25 every 4 until 112  # taps\n", err));
  CHECK(err.empty());
  CHECK(s.at(59.9).buttons == 0xFFFF);
  CHECK(s.at(60).buttons == (0xFFFF & ~bit(3)));
  CHECK(s.at(60.29).buttons == (0xFFFF & ~bit(3)));
  CHECK(s.at(60.3).buttons == 0xFFFF);  // the hold ends at AT + DURATION, excluded
  // taps at 100, 104, 108, 112 (the start 112 is not after END 112)
  for (double t : {100.0, 104.0, 108.0, 112.0}) {
    CHECK(s.at(t).buttons == (0xFFFF & ~bit(14)));
    CHECK(s.at(t + 0.25).buttons == 0xFFFF);
  }
  CHECK(s.at(116).buttons == 0xFFFF);
  CHECK(s.times().size() == 2 + 8);
}

static void test_frames_and_sticks() {
  InputScript s;
  std::string err;
  CHECK(s.parse("stick 0 127 120f 60f\nrstick -128 -128 1 1\npress UP 1 1\npress left 1.5 1\n", err));
  const double f = 1.0 / 59.94;
  CHECK(s.at(120 * f - 1e-6).left_y == 0x80);
  CHECK(s.at(120 * f + 1e-6).left_y == 0x80 - 127);  // y up on the command line is a smaller value on the pad
  CHECK(s.at(120 * f + 1e-6).left_x == 0x80);
  CHECK(s.at(180 * f + 1e-6).left_y == 0x80);
  CHECK(s.at(1.2).right_x == 0 && s.at(1.2).right_y == 255);
  CHECK(s.at(1.2).left_x == 0x80);
  // buttons of overlapping events are OR-ed
  CHECK(s.at(1.7).buttons == (0xFFFF & ~bit(4) & ~bit(7)));
}

static void test_last_stick_wins() {
  InputScript s;
  std::string err;
  CHECK(s.parse("stick 100 0 0 10\nstick -50 0 5 10\n", err));
  CHECK(s.at(2).left_x == 0x80 + 100);
  CHECK(s.at(7).left_x == 0x80 - 50);
  CHECK(s.at(12).left_x == 0x80 - 50);
  CHECK(s.at(16).left_x == 0x80);
}

static void test_refusals() {
  const char* const bad[] = {"press FIRE 1 1", "press start 1", "stick 200 0 1 1", "press start x 1", "press start 1 1 every 0 until 5",
                             "press start 1 1 every 2", "jump 1 1", "press start 1 1 every 1 until"};
  for (const char* line : bad) {
    InputScript s;
    std::string err;
    CHECK(!s.parse(std::string("press start 1 1\n") + line + "\n", err));
    CHECK(err.rfind("line 2:", 0) == 0);
    CHECK(s.empty());  // nothing of a refused text is kept
  }
  InputScript s;
  CHECK(!s.add_press("nope", 0, 1));
  CHECK(s.add_press("circle", 3, 1));
  CHECK(s.at(3.5).buttons == (0xFFFF & ~bit(13)));
}

int main() {
  test_press_and_repeat();
  test_frames_and_sticks();
  test_last_stick_wins();
  test_refusals();
  if (g_failures) std::fprintf(stderr, "%d failure(s)\n", g_failures);
  else std::puts("input script tests passed");
  return g_failures ? 1 : 0;
}
