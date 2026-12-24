// SPDX-License-Identifier: GPL-3.0-or-later
// The speed counter and the per-thread CPU report of the runner: pure arithmetic and parsing, fed with made-up time.
#include <cstdio>
#include <cstring>
#include <map>
#include <string>

#include "ps2rt/speed.hpp"
#include "ps2rt/thread_cpu.hpp"

using namespace ps2rt;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)
#define NEAR(a, b) CHECK(((a) - (b)) < 1e-9 && ((b) - (a)) < 1e-9)

namespace {

void test_rates() {
  SpeedMeter::Sample a, b;
  b.wall_s = 2.0;
  b.guest_s = 3.0;     // the guest ran 1.5 times faster than the wall clock
  b.vblanks = 180;     // 90 frames per wall second
  b.presented = 100;
  const SpeedMeter::Rates r = SpeedMeter::between(a, b);
  NEAR(r.realtime, 1.5);
  NEAR(r.guest_fps, 90.0);
  NEAR(r.present_fps, 50.0);
  // no wall time between the samples: no rates, and no division by zero
  const SpeedMeter::Rates z = SpeedMeter::between(b, b);
  NEAR(z.realtime, 0.0);
  NEAR(z.guest_fps, 0.0);
}

void test_tick_period() {
  SpeedMeter m;
  SpeedMeter::Rates r;
  SpeedMeter::Sample s;
  s.wall_s = 0.4;
  s.vblanks = 24;
  s.guest_s = 0.4;
  CHECK(!m.tick(s, &r));  // less than a second since the start: nothing to report
  s.wall_s = 1.0;
  s.vblanks = 60;
  s.guest_s = 1.0;
  CHECK(m.tick(s, &r));
  NEAR(r.guest_fps, 60.0);
  NEAR(r.realtime, 1.0);
  s.wall_s = 1.5;
  s.vblanks = 70;
  s.guest_s = 1.2;
  CHECK(!m.tick(s, &r));
  s.wall_s = 2.5;  // the next report covers the time since the last one, not since the start
  s.vblanks = 90;
  s.guest_s = 1.6;
  CHECK(m.tick(s, &r));
  NEAR(r.guest_fps, 20.0);  // 30 frames since the report at 1.0 s, 1.5 s ago
  NEAR(r.realtime, 0.4);    // 0.6 guest seconds in 1.5 wall seconds
}

void test_title_and_summary() {
  SpeedMeter::Rates r;
  r.guest_fps = 59.94;
  r.present_fps = 30.0;
  r.realtime = 1.0;
  const std::string t = SpeedMeter::title("toa", r);
  CHECK(t == "toa - 59.9 fps, 30.0 shown, 1.00x");
  SpeedMeter::Sample e;
  e.wall_s = 400.0;
  e.guest_s = 400.0;
  e.vblanks = 23976;
  e.presented = 12000;
  const std::string s = SpeedMeter::summary(e);
  CHECK(s.find("guest 400.00 s in 400.00 s of wall time = 1.000x real time") != std::string::npos);
  CHECK(s.find("23976 guest frames (59.9 per wall second)") != std::string::npos);
  CHECK(s.find("12000 pictures shown (30.0 per wall second)") != std::string::npos);
}

void test_task_stat() {
  std::string name;
  double ticks = 0;
  // a name with spaces and a closing parenthesis in it: the fields are counted from the last ')'
  const char* line = "4242 (ps2 gs) x) S 1 2 3 4 5 6 7 8 9 10 250 150 0 0 20 0 1 0 100 1000 2 18446744073709551615";
  CHECK(parse_task_stat(line, &name, &ticks));
  CHECK(name == "ps2 gs) x");
  NEAR(ticks, 400.0);
  CHECK(parse_task_stat("1 (ps2-ee) R 0 0 0 0 0 0 0 0 0 0 7 3 0 0", &name, &ticks));
  CHECK(name == "ps2-ee");
  NEAR(ticks, 10.0);
  CHECK(!parse_task_stat("garbage", &name, &ticks));
  CHECK(!parse_task_stat("1 (cut) S 0 0 0 0 0 0 0 0 0 0 7", &name, &ticks));  // utime and stime missing
}

void test_format() {
  std::map<std::string, double> before = {{"ps2-ee", 10.0}, {"ps2-gs", 5.0}};
  std::map<std::string, double> now = {{"ps2-ee", 16.0}, {"ps2-gs", 5.0}, {"ps2-gs-row", 3.0}};
  // 2 guest seconds passed: the EE thread used 6 s of CPU, the GS thread none, a thread that is new counts in full
  const std::string s = format_thread_cpu(now, before, 2.0);
  CHECK(s == "ps2-ee 3.00, ps2-gs-row 1.50");
  CHECK(format_thread_cpu(now, before, 0.0) == "no thread data");
#if defined(__linux__)
  // the process's own threads are listed and have used some CPU by now (the test burns a little)
  volatile unsigned long long x = 0;
  for (unsigned long long i = 0; i < 200000000ull; ++i) x = x + i;
  const std::map<std::string, double> mine = sample_thread_cpu();
  CHECK(!mine.empty());
  double total = 0;
  for (const auto& kv : mine) total += kv.second;
  CHECK(total > 0.0);
#endif
}

}  // namespace

int main() {
  test_rates();
  test_tick_period();
  test_title_and_summary();
  test_task_stat();
  test_format();
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("speed tests passed");
  return 0;
}
