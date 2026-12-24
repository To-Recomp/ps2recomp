// SPDX-License-Identifier: GPL-3.0-or-later
// PSPRT_PROFILE report: the layout of the text (rows, shares, per-frame figures) from known numbers, and the frame time percentiles.
#include <string>

#include "psprt/profile.hpp"
#include "test_util.hpp"

using namespace psprt;

namespace {

prof::Report sample() {
  prof::Report r;
  r.wall_ns = 2000000000ull;  // 2 s
  r.switches = 600;
  r.frame.frames = 100;
  r.frame.mean_ms = 20.0;
  r.frame.p50_ms = 19.5;
  r.frame.p95_ms = 30.0;
  r.frame.p99_ms = 41.5;
  r.frame.max_ms = 45.25;
  r.frame.over_16ms = 90;
  r.frame.over_33ms = 4;
  r.stages = {{"guest code", 0, 1000000000ull}, {"ge triangle", 5000, 500000000ull}, {"window: render present", 100, 40000000ull}};
  r.hle = {{"sceGe_user:sceGeListEnQueue", 400, 20000000ull}, {"sceAudio:sceAudioOutputBlocking", 200, 90000000ull}, {"sceCtrl:sceCtrlPeekBufferPositive", 300, 0}};
  return r;
}

void test_layout() {
  const std::string s = prof::format_report(sample());
  CHECK(s.find("psprt profile: 2000.0 ms wall, 100 frames, 50.00 frames per second\n") == 0);
  // 1000 ms of 2000 ms: 50 %, 10 ms per frame
  CHECK(s.find("  guest code                        0       1000.0     10.000   50.0%\n") != std::string::npos);
  CHECK(s.find("  hle (own time)                    0        110.0      1.100    5.5%\n") != std::string::npos);
  CHECK(s.find("  ge triangle                    5000        500.0      5.000   25.0%\n") != std::string::npos);
  CHECK(s.find("  window: render present          100         40.0      0.400    2.0%\n") != std::string::npos);
  // the busiest imported function first, the one with no time left out
  const auto a = s.find("sceAudio:sceAudioOutputBlocking"), b = s.find("sceGe_user:sceGeListEnQueue");
  CHECK(a != std::string::npos && b != std::string::npos && a < b);
  CHECK(s.find("sceCtrl:sceCtrlPeekBufferPositive") == std::string::npos);
  CHECK(s.find("  host thread switches: 600 (6.0 per frame)\n") != std::string::npos);
  CHECK(s.find("  wall ms per frame: mean 20.00, p50 19.5, p95 30.0, p99 41.5, max 45.25; over 16.7 ms: 90, over 33.4 ms: 4\n") != std::string::npos);
}

void test_top_limit() {
  prof::Report r = sample();
  const std::string s = prof::format_report(r, 1);
  CHECK(s.find("sceAudio:sceAudioOutputBlocking") != std::string::npos);
  CHECK(s.find("sceGe_user:sceGeListEnQueue") == std::string::npos);
}

void test_slowest_frames() {
  prof::Report r = sample();
  prof::SlowFrame f;
  f.frame = 4711;
  f.compute_ns = 31500000ull;
  f.stage_ns[prof::kGeTriangle] = 20000000ull;
  f.stage_ns[prof::kVideo] = 7000000ull;
  f.stage_ns[prof::kGuest] = 3000000ull;
  f.stage_ns[prof::kIdle] = 90000000ull;  // the wait for the device is never a cause
  f.top_hle = "sceMpeg:sceMpegAvcDecode";
  f.top_hle_ns = 6500000ull;
  r.slowest.push_back(f);
  const std::string s = prof::format_report(r);
  CHECK(s.find("    frame    4711   31.5 ms: ge triangle 20.0 video decode 7.0 guest code 3.0; sceMpeg:sceMpegAvcDecode 6.5\n") != std::string::npos);
  CHECK(prof::format_report(sample()).find("slowest frames") == std::string::npos);
}

void test_percentiles() {
  prof::FrameAcc a;
  for (int i = 0; i < 98; ++i) a.add(16000000ull);  // 16 ms: bucket 32 (upper edge 16.5 ms)
  a.add(40000000ull);
  a.add(70000000ull);
  const prof::FrameStats f = prof::frame_stats_from(a);
  CHECK(f.frames == 100);
  CHECK(f.p50_ms == 16.5);
  CHECK(f.p95_ms == 16.5);
  CHECK(f.p99_ms == 40.5);
  CHECK(f.max_ms == 70.0);
  CHECK(f.over_16ms == 2 && f.over_33ms == 2);
  CHECK(f.mean_ms > 16.7 && f.mean_ms < 16.9);
}

}  // namespace

int main() {
  test_layout();
  test_top_limit();
  test_slowest_frames();
  test_percentiles();
  if (g_failures) std::fprintf(stderr, "%d failures\n", g_failures);
  return g_failures ? 1 : 0;
}
