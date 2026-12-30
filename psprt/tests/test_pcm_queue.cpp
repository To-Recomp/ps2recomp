// SPDX-License-Identifier: GPL-3.0-or-later
// PcmQueue and AudioPacer: the queue's hand-over rules, a threaded stress run, and a discrete-event model of the game thread against a sound
// device whose clock differs from the wall clock or whose game thread is stalled by the host (what the window runs measured: a wall-clock paced
// producer drifts into underruns or overflow and bursts after a stall, a device-paced one does neither).
#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

#include "psprt/pcm_queue.hpp"
#include "test_util.hpp"

using namespace psprt;

namespace {

void ramp(std::vector<s16>& v, u32 from, u32 frames) {
  v.resize(static_cast<size_t>(frames) * 2);
  for (u32 i = 0; i < frames; ++i) v[i * 2] = static_cast<s16>(from + i), v[i * 2 + 1] = static_cast<s16>(-static_cast<int>(from + i));
}

void test_rules() {
  PcmQueue q(1024);
  q.set_prebuffer(300);
  std::vector<s16> in, out(2 * 100);
  ramp(in, 1, 200);
  CHECK(q.push(in.data(), 200) == 200);
  q.pull(out.data(), 100);  // below the prebuffer: silence, and not a dropout (the game has not started its sound)
  CHECK(out[0] == 0 && out[198] == 0);
  CHECK(!q.started() && q.underruns() == 0 && q.silent_frames() == 0 && q.fill() == 200);
  ramp(in, 201, 150);
  CHECK(q.push(in.data(), 150) == 150);
  q.pull(out.data(), 100);  // 350 queued: plays, in order
  CHECK(q.started() && out[0] == 1 && out[1] == -1 && out[198] == 100 && q.fill() == 250);
  q.pull(out.data(), 100);
  q.pull(out.data(), 100);
  CHECK(out[0] == 201 && q.fill() == 50);
  q.pull(out.data(), 100);  // 50 left: they play, then silence, once
  CHECK(out[0] == 301 && out[98] == 350 && out[100] == 0 && out[198] == 0);
  CHECK(q.underruns() == 1 && q.silent_frames() == 50 && q.fill() == 0);
  ramp(in, 1000, 250);
  q.push(in.data(), 250);
  q.pull(out.data(), 100);  // refilling: 250 < prebuffer 300, silence, still one underrun
  CHECK(out[0] == 0 && q.underruns() == 1 && q.silent_frames() == 150);
  q.push(in.data(), 100);
  q.pull(out.data(), 100);
  CHECK(out[0] == 1000 && q.underruns() == 1);
}

void test_overflow() {
  PcmQueue q(1024);  // exactly 1024 frames
  std::vector<s16> in;
  ramp(in, 1, 1500);
  CHECK(q.push(in.data(), 1500) == 1024);
  CHECK(q.dropped_frames() == 476 && q.fill() == 1024);
  std::vector<s16> out(2 * 1024);
  q.pull(out.data(), 1024);  // wrap-around: the oldest 1024, whole
  CHECK(out[0] == 1 && out[2046] == 1024);
  CHECK(q.push(in.data(), 700) == 700);  // positions past the capacity
  q.set_prebuffer(0);
  q.pull(out.data(), 700);
  CHECK(out[0] == 1 && out[1398] == 700);
}

// A producer and a consumer thread: every frame arrives once, in order.
void test_threads() {
  PcmQueue q(2048);
  q.set_prebuffer(1);
  constexpr u32 kTotal = 400000;
  std::atomic<bool> bad{false};
  std::thread consumer([&] {
    std::vector<s16> out(2 * 256);
    u32 expect = 0;
    while (expect < kTotal) {
      q.pull(out.data(), 256);
      for (u32 i = 0; i < 256; ++i) {
        if (out[i * 2] == 0 && out[i * 2 + 1] == 0) continue;  // silence while the producer is behind
        const s16 want = static_cast<s16>(1 + expect % 30000);
        if (out[i * 2] != want || out[i * 2 + 1] != -want) bad = true;
        ++expect;
      }
    }
  });
  std::vector<s16> in;
  u32 sent = 0;
  while (sent < kTotal) {
    const u32 n = std::min<u32>(1 + (sent * 7) % 600, kTotal - sent);
    in.resize(static_cast<size_t>(n) * 2);
    for (u32 i = 0; i < n; ++i) in[i * 2] = static_cast<s16>(1 + (sent + i) % 30000), in[i * 2 + 1] = static_cast<s16>(-in[i * 2]);
    u32 done = 0;
    while (done < n) {
      done += q.push(in.data() + static_cast<size_t>(done) * 2, n - done);
      // when the queue is full the same samples are offered again: nothing is lost, the test's producer waits like the real one does
      if (done < n) {
        std::this_thread::yield();
      }
    }
    sent += n;
  }
  consumer.join();
  CHECK(!bad);
}

// ---- model --------------------------------------------------------------------------------------------------------------------------------
struct Result { u64 underruns, silent_ms, dropped; u32 target_ms; };

// Virtual time in microseconds. The device calls back every 1024 frames of ITS clock (`device_ppm` off nominal). The game thread makes one frame
// of sound (the exact count for 59.94 Hz), spends `cost_us` on it, then waits: by the wall clock (the former behaviour) or, once the device plays,
// by the pacer (what SdlFrontend::pace does, including the growing target after an underrun). Every `stall_every_us` the host takes the game thread
// away for `stall_us` (other work on the machine).
Result simulate(bool device_paced, int device_ppm, u64 seconds, u32 cost_us, u64 stall_every_us, u64 stall_us, bool slowdown = false) {
  PcmQueue q(1u << 14);
  q.set_slowdown(slowdown);
  AudioPacer pacer;
  q.set_prebuffer(pacer.target());
  const double dev_period = 1024.0 * 1e6 / (44100.0 * (1.0 + device_ppm * 1e-6));
  double dev_next = 0;
  u64 game_next = 0, wall_next = 0, stall_next = stall_every_us ? stall_every_us : ~0ull, made = 0, frames = 0, seen_underruns = 0;
  const u64 end = seconds * 1000000;
  std::vector<s16> block(2 * 1024, 1), out(2 * 1024);
  for (;;) {
    if (std::min(static_cast<u64>(dev_next), game_next) > end) break;
    if (static_cast<u64>(dev_next) <= game_next) {
      q.pull(out.data(), 1024);
      dev_next += dev_period;
      continue;
    }
    const u64 now = game_next;
    if (now >= stall_next) {  // the host has the game thread
      game_next = now + stall_us;
      stall_next += stall_every_us;
      continue;
    }
    ++frames;
    const u64 total = frames * 44100ull * 16683ull / 1000000ull;
    q.push(block.data(), static_cast<u32>(total - made));
    made = total;
    if (device_paced && q.underruns() != seen_underruns) {
      seen_underruns = q.underruns();
      pacer.underrun();
      q.set_prebuffer(pacer.target());
    }
    if (device_paced && q.started()) {
      game_next = now + cost_us + pacer.wait_us(q.fill());
      wall_next = game_next;
    } else {
      wall_next += 16683;  // the former pacing: `next += period; sleep_until(next)`, which runs flat out until the debt of a stall is paid
      game_next = std::max<u64>(wall_next, now + cost_us);
    }
  }
  return {q.underruns(), q.silent_frames() * 1000 / 44100, q.dropped_frames(), pacer.target() * 1000 / 44100};
}

void test_model() {
  // A device 0.4 % slow against the wall clock (the sink's clock is not the machine's): the queue grows until the ring overflows and sound is thrown away.
  const Result wall_slow = simulate(false, -4000, 300, 3000, 0, 0);
  CHECK(wall_slow.dropped > 20000);
  const Result dev_slow = simulate(true, -4000, 120, 3000, 0, 0);
  CHECK(dev_slow.dropped == 0 && dev_slow.underruns == 0);
  // A device 0.4 % fast: the wall-clock producer cannot keep up, an underrun every few seconds.
  const Result wall_fast = simulate(false, 4000, 120, 3000, 0, 0);
  CHECK(wall_fast.underruns >= 5);
  const Result dev_fast = simulate(true, 4000, 120, 3000, 0, 0);
  CHECK(dev_fast.underruns == 0 && dev_fast.silent_ms == 0);
  // The host takes the game thread for 120 ms every 4 s: the pacer's target grows by 20 ms per underrun until it covers the stall, then no more.
  const Result stalls = simulate(true, 0, 120, 3000, 4000000, 120000);
  CHECK(stalls.underruns >= 1 && stalls.underruns <= 5 && stalls.target_ms >= 120);
  const Result late = simulate(true, 0, 200, 3000, 4000000, 120000);
  CHECK(late.underruns == stalls.underruns);  // the same ones: after the target grew it stays quiet
  // The host takes the game thread for 1.5 s: the wall-clock producer then runs ahead for a second and a half and the sound it makes is thrown away
  // (a window run with 6 s of stalls dropped 5.6 s of sound); the device-paced one only refills what the device played meanwhile.
  const Result wall_stall = simulate(false, 0, 60, 3000, 10000000, 1500000);
  CHECK(wall_stall.dropped > 20000);
  const Result dev_stall = simulate(true, 0, 60, 3000, 10000000, 1500000);
  CHECK(dev_stall.dropped == 0);
  // No stall, a device on the dot: nothing at all.
  const Result ideal = simulate(true, 0, 60, 3000, 0, 0);
  CHECK(ideal.underruns == 0 && ideal.dropped == 0 && ideal.target_ms == 60);
}

// The slow-motion playback: untouched samples while the queue is fed, slower (interpolated, continuous) playback when it is not.
void test_slowdown() {
  PcmQueue q(4096);
  q.set_slowdown(true);
  q.set_prebuffer(400);
  std::vector<s16> in, out(2 * 100);
  ramp(in, 1, 1000);
  q.push(in.data(), 1000);
  q.pull(out.data(), 100);  // 1000 queued, well above half the prebuffer: exact
  CHECK(out[0] == 1 && out[198] == 100 && q.fill() == 900 && q.slowed_frames() == 0);
  while (q.fill() >= 200) q.pull(out.data(), 100);  // down to 100..199 queued: below 200 (half of 400)
  const u32 f0 = q.fill();
  q.pull(out.data(), 100);  // slowed: fewer queued frames used than frames played, the ramp is still a ramp (no silence, no jump)
  CHECK(q.slowed_frames() > 0 && q.underruns() == 0);
  CHECK(f0 - q.fill() < 100);
  bool smooth = true;
  for (u32 i = 1; i < 100; ++i) smooth = smooth && out[i * 2] >= out[(i - 1) * 2] && out[i * 2] - out[(i - 1) * 2] <= 1;
  CHECK(smooth);
  // Without it the same queue runs dry in the same situation (the rules stay exact when the option is off).
  PcmQueue p(4096);
  p.set_prebuffer(400);
  p.push(in.data(), 1000);
  while (p.fill() >= 100) p.pull(out.data(), 100);
  p.pull(out.data(), 100);
  CHECK(p.underruns() == 1);
}

void test_slow_host() {
  // A host that needs 33 ms for a 16.7 ms frame (half speed): the game thread never waits, the queue is always short.
  const Result chopped = simulate(true, 0, 60, 33000, 0, 0, false);
  const Result smooth = simulate(true, 0, 60, 33000, 0, 0, true);
  CHECK(chopped.underruns >= 20 && chopped.silent_ms > 5000);  // bursts of sound and silence
  CHECK(smooth.underruns <= 3 && smooth.silent_ms < 500);       // one continuous slowed stream (a few at the start while the target grows)
  // Fast enough: no difference at all.
  const Result a = simulate(true, 0, 60, 3000, 0, 0, false), b = simulate(true, 0, 60, 3000, 0, 0, true);
  CHECK(a.underruns == b.underruns && a.silent_ms == b.silent_ms && b.underruns == 0);
}

}  // namespace

int main() {
  test_rules();
  test_overflow();
  test_threads();
  test_model();
  test_slowdown();
  test_slow_host();
  return g_failures ? 1 : 0;
}
