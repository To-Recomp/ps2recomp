// SPDX-License-Identifier: GPL-3.0-or-later
// The hand-over between the game thread (one block of mixed sound per video frame) and the sound device's callback, and the rule that paces the
// game thread by the device clock. No locks: the callback runs on the device's real-time thread and must never wait for the game or the window.
#pragma once
#include <atomic>
#include <memory>

#include "psprt/types.hpp"

namespace psprt {

// Single producer (game thread), single consumer (device callback) queue of interleaved 16-bit stereo frames.
class PcmQueue {
 public:
  // `capacity_frames` is rounded up to a power of two.
  explicit PcmQueue(u32 capacity_frames = 1u << 16);

  // Producer: stores what fits and returns the frames stored; the rest is dropped (counted) because the device is not consuming.
  u32 push(const s16* stereo, u32 frames);
  // Consumer: always fills `out` with `frames` frames, silence where the queue has nothing. Plays only once `prebuffer` frames are queued, and after
  // an underrun waits for them again (a refill, not a stutter).
  void pull(s16* out, u32 frames);

  u32 fill() const;  // frames queued (producer side view)
  void set_prebuffer(u32 frames) { prebuffer_.store(frames, std::memory_order_relaxed); }
  // A host that cannot make the sound as fast as the device plays it (the game runs in slow motion) gets continuous sound in slow motion too, instead of
  // bursts and silence: below half the prebuffer the queue is played at the speed the game makes sound (measured over the last callbacks, 0.2 to 1 times,
  // interpolated), slower still when little is left. At or above that the samples go out untouched. Off by default (the rules above stay exact).
  void set_slowdown(bool on) { slowdown_.store(on, std::memory_order_relaxed); }
  u64 slowed_frames() const { return slowed_.load(std::memory_order_relaxed); }  // output frames played slower than the game made them
  bool started() const { return started_.load(std::memory_order_relaxed); }  // the first prebuffer was reached: silence from now on is a dropout
  u64 underruns() const { return underruns_.load(std::memory_order_relaxed); }       // times the device found the queue empty while playing
  u64 silent_frames() const { return silent_.load(std::memory_order_relaxed); }       // frames of silence after the start (underruns and refills)
  u64 dropped_frames() const { return dropped_.load(std::memory_order_relaxed); }     // frames the producer could not store

 private:
  std::unique_ptr<s16[]> buf_;
  u32 mask_;
  std::atomic<u64> head_{0}, tail_{0};  // consumer / producer positions in frames
  std::atomic<u32> prebuffer_{0};
  bool playing_ = false;                // consumer only
  double frac_ = 0.0;                   // consumer only: position between two queued frames while playing slowed down
  u64 last_tail_ = 0;                   // consumer only: the producer's position at the last callback
  double made_ = 1.0;                   // consumer only: sound made per sound played, averaged over the last callbacks
  std::atomic<bool> slowdown_{false};
  std::atomic<u64> slowed_{0};
  std::atomic<bool> started_{false};
  std::atomic<u64> underruns_{0}, silent_{0}, dropped_{0};
};

// Keeps the queue near a target so the sound device, not a wall clock, sets the game's speed: a wall clock and a device clock never agree, the
// difference accumulates, and one of them runs dry or overflows. The target grows after an underrun (the host was too busy for the lower one).
class AudioPacer {
 public:
  static constexpr u32 kRate = 44100;
  explicit AudioPacer(u32 target_ms = 60, u32 max_ms = 250, u32 max_wait_us = 2 * 16683)
      : target_(kRate * target_ms / 1000), max_(kRate * max_ms / 1000), max_wait_us_(max_wait_us) {}
  u32 target() const { return target_; }
  // After a block of sound was queued: how long the game thread should wait before running the next frame (0: run at once to catch up).
  u32 wait_us(u32 fill) const {
    if (fill <= target_) return 0;
    const u64 us = static_cast<u64>(fill - target_) * 1000000u / kRate;
    return us > max_wait_us_ ? max_wait_us_ : static_cast<u32>(us);
  }
  void underrun() {
    target_ += kRate / 50;  // 20 ms
    if (target_ > max_) target_ = max_;
  }

 private:
  u32 target_, max_, max_wait_us_;
};

}  // namespace psprt
