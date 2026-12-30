// SPDX-License-Identifier: GPL-3.0-or-later
#include "psprt/pcm_queue.hpp"

#include <algorithm>
#include <cstring>

namespace psprt {

PcmQueue::PcmQueue(u32 capacity_frames) {
  u32 n = 2;
  while (n < capacity_frames) n <<= 1;
  mask_ = n - 1;
  buf_.reset(new s16[static_cast<size_t>(n) * 2]());
}

u32 PcmQueue::fill() const {
  return static_cast<u32>(tail_.load(std::memory_order_acquire) - head_.load(std::memory_order_acquire));
}

u32 PcmQueue::push(const s16* stereo, u32 frames) {
  const u64 tail = tail_.load(std::memory_order_relaxed), head = head_.load(std::memory_order_acquire);
  const u32 room = static_cast<u32>(mask_ + 1 - (tail - head));
  const u32 n = std::min(frames, room);
  for (u32 i = 0; i < n; ++i) {
    const size_t at = static_cast<size_t>((tail + i) & mask_) * 2;
    buf_[at] = stereo[i * 2];
    buf_[at + 1] = stereo[i * 2 + 1];
  }
  tail_.store(tail + n, std::memory_order_release);
  if (n < frames) dropped_.fetch_add(frames - n, std::memory_order_relaxed);
  return n;
}

void PcmQueue::pull(s16* out, u32 frames) {
  const u64 head = head_.load(std::memory_order_relaxed), tail = tail_.load(std::memory_order_acquire);
  u32 avail = static_cast<u32>(tail - head);
  if (!playing_ && avail >= prebuffer_.load(std::memory_order_relaxed) && avail > 0) {
    playing_ = true;
    started_.store(true, std::memory_order_relaxed);
  }
  u32 n = 0;
  {  // how fast the game makes sound compared with how fast it is played (1 when it keeps up)
    const double pushed = static_cast<double>(tail - last_tail_);
    last_tail_ = tail;
    made_ = 0.8 * made_ + 0.2 * std::min(1.0, pushed / static_cast<double>(frames));
  }
  const u32 low = slowdown_.load(std::memory_order_relaxed) ? prebuffer_.load(std::memory_order_relaxed) / 2 : 0;
  if (playing_ && low && (avail < low || frac_ != 0.0)) {
    // Slowed down: output frame i reads the queue at position pos (linear interpolation), pos advancing by `rate` per output frame.
    const double rate = avail < low ? std::max(0.2, made_) * std::min(1.0, 0.4 + 1.2 * static_cast<double>(avail) / static_cast<double>(low)) : 1.0;
    double pos = frac_;
    auto at = [&](u32 idx, int ch) { return static_cast<double>(buf_[static_cast<size_t>((head + idx) & mask_) * 2 + ch]); };
    for (; n < frames; ++n) {
      const u32 idx = static_cast<u32>(pos);
      if (idx + 1 >= avail) break;
      const double f = pos - static_cast<double>(idx);
      for (int ch = 0; ch < 2; ++ch) {
        const double v = at(idx, ch) * (1.0 - f) + at(idx + 1, ch) * f;
        out[n * 2 + ch] = static_cast<s16>(v >= 0 ? v + 0.5 : v - 0.5);
      }
      pos += rate;
    }
    const u32 used = std::min(static_cast<u32>(pos), avail);
    head_.store(head + used, std::memory_order_release);
    frac_ = rate < 1.0 ? pos - static_cast<double>(used) : 0.0;  // back at full speed the sub-frame offset is dropped (less than one sample)
    if (rate < 1.0) slowed_.fetch_add(n, std::memory_order_relaxed);
    if (n < frames) {
      frac_ = 0.0;
      playing_ = false;
      underruns_.fetch_add(1, std::memory_order_relaxed);
    }
  } else if (playing_) {
    n = std::min(frames, avail);
    for (u32 i = 0; i < n; ++i) {
      const size_t at = static_cast<size_t>((head + i) & mask_) * 2;
      out[i * 2] = buf_[at];
      out[i * 2 + 1] = buf_[at + 1];
    }
    head_.store(head + n, std::memory_order_release);
    if (n < frames) {  // ran dry: refill before playing on
      playing_ = false;
      underruns_.fetch_add(1, std::memory_order_relaxed);
    }
  }
  if (n < frames) {
    std::memset(out + static_cast<size_t>(n) * 2, 0, static_cast<size_t>(frames - n) * 4);
    if (started_.load(std::memory_order_relaxed)) silent_.fetch_add(frames - n, std::memory_order_relaxed);
  }
}

}  // namespace psprt
