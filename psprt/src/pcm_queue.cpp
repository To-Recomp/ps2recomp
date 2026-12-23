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
  if (playing_) {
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
