// SPDX-License-Identifier: GPL-3.0-or-later
// The GIF: turns the packet streams of its three paths into register writes and image data for the GS.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>

#include "ps2rt/gs.hpp"

namespace ps2rt {

class Gif {
public:
  // With `async` a worker thread feeds the GS, so the thread that kicks a packet (the EE, or the VU1 it runs) goes on at once, as the
  // hardware does; the queue is bounded and the producer waits when the GS falls behind.
  explicit Gif(Gs& gs, bool async = false);
  ~Gif();
  Gif(const Gif&) = delete;
  Gif& operator=(const Gif&) = delete;

  // Feeds `qwords` quadwords (16 bytes each) of a packet stream that arrives over `path` (1: VU1 XGKICK, 2: VIF1 DIRECT/DIRECTHL,
  // 3: DMA channel 2). The stream may be cut at any quadword boundary between calls: tag state is kept per path. Tags are GIF tags
  // (NLOOP, EOP, PRE/PRIM, FLG PACKED/REGLIST/IMAGE/disabled, NREG, REGS). PACKED data goes through the register-specific packed
  // formats (PRIM, RGBAQ, ST, UV, XYZF2, XYZ2, TEX0, CLAMP, FOG, XYZF3, XYZ3, A+D, NOP).
  void submit(int path, const std::uint8_t* data, std::size_t qwords);

  // A mark on the stream: reached(mark()) turns true once everything submitted before the call has been processed by the GS. A DMA
  // transfer is over when the GIF has taken its data, so the EE side asks for a mark when it starts one.
  std::uint64_t mark() const;
  bool reached(std::uint64_t mark) const;
  // Waits until everything submitted so far has reached the GS.
  void flush();
  // Called from the worker when a SIGNAL or FINISH raised the GS interrupt.
  void set_interrupt_callback(std::function<void()> fn);

private:
  struct Impl;
  struct Worker;
  Impl* impl_;
  Gs* gs_;
  Worker* worker_ = nullptr;
  std::atomic<std::uint64_t> submitted_{0}, completed_{0};
};

}  // namespace ps2rt
