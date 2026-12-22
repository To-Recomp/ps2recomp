// SPDX-License-Identifier: GPL-3.0-or-later
// The GIF: turns the packet streams of its three paths into register writes and image data for the GS.
#pragma once

#include <cstddef>
#include <cstdint>

#include "ps2rt/gs.hpp"

namespace ps2rt {

class Gif {
public:
  // With `pipelined` the GIF parses the stream itself, on the thread that submits it, and hands the register writes and image data to
  // a worker thread that does the drawing, so the EE (and the VU1 it runs) goes on while the GS draws, as on the hardware. What the
  // program can see of the GS does not depend on how far the worker has got: SIGNAL, FINISH and LABEL take effect when the stream
  // reaches them (as they do when the GS draws in step), a DMA transfer into the GIF is over after its modelled time, and anything
  // that reads the drawing's results (local memory, a RESET) waits for the worker first. The same program therefore runs the same on
  // either setting. The queue is bounded: the producer waits when the GS falls far behind.
  explicit Gif(Gs& gs, bool pipelined = false);
  ~Gif();
  Gif(const Gif&) = delete;
  Gif& operator=(const Gif&) = delete;

  // Feeds `qwords` quadwords (16 bytes each) of a packet stream that arrives over `path` (1: VU1 XGKICK, 2: VIF1 DIRECT/DIRECTHL,
  // 3: DMA channel 2). The stream may be cut at any quadword boundary between calls: tag state is kept per path. Tags are GIF tags
  // (NLOOP, EOP, PRE/PRIM, FLG PACKED/REGLIST/IMAGE/disabled, NREG, REGS). PACKED data goes through the register-specific packed
  // formats (PRIM, RGBAQ, ST, UV, XYZF2, XYZ2, TEX0, CLAMP, FOG, XYZF3, XYZ3, A+D, NOP).
  void submit(int path, const std::uint8_t* data, std::size_t qwords);

  // Waits until everything submitted so far has been drawn.
  void flush();

private:
  struct Impl;
  struct Worker;
  void hand_over();
  Impl* impl_;
  Gs* gs_;
  Worker* worker_ = nullptr;
};

}  // namespace ps2rt
