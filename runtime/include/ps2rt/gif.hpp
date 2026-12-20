// SPDX-License-Identifier: GPL-3.0-or-later
// The GIF: turns the packet streams of its three paths into register writes and image data for the GS.
#pragma once

#include <cstddef>
#include <cstdint>

#include "ps2rt/gs.hpp"

namespace ps2rt {

class Gif {
public:
  explicit Gif(Gs& gs);
  ~Gif();
  Gif(const Gif&) = delete;
  Gif& operator=(const Gif&) = delete;

  // Feeds `qwords` quadwords (16 bytes each) of a packet stream that arrives over `path` (1: VU1 XGKICK, 2: VIF1 DIRECT/DIRECTHL,
  // 3: DMA channel 2). The stream may be cut at any quadword boundary between calls: tag state is kept per path. Tags are GIF tags
  // (NLOOP, EOP, PRE/PRIM, FLG PACKED/REGLIST/IMAGE/disabled, NREG, REGS). PACKED data goes through the register-specific packed
  // formats (PRIM, RGBAQ, ST, UV, XYZF2, XYZ2, TEX0, CLAMP, FOG, XYZF3, XYZ3, A+D, NOP).
  void submit(int path, const std::uint8_t* data, std::size_t qwords);

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps2rt
