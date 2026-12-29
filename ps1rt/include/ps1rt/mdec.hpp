// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "ps1rt/device.hpp"
#include "ps1rt/state.hpp"

namespace ps1rt {

class Machine;

// The macroblock decoder (0x1f801820 command/parameter and data, 0x1f801824 control/status; device base 0x1f801820). Commands: decode
// macroblocks (15/24-bit output, signed/unsigned), set quantization tables, set scale (IDCT) table. Input arrives by DMA channel 0
// (run-length coded 16-bit halfwords as words), output leaves by DMA channel 1 (blocks of 16x16 pixels).
class Mdec : public Device {
public:
  explicit Mdec(Machine& machine);
  ~Mdec() override;
  u32 read(u32 offset, unsigned size) override;
  void write(u32 offset, unsigned size, u32 value) override;

  void dma_write(const u32* words, u32 count);  // channel 0: command and compressed data
  void dma_read(u32* out, u32 count);           // channel 1: decoded pixels
  void sync(Ar& ar);                            // save state

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps1rt
