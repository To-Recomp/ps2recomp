// SPDX-License-Identifier: GPL-3.0-or-later
// VIF1 with VU1: the vector interface unit that decodes VIF codes from DMA channel 1, unpacks data into VU1 memory, uploads microcode
// and starts microprograms; VU1 itself runs them and sends GIF packets (PATH1) through XGKICK.
#pragma once

#include <cstddef>
#include <cstdint>

#include "ps2rt/cpu.hpp"
#include "ps2rt/gif.hpp"

namespace ps2rt {

// Where VU1 (XGKICK, PATH1) and VIF1 (DIRECT, PATH2) deliver GIF packets. `Gif` is adapted to it by Vif1(Memory&, Gif&); tests
// and other consumers can supply their own. `qwords` quadwords, tags included; a packet may arrive in several calls (DIRECT).
class GifSink {
public:
  virtual ~GifSink() = default;
  virtual void submit(int path, const std::uint8_t* data, std::size_t qwords) = 0;
};

class Vif1 {
public:
  // `mem` is main memory (VIF codes like MPG and UNPACK carry data inline; some (DIRECT) forward it to the GIF; the VU1 reads nothing
  // from main memory by itself).
  Vif1(Memory& mem, Gif& gif);
  Vif1(Memory& mem, GifSink& sink);
  ~Vif1();
  Vif1(const Vif1&) = delete;
  Vif1& operator=(const Vif1&) = delete;

  // Feeds `qwords` quadwords from DMA channel 1 (source chain data, tags already stripped; a transfer may be cut at any quadword
  // boundary, a VIF code and its data may straddle calls). Microprograms run to completion inside the call that starts them.
  void write(const std::uint8_t* data, std::size_t qwords);

  // Same decoder, fed 32-bit words (any count; write(d, q) == write_words(d, 4 * q)). For DMA tags with TTE, which push the upper
  // 64 bits of the tag into the VIF.
  void write_words(const std::uint8_t* data, std::size_t words);

  // MSKPATH3 state last set by the VIF code (true: PATH3 masked). The integrator gates DMA channel 2 with it.
  bool path3_masked() const;
  // True once after a VIF code with the I bit raised the VIF1 interrupt (INTC cause 5); the decoder then waits for FBRST.STC.
  bool take_interrupt();

  // Registers at 0x10003C00 (VIF1) as the EE reads and writes them: STAT 0x00, FBRST 0x10, ERR 0x20, MARK 0x30, CYCLE 0x40, MODE 0x50,
  // NUM 0x60, MASK 0x70, CODE 0x80, ITOPS 0x90, BASE 0xA0, OFST 0xB0, TOPS 0xC0, ITOP 0xD0, TOP 0xE0, R0-R3 0x100,0x110,0x120,0x130, C0-C3 0x140,0x150,0x160,0x170 (each a 32-bit
  // value). STAT.VEW is always 0 (microprograms run synchronously); a code with the I bit stalls the decoder (STAT.VIS/INT) until FBRST.STC,
  // as do FBRST.STP/FBK; data written meanwhile is queued.
  std::uint32_t reg_read(std::uint32_t offset);
  void reg_write(std::uint32_t offset, std::uint32_t value);

  // Writes the next `max_runs` microprogram runs (0: all) with the machine they started from and the hashes of what they left behind to
  // `path`, for replay checks (replay.hpp). False when the file cannot be created.
  bool start_capture(const std::string& path, std::uint64_t max_runs);

  // VU1 control registers and memory as the EE sees them (0x11008000 micro memory 16 KiB, 0x1100C000 data memory 16 KiB).
  std::uint8_t* vu1_micro();
  std::uint8_t* vu1_data();

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps2rt
