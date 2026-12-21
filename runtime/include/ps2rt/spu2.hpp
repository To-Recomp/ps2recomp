// SPDX-License-Identifier: GPL-3.0-or-later
// The PS2 sound chip (SPU2): two cores of 24 ADPCM voices each, 2 MB of sound RAM, per-core mixer, master volume and reverb.
// Core 0's output is the "external input A" of core 1 (as on hardware); the stereo frames this class produces are the output of
// core 1. Registers are the 16-bit registers the IOP sees at 0x1F900000..0x1F9007FF (the offsets passed here are relative to
// that base). Everything below runs on the host's time: run() is told how much emulated time passed.
//
// Address registers (SSA, LSAX, NAX, TSA, IRQA, ESA, EEA and the reverb offsets) hold SPU RAM addresses in units of 16-bit
// words (one ADPCM block is 8 of them), as the chip does; the byte address in ram() is twice the register value.
//
// Approximations (hardware behaviour that is not modelled):
//  - interpolation between voice samples is linear, not the 4-point Gaussian of the chip;
//  - the reverb runs at 24 kHz (both channels every second frame) with a 2-tap box filter at its input instead of the chip's
//    FIR down/up-sampling; reverb memory accesses do not raise IRQA interrupts;
//  - AutoDMA input is a FIFO of stereo frames played through BVOL and the MMIX memory-input bits; the 0x2000/0x2200 input buffers
//    in sound RAM are not written and an ADMA IRQA match is not detected; the SPDIF input is silent;
//  - key-on/off take effect immediately when the register is written, not at the next 1/48000 s boundary;
//  - the exact MMIX bit assignment is documented in spu2_mix.cpp; EVOL/AVOL/BVOL are plain signed volumes without sweep;
//  - the ATTR bits "unknown", the AutoDMA status and the SPDIF block only store what is written.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace ps2rt {

class Spu2 {
 public:
  Spu2();
  ~Spu2();
  Spu2(const Spu2&) = delete;
  Spu2& operator=(const Spu2&) = delete;

  // 16-bit register file; 32-bit register pairs are two halves exactly as in hardware (address registers: high half first,
  // voice-mask registers such as KON/KOFF/ENDX: voices 0-15 first). Reads of registers without a live value return the last
  // value written.
  std::uint16_t read16(std::uint32_t off);
  void write16(std::uint32_t off, std::uint16_t value);

  // DMA between IOP RAM and SPU RAM at the core's transfer address (TSA, advancing, wrapping at 2 MB).
  void dma_write(int core, const std::uint8_t* data, std::uint32_t bytes);
  void dma_read(int core, std::uint8_t* out, std::uint32_t bytes);
  // True while the core's AutoDMA input (ADMAS) is enabled: dma_write then feeds the memory-input FIFO (units of 0x400 bytes, 0x200
  // bytes of left samples then 0x200 bytes of right samples) instead of the sound RAM, and the core plays it at 48 kHz.
  bool autodma(int core) const;

  // reason 0: the core's IRQA address was reached with IRQ enabled. The callback is invoked without internal locks held (it may
  // call back into this object), from the thread that triggered the event (run() or a register access/DMA).
  void set_irq_callback(std::function<void(int core, int reason)> cb);

  // Advances the chip by `ns` nanoseconds of emulated time (48000 frames per second, fractions carry over). Stereo frames are
  // appended to a bounded ring; when it is full the oldest frames are dropped and counted.
  void run(std::uint64_t ns);
  // Takes up to `frames` stereo frames (interleaved L,R) from the ring; returns the number taken.
  std::size_t pull(std::int16_t* out, std::size_t frames);

  std::string describe() const;
  std::uint8_t* ram();  // 2 MB of SPU RAM
  static constexpr std::uint32_t kRamSize = 2u << 20;

  struct Impl;

 private:
  std::unique_ptr<Impl> impl_;
};

// Decodes one 16-byte SPU-ADPCM block into 28 samples. `h1`/`h2` are the two previous output samples (updated). Exposed so the
// format can be tested directly.
void spu2_decode_adpcm(const std::uint8_t block[16], std::int16_t out[28], int& h1, int& h2);

}  // namespace ps2rt
