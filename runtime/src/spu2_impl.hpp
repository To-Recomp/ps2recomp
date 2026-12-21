// SPDX-License-Identifier: GPL-3.0-or-later
// Private state of the SPU2 (see spu2.hpp / spu2.cpp: registers and DMA, spu2_mix.cpp: voices, envelopes, mixing, reverb).
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <utility>
#include <vector>

#include "ps2rt/spu2.hpp"

namespace ps2rt {
namespace spu2 {

constexpr int kVoices = 24;
constexpr std::uint32_t kAddrMask = 0xFFFFF;   // SPU RAM addresses are 20-bit, in 16-bit words
constexpr std::uint32_t kBlockMask = 0xFFFF8;  // ADPCM blocks are 8 words and 8-word aligned
constexpr std::uint32_t kFrameRate = 48000;
constexpr std::size_t kRingFrames = 32768;
// AutoDMA (ADMA): the IOP's DMA feeds the core's memory input in units of 0x400 bytes, 0x200 bytes of left samples followed by 0x200
// bytes of right samples; the core consumes one stereo frame per output frame. The FIFO is bounded (the DMA pacing keeps it short).
constexpr std::uint32_t kAdmaUnitBytes = 0x400;
constexpr std::size_t kAdmaFifoFrames = 8192;

// Core register offsets (relative to the core's base, 0x000 or 0x400).
constexpr std::uint32_t kRegVoiceAddr = 0x1C0;  // SSA/LSAX/NAX, 12 bytes per voice
constexpr std::uint32_t kRegReverbEsa = 0x2E0;
constexpr std::uint32_t kRegReverbFirst = 0x2E4;  // 22 32-bit offsets, 4 bytes each, up to 0x338
constexpr std::uint32_t kRegEea = 0x33C;
constexpr std::uint32_t kRegEndx = 0x340;
constexpr std::uint32_t kRegStatx = 0x344;
// Per-core volume block in the "global" area: core c at 0x760 + 0x28 * c.
constexpr std::uint32_t kRegGlobal = 0x760;
constexpr std::uint32_t kGlobalStride = 0x28;

constexpr std::uint16_t kAttrIrqEnable = 0x0040;
constexpr std::uint16_t kAttrEffectEnable = 0x0080;
constexpr std::uint16_t kAttrMute = 0x4000;  // as on the PSX SPU: 1 = output enabled (unmuted)
constexpr std::uint16_t kAttrEnable = 0x8000;
constexpr std::uint16_t kStatxIrq = 0x0040;
constexpr std::uint16_t kStatxReady = 0x0080;
constexpr std::uint16_t kStatxBusy = 0x0400;

// Indices into Core::rva (the 22 reverb address/size registers in register order) and Core::rv (the reverb volumes).
enum RevAddr {
  kApf1Size, kApf2Size, kSameLDst, kSameRDst, kComb1L, kComb1R, kComb2L, kComb2R, kSameLSrc, kSameRSrc, kDiffLDst,
  kDiffRDst, kComb3L, kComb3R, kComb4L, kComb4R, kDiffLSrc, kDiffRSrc, kApf1LDst, kApf1RDst, kApf2LDst, kApf2RDst,
  kRevAddrCount
};
enum RevVol { kIirVol, kComb1Vol, kComb2Vol, kComb3Vol, kComb4Vol, kWallVol, kApf1Vol, kApf2Vol, kInCoefL, kInCoefR, kRevVolCount };

enum class Phase : std::uint8_t { Off, Attack, Decay, Sustain, Release };

// Advances a PSX-style envelope magnitude (0..0x7FFF) by one frame. `shift`/`step_field` are the rate fields of the register.
// The level moves every 2^max(0, shift-11) frames by (7-step) or (-8+step) shifted left by max(0, 11-shift); exponential
// increase slows down by 4 above 0x6000, exponential decrease scales the step by the level.
void ramp(std::int32_t& level, std::uint32_t& counter, bool exp, bool dec, unsigned shift, int step_field);

// A volume register with the chip's two formats: fixed (bit 15 clear: signed value * 2) or sweeping (bit 15 set).
struct Sweep {
  std::uint16_t reg = 0;
  std::int32_t cur = 0;  // effective volume, -0x8000..0x7FFF; a signal is scaled by (signal * cur) >> 15
  std::uint32_t counter = 0;
  void write(std::uint16_t v);
  void tick();
};

struct Voice {
  Sweep vol[2];
  std::uint16_t pitch = 0, adsr1 = 0, adsr2 = 0;
  std::uint32_t ssa = 0, lsax = 0, nax = 0;
  bool lsax_pending = false;  // LSAX was written since the last key-on: it overrides the "loop start = SSA" default
  Phase phase = Phase::Off;
  std::int32_t env = 0;
  std::uint32_t env_counter = 0;
  // ADPCM stream: the block being played and the one after it (decoded ahead so interpolation can look one sample forward).
  std::int16_t cur[28] = {}, nxt[28] = {};
  std::uint8_t cur_flags = 0, nxt_flags = 0;
  std::uint32_t cur_addr = 0, nxt_addr = 0;
  bool nxt_valid = false;
  std::uint32_t idx = 0, frac = 0;  // sample index in cur and 12-bit fraction
  std::int32_t mod_out = 0;         // envelope-scaled output, the pitch-modulation source of the next voice
};

struct Core {
  Voice v[kVoices];
  std::uint32_t pmon = 0, non = 0;
  std::uint32_t vmix[4] = {};  // dry L, wet L, dry R, wet R voice masks
  std::uint32_t endx = 0;
  std::uint16_t mmix = 0, attr = 0, statx = kStatxReady;
  std::uint32_t irqa = 0, tsa = 0, esa = 0;
  std::uint16_t eea = 0;
  Sweep mvol[2];
  std::int16_t evol[2] = {}, avol[2] = {}, bvol[2] = {};
  std::int16_t rv[kRevVolCount] = {};
  std::uint32_t rva[kRevAddrCount] = {};
  // Noise generator.
  std::uint16_t noise = 1;
  std::int32_t noise_timer = 0;
  // Reverb.
  std::uint32_t rev_cursor = 0;
  std::int32_t rev_in[2] = {};
  std::int32_t rev_out[2] = {};
  bool rev_odd = false;
  // AutoDMA input: ADMAS (core register 0x1B0) bit `core` enables it.
  bool adma = false;
  std::vector<std::uint8_t> adma_partial;                  // bytes of an incomplete unit
  std::deque<std::pair<std::int16_t, std::int16_t>> adma_fifo;  // frames waiting for the mixer
  std::uint64_t adma_bytes = 0, adma_underruns = 0;
};

}  // namespace spu2

struct Spu2::Impl {
  std::mutex m;
  std::vector<std::uint8_t> ram;
  std::array<std::uint16_t, 0x400> raw{};  // last value written to each 16-bit register
  spu2::Core core[2];
  std::function<void(int, int)> irq_cb;
  std::vector<std::pair<int, int>> pending_irq;

  std::vector<std::int16_t> ring;  // interleaved L,R
  std::size_t ring_head = 0, ring_count = 0;
  std::uint64_t produced = 0, dropped = 0;
  std::uint64_t dma_to_spu[2] = {}, dma_from_spu[2] = {};  // bytes moved by DMA, per core (diagnostics)
  std::uint64_t frame_acc = 0;  // time not yet turned into frames, in ns * 48000 (a frame is 1e9 units)

  Impl();

  // spu2.cpp: registers, DMA, interrupts. Callers hold `m`.
  std::uint16_t read_reg(std::uint32_t off);
  void write_reg(std::uint32_t off, std::uint16_t v);
  void write_voice_reg(int ci, int v, std::uint32_t sub, std::uint16_t value);
  void write_global_reg(std::uint32_t off, std::uint16_t value);
  void raise_irq(int ci);
  void check_irq(int ci, std::uint32_t start, std::uint32_t words);
  void transfer(int ci, std::uint8_t* host, std::uint32_t bytes, bool to_spu);
  void adma_write(int ci, const std::uint8_t* host, std::uint32_t bytes);

  // spu2_mix.cpp: one output frame. Callers hold `m`.
  void key_on(int ci, int v);
  void key_off(int ci, int v);
  void step_frame();
  void step_core(int ci, const std::int32_t in_a[2], std::int32_t out[2]);
  void enter_block(int ci, spu2::Voice& vo);
  bool advance_block(int ci, int v);
  void reverb(spu2::Core& c, std::int32_t in_l, std::int32_t in_r);
  void push_frame(std::int16_t l, std::int16_t r);

  std::int16_t rd16(std::uint32_t word_addr) const;
  void wr16(std::uint32_t word_addr, std::int16_t value);
};

}  // namespace ps2rt
