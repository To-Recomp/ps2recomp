// SPDX-License-Identifier: GPL-3.0-or-later
// SPU2 signal path: voices (ADPCM stream, pitch, ADSR, volume), the per-core mixer, master volume, reverb and the output ring.
// Hardware facts used here come from the Nocash PSX-SPX SPU chapter (ADPCM, ADSR, sweep, noise, reverb equations: the SPU2
// cores are the PSX SPU scaled up) and PCSX2's SPU2 sources (register layout, 48 kHz rate, two-core routing).
//
// Mixer routing (MMIX, per core). Each group of four bits is {dry L, dry R, wet L, wet R}:
//   bits 11..8  the core's own voices (after the per-voice VMIX masks)
//   bits  7..4  the memory input (BVOL path: the AutoDMA FIFO)
//   bits  3..0  external input A: core 0's output for core 1, nothing for core 0
// "Dry" goes straight to the output, "wet" feeds the reverb. The reverb return is added to the output scaled by EVOL.
// The assignment of the groups is the usual reading of the libsd constants (SD_MMIX_*), not verified against hardware.
#include <algorithm>
#include <cstring>

#include "ps2rt/spu2.hpp"
#include "spu2_impl.hpp"

namespace ps2rt {

using namespace spu2;

namespace spu2 {

namespace {
inline std::int32_t clamp16(std::int32_t v) { return std::max(-32768, std::min(32767, v)); }
inline std::int32_t mul15(std::int32_t a, std::int32_t b) { return (a * b) >> 15; }
}  // namespace

void ramp(std::int32_t& level, std::uint32_t& counter, bool exp, bool dec, unsigned shift, int step_field) {
  std::uint32_t cycles = 1u << (shift > 11 ? shift - 11 : 0);
  std::int32_t step = dec ? (-8 + step_field) : (7 - step_field);
  step *= 1 << (shift < 11 ? 11 - shift : 0);
  if (exp && !dec && level > 0x6000) cycles *= 4;
  if (++counter < cycles) return;
  counter = 0;
  // Arithmetic shift of a negative product floors, so a decreasing exponential always makes progress down to 0.
  if (exp && dec) step = (step * level) >> 15;
  level = std::max(0, std::min(0x7FFF, level + step));
}

void Sweep::write(std::uint16_t v) {
  reg = v;
  // Fixed format: the register holds volume/2 as a signed 15-bit number (bit 14 is the sign), so 0x3FFF is full scale.
  if (!(v & 0x8000)) cur = static_cast<std::int16_t>(static_cast<std::uint16_t>(v << 1));
  counter = 0;
}

void Sweep::tick() {
  if (!(reg & 0x8000)) return;
  // Sweeping format: bit 14 exponential, bit 13 decrease, bit 12 negative phase, bits 2-6 shift, bits 0-1 step. The ramp moves
  // the magnitude; the negative phase reports it negated.
  const bool neg = (reg & 0x1000) != 0;
  std::int32_t mag = cur < 0 ? -cur : cur;
  mag = std::min(mag, 0x7FFF);
  ramp(mag, counter, (reg & 0x4000) != 0, (reg & 0x2000) != 0, (reg >> 2) & 31u, reg & 3);
  cur = neg ? -mag : mag;
}

}  // namespace spu2

void Spu2::Impl::push_frame(std::int16_t l, std::int16_t r) {
  if (ring_count == kRingFrames) {
    ring_head = (ring_head + 1) % kRingFrames;
    --ring_count;
    ++dropped;
  }
  const std::size_t p = ((ring_head + ring_count) % kRingFrames) * 2;
  ring[p] = l;
  ring[p + 1] = r;
  ++ring_count;
  ++produced;
}

void Spu2::Impl::enter_block(int ci, Voice& vo) {
  const std::uint8_t flags = vo.cur_flags;
  if (flags & 4) vo.lsax = vo.cur_addr;  // loop start
  check_irq(ci, vo.cur_addr, 8);
  if (flags & 1) {  // loop end: continue at the loop address (repeat) or stop after this block
    vo.nxt_valid = (flags & 2) != 0;
    vo.nxt_addr = vo.lsax & kBlockMask;
  } else {
    vo.nxt_valid = true;
    vo.nxt_addr = (vo.cur_addr + 8) & kBlockMask;
  }
  vo.nax = vo.nxt_addr;
  if (vo.nxt_valid) {
    int h1 = vo.cur[27], h2 = vo.cur[26];  // the filter history continues across blocks and loop jumps
    const std::uint8_t* b = &ram[vo.nxt_addr * 2];
    vo.nxt_flags = b[1];
    spu2_decode_adpcm(b, vo.nxt, h1, h2);
  }
}

bool Spu2::Impl::advance_block(int ci, int v) {
  Core& c = core[ci];
  Voice& vo = c.v[v];
  if (vo.cur_flags & 1) {
    c.endx |= 1u << v;
    if (!(vo.cur_flags & 2)) {  // loop end without repeat: the voice is muted and released at once
      vo.phase = Phase::Off;
      vo.env = 0;
      return false;
    }
  }
  std::memcpy(vo.cur, vo.nxt, sizeof vo.cur);
  vo.cur_flags = vo.nxt_flags;
  vo.cur_addr = vo.nxt_addr;
  enter_block(ci, vo);
  return true;
}

void Spu2::Impl::key_on(int ci, int v) {
  Core& c = core[ci];
  Voice& vo = c.v[v];
  vo.phase = Phase::Attack;
  vo.env = 0;
  vo.env_counter = 0;
  vo.idx = 0;
  vo.frac = 0;
  vo.mod_out = 0;
  c.endx &= ~(1u << v);
  vo.cur_addr = vo.ssa & kBlockMask;
  if (!vo.lsax_pending) vo.lsax = vo.cur_addr;
  vo.lsax_pending = false;
  int h1 = 0, h2 = 0;
  const std::uint8_t* b = &ram[vo.cur_addr * 2];
  vo.cur_flags = b[1];
  spu2_decode_adpcm(b, vo.cur, h1, h2);
  enter_block(ci, vo);
}

void Spu2::Impl::key_off(int ci, int v) {
  Voice& vo = core[ci].v[v];
  if (vo.phase == Phase::Off) return;
  vo.phase = Phase::Release;
  vo.env_counter = 0;
}

namespace {

void tick_env(Voice& vo) {
  switch (vo.phase) {
    case Phase::Attack:
      ramp(vo.env, vo.env_counter, (vo.adsr1 & 0x8000) != 0, false, (vo.adsr1 >> 10) & 31u, (vo.adsr1 >> 8) & 3);
      if (vo.env >= 0x7FFF) {
        vo.phase = Phase::Decay;
        vo.env_counter = 0;
      }
      break;
    case Phase::Decay: {
      const std::int32_t target = ((vo.adsr1 & 0xF) + 1) * 0x800;
      if (vo.env > target) ramp(vo.env, vo.env_counter, true, true, (vo.adsr1 >> 4) & 0xF, 0);
      if (vo.env <= target) {
        vo.phase = Phase::Sustain;
        vo.env_counter = 0;
      }
      break;
    }
    case Phase::Sustain:
      ramp(vo.env, vo.env_counter, (vo.adsr2 & 0x8000) != 0, (vo.adsr2 & 0x4000) != 0, (vo.adsr2 >> 8) & 31u,
           (vo.adsr2 >> 6) & 3);
      break;
    case Phase::Release:
      ramp(vo.env, vo.env_counter, (vo.adsr2 & 0x20) != 0, true, vo.adsr2 & 31u, 0);
      if (vo.env == 0) vo.phase = Phase::Off;
      break;
    case Phase::Off: break;
  }
}

}  // namespace

void Spu2::Impl::reverb(Core& c, std::int32_t in_l, std::int32_t in_r) {
  // The chip runs the reverb at half the sample rate; both channels are computed every second frame from the mean of the
  // last two inputs and the result is held in between.
  if (!c.rev_odd) {
    c.rev_in[0] = in_l;
    c.rev_in[1] = in_r;
    c.rev_odd = true;
    return;
  }
  c.rev_odd = false;
  const std::int32_t xl = clamp16((c.rev_in[0] + in_l) >> 1), xr = clamp16((c.rev_in[1] + in_r) >> 1);

  const std::uint32_t esa = c.esa & kAddrMask;
  const std::uint32_t end = (static_cast<std::uint32_t>(c.eea) << 16) | 0xFFFFu;
  if (end < esa) {
    c.rev_out[0] = c.rev_out[1] = 0;
    return;
  }
  const std::uint32_t len = end - esa + 1;
  // All offsets are relative to the work area start and move with the cursor, which is what turns them into delay lines.
  auto addr = [&](std::uint32_t off, std::uint32_t back) { return esa + (off % len + c.rev_cursor + len - back) % len; };
  auto rd = [&](RevAddr a, std::uint32_t back = 0) -> std::int32_t { return rd16(addr(c.rva[a], back)); };
  auto wr = [&](RevAddr a, std::int32_t v) { wr16(addr(c.rva[a], 0), static_cast<std::int16_t>(clamp16(v))); };
  const std::int32_t iir = c.rv[kIirVol], wall = c.rv[kWallVol];

  const std::int32_t lin = clamp16(mul15(xl, c.rv[kInCoefL])), rin = clamp16(mul15(xr, c.rv[kInCoefR]));
  auto reflect = [&](RevAddr dst, RevAddr src, std::int32_t in) {
    const std::int32_t prev = rd(dst, 1);
    const std::int32_t v = clamp16(in + mul15(rd(src), wall) - prev);
    wr(dst, mul15(v, iir) + prev);
  };
  reflect(kSameLDst, kSameLSrc, lin);
  reflect(kSameRDst, kSameRSrc, rin);
  reflect(kDiffLDst, kDiffRSrc, lin);  // the difference lines feed each other across channels
  reflect(kDiffRDst, kDiffLSrc, rin);

  auto combs = [&](RevAddr a1, RevAddr a2, RevAddr a3, RevAddr a4) {
    return clamp16(mul15(rd(a1), c.rv[kComb1Vol]) + mul15(rd(a2), c.rv[kComb2Vol]) + mul15(rd(a3), c.rv[kComb3Vol]) +
                   mul15(rd(a4), c.rv[kComb4Vol]));
  };
  auto allpass = [&](std::int32_t x, RevAddr dst, RevAddr size, RevVol vol) {
    const std::uint32_t d = c.rva[dst] % len + len - c.rva[size] % len;
    const std::int32_t v = c.rv[vol];
    x = clamp16(x - mul15(rd16(addr(d, 0)), v));
    wr(dst, x);
    return clamp16(mul15(x, v) + rd16(addr(d, 0)));
  };
  std::int32_t lout = combs(kComb1L, kComb2L, kComb3L, kComb4L);
  std::int32_t rout = combs(kComb1R, kComb2R, kComb3R, kComb4R);
  lout = allpass(lout, kApf1LDst, kApf1Size, kApf1Vol);
  rout = allpass(rout, kApf1RDst, kApf1Size, kApf1Vol);
  lout = allpass(lout, kApf2LDst, kApf2Size, kApf2Vol);
  rout = allpass(rout, kApf2RDst, kApf2Size, kApf2Vol);
  c.rev_out[0] = lout;
  c.rev_out[1] = rout;
  c.rev_cursor = (c.rev_cursor + 1) % len;
}

void Spu2::Impl::step_core(int ci, const std::int32_t in_a[2], std::int32_t out[2]) {
  Core& c = core[ci];

  // Noise generator (PSX-SPX): the clock field is shift (bits 10-13) and step (bits 8-9) of ATTR.
  {
    const unsigned clk = (c.attr >> 8) & 0x3Fu, shift = (clk >> 2) & 0xFu, step = clk & 3u;
    c.noise_timer -= static_cast<std::int32_t>(4 + step);
    const unsigned parity = ((c.noise >> 15) ^ (c.noise >> 12) ^ (c.noise >> 11) ^ (c.noise >> 10) ^ 1u) & 1u;
    if (c.noise_timer < 0) {
      c.noise = static_cast<std::uint16_t>((c.noise << 1) | parity);
      c.noise_timer += static_cast<std::int32_t>(0x20000u >> shift);
    }
    if (c.noise_timer < 0) c.noise_timer += static_cast<std::int32_t>(0x20000u >> shift);
  }

  std::int32_t dry[2] = {0, 0}, wet[2] = {0, 0};
  for (int v = 0; v < kVoices; ++v) {
    Voice& vo = c.v[v];
    if (vo.phase == Phase::Off) {
      vo.mod_out = 0;
      continue;
    }
    tick_env(vo);
    std::int32_t pitch = std::min<std::int32_t>(vo.pitch, 0x3FFF);
    if (v > 0 && (c.pmon >> v & 1)) pitch = (pitch * (c.v[v - 1].mod_out + 0x8000)) >> 15;

    std::int32_t s;
    if (c.non >> v & 1) {
      s = static_cast<std::int16_t>(c.noise);
    } else {
      const std::int32_t a = vo.cur[vo.idx];
      const std::int32_t b = vo.idx + 1 < 28 ? vo.cur[vo.idx + 1] : (vo.nxt_valid ? vo.nxt[0] : vo.cur[27]);
      s = a + (((b - a) * static_cast<std::int32_t>(vo.frac)) >> 12);
    }
    s = mul15(s, vo.env);
    vo.mod_out = s;
    vo.vol[0].tick();
    vo.vol[1].tick();
    const std::int32_t l = mul15(s, vo.vol[0].cur), r = mul15(s, vo.vol[1].cur);
    if (c.vmix[0] >> v & 1) dry[0] += l;
    if (c.vmix[1] >> v & 1) wet[0] += l;
    if (c.vmix[2] >> v & 1) dry[1] += r;
    if (c.vmix[3] >> v & 1) wet[1] += r;

    const std::uint32_t p = vo.frac + static_cast<std::uint32_t>(pitch);
    vo.idx += p >> 12;
    vo.frac = p & 0xFFF;
    while (vo.idx >= 28) {
      vo.idx -= 28;
      if (!advance_block(ci, v)) break;
    }
  }

  const std::int32_t a_l = mul15(in_a[0], c.avol[0]), a_r = mul15(in_a[1], c.avol[1]);
  std::int32_t b_l = 0, b_r = 0;  // memory input (AutoDMA)
  if (c.adma) {
    if (c.adma_fifo.empty()) {
      ++c.adma_underruns;
    } else {
      b_l = mul15(c.adma_fifo.front().first, c.bvol[0]);
      b_r = mul15(c.adma_fifo.front().second, c.bvol[1]);
      c.adma_fifo.pop_front();
    }
  }
  const std::uint16_t m = c.mmix;
  const std::int32_t dry_l = clamp16(((m & 0x800) ? dry[0] : 0) + ((m & 0x8) ? a_l : 0) + ((m & 0x80) ? b_l : 0));
  const std::int32_t dry_r = clamp16(((m & 0x400) ? dry[1] : 0) + ((m & 0x4) ? a_r : 0) + ((m & 0x40) ? b_r : 0));
  const std::int32_t wet_l = clamp16(((m & 0x200) ? wet[0] : 0) + ((m & 0x2) ? a_l : 0) + ((m & 0x20) ? b_l : 0));
  const std::int32_t wet_r = clamp16(((m & 0x100) ? wet[1] : 0) + ((m & 0x1) ? a_r : 0) + ((m & 0x10) ? b_r : 0));

  if (c.attr & kAttrEffectEnable) {
    reverb(c, wet_l, wet_r);
  } else {
    c.rev_out[0] = c.rev_out[1] = 0;
    c.rev_odd = false;
  }
  c.mvol[0].tick();
  c.mvol[1].tick();
  const std::int32_t ol = clamp16(dry_l + mul15(c.rev_out[0], c.evol[0]));
  const std::int32_t orr = clamp16(dry_r + mul15(c.rev_out[1], c.evol[1]));
  const bool audible = (c.attr & kAttrEnable) && (c.attr & kAttrMute);
  out[0] = audible ? clamp16(mul15(ol, c.mvol[0].cur)) : 0;
  out[1] = audible ? clamp16(mul15(orr, c.mvol[1].cur)) : 0;
}

void Spu2::Impl::step_frame() {
  const std::int32_t none[2] = {0, 0};
  std::int32_t o0[2], o1[2];
  step_core(0, none, o0);
  step_core(1, o0, o1);  // core 0 feeds core 1's external input A
  push_frame(static_cast<std::int16_t>(o1[0]), static_cast<std::int16_t>(o1[1]));
}

}  // namespace ps2rt
