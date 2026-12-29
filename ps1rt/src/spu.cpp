// SPDX-License-Identifier: GPL-3.0-or-later
// The SPU (psx-spx "Sound Processing Unit"): 24 ADPCM voices with Gaussian interpolation and ADSR/sweep envelopes, noise, pitch
// modulation, the 22050 Hz reverb, CD/external input mixing, sound RAM transfers and the SPU IRQ.
//
// Timing model: the SPU runs on a single 44100 Hz frame clock (one frame = 768 CPU cycles). tick() generates the frames that are due
// by the CPU cycle counter and queues the audio in a ring; render() drains the ring and only generates extra frames itself when the
// consumer is ahead of emulated time. Either way a frame is generated exactly once, so voices, ENDX and IRQs behave the same with and
// without an audio consumer.
#include <algorithm>
#include <cstring>
#include <mutex>
#include <vector>

#include "ps1rt/machine.hpp"
#include "ps1rt/spu.hpp"
#include "spu_gauss.hpp"

namespace ps1rt {

namespace {

constexpr u32 kRamSize = 0x80000;
constexpr u32 kRamMask = kRamSize - 1;
constexpr u32 kCyclesPerFrame = kCpuHz / 44100;  // 768 exactly
constexpr u32 kRingFrames = 16384;               // ~370 ms of queued audio when nobody renders

inline s32 clamp16(s32 v) { return v < -0x8000 ? -0x8000 : (v > 0x7fff ? 0x7fff : v); }
inline s32 clamp16(s64 v) { return v < -0x8000 ? -0x8000 : (v > 0x7fff ? 0x7fff : static_cast<s32>(v)); }

// SPU-ADPCM filter coefficients (/64), shared with CD-XA.
constexpr s32 kFilterPos[5] = {0, 60, 115, 98, 122};
constexpr s32 kFilterNeg[5] = {0, 0, -52, -55, -60};

// 39-tap reverb resampling FIR (only the non-zero taps; the filter is symmetric around tap 19).
constexpr s32 kFir[39] = {-0x0001, 0, 0x0002, 0, -0x000A, 0, 0x0023, 0, -0x0067, 0, 0x010A, 0, -0x0268, 0, 0x0534, 0, -0x0B90, 0, 0x2806,
                          0x4000, 0x2806, 0, -0x0B90, 0, 0x0534, 0, -0x0268, 0, 0x010A, 0, -0x0067, 0, 0x0023, 0, -0x000A, 0, 0x0002, 0, -0x0001};

// One envelope step of the ADSR generator / volume sweep ("Envelope Operation depending on Shift/Step/Mode/Direction").
// `never` is the "all rate bits set" case where the level neither steps nor saturates.
void env_step(s32& level, s32& counter, bool exponential, bool decrease, bool phase_negative, int shift, int step, bool never) {
  s32 adsr_step = 7 - step;
  if (decrease != phase_negative) adsr_step = ~adsr_step;  // +7..+4 -> -8..-5
  const int up = std::max(0, 11 - shift);
  adsr_step *= (1 << up);
  s32 counter_inc = 0x8000 >> std::max(0, shift - 11);
  if (exponential && !decrease && level > 0x6000) {
    if (shift < 10) adsr_step /= 4;
    else if (shift >= 11) counter_inc /= 4;
    else { adsr_step /= 2; counter_inc /= 2; }
  } else if (exponential && decrease) {
    adsr_step = (adsr_step * level) >> 15;
  }
  if (!never) counter_inc = std::max(counter_inc, 1);
  else counter_inc = 0;
  counter += counter_inc;
  if ((counter & 0x8000) == 0) return;
  counter = 0;
  level += adsr_step;
  if (!decrease) level = std::min(std::max(level, -0x8000), 0x7fff);
  else if (phase_negative) level = std::min(std::max(level, -0x8000), 0);
  else level = std::max(level, 0);
}

// Volume register with the direct and sweep modes (voice volumes, main volume).
struct Sweep {
  u16 reg = 0;
  s32 level = 0, counter = 0;
  void write(u16 v) {
    reg = v;
    if (!(v & 0x8000)) level = static_cast<s16>(static_cast<u16>(v << 1));  // 15-bit value, the volume is that doubled
  }
  void tick() {
    if (!(reg & 0x8000)) return;
    env_step(level, counter, reg & 0x4000, reg & 0x2000, reg & 0x1000, (reg >> 2) & 0x1f, reg & 3, (reg & 0x7f) == 0x7f);
  }
};

enum class Phase : u8 { Attack, Decay, Sustain, Release };

struct Voice {
  Sweep vol_l, vol_r;
  u16 pitch = 0, start = 0, adsr1 = 0, adsr2 = 0, repeat = 0;  // start/repeat in 8-byte units
  s32 env = 0, env_counter = 0;
  Phase phase = Phase::Release;
  bool active = false;
  u32 addr = 0;     // byte address of the block being played
  u32 counter = 0;  // bits 12.. = sample within the block, bits 4..11 = interpolation index
  s16 buf[31] = {}; // 3 samples of the previous block, then the 28 of the current block
  s32 p1 = 0, p2 = 0;  // ADPCM filter history
  u8 flags = 0;
  s32 outx = 0;
};

}  // namespace

struct Spu::Impl {
  Machine& m;
  std::mutex mu;
  std::vector<u8> ram = std::vector<u8>(kRamSize, 0);
  u16 regs[0x200] = {};  // raw backing for registers without special behaviour
  Voice v[24];
  Sweep main_l, main_r;
  u16 evoll = 0, evolr = 0;
  u32 kon = 0, kof = 0, pmon = 0, non = 0, eon = 0, endx = 0;
  u16 esa = 0, irqa = 0, tsa = 0, attr = 0, ram_ctrl = 0;
  u16 cd_vol_l = 0, cd_vol_r = 0, ext_vol_l = 0, ext_vol_r = 0;
  u32 xfer_addr = 0;
  std::vector<u16> fifo;
  bool irq_flag = false, irq_pending = false;

  // noise
  s32 noise_timer = 0;
  s32 noise_level = 0;

  // reverb
  u32 rev_cur = 0;
  s32 in_hist[2][39] = {};   // downsampling FIR input (44.1 kHz), index 0 = newest
  s32 out_hist[2][39] = {};  // upsampling FIR input (zero-stuffed 22.05 kHz)
  u32 frame_parity = 0;

  // capture buffers
  u32 cap_idx = 0;

  u64 frames_done = 0;
  std::vector<s16> ring = std::vector<s16>(kRingFrames * 2, 0);
  u32 ring_head = 0, ring_count = 0;

  std::function<bool(s16&, s16&)>* cd = nullptr;
  std::function<bool(s16&, s16&)>* ext = nullptr;

  explicit Impl(Machine& mach) : m(mach) {}

  // ---- RAM access with the IRQ address watch ----
  void touch(u32 addr) {
    if ((attr & 0x40) && ((addr & kRamMask) >> 3) == irqa && !irq_flag) {
      irq_flag = true;
      irq_pending = true;
    }
  }
  s16 ram_read16(u32 addr) {
    addr &= kRamMask & ~1u;
    touch(addr);
    return static_cast<s16>(ram[addr] | ram[addr + 1] << 8);
  }
  void ram_write16(u32 addr, s32 v) {
    addr &= kRamMask & ~1u;
    touch(addr);
    ram[addr] = static_cast<u8>(v);
    ram[addr + 1] = static_cast<u8>(v >> 8);
  }
  void flush_irq() {
    if (irq_pending) {
      irq_pending = false;
      m.raise(Irq::Spu);
    }
  }

  // ---- voices ----
  void decode_block(Voice& vc) {
    const u32 a = vc.addr & kRamMask;
    touch(a);
    touch(a + 8);
    const u8* b = &ram[a];
    int shift = b[0] & 0xf;
    const int filter = std::min<int>((b[0] >> 4) & 7, 4);
    if (shift > 12) shift = 9;
    vc.flags = b[1];
    if (vc.flags & 4) vc.repeat = static_cast<u16>(a >> 3);
    const s32 f0 = kFilterPos[filter], f1 = kFilterNeg[filter];
    for (int i = 0; i < 28; ++i) {
      const int nib = (b[2 + (i >> 1)] >> ((i & 1) * 4)) & 0xf;
      s32 s = static_cast<s16>(static_cast<u16>(nib << 12)) >> shift;
      s += (vc.p1 * f0 + vc.p2 * f1 + 32) >> 6;
      s = clamp16(s);
      vc.p2 = vc.p1;
      vc.p1 = s;
      vc.buf[3 + i] = static_cast<s16>(s);
    }
  }

  void advance_block(Voice& vc, u32 index) {
    std::memmove(vc.buf, vc.buf + 28, 3 * sizeof(s16));
    if (vc.flags & 1) {  // loop end: jump to the repeat address
      endx |= 1u << index;
      vc.addr = static_cast<u32>(vc.repeat) * 8;
      if (!(vc.flags & 2)) {  // end without repeat: mute
        vc.phase = Phase::Release;
        vc.env = 0;
      }
    } else {
      vc.addr = (vc.addr + 16) & kRamMask;
    }
    decode_block(vc);
  }

  void key_on(u32 i) {
    Voice& vc = v[i];
    vc.active = true;
    vc.addr = static_cast<u32>(vc.start) * 8 & kRamMask;
    vc.repeat = vc.start;
    vc.counter = 0;
    vc.env = 0;
    vc.env_counter = 0;
    vc.phase = Phase::Attack;
    vc.p1 = vc.p2 = 0;
    std::memset(vc.buf, 0, sizeof vc.buf);
    endx &= ~(1u << i);
    decode_block(vc);
  }

  void key_off(u32 i) {
    Voice& vc = v[i];
    if (vc.active) vc.phase = Phase::Release;
  }

  void tick_adsr(Voice& vc) {
    switch (vc.phase) {
      case Phase::Attack:
        env_step(vc.env, vc.env_counter, vc.adsr1 & 0x8000, false, false, (vc.adsr1 >> 10) & 0x1f, (vc.adsr1 >> 8) & 3,
                 ((vc.adsr1 >> 8) & 0x7f) == 0x7f);
        if (vc.env >= 0x7fff) { vc.phase = Phase::Decay; vc.env_counter = 0; }
        break;
      case Phase::Decay:
        env_step(vc.env, vc.env_counter, true, true, false, (vc.adsr1 >> 4) & 0xf, 0, false);
        if (vc.env <= static_cast<s32>(((vc.adsr1 & 0xf) + 1) * 0x800)) { vc.phase = Phase::Sustain; vc.env_counter = 0; }
        break;
      case Phase::Sustain:
        env_step(vc.env, vc.env_counter, vc.adsr2 & 0x8000, vc.adsr2 & 0x4000, false, (vc.adsr2 >> 8) & 0x1f, (vc.adsr2 >> 6) & 3,
                 ((vc.adsr2 >> 6) & 0x7f) == 0x7f);
        break;
      case Phase::Release:
        env_step(vc.env, vc.env_counter, vc.adsr2 & 0x20, true, false, vc.adsr2 & 0x1f, 0, (vc.adsr2 & 0x1f) == 0x1f);
        break;
    }
  }

  // ---- reverb ----
  u32 rev_addr(s32 off_bytes) const {
    const u32 base = static_cast<u32>(esa) * 8 & kRamMask;
    const s64 span = static_cast<s64>(kRamSize) - base;
    if (span <= 0) return base;
    s64 rel = (static_cast<s64>(rev_cur) - base + off_bytes) % span;
    if (rel < 0) rel += span;
    return (base + static_cast<u32>(rel)) & ~1u;
  }
  s32 rv(u16 reg8, s32 extra = 0) { return ram_read16(rev_addr(static_cast<s32>(reg8) * 8 + extra)); }
  void rw(u16 reg8, s32 val, s32 extra = 0) {
    if (attr & 0x80) ram_write16(rev_addr(static_cast<s32>(reg8) * 8 + extra), clamp16(val));
  }
  static s32 vol(u16 r) { return static_cast<s16>(r); }
  static s32 mulq(s32 a, s32 b) { return static_cast<s32>((static_cast<s64>(a) * b) >> 15); }

  void reverb_step(const s32 in[2], s32 out[2]) {
    const bool on = attr & 0x80;
    const s32 vIIR = vol(regs[0x1c4 >> 1]), vWALL = vol(regs[0x1ce >> 1]);
    const u16 dAPF1 = regs[0x1c0 >> 1], dAPF2 = regs[0x1c2 >> 1];
    const s32 vC[4] = {vol(regs[0x1c6 >> 1]), vol(regs[0x1c8 >> 1]), vol(regs[0x1ca >> 1]), vol(regs[0x1cc >> 1])};
    const s32 vAPF1 = vol(regs[0x1d0 >> 1]), vAPF2 = vol(regs[0x1d2 >> 1]);
    auto R = [&](u32 off) { return regs[off >> 1]; };
    // L = 0, R = 1: register pairs are (left, right) at consecutive halfwords.
    const u16 mSAME[2] = {R(0x1d4), R(0x1d6)}, dSAME[2] = {R(0x1e0), R(0x1e2)}, mDIFF[2] = {R(0x1e4), R(0x1e6)}, dDIFF[2] = {R(0x1f0), R(0x1f2)};
    const u16 mCOMB[4][2] = {{R(0x1d8), R(0x1da)}, {R(0x1dc), R(0x1de)}, {R(0x1e8), R(0x1ea)}, {R(0x1ec), R(0x1ee)}};
    const u16 mAPF1[2] = {R(0x1f4), R(0x1f6)}, mAPF2[2] = {R(0x1f8), R(0x1fa)};

    auto iir = [&](s32 x, u16 d, u16 m) {
      const s32 prev = rv(m, -2);
      s32 res = clamp16(static_cast<s64>(mulq(x + mulq(rv(d), vWALL) - prev, vIIR)) + prev);
      if (vIIR == -0x8000) res = clamp16(-res);  // hardware quirk: the stored value is negated
      rw(m, res);
    };
    if (on) {
      iir(in[0], dSAME[0], mSAME[0]);
      iir(in[1], dSAME[1], mSAME[1]);
      iir(in[0], dDIFF[1], mDIFF[0]);
      iir(in[1], dDIFF[0], mDIFF[1]);
    }
    for (int s = 0; s < 2; ++s) {
      s64 acc = 0;
      for (int k = 0; k < 4; ++k) acc += static_cast<s64>(vC[k]) * rv(mCOMB[k][s]);
      s32 o = clamp16(acc >> 15);
      const s32 t1 = rv(mAPF1[s], -static_cast<s32>(dAPF1) * 8);
      o = clamp16(o - mulq(vAPF1, t1));
      rw(mAPF1[s], o);
      o = clamp16(static_cast<s64>(mulq(o, vAPF1)) + t1);
      const s32 t2 = rv(mAPF2[s], -static_cast<s32>(dAPF2) * 8);
      o = clamp16(o - mulq(vAPF2, t2));
      rw(mAPF2[s], o);
      o = clamp16(static_cast<s64>(mulq(o, vAPF2)) + t2);
      out[s] = o;
    }
    rev_cur += 2;
    if (rev_cur >= kRamSize) rev_cur = static_cast<u32>(esa) * 8 & kRamMask;
    else if (rev_cur < (static_cast<u32>(esa) * 8 & kRamMask)) rev_cur = static_cast<u32>(esa) * 8 & kRamMask;
  }

  // ---- one 44.1 kHz frame ----
  void frame(s32& out_l, s32& out_r) {
    // noise generator
    {
      const int nshift = (attr >> 10) & 0xf, nstep = ((attr >> 8) & 3) + 4;
      noise_timer -= nstep;
      const s32 parity = (((noise_level >> 15) ^ (noise_level >> 12) ^ (noise_level >> 11) ^ (noise_level >> 10)) & 1) ^ 1;
      if (noise_timer < 0) {
        noise_level = static_cast<s16>(static_cast<u16>(noise_level * 2 + parity));
        noise_timer += 0x20000 >> nshift;
        if (noise_timer < 0) noise_timer += 0x20000 >> nshift;
      }
    }
    s32 sum_l = 0, sum_r = 0, rev_l = 0, rev_r = 0;
    s32 prev_out = 0, cap_v1 = 0, cap_v3 = 0;
    for (u32 i = 0; i < 24; ++i) {
      Voice& vc = v[i];
      if (!vc.active) {
        prev_out = 0;
        vc.outx = 0;
        vc.vol_l.tick();
        vc.vol_r.tick();
        continue;
      }
      s32 step = vc.pitch;
      if ((pmon >> i & 1) && i > 0) {
        const s32 factor = prev_out + 0x8000;
        step = static_cast<s16>(static_cast<u16>(step));
        step = (step * factor) >> 15;
        step &= 0xffff;
      }
      if (step > 0x3fff) step = 0x4000;
      s32 sample;
      if (non >> i & 1) {
        sample = noise_level;
      } else {
        const u32 idx = vc.counter >> 12, gi = (vc.counter >> 4) & 0xff;
        sample = ((kSpuGauss[0xff - gi] * vc.buf[idx]) >> 15) + ((kSpuGauss[0x1ff - gi] * vc.buf[idx + 1]) >> 15) +
                 ((kSpuGauss[0x100 + gi] * vc.buf[idx + 2]) >> 15) + ((kSpuGauss[gi] * vc.buf[idx + 3]) >> 15);
        sample = clamp16(sample);
      }
      sample = (sample * vc.env) >> 15;
      vc.outx = sample;
      prev_out = sample;
      const s32 l = (sample * vc.vol_l.level) >> 15, r = (sample * vc.vol_r.level) >> 15;
      sum_l += l;
      sum_r += r;
      if (eon >> i & 1) { rev_l += l; rev_r += r; }
      if (i == 1) cap_v1 = sample;
      if (i == 3) cap_v3 = sample;
      vc.vol_l.tick();
      vc.vol_r.tick();
      tick_adsr(vc);
      vc.counter += static_cast<u32>(step);
      while ((vc.counter >> 12) >= 28) {
        vc.counter -= 28u << 12;
        advance_block(vc, i);
      }
    }
    // SPU mute / enable only silence the SPU's own mix, CD audio passes ("Don't care for CD Audio")
    const bool spu_on = (attr & 0xc000) == 0xc000;
    if (!spu_on) { sum_l = sum_r = rev_l = rev_r = 0; }

    // CD audio and external input
    s16 cl = 0, cr = 0;
    s32 cd_l = 0, cd_r = 0;
    if (cd && *cd && (*cd)(cl, cr)) {
      if (attr & 1) {
        cd_l = (cl * vol(cd_vol_l)) >> 15;
        cd_r = (cr * vol(cd_vol_r)) >> 15;
      }
    } else {
      cl = cr = 0;
    }
    s16 el = 0, er = 0;
    if (ext && *ext && (*ext)(el, er) && (attr & 2)) {
      const s32 ext_l = (el * vol(ext_vol_l)) >> 15, ext_r = (er * vol(ext_vol_r)) >> 15;
      sum_l += ext_l;
      sum_r += ext_r;
      if (attr & 8) { rev_l += ext_l; rev_r += ext_r; }
    }
    if (attr & 4) { rev_l += cd_l; rev_r += cd_r; }
    sum_l += cd_l;
    sum_r += cd_r;

    // capture buffers (CD left/right before volume, voices 1 and 3)
    {
      const u32 o = cap_idx * 2;
      const u32 saved_attr = attr;
      if (!(ram_ctrl & 0xc)) attr &= ~0x40;  // capture IRQs only occur with RAM_CTRL.bit2-3 set
      ram_write16(0x000 + o, cl);
      ram_write16(0x400 + o, cr);
      ram_write16(0x800 + o, cap_v1);
      ram_write16(0xc00 + o, cap_v3);
      attr = saved_attr;
      cap_idx = (cap_idx + 1) & 0x1ff;
    }

    // reverb at 22.05 kHz: FIR-downsample the input, run on even frames, zero-stuff and FIR-upsample the output
    for (int s = 0; s < 2; ++s) {
      std::memmove(in_hist[s] + 1, in_hist[s], 38 * sizeof(s32));
      std::memmove(out_hist[s] + 1, out_hist[s], 38 * sizeof(s32));
    }
    in_hist[0][0] = clamp16(rev_l);
    in_hist[1][0] = clamp16(rev_r);
    if ((frame_parity++ & 1) == 0) {
      s32 in[2], out[2];
      for (int s = 0; s < 2; ++s) {
        s64 acc = 0;
        for (int k = 0; k < 39; ++k) if (kFir[k]) acc += static_cast<s64>(kFir[k]) * in_hist[s][k];
        in[s] = clamp16(acc >> 15);
      }
      in[0] = mulq(in[0], vol(regs[0x1fc >> 1]));
      in[1] = mulq(in[1], vol(regs[0x1fe >> 1]));
      reverb_step(in, out);
      out_hist[0][0] = out[0];
      out_hist[1][0] = out[1];
    } else {
      out_hist[0][0] = out_hist[1][0] = 0;
    }
    s32 rev_out[2];
    for (int s = 0; s < 2; ++s) {
      s64 acc = 0;
      for (int k = 0; k < 39; ++k) if (kFir[k]) acc += static_cast<s64>(kFir[k]) * out_hist[s][k];
      rev_out[s] = clamp16(acc >> 14);
    }
    sum_l += mulq(rev_out[0], static_cast<s16>(evoll));
    sum_r += mulq(rev_out[1], static_cast<s16>(evolr));

    main_l.tick();
    main_r.tick();
    out_l = clamp16(mulq(clamp16(sum_l), main_l.level));
    out_r = clamp16(mulq(clamp16(sum_r), main_r.level));
  }

  void generate(s16* out, u32 frames) {
    for (u32 i = 0; i < frames; ++i) {
      s32 l, r;
      frame(l, r);
      out[i * 2] = static_cast<s16>(l);
      out[i * 2 + 1] = static_cast<s16>(r);
    }
    frames_done += frames;
  }

  // ---- transfers ----
  unsigned mode() const { return (attr >> 4) & 3; }
  void xfer_write16(u16 w) {
    ram_write16(xfer_addr, static_cast<s16>(w));
    xfer_addr = (xfer_addr + 2) & kRamMask;
  }
  void flush_fifo() {
    for (u16 w : fifo) xfer_write16(w);
    fifo.clear();
  }

  // ---- registers ----
  u16 read16(u32 off) {
    off &= ~1u;
    if (off < 0x180) {
      const Voice& vc = v[off >> 4];
      switch ((off & 0xf) >> 1) {
        case 0: return vc.vol_l.reg;
        case 1: return vc.vol_r.reg;
        case 2: return vc.pitch;
        case 3: return vc.start;
        case 4: return vc.adsr1;
        case 5: return vc.adsr2;
        case 6: return static_cast<u16>(vc.env);
        default: return vc.repeat;
      }
    }
    if (off >= 0x200 && off < 0x260) {
      const Voice& vc = v[(off - 0x200) >> 2];
      return static_cast<u16>(((off - 0x200) & 2) ? vc.vol_r.level : vc.vol_l.level);
    }
    switch (off) {
      case 0x180: return main_l.reg;
      case 0x182: return main_r.reg;
      case 0x184: return evoll;
      case 0x186: return evolr;
      case 0x188: return static_cast<u16>(kon);
      case 0x18a: return static_cast<u16>(kon >> 16 & 0xff);
      case 0x18c: return static_cast<u16>(kof);
      case 0x18e: return static_cast<u16>(kof >> 16 & 0xff);
      case 0x190: return static_cast<u16>(pmon);
      case 0x192: return static_cast<u16>(pmon >> 16 & 0xff);
      case 0x194: return static_cast<u16>(non);
      case 0x196: return static_cast<u16>(non >> 16 & 0xff);
      case 0x198: return static_cast<u16>(eon);
      case 0x19a: return static_cast<u16>(eon >> 16 & 0xff);
      case 0x19c: return static_cast<u16>(endx);
      case 0x19e: return static_cast<u16>(endx >> 16 & 0xff);
      case 0x1a2: return esa;
      case 0x1a4: return irqa;
      case 0x1a6: return tsa;
      case 0x1aa: return attr;
      case 0x1ac: return ram_ctrl;
      case 0x1ae: {
        u16 s = attr & 0x3f;
        if (irq_flag) s |= 0x40;
        if (attr & 0x20) s |= 0x80;
        if (mode() == 2) s |= 0x100;
        if (mode() == 3) s |= 0x200;
        if (cap_idx >= 0x100) s |= 0x800;
        return s;
      }
      case 0x1b0: return cd_vol_l;
      case 0x1b2: return cd_vol_r;
      case 0x1b4: return ext_vol_l;
      case 0x1b6: return ext_vol_r;
      case 0x1b8: return static_cast<u16>(main_l.level);
      case 0x1ba: return static_cast<u16>(main_r.level);
      default: return regs[off >> 1];
    }
  }

  void write16(u32 off, u16 val) {
    off &= ~1u;
    if (off < 0x180) {
      Voice& vc = v[off >> 4];
      switch ((off & 0xf) >> 1) {
        case 0: vc.vol_l.write(val); break;
        case 1: vc.vol_r.write(val); break;
        case 2: vc.pitch = val; break;
        case 3: vc.start = val; break;
        case 4: vc.adsr1 = val; break;
        case 5: vc.adsr2 = val; break;
        case 6: vc.env = static_cast<s16>(val); break;
        default: vc.repeat = val; break;
      }
      return;
    }
    if (off >= 0x200 && off < 0x260) {  // current volumes: internal, writes only land in the raw backing
      regs[off >> 1] = val;
      return;
    }
    const u32 hi = val & 0xff;
    switch (off) {
      case 0x180: main_l.write(val); break;
      case 0x182: main_r.write(val); break;
      case 0x184: evoll = val; break;
      case 0x186: evolr = val; break;
      case 0x188: kon = (kon & ~0xffffu) | val; for (u32 i = 0; i < 16; ++i) if (val >> i & 1) key_on(i); break;
      case 0x18a: kon = (kon & 0xffff) | hi << 16; for (u32 i = 0; i < 8; ++i) if (hi >> i & 1) key_on(16 + i); break;
      case 0x18c: kof = (kof & ~0xffffu) | val; for (u32 i = 0; i < 16; ++i) if (val >> i & 1) key_off(i); break;
      case 0x18e: kof = (kof & 0xffff) | hi << 16; for (u32 i = 0; i < 8; ++i) if (hi >> i & 1) key_off(16 + i); break;
      case 0x190: pmon = (pmon & ~0xffffu) | (val & 0xfffe); break;  // voice 0 cannot be modulated
      case 0x192: pmon = (pmon & 0xffff) | hi << 16; break;
      case 0x194: non = (non & ~0xffffu) | val; break;
      case 0x196: non = (non & 0xffff) | hi << 16; break;
      case 0x198: eon = (eon & ~0xffffu) | val; break;
      case 0x19a: eon = (eon & 0xffff) | hi << 16; break;
      case 0x19c: case 0x19e: break;  // ENDX is read-only
      case 0x1a2:
        esa = val;
        rev_cur = static_cast<u32>(val) * 8 & kRamMask;
        break;
      case 0x1a4: irqa = val; break;
      case 0x1a6:
        tsa = val;
        xfer_addr = static_cast<u32>(val) * 8 & kRamMask;
        break;
      case 0x1a8:
        if (fifo.size() < 32) fifo.push_back(val);
        if (mode() == 1) flush_fifo();
        break;
      case 0x1aa:
        attr = val;
        if (!(val & 0x40)) irq_flag = false;
        if (mode() == 1) flush_fifo();
        break;
      case 0x1ac: ram_ctrl = val; break;
      case 0x1ae: break;  // STATX is read-only
      case 0x1b0: cd_vol_l = val; break;
      case 0x1b2: cd_vol_r = val; break;
      case 0x1b4: ext_vol_l = val; break;
      case 0x1b6: ext_vol_r = val; break;
      case 0x1b8: case 0x1ba: break;
      default: regs[off >> 1] = val; break;
    }
  }
};

void Spu::sync(Ar& ar) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lk(s.mu);
  ar.tag(0x53505531);
  ar(s.ram)(s.regs)(s.v)(s.main_l)(s.main_r)(s.evoll)(s.evolr)(s.kon)(s.kof)(s.pmon)(s.non)(s.eon)(s.endx)(s.esa)(s.irqa)(s.tsa)(s.attr)(s.ram_ctrl);
  ar(s.cd_vol_l)(s.cd_vol_r)(s.ext_vol_l)(s.ext_vol_r)(s.xfer_addr)(s.fifo)(s.irq_flag)(s.irq_pending)(s.noise_timer)(s.noise_level)(s.rev_cur)(s.in_hist)(s.out_hist);
  ar(s.frame_parity)(s.cap_idx)(s.frames_done)(s.ring)(s.ring_head)(s.ring_count);
}

Spu::Spu(Machine& machine) : impl_(new Impl(machine)) { impl_->cd = &cd_audio;
  impl_->ext = &ext_audio;
}
Spu::~Spu() { delete impl_; }

u32 Spu::read(u32 offset, unsigned size) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lk(s.mu);
  if (size == 4) return s.read16(offset) | static_cast<u32>(s.read16(offset + 2)) << 16;
  const u16 h = s.read16(offset);
  return size == 1 ? ((offset & 1) ? h >> 8 : h & 0xff) : h;
}

void Spu::write(u32 offset, unsigned size, u32 value) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lk(s.mu);
  {
    if (size == 4) {  // a 32-bit write is two halfword writes
      s.write16(offset, static_cast<u16>(value));
      s.write16(offset + 2, static_cast<u16>(value >> 16));
    } else if (size == 2) {
      s.write16(offset, static_cast<u16>(value));
    } else if (!(offset & 1)) {  // 8-bit writes: odd addresses are ignored, even ones act as a full 16-bit write
      s.write16(offset, static_cast<u16>(value));
    }
  }
  s.flush_irq();
}

void Spu::tick(u64 now) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lk(s.mu);
  const u64 target = now / kCyclesPerFrame;
  while (s.frames_done < target) {
    s16 f[2];
    s.generate(f, 1);
    if (s.ring_count == kRingFrames) {  // nobody listens: drop the oldest frame
      s.ring_head = (s.ring_head + 1) % kRingFrames;
      --s.ring_count;
    }
    const u32 tail = (s.ring_head + s.ring_count) % kRingFrames;
    s.ring[tail * 2] = f[0];
    s.ring[tail * 2 + 1] = f[1];
    ++s.ring_count;
  }
  s.flush_irq();
}

void Spu::render(s16* out, u32 frames, u32 speed) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lk(s.mu);
  if (speed > 1) {
    for (u32 i = 0; i < frames; ++i) {
      s32 l = 0, r = 0;
      u32 n = 0;
      for (; n < speed && s.ring_count; ++n) {
        l += s.ring[s.ring_head * 2];
        r += s.ring[s.ring_head * 2 + 1];
        s.ring_head = (s.ring_head + 1) % kRingFrames;
        --s.ring_count;
      }
      out[i * 2] = n ? static_cast<s16>(l / static_cast<s32>(n)) : 0;
      out[i * 2 + 1] = n ? static_cast<s16>(r / static_cast<s32>(n)) : 0;
    }
    return;
  }
  u32 i = 0;
  while (i < frames && s.ring_count) {
    out[i * 2] = s.ring[s.ring_head * 2];
    out[i * 2 + 1] = s.ring[s.ring_head * 2 + 1];
    s.ring_head = (s.ring_head + 1) % kRingFrames;
    --s.ring_count;
    ++i;
  }
  if (i < frames) s.generate(out + i * 2, frames - i);  // consumer is ahead of emulated time
}

u32 Spu::queued() {
  std::lock_guard<std::mutex> lk(impl_->mu);
  return impl_->ring_count;
}

void Spu::trim_queue(u32 frames) {
  std::lock_guard<std::mutex> lk(impl_->mu);
  if (impl_->ring_count > frames) impl_->ring_count = frames;
}

void Spu::dma_write(const u32* words, u32 count) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lk(s.mu);
  {
    if (s.mode() == 2) {
      for (u32 i = 0; i < count; ++i) {
        s.xfer_write16(static_cast<u16>(words[i]));
        s.xfer_write16(static_cast<u16>(words[i] >> 16));
      }
    }
  }
  s.flush_irq();
}

void Spu::dma_read(u32* out, u32 count) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lk(s.mu);
  for (u32 i = 0; i < count; ++i) {
    u32 w = 0;
    if (s.mode() == 3) {
      for (int h = 0; h < 2; ++h) {
        w |= static_cast<u32>(static_cast<u16>(s.ram_read16(s.xfer_addr))) << (h * 16);
        s.xfer_addr = (s.xfer_addr + 2) & kRamMask;
      }
    }
    out[i] = w;
  }
  s.flush_irq();
}

}  // namespace ps1rt
