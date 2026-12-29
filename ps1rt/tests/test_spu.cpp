// SPDX-License-Identifier: GPL-3.0-or-later
// Tests of the PS1 SPU: ADPCM decoding, voice stepping (pitch, loops, ENDX), ADSR phases, volumes and sweep, noise, DMA/manual transfers,
// the IRQ address, the reverb and thread-safety. Expected values are computed by hand from the documented formulas; the sample data is
// synthetic.
#include <atomic>
#include <cstdio>
#include <cstring>
#include <chrono>
#include <thread>
#include <vector>

#include "ps1rt/machine.hpp"

using namespace ps1rt;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)
#define CHECK_EQ(a, b)                                                                                                  \
  do {                                                                                                                  \
    const long long va_ = static_cast<long long>(a), vb_ = static_cast<long long>(b);                                  \
    if (va_ != vb_) {                                                                                                   \
      std::fprintf(stderr, "%s:%d: CHECK_EQ failed: %s = %lld, expected %s = %lld\n", __FILE__, __LINE__, #a, va_, #b, vb_); \
      ++g_failures;                                                                                                     \
    }                                                                                                                   \
  } while (0)

namespace {

// Register offsets inside the SPU window.
constexpr u32 VOLL = 0x00, VOLR = 0x02, PITCH = 0x04, SSA = 0x06, ADSR1 = 0x08, ADSR2 = 0x0a, ENVX = 0x0c, LSAX = 0x0e;
constexpr u32 MVOLL = 0x180, MVOLR = 0x182, EVOLL = 0x184, EVOLR = 0x186, KON0 = 0x188, KOF0 = 0x18c, PMON0 = 0x190, NON0 = 0x194, EON0 = 0x198,
              ENDX0 = 0x19c, ESA = 0x1a2, IRQA = 0x1a4, TSA = 0x1a6, FIFO = 0x1a8, ATTR = 0x1aa, RAMCTRL = 0x1ac, STATX = 0x1ae,
              AVOLL = 0x1b0, AVOLR = 0x1b2, BVOLL = 0x1b4, BVOLR = 0x1b6;
constexpr u32 VOLXBASE = 0x200;

constexpr u16 kOn = 0xc000;  // SPU enabled and unmuted

s32 mq(s32 a, s32 b) { return static_cast<s32>((static_cast<s64>(a) * b) >> 15); }

struct Rig {
  Machine m;
  Spu& s = m.spu;
  u64 cycles = 0;
  Rig() {
    w(ATTR, kOn);
    w(MVOLL, 0x3fff);  // direct volume 0x3fff -> level 0x7ffe
    w(MVOLR, 0x3fff);
  }
  void w(u32 off, u32 v) { s.write(off, 2, v); }
  u32 r(u32 off) { return s.read(off, 2); }
  void vw(unsigned v, u32 reg, u32 val) { w(v * 0x10 + reg, val); }
  u32 vr(unsigned v, u32 reg) { return r(v * 0x10 + reg); }

  void upload(u32 addr, const std::vector<u8>& bytes) {
    std::vector<u32> words((bytes.size() + 3) / 4, 0);
    std::memcpy(words.data(), bytes.data(), bytes.size());
    w(ATTR, kOn);
    w(TSA, addr / 8);
    w(ATTR, kOn | 0x20);
    s.dma_write(words.data(), static_cast<u32>(words.size()));
    w(ATTR, kOn);
  }
  std::vector<u8> download(u32 addr, u32 len) {
    std::vector<u32> words(len / 4);
    w(ATTR, kOn);
    w(TSA, addr / 8);
    w(ATTR, kOn | 0x30);
    s.dma_read(words.data(), static_cast<u32>(words.size()));
    w(ATTR, kOn);
    std::vector<u8> out(len);
    std::memcpy(out.data(), words.data(), len);
    return out;
  }
  std::vector<s16> render(u32 frames) {
    std::vector<s16> o(frames * 2);
    s.render(o.data(), frames);
    return o;
  }
};

// A 16-byte ADPCM block from 28 signed 4-bit samples.
std::vector<u8> block(u8 header, u8 flags, const int (&nib)[28]) {
  std::vector<u8> b(16, 0);
  b[0] = header;
  b[1] = flags;
  for (int i = 0; i < 28; ++i) b[2 + i / 2] |= static_cast<u8>((nib[i] & 0xf) << ((i & 1) * 4));
  return b;
}
std::vector<u8> cat(std::initializer_list<std::vector<u8>> parts) {
  std::vector<u8> o;
  for (const auto& p : parts) o.insert(o.end(), p.begin(), p.end());
  return o;
}

// Starts voice `v` at `addr`, plays at `pitch`, with the envelope pinned at 0x4000 (the attack never steps, rate bits all ones, and the
// level never reaches 0x7fff, so the envelope stays put) and both voice volumes at level 0x7ffe.
void start_pinned(Rig& t, unsigned v, u32 addr, u32 pitch) {
  t.vw(v, VOLL, 0x3fff);
  t.vw(v, VOLR, 0x3fff);
  t.vw(v, PITCH, pitch);
  t.vw(v, SSA, addr / 8);
  t.vw(v, ADSR1, 0x7f00);
  t.vw(v, ADSR2, 0);
  t.w(KON0 + (v >= 16 ? 2 : 0), 1u << (v & 15));
  t.vw(v, ENVX, 0x4000);
}

// The final left/right sample of a single pinned voice whose interpolated sample is `smp`.
s32 final_of(s32 smp) {
  const s32 env = (smp * 0x4000) >> 15;
  const s32 l = mq(env, 0x7ffe);
  return mq(l, 0x7ffe);
}

// Interpolated output of the doc's formula at a sample-aligned position (index 0): gauss[0xFF]=0x12C7, gauss[0x1FF]=0x59B3,
// gauss[0x100]=0x1307 and gauss[0]=-1, applied to (oldest, older, old, new) = (d[f-3], d[f-2], d[f-1], d[f]).
template <class D>
s32 interp(D d, int f) {
  return ((0x12c7 * d(f - 3)) >> 15) + ((0x59b3 * d(f - 2)) >> 15) + ((0x1307 * d(f - 1)) >> 15) + ((-1 * d(f)) >> 15);
}

void test_adpcm_decode() {
  // Filter 0, shift 0: sample = nibble << 12. Nibbles 1, 2, -1, 7, -8, then zeros.
  {
    Rig t;
    const int n[28] = {1, 2, -1, 7, -8};
    t.upload(0x1000, block(0x00, 0x07, n));
    start_pinned(t, 0, 0x1000, 0x1000);
    const s32 d_[5] = {4096, 8192, -4096, 28672, -32768};
    auto d = [&](int k) { return k < 0 ? 0 : (k < 5 ? d_[k] : 0); };
    auto out = t.render(8);
    for (int f = 0; f < 8; ++f) {
      CHECK_EQ(out[f * 2], final_of(interp(d, f)));
      CHECK_EQ(out[f * 2 + 1], final_of(interp(d, f)));
    }
  }
  // Filter 1 (+60/64), shift 0: s0 = 4096; s1 = (4096*60+32)>>6 = 3840; s2 = (3840*60+32)>>6 = 3600; s3 = 3375; s4 = 3164; s5 = 2966.
  {
    Rig t;
    const int n[28] = {1};
    t.upload(0x1000, block(0x10, 0x07, n));
    start_pinned(t, 0, 0x1000, 0x1000);
    const s32 d_[6] = {4096, 3840, 3600, 3375, 3164, 2966};
    auto d = [&](int k) { return k < 0 ? 0 : d_[k]; };
    auto out = t.render(6);
    for (int f = 0; f < 6; ++f) CHECK_EQ(out[f * 2], final_of(interp(d, f)));
  }
  // Filter 2 (+115/-52): s0 = 4096; s1 = (4096*115+32)>>6 = 7360; s2 = (7360*115 - 4096*52 + 32)>>6 = 9897.
  {
    Rig t;
    const int n[28] = {1};
    t.upload(0x1000, block(0x20, 0x07, n));
    start_pinned(t, 0, 0x1000, 0x1000);
    const s32 d_[3] = {4096, 7360, 9897};
    auto d = [&](int k) { return k < 0 ? 0 : d_[k]; };
    auto out = t.render(3);
    for (int f = 0; f < 3; ++f) CHECK_EQ(out[f * 2], final_of(interp(d, f)));
  }
  // Shift 12: nibble 7 -> 0x7000 >> 12 = 7; nibble -1 -> -1. Shifts above 12 behave like 9: 0x7000 >> 9 = 56.
  {
    Rig t;
    const int n[28] = {7, -1};
    t.upload(0x1000, block(0x0c, 0x07, n));
    start_pinned(t, 0, 0x1000, 0x1000);
    const s32 d_[2] = {7, -1};
    auto d = [&](int k) { return k < 0 ? 0 : (k < 2 ? d_[k] : 0); };
    auto out = t.render(4);
    for (int f = 0; f < 4; ++f) CHECK_EQ(out[f * 2], final_of(interp(d, f)));
  }
  {
    Rig t;
    const int n[28] = {7};
    t.upload(0x1000, block(0x0f, 0x07, n));
    start_pinned(t, 0, 0x1000, 0x1000);
    const s32 d_[1] = {56};
    auto d = [&](int k) { return k < 0 ? 0 : (k < 1 ? d_[k] : 0); };
    auto out = t.render(4);
    for (int f = 0; f < 4; ++f) CHECK_EQ(out[f * 2], final_of(interp(d, f)));
  }
}

void test_adsr() {
  Rig t;
  const int n[28] = {};
  t.upload(0x1000, block(0, 0x07, n));
  t.vw(0, PITCH, 0x1000);
  t.vw(0, SSA, 0x1000 / 8);
  // Attack: linear, shift 0, step 0: +7<<11 = 0x3800 per frame. Decay: shift 0 exponential, sustain level 7 -> (7+1)*0x800 = 0x4000.
  t.vw(0, ADSR1, 0x0007);
  // Sustain: linear increase, shift 0, step 0 (+0x3800). Release: linear, shift 0 (-0x4000).
  t.w(KON0, 1);
  CHECK_EQ(t.vr(0, ENVX), 0);
  t.render(1);
  CHECK_EQ(t.vr(0, ENVX), 0x3800);
  t.render(1);
  CHECK_EQ(t.vr(0, ENVX), 0x7000);
  t.render(1);
  CHECK_EQ(t.vr(0, ENVX), 0x7fff);
  // Decay, exponential: step = (-0x4000 * 0x7fff) >> 15 = -0x4000 -> 0x3fff <= 0x4000: sustain phase.
  t.render(1);
  CHECK_EQ(t.vr(0, ENVX), 0x3fff);
  // Sustain with the increase direction, linear, shift 0, step 0.
  t.vw(0, ADSR2, 0x0000);  // direction bit 14 clear = increase
  t.render(1);
  CHECK_EQ(t.vr(0, ENVX), 0x3fff + 0x3800);
  // Key off: linear release, shift 0: -0x4000 per frame, clamped at 0.
  t.w(KOF0, 1);
  t.render(1);
  CHECK_EQ(t.vr(0, ENVX), 0x77ff - 0x4000);
  t.render(1);
  CHECK_EQ(t.vr(0, ENVX), 0);
  t.render(3);
  CHECK_EQ(t.vr(0, ENVX), 0);

  // Slow attack: shift 12 -> a step every second frame; step 0 -> +7 (no shift left).
  {
    Rig u;
    u.upload(0x1000, block(0, 0x07, n));
    u.vw(0, PITCH, 0x1000);
    u.vw(0, SSA, 0x200);
    u.vw(0, ADSR1, 12 << 10);
    u.w(KON0, 1);
    u.render(1);
    CHECK_EQ(u.vr(0, ENVX), 0);
    u.render(1);
    CHECK_EQ(u.vr(0, ENVX), 7);
    u.render(2);
    CHECK_EQ(u.vr(0, ENVX), 14);
  }
  // Exponential attack: +0x3800, +0x3800 (-> 0x7000 > 0x6000), then the step is divided by 4 (shift < 10): +0xE00.
  {
    Rig u;
    u.upload(0x1000, block(0, 0x07, n));
    u.vw(0, PITCH, 0x1000);
    u.vw(0, SSA, 0x200);
    u.vw(0, ADSR1, 0x8000);
    u.w(KON0, 1);
    u.render(3);
    CHECK_EQ(u.vr(0, ENVX), 0x7e00);
  }
  // Exponential release from 0x4000: step = (-0x4000 * 0x4000) >> 15 = -0x2000.
  {
    Rig u;
    u.upload(0x1000, block(0, 0x07, n));
    u.vw(0, PITCH, 0x1000);
    u.vw(0, SSA, 0x200);
    u.vw(0, ADSR1, 0x7f00);
    u.vw(0, ADSR2, 0x0020);
    u.w(KON0, 1);
    u.vw(0, ENVX, 0x4000);
    u.w(KOF0, 1);
    u.render(1);
    CHECK_EQ(u.vr(0, ENVX), 0x2000);
  }
  // Key on again restarts from zero and clears ENDX; ENVX is writable.
  {
    Rig u;
    u.vw(0, ENVX, 0x1234);
    CHECK_EQ(u.vr(0, ENVX), 0x1234);
  }
}

void test_stepping_and_endx() {
  const int zeros[28] = {};
  // One block with end+mute (flags 1): ENDX at the end of block (28 samples at pitch 0x1000), envelope forced to zero.
  struct Case { u32 pitch; int frames; };
  const Case cases[] = {{0x1000, 28}, {0x2000, 14}, {0x0800, 56}, {0x4000, 7}, {0x8000, 7}};  // >0x3fff is clipped to 0x4000
  for (const Case& c : cases) {
    Rig t;
    t.upload(0x1000, block(0, 0x01, zeros));
    t.vw(0, PITCH, c.pitch);
    t.vw(0, SSA, 0x200);
    t.vw(0, ADSR1, 0x7f00);
    t.w(KON0, 1);
    t.vw(0, ENVX, 0x4000);
    t.render(c.frames - 1);
    CHECK_EQ(t.r(ENDX0) & 1, 0);
    CHECK_EQ(t.vr(0, ENVX), 0x4000);
    t.render(1);
    CHECK_EQ(t.r(ENDX0) & 1, 1);
    CHECK_EQ(t.vr(0, ENVX), 0);  // end without repeat: release with level 0
    // Key on clears the bit again.
    t.w(KON0, 1);
    CHECK_EQ(t.r(ENDX0) & 1, 0);
  }
  // Voices 16..23 are in the second halfword.
  {
    Rig t;
    t.upload(0x1000, block(0, 0x03, zeros));
    t.vw(17, PITCH, 0x4000);
    t.vw(17, SSA, 0x200);
    t.w(KON0 + 2, 2);
    t.render(7);
    CHECK_EQ(t.r(ENDX0 + 2), 2);
    CHECK_EQ(t.r(ENDX0), 0);
  }
  // Pitch 0 never advances.
  {
    Rig t;
    t.upload(0x1000, block(0, 0x03, zeros));
    t.vw(0, PITCH, 0);
    t.vw(0, SSA, 0x200);
    t.w(KON0, 1);
    t.render(500);
    CHECK_EQ(t.r(ENDX0), 0);
  }
}

void test_loop_flags() {
  Rig t;
  int loud[28], quiet[28] = {};
  for (int& x : loud) x = 4;  // 0x4000 each
  // X (plain, loud) -> A (loop start, silent) -> B (loop end + repeat, silent): playback must settle into A,B forever.
  t.upload(0x1000, cat({block(0x00, 0x00, loud), block(0x00, 0x04, quiet), block(0x00, 0x03, quiet)}));
  start_pinned(t, 0, 0x1000, 0x1000);
  CHECK_EQ(t.vr(0, LSAX), 0x200);  // key on copies the start address to the repeat address
  auto out = t.render(28 * 3);
  CHECK_EQ(t.vr(0, LSAX), 0x202);  // block A had the loop start flag
  CHECK_EQ(t.r(ENDX0) & 1, 1);     // block B ended
  bool loud_seen = false;
  for (int f = 4; f < 28; ++f) loud_seen |= out[f * 2] != 0;
  CHECK(loud_seen);
  out = t.render(28 * 4);
  for (int f = 0; f < 28 * 4; ++f) CHECK_EQ(out[f * 2], 0);  // never returns to the loud block X
  CHECK_EQ(t.vr(0, LSAX), 0x202);
  CHECK_EQ(t.vr(0, ENVX), 0x4000);  // repeat flag set: not muted
}

void test_volumes() {
  // Direct volume: positive, negative (phase inverted) and the CD / main volume path.
  Rig t;
  int loud[28];
  for (int& x : loud) x = 4;
  t.upload(0x1000, block(0x00, 0x07, loud));
  start_pinned(t, 0, 0x1000, 0x1000);
  t.vw(0, VOLR, 0x4000 + 0x3fff);  // 0x7fff -> level (0x7fff << 1) as s16 = -2 (nearly -0)
  t.vw(0, VOLL, 0x2000);           // -> level 0x4000 (half)
  auto o = t.render(40);
  // steady state: all-0x4000 input: interpolated = 0x4000 * (4807+22963+4871-1 >> 15 each); simply compare the ratio of L to R.
  const s32 smp = (((0x12c7 * 0x4000) >> 15) + ((0x59b3 * 0x4000) >> 15) + ((0x1307 * 0x4000) >> 15) + ((-1 * 0x4000) >> 15));
  const s32 env = (smp * 0x4000) >> 15;
  CHECK_EQ(o[39 * 2], mq(mq(env, 0x4000), 0x7ffe));
  CHECK_EQ(o[39 * 2 + 1], mq(mq(env, -2), 0x7ffe));
  // Negative volume inverts the phase.
  t.vw(0, VOLL, 0x4000);  // level = -0x8000
  o = t.render(40);
  CHECK_EQ(o[39 * 2], mq(mq(env, -0x8000), 0x7ffe));
  CHECK(o[39 * 2] < 0);

  // Main volume: zero silences everything; half scales.
  t.w(MVOLL, 0);
  t.vw(0, VOLL, 0x3fff);
  o = t.render(40);
  CHECK_EQ(o[39 * 2], 0);

  // Sweep: linear increase, shift 0, step 0 (+0x3800 per frame) from level 0 up to 0x7fff.
  Rig u;
  u.vw(1, VOLL, 0);
  u.vw(1, VOLL, 0x8000);
  CHECK_EQ(u.r(VOLXBASE + 4), 0);
  u.render(1);
  CHECK_EQ(u.r(VOLXBASE + 4), 0x3800);
  u.render(1);
  CHECK_EQ(u.r(VOLXBASE + 4), 0x7000);
  u.render(1);
  CHECK_EQ(u.r(VOLXBASE + 4), 0x7fff);
  // Sweep decrease (linear, shift 0, step 0: -8<<11 = -0x4000) back to zero.
  u.vw(1, VOLL, 0x8000 | 0x2000);
  u.render(1);
  CHECK_EQ(u.r(VOLXBASE + 4), 0x3fff);
  u.render(1);
  CHECK_EQ(u.r(VOLXBASE + 4), 0);
  // Main volume sweep goes through the same generator.
  u.w(MVOLR, 0);
  u.w(MVOLR, 0x8000);
  u.render(2);
  CHECK_EQ(u.r(0x1ba), 0x7000);
}

void test_noise() {
  // Noise shift 15, step 4: the LFSR advances every frame: level = level*2 + parity; parity = b15^b12^b11^b10^1.
  Rig t;
  const int zeros[28] = {};
  t.upload(0x1000, block(0x00, 0x07, zeros));
  t.w(ATTR, kOn | (15 << 10));
  start_pinned(t, 0, 0x1000, 0x1000);
  t.w(NON0, 1);
  auto o = t.render(10);
  for (int f = 0; f < 10; ++f) CHECK_EQ(o[f * 2], final_of((1 << (f + 1)) - 1));
}

void test_pitch_modulation() {
  // PMON bit 0 is not writable; bit 1 modulates voice 1 by voice 0's output.
  Rig t;
  t.w(PMON0, 0xffff);
  CHECK_EQ(t.r(PMON0), 0xfffe);
  t.w(KON0, 0);
  // Voice 0 silent (output 0): factor 0x8000 -> step = pitch * 0x8000 >> 15 = pitch (modulation by 0 keeps the rate).
  const int zeros[28] = {};
  t.upload(0x1000, block(0, 0x01, zeros));
  t.w(PMON0, 0x0002);
  t.vw(0, PITCH, 0);
  t.vw(0, SSA, 0x200);
  t.w(KON0, 1);
  t.vw(1, PITCH, 0x2000);
  t.vw(1, SSA, 0x200);
  t.w(KON0, 2);
  t.render(13);
  CHECK_EQ(t.r(ENDX0) & 2, 0);
  t.render(1);
  CHECK_EQ(t.r(ENDX0) & 2, 2);
  // Voice 0 itself (pitch 0) never ended.
  CHECK_EQ(t.r(ENDX0) & 1, 0);
}

void test_dma_and_transfers() {
  Rig t;
  std::vector<u8> data(256);
  for (size_t i = 0; i < data.size(); ++i) data[i] = static_cast<u8>(i * 7 + 3);
  t.upload(0x2000, data);
  CHECK(t.download(0x2000, 256) == data);
  // Read from the middle and across the transfer address advance.
  auto part = t.download(0x2040, 64);
  CHECK(std::memcmp(part.data(), data.data() + 0x40, 64) == 0);
  // The transfer address register does not advance, the internal one does: two successive DMA reads continue.
  t.w(ATTR, kOn);
  t.w(TSA, 0x2000 / 8);
  t.w(ATTR, kOn | 0x30);
  u32 a[4], b[4];
  t.s.dma_read(a, 4);
  t.s.dma_read(b, 4);
  CHECK_EQ(t.r(TSA), 0x2000 / 8);
  CHECK(std::memcmp(a, data.data(), 16) == 0);
  CHECK(std::memcmp(b, data.data() + 16, 16) == 0);
  // Without the write mode a DMA goes nowhere.
  t.w(ATTR, kOn);
  t.w(TSA, 0x2000 / 8);
  u32 junk[4] = {0xdeadbeef, 0xdeadbeef, 0xdeadbeef, 0xdeadbeef};
  t.s.dma_write(junk, 4);
  CHECK(t.download(0x2000, 256) == data);

  // Manual write through the FIFO: write halfwords first, then switch the mode.
  t.w(ATTR, kOn);
  t.w(TSA, 0x3000 / 8);
  t.w(FIFO, 0x1111);
  t.w(FIFO, 0x2222);
  t.w(FIFO, 0x3333);
  t.w(ATTR, kOn | 0x10);
  t.w(ATTR, kOn);
  auto m = t.download(0x3000, 8);
  const u8 expect[6] = {0x11, 0x11, 0x22, 0x22, 0x33, 0x33};
  CHECK(std::memcmp(m.data(), expect, 6) == 0);
  CHECK_EQ(m[6], 0);

  // STATX mirrors the mode bits (applied) and reports the DMA requests; ATTR reads back.
  t.w(ATTR, kOn | 0x20);
  CHECK_EQ(t.r(STATX) & 0x3f, 0x20);
  CHECK(t.r(STATX) & 0x100);
  CHECK(t.r(STATX) & 0x80);
  CHECK(!(t.r(STATX) & 0x200));
  t.w(ATTR, kOn | 0x30);
  CHECK(t.r(STATX) & 0x200);
  CHECK_EQ(t.r(ATTR), kOn | 0x30);
  CHECK_EQ(t.r(STATX) & 0x400, 0);  // transfers complete instantly

  // Register file: 32-bit access is two halfwords; 8-bit writes to even addresses act as 16-bit writes, odd ones are ignored.
  t.s.write(PITCH, 4, 0x00201000);
  CHECK_EQ(t.vr(0, PITCH), 0x1000);
  CHECK_EQ(t.vr(0, SSA), 0x20);
  CHECK_EQ(t.s.read(PITCH, 4), 0x00201000u);
  t.s.write(0x10 + PITCH + 1, 1, 0xff);
  CHECK_EQ(t.vr(1, PITCH), 0);
  t.s.write(0x10 + PITCH, 1, 0x5678);
  CHECK_EQ(t.vr(1, PITCH), 0x5678);
  CHECK_EQ(t.s.read(0x10 + PITCH + 1, 1), 0x56u);
  t.w(KON0, 0x0005);
  CHECK_EQ(t.r(KON0), 0x0005);
  t.w(ESA, 0xf000);
  CHECK_EQ(t.r(ESA), 0xf000);
  t.w(0x1c0, 0x1234);  // reverb registers read back
  CHECK_EQ(t.r(0x1c0), 0x1234);
  t.w(AVOLL, 0x7fff);
  CHECK_EQ(t.r(AVOLL), 0x7fff);
}

void test_irq() {
  const int zeros[28] = {};
  // Voice reading the IRQ address: raised from tick() with no audio consumer, acknowledged through ATTR.bit6.
  {
    Rig t;
    t.upload(0x1000, block(0, 0x07, zeros));
    t.w(IRQA, 0x1000 / 8);
    t.vw(0, PITCH, 0x1000);
    t.vw(0, SSA, 0x200);
    // IRQ disabled: the key-on read does not trigger.
    t.w(KON0, 1);
    t.s.tick(768 * 30);
    CHECK_EQ(t.m.i_stat & (1u << 9), 0);
    CHECK_EQ(t.r(STATX) & 0x40, 0);
    // Enabled: the loop restarts at the IRQ address after 28 frames.
    t.w(ATTR, kOn | 0x40);
    CHECK_EQ(t.m.i_stat & (1u << 9), 0);
    t.s.tick(768 * 60);
    CHECK(t.m.i_stat & (1u << 9));
    CHECK(t.r(STATX) & 0x40);
    // Acknowledge: clearing the enable bit drops the flag; re-enabling lets the next pass raise again.
    t.m.i_stat = 0;
    t.w(ATTR, kOn);
    CHECK_EQ(t.r(STATX) & 0x40, 0);
    t.w(ATTR, kOn | 0x40);
    t.s.tick(768 * 70);
    CHECK_EQ(t.m.i_stat & (1u << 9), 0);  // not at the block boundary yet
    t.s.tick(768 * 90);
    CHECK(t.m.i_stat & (1u << 9));
  }
  // The IRQ address in the second half of a block also triggers (the block read covers 16 bytes).
  {
    Rig t;
    t.upload(0x1000, block(0, 0x07, zeros));
    t.w(IRQA, 0x1008 / 8);
    t.w(ATTR, kOn | 0x40);
    t.vw(0, SSA, 0x200);
    t.w(KON0, 1);
    CHECK(t.m.i_stat & (1u << 9));
  }
  // A voice elsewhere in sound RAM does not trigger.
  {
    Rig t;
    t.upload(0x1000, block(0, 0x07, zeros));
    t.w(IRQA, 0x5000 / 8);
    t.w(ATTR, kOn | 0x40);
    t.vw(0, SSA, 0x200);
    t.w(KON0, 1);
    t.s.tick(768 * 200);
    CHECK_EQ(t.m.i_stat & (1u << 9), 0);
  }
  // Data transfers trap the IRQ too.
  {
    Rig t;
    t.w(IRQA, 0x4010 / 8);
    t.w(ATTR, kOn | 0x40);
    std::vector<u32> words(0x40 / 4, 1);
    t.w(TSA, 0x4000 / 8);
    t.w(ATTR, kOn | 0x40 | 0x20);
    t.s.dma_write(words.data(), 2);  // up to 0x4008: before the IRQ address
    CHECK_EQ(t.m.i_stat & (1u << 9), 0);
    t.s.dma_write(words.data(), 4);  // reaches 0x4010
    CHECK(t.m.i_stat & (1u << 9));
    CHECK(t.r(STATX) & 0x40);
  }
}

void test_reverb() {
  const int loud[28] = {4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4};
  // Disabled reverb with an empty buffer: silence, and nothing is written to the reverb area even with voices sent to it.
  {
    Rig t;
    t.upload(0x1000, block(0, 0x07, loud));
    start_pinned(t, 0, 0x1000, 0x1000);
    t.vw(0, VOLL, 0);
    t.vw(0, VOLR, 0);
    t.w(EON0, 1);
    t.w(0x1fc, 0x7fff);
    t.w(0x1fe, 0x7fff);
    t.w(EVOLL, 0x7fff);
    t.w(EVOLR, 0x7fff);
    t.w(ESA, 0xe000);
    t.w(0x1c4, 0x7fff);
    t.w(0x1d4, 0x100);
    t.w(0x1d6, 0x200);
    auto o = t.render(300);
    for (s16 v : o) CHECK_EQ(v, 0);
    auto buf = t.download(0x70000, 0x10000);
    bool any = false;
    for (u8 b : buf) any |= b != 0;
    CHECK(!any);
  }
  // Enabled reverb (ATTR.bit7) with the voice at full volume going into it writes the same-side reflection into the buffer.
  {
    Rig t;
    t.upload(0x1000, block(0, 0x07, loud));
    start_pinned(t, 0, 0x1000, 0x1000);
    t.w(EON0, 1);
    t.w(0x1fc, 0x7fff);
    t.w(0x1fe, 0x7fff);
    t.w(EVOLL, 0x7fff);
    t.w(EVOLR, 0x7fff);
    t.w(ESA, 0xe000);
    t.w(0x1c4, 0x7fff);  // vIIR
    t.w(0x1d4, 0x100);   // mLSAME
    t.w(0x1d6, 0x200);   // mRSAME
    t.w(ATTR, kOn | 0x80);
    t.render(300);
    auto buf = t.download(0x70000, 0x10000);
    bool any = false;
    for (u8 b : buf) any |= b != 0;
    CHECK(any);
  }
  // Disabled reverb still plays what is in the buffer (so uncompressed 22.05 kHz audio can be output): a buffer filled with 0x1000,
  // all APF volumes zero -> Lout = [mLAPF2 - dAPF2] = 0x1000. After the 39-tap resampler has filled, the output alternates between the
  // two phases of the zero-stuffed filter (tap sums 0x4000 and 0x3FFE): 2047 and 2046 after EVOL (0x4000) and the main volume.
  {
    Rig t;
    std::vector<u8> fill(0x10000);
    for (size_t i = 0; i < fill.size(); i += 2) { fill[i] = 0x00; fill[i + 1] = 0x10; }
    t.upload(0x70000, fill);
    t.w(ESA, 0xe000);
    t.w(0x1f4, 0x10);
    t.w(0x1f6, 0x20);
    t.w(0x1f8, 0x30);
    t.w(0x1fa, 0x40);
    t.w(EVOLL, 0x4000);
    t.w(EVOLR, 0x4000);
    auto o = t.render(120);
    bool a = false, b = false;
    for (int f = 60; f < 120; ++f) {
      for (int c = 0; c < 2; ++c) {
        const s16 v = o[f * 2 + c];
        CHECK(v == 2047 || v == 2046);
        a |= v == 2047;
        b |= v == 2046;
      }
    }
    CHECK(a && b);
  }
}

void test_cd_audio() {
  Rig t;
  t.s.cd_audio = [](s16& l, s16& r) { l = 1000; r = -2000; return true; };
  // CD input disabled in ATTR: nothing.
  auto o = t.render(4);
  CHECK_EQ(o[6], 0);
  t.w(ATTR, kOn | 1);
  t.w(AVOLL, 0x7fff);
  t.w(AVOLR, 0x7fff);
  o = t.render(4);
  // (1000*0x7fff)>>15 = 999 -> (999*0x7ffe)>>15 = 998; (-2000*0x7fff)>>15 = -2000 -> (-2000*0x7ffe)>>15 = -2000.
  CHECK_EQ(o[6], 998);
  CHECK_EQ(o[7], -2000);
  // The CD volume register scales; negative inverts.
  t.w(AVOLL, 0xc000);  // -0.5
  o = t.render(2);
  CHECK_EQ(o[2], mq(mq(1000, -0x4000), 0x7ffe));
  // The CD passes even with the SPU disabled/muted, and is dropped when the CD controller has no audio.
  t.w(ATTR, 1);
  t.w(AVOLL, 0x7fff);
  o = t.render(2);
  CHECK_EQ(o[2], 998);
  t.s.cd_audio = [](s16&, s16&) { return false; };
  o = t.render(2);
  CHECK_EQ(o[2], 0);
  // External audio (BVOL, ATTR.bit1).
  t.s.ext_audio = [](s16& l, s16& r) { l = 500; r = 500; return true; };
  t.w(BVOLL, 0x7fff);
  t.w(BVOLR, 0x7fff);
  o = t.render(2);
  CHECK_EQ(o[2], 0);
  t.w(ATTR, 2);
  o = t.render(2);
  CHECK_EQ(o[2], mq(mq(500, 0x7fff), 0x7ffe));
}

void test_tick_drives_voices() {
  // With no consumer at all, tick() advances the voices at 44100 Hz (768 cycles per frame) and render() then drains what was queued.
  Rig t;
  const int zeros[28] = {};
  t.upload(0x1000, block(0, 0x01, zeros));
  t.vw(0, PITCH, 0x1000);
  t.vw(0, SSA, 0x200);
  t.w(KON0, 1);
  t.s.tick(768 * 27 + 767);
  CHECK_EQ(t.r(ENDX0) & 1, 0);
  t.s.tick(768 * 28);
  CHECK_EQ(t.r(ENDX0) & 1, 1);
  auto o = t.render(5);  // consumes queued frames, not new ones: the voice is not advanced a second time
  (void)o;
  CHECK_EQ(t.r(ENDX0) & 1, 1);
  // Output queued by tick() and then rendered matches the stream generated directly.
  Rig a, b;
  const int loud[28] = {1, 2, 3, 4, 5, 6, 7, 6, 5, 4, 3, 2, 1, 0, -1, -2, -3, -4, -5, -6, -7, -6, -5, -4, -3, -2, -1, 0};
  for (Rig* r : {&a, &b}) {
    r->upload(0x1000, block(0, 0x07, loud));
    start_pinned(*r, 0, 0x1000, 0x1234);
  }
  a.s.tick(768 * 50);
  auto oa = a.render(50);
  auto ob = b.render(50);
  CHECK(oa == ob);
}

void test_thread_safety() {
  Rig t;
  const int loud[28] = {1, 2, 3, 4, 5, 6, 7, 6, 5, 4, 3, 2, 1, 0, -1, -2, -3, -4, -5, -6, -7, -6, -5, -4, -3, -2, -1, 0};
  t.upload(0x1000, block(0x00, 0x07, loud));
  std::atomic<bool> done{false};
  std::atomic<long> frames{0};
  std::thread audio([&] {
    std::vector<s16> buf(512 * 2);
    while (!done) {
      t.s.render(buf.data(), 512);
      frames += 512;
      // A real audio callback runs once per buffer period; spinning here would starve the writer on the (unfair) chip mutex.
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  });
  for (int i = 0; i < 20000; ++i) {
    const unsigned v = static_cast<unsigned>(i % 24);
    t.vw(v, PITCH, 0x800 + (i & 0x7ff));
    t.vw(v, SSA, 0x200);
    t.vw(v, VOLL, 0x3fff);
    t.vw(v, ADSR1, 0x00ff);
    t.w(KON0 + (v >= 16 ? 2 : 0), 1u << (v & 15));
    if (i % 3 == 0) t.w(KOF0, 1u << (v & 15));
    t.w(MVOLL, 0x2000 + (i & 0xfff));
    t.w(ESA, 0xf000);
    (void)t.r(ENDX0);
    if (i % 100 == 0) t.s.tick(768 * 100);  // the game side advances the chip by 100 frames per hundred register writes
  }
  done = true;
  audio.join();
  CHECK(frames > 0);
}

}  // namespace

// Fast-forward: render(out, n, speed) drains the queue `speed` times as fast, each output frame the average of `speed` queued frames, and never generates
// sound ahead of the emulated time.
void test_fast_forward() {
  auto make = [](Rig& t) {
    const int n[28] = {1, 2, -1, 7, -8, 3, -3, 5, 1, 2, -1, 7, -8, 3, -3, 5};
    t.upload(0x1000, block(0x00, 0x07, n));
    start_pinned(t, 0, 0x1000, 0x1000);
    t.s.tick(768ull * 64);  // 64 frames of sound queued
  };
  Rig a, b;
  make(a);
  make(b);
  std::vector<s16> normal(64 * 2), fast(16 * 2);
  a.s.render(normal.data(), 64);
  b.s.render(fast.data(), 16, 4);
  for (int i = 0; i < 16; ++i)
    for (int ch = 0; ch < 2; ++ch) {
      s32 sum = 0;
      for (int k = 0; k < 4; ++k) sum += normal[(4 * i + k) * 2 + ch];
      CHECK_EQ(fast[i * 2 + ch], sum / 4);
    }
  // The queue is empty now: more fast output is silence, not sound the SPU makes up.
  std::vector<s16> more(4 * 2, 1);
  b.s.render(more.data(), 4, 4);
  for (s16 v : more) CHECK_EQ(v, 0);
}

int main() {
  test_fast_forward();
  test_adpcm_decode();
  test_adsr();
  test_stepping_and_endx();
  test_loop_flags();
  test_volumes();
  test_noise();
  test_pitch_modulation();
  test_dma_and_transfers();
  test_irq();
  test_reverb();
  test_cd_audio();
  test_tick_drives_voices();
  test_thread_safety();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("ps1rt_test_spu: all tests passed\n");
  return 0;
}
