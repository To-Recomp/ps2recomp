// SPDX-License-Identifier: GPL-3.0-or-later
// Tests of the SPU2: ADPCM decoding, voice stream (loops, ENDX, pitch), envelopes, volumes and mixing, DMA, IRQA, reverb and the
// register file. Expected values are computed by hand from the documented formulas; sample data is synthetic.
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "ps2rt/spu2.hpp"

using namespace ps2rt;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)
#define CHECK_EQ(a, b)                                                                                              \
  do {                                                                                                              \
    const long long va_ = static_cast<long long>(a), vb_ = static_cast<long long>(b);                              \
    if (va_ != vb_) {                                                                                               \
      std::fprintf(stderr, "%s:%d: CHECK_EQ failed: %s = %lld, expected %s = %lld\n", __FILE__, __LINE__, #a, va_, #b, vb_); \
      ++g_failures;                                                                                                 \
    }                                                                                                               \
  } while (0)

namespace {

constexpr std::uint32_t C1 = 0x400;           // register base of core 1
constexpr std::uint32_t kMvol1 = 0x760 + 0x28;  // core 1 volume block

// Runs exactly n output frames (the time is rounded up by under 1 ns so the integer frame count is n).
void frames(Spu2& s, unsigned n) { s.run((static_cast<std::uint64_t>(n) * 1000000000ull + 47999) / 48000); }

void write32(Spu2& s, std::uint32_t off, std::uint32_t v) {  // address pairs: high half first
  s.write16(off, static_cast<std::uint16_t>(v >> 16));
  s.write16(off + 2, static_cast<std::uint16_t>(v));
}

// One ADPCM block at a word address: header byte (filter << 4 | shift), flags, and 28 nibbles all equal to `nib`.
void put_block(Spu2& s, std::uint32_t word_addr, std::uint8_t header, std::uint8_t flags, std::uint8_t nib) {
  std::uint8_t* p = s.ram() + word_addr * 2;
  p[0] = header;
  p[1] = flags;
  for (int i = 2; i < 16; ++i) p[i] = static_cast<std::uint8_t>(nib | (nib << 4));
}

// Core 1 output path: enabled, unmuted, voices routed dry, master volume 0.5 (register 0x2000 -> 0x4000 of 0x8000).
void setup_out(Spu2& s) {
  s.write16(C1 + 0x19A, 0xC000);
  s.write16(C1 + 0x198, 0x0F00);
  s.write16(kMvol1 + 0, 0x2000);
  s.write16(kMvol1 + 2, 0x2000);
}

// A voice with the fastest attack and no decay: the envelope sits at 0x7FFF from the 3rd frame on. Volume 0.5 on both sides.
constexpr std::uint16_t kAdsrFull1 = 0x000F, kAdsrFull2 = 0x0000;

void setup_voice(Spu2& s, int core, int v, std::uint32_t ssa, std::uint16_t pitch, std::uint16_t adsr1 = kAdsrFull1,
                 std::uint16_t adsr2 = kAdsrFull2, std::uint16_t vol = 0x2000, bool left = true, bool right = true) {
  const std::uint32_t b = core ? C1 : 0;
  s.write16(b + v * 0x10 + 0, vol);
  s.write16(b + v * 0x10 + 2, vol);
  s.write16(b + v * 0x10 + 4, pitch);
  s.write16(b + v * 0x10 + 6, adsr1);
  s.write16(b + v * 0x10 + 8, adsr2);
  write32(s, b + 0x1C0 + v * 12, ssa);
  const std::uint32_t lo = v < 16 ? 0 : 2;
  const std::uint16_t bit = static_cast<std::uint16_t>(v < 16 ? 1u << v : 1u << (v - 16));
  if (left) s.write16(b + 0x188 + lo, static_cast<std::uint16_t>(s.read16(b + 0x188 + lo) | bit));
  if (right) s.write16(b + 0x190 + lo, static_cast<std::uint16_t>(s.read16(b + 0x190 + lo) | bit));
}

void key_on(Spu2& s, int core, int v) {
  const std::uint32_t b = core ? C1 : 0;
  if (v < 16) s.write16(b + 0x1A0, static_cast<std::uint16_t>(1u << v));
  else s.write16(b + 0x1A2, static_cast<std::uint16_t>(1u << (v - 16)));
}

void key_off(Spu2& s, int core, int v) {
  const std::uint32_t b = core ? C1 : 0;
  if (v < 16) s.write16(b + 0x1A4, static_cast<std::uint16_t>(1u << v));
  else s.write16(b + 0x1A6, static_cast<std::uint16_t>(1u << (v - 16)));
}

std::vector<std::int16_t> grab(Spu2& s, std::size_t n) {
  std::vector<std::int16_t> v(n * 2);
  const std::size_t got = s.pull(v.data(), n);
  v.resize(got * 2);
  return v;
}

bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

// ---------------------------------------------------------------------------------------------------------------------

void test_adpcm_filters() {
  // Header byte = filter << 4 | shift; sample nibbles are packed low nibble first after the 2 header bytes.
  std::uint8_t b[16] = {};
  std::int16_t out[28];
  int h1 = 0, h2 = 0;

  // Filter 0, shift 12: the output is the signed nibble. Nibbles 0,1,7,8,E,F -> 0,1,7,-8,-2,-1.
  b[0] = 0x0C;
  b[2] = 0x10;
  b[3] = 0x87;
  b[4] = 0xFE;
  spu2_decode_adpcm(b, out, h1, h2);
  CHECK_EQ(out[0], 0);
  CHECK_EQ(out[1], 1);
  CHECK_EQ(out[2], 7);
  CHECK_EQ(out[3], -8);
  CHECK_EQ(out[4], -2);
  CHECK_EQ(out[5], -1);
  CHECK_EQ(out[6], 0);
  CHECK_EQ(out[27], 0);
  CHECK_EQ(h1, 0);

  // Shift 8: (nibble << 12) >> 8: 1 -> 16, 7 -> 112, 8 -> -128.
  std::memset(b, 0, sizeof b);
  b[0] = 0x08;
  b[2] = 0x71;
  b[3] = 0x08;
  spu2_decode_adpcm(b, out, h1 = 0, h2 = 0);
  CHECK_EQ(out[0], 16);
  CHECK_EQ(out[1], 112);
  CHECK_EQ(out[2], -128);
  CHECK_EQ(out[3], 0);

  // A shift above 12 acts as 9: nibble 1 -> 0x1000 >> 9 = 8.
  std::memset(b, 0, sizeof b);
  b[0] = 0x0D;
  b[2] = 0x01;
  h1 = h2 = 0;
  spu2_decode_adpcm(b, out, h1, h2);
  CHECK_EQ(out[0], 8);
  CHECK_EQ(out[1], 0);

  // Filter 1 (60/64), nibble 4 at shift 12: s = 4 + ((prev*60 + 32) >> 6): 4, 4+4=8, 4+8=12, 4+11=15.
  std::memset(b, 0, sizeof b);
  b[0] = 0x1C;
  b[2] = 0x44;
  b[3] = 0x44;
  h1 = h2 = 0;
  spu2_decode_adpcm(b, out, h1, h2);
  CHECK_EQ(out[0], 4);
  CHECK_EQ(out[1], 8);
  CHECK_EQ(out[2], 12);
  CHECK_EQ(out[3], 15);

  // Filter 2 (115, -52), nibble 1: 1; 1+((115+32)>>6)=3; 1+((345-52+32)>>6)=6; 1+((690-156+32)>>6)=9.
  std::memset(b, 0, sizeof b);
  b[0] = 0x2C;
  b[2] = 0x11;
  b[3] = 0x11;
  h1 = h2 = 0;
  spu2_decode_adpcm(b, out, h1, h2);
  CHECK_EQ(out[0], 1);
  CHECK_EQ(out[1], 3);
  CHECK_EQ(out[2], 6);
  CHECK_EQ(out[3], 9);

  // Filter 3 (98, -55): 1; 1+((98+32)>>6)=3; 1+((294-55+32)>>6)=5; 1+((490-165+32)>>6)=6.
  b[0] = 0x3C;
  h1 = h2 = 0;
  spu2_decode_adpcm(b, out, h1, h2);
  CHECK_EQ(out[0], 1);
  CHECK_EQ(out[1], 3);
  CHECK_EQ(out[2], 5);
  CHECK_EQ(out[3], 6);

  // Filter 4 (122, -60): 1; 1+((122+32)>>6)=3; 1+((366-60+32)>>6)=6; 1+((732-180+32)>>6)=10.
  b[0] = 0x4C;
  h1 = h2 = 0;
  spu2_decode_adpcm(b, out, h1, h2);
  CHECK_EQ(out[0], 1);
  CHECK_EQ(out[1], 3);
  CHECK_EQ(out[2], 6);
  CHECK_EQ(out[3], 10);

  // The history of the previous block enters the first samples: prev = 100, 50 with filter 1 and nibble 0: (6000+32)>>6 = 94.
  std::memset(b, 0, sizeof b);
  b[0] = 0x1C;
  h1 = 100;
  h2 = 50;
  spu2_decode_adpcm(b, out, h1, h2);
  CHECK_EQ(out[0], 94);
  // ... and the history is handed on: the last two outputs.
  CHECK_EQ(h1, out[27]);
  CHECK_EQ(h2, out[26]);

  // Output is clamped to 16 bits: nibble 7 at shift 0 is 0x7000 and filter 4 on history 0x7000 adds (0x7000*122+32)>>6 = 54656.
  std::memset(b, 0, sizeof b);
  b[0] = 0x40;
  b[2] = 0x77;
  h1 = 0x7000;
  h2 = 0;
  spu2_decode_adpcm(b, out, h1, h2);
  CHECK_EQ(out[0], 32767);
}

void test_voice_chain() {
  // One looping block of constant nibble 1 (sample 0x1000) through envelope, voice volume, mixer and master volume.
  Spu2 s;
  setup_out(s);
  put_block(s, 0x1000, 0x00, 0x07, 1);
  setup_voice(s, 1, 0, 0x1000, 0x1000);
  key_on(s, 1, 0);
  frames(s, 8);
  auto o = grab(s, 8);
  CHECK_EQ(o.size(), 16u);
  // Frame 1: env 0x3800 -> 4096*0x3800>>15 = 1792; *0.5 = 896; *0.5 = 448. Frame 2: env 0x7000 -> 3584, 1792, 896.
  // From frame 3 the envelope is 0x7FFF: 4096*0x7FFF>>15 = 4095; 4095*0x4000>>15 = 2047; 2047*0x4000>>15 = 1023.
  CHECK_EQ(o[0], 448);
  CHECK_EQ(o[1], 448);
  CHECK_EQ(o[2], 896);
  CHECK_EQ(o[3], 896);
  for (int i = 2; i < 8; ++i) {
    CHECK_EQ(o[2 * i], 1023);
    CHECK_EQ(o[2 * i + 1], 1023);
  }
  CHECK_EQ(s.read16(C1 + 0x0A), 0x7FFF);  // ENVX

  // Left-only routing: the right channel stays silent.
  Spu2 t;
  setup_out(t);
  put_block(t, 0x1000, 0x00, 0x07, 1);
  setup_voice(t, 1, 0, 0x1000, 0x1000, kAdsrFull1, kAdsrFull2, 0x2000, true, false);
  key_on(t, 1, 0);
  frames(t, 6);
  o = grab(t, 6);
  CHECK_EQ(o[2 * 5], 1023);
  CHECK_EQ(o[2 * 5 + 1], 0);

  // Negative volume (bit 14 = sign): 0x6000 -> 0xC000 = -16384. 4095 * -16384 >> 15 = -2047.5 -> -2048; * 0.5 -> -1024.
  Spu2 u;
  setup_out(u);
  put_block(u, 0x1000, 0x00, 0x07, 1);
  setup_voice(u, 1, 0, 0x1000, 0x1000, kAdsrFull1, kAdsrFull2, 0x6000);
  key_on(u, 1, 0);
  frames(u, 6);
  o = grab(u, 6);
  CHECK_EQ(o[2 * 5], -1024);

  // Two voices add up before the master volume: (2047 + 2047) * 0.5 = 2047.
  Spu2 w;
  setup_out(w);
  put_block(w, 0x1000, 0x00, 0x07, 1);
  setup_voice(w, 1, 0, 0x1000, 0x1000);
  setup_voice(w, 1, 1, 0x1000, 0x1000);
  key_on(w, 1, 0);
  key_on(w, 1, 1);
  frames(w, 6);
  o = grab(w, 6);
  CHECK_EQ(o[2 * 5], 2047);

  // Saturation: sample 0x7000, voice volume 0x3FFF (= 0x7FFE), env 0x7FFF -> 28671 -> 28669 per voice; two voices 57338 clamp to
  // 32767; master 0x3FFF: (32767 * 0x7FFE) >> 15 = 32765.
  Spu2 x;
  setup_out(x);
  x.write16(kMvol1 + 0, 0x3FFF);
  x.write16(kMvol1 + 2, 0x3FFF);
  put_block(x, 0x1000, 0x00, 0x07, 7);
  setup_voice(x, 1, 0, 0x1000, 0x1000, kAdsrFull1, kAdsrFull2, 0x3FFF);
  setup_voice(x, 1, 1, 0x1000, 0x1000, kAdsrFull1, kAdsrFull2, 0x3FFF);
  key_on(x, 1, 0);
  key_on(x, 1, 1);
  frames(x, 6);
  o = grab(x, 6);
  CHECK_EQ(o[2 * 5], 32765);
}

void test_core0_feeds_core1() {
  // Core 0 plays the constant sample: its output is 1023 (same chain as above). Core 1 hears it through external input A:
  // AVOL 0x4000 -> 1023*0x4000>>15 = 511, MMIX bit 3/2 (dry L/R) -> core 1 master 0.5 -> 255.
  Spu2 s;
  s.write16(0x19A, 0xC000);
  s.write16(0x198, 0x0F00);
  s.write16(0x760, 0x2000);
  s.write16(0x762, 0x2000);
  put_block(s, 0x1000, 0x00, 0x07, 1);
  setup_voice(s, 0, 0, 0x1000, 0x1000);
  key_on(s, 0, 0);
  s.write16(C1 + 0x19A, 0xC000);
  s.write16(C1 + 0x198, 0x000C);
  s.write16(kMvol1 + 0, 0x2000);
  s.write16(kMvol1 + 2, 0x2000);
  s.write16(kMvol1 + 8, 0x4000);
  s.write16(kMvol1 + 10, 0x4000);
  frames(s, 6);
  auto o = grab(s, 6);
  CHECK_EQ(o[2 * 5], 255);
  CHECK_EQ(o[2 * 5 + 1], 255);

  // Without the MMIX bits core 1 does not take the input: silence (core 0 has no direct output of its own).
  Spu2 t;
  t.write16(0x19A, 0xC000);
  t.write16(0x198, 0x0F00);
  t.write16(0x760, 0x2000);
  t.write16(0x762, 0x2000);
  put_block(t, 0x1000, 0x00, 0x07, 1);
  setup_voice(t, 0, 0, 0x1000, 0x1000);
  key_on(t, 0, 0);
  t.write16(C1 + 0x19A, 0xC000);
  t.write16(C1 + 0x198, 0x0000);
  t.write16(kMvol1 + 0, 0x2000);
  t.write16(kMvol1 + 2, 0x2000);
  t.write16(kMvol1 + 8, 0x4000);
  t.write16(kMvol1 + 10, 0x4000);
  frames(t, 6);
  o = grab(t, 6);
  CHECK_EQ(o[2 * 5], 0);

  // A muted core (ATTR bit 14 clear) outputs silence even though its voices run.
  Spu2 u;
  setup_out(u);
  u.write16(C1 + 0x19A, 0x8000);
  put_block(u, 0x1000, 0x00, 0x07, 1);
  setup_voice(u, 1, 0, 0x1000, 0x1000);
  key_on(u, 1, 0);
  frames(u, 6);
  o = grab(u, 6);
  CHECK_EQ(o[2 * 5], 0);
  CHECK(has(u.describe(), "core1=1"));
}

void test_autodma() {
  // AutoDMA input: a 0x400-byte unit is 0x200 bytes of left samples then 0x200 of right ones, one frame per output frame, played
  // through BVOL (0.5) and the master volume (0.5) when MMIX routes the memory input dry (bits 7/6).
  Spu2 s;
  setup_out(s);
  s.write16(C1 + 0x198, 0x00C0);
  s.write16(kMvol1 + 0x0C, 0x4000);
  s.write16(kMvol1 + 0x0E, 0x4000);
  std::vector<std::uint8_t> unit(0x400);
  for (int i = 0; i < 0x100; ++i) {
    const std::int16_t l = static_cast<std::int16_t>(1000 + i), r = static_cast<std::int16_t>(-2000 - i);
    std::memcpy(&unit[2 * i], &l, 2);
    std::memcpy(&unit[0x200 + 2 * i], &r, 2);
  }
  CHECK(!s.autodma(1));
  s.write16(C1 + 0x1B0, 0x2);  // ADMAS bit 1: core 1
  CHECK(s.autodma(1));
  CHECK(!s.autodma(0));
  s.dma_write(1, unit.data(), 0x400);
  frames(s, 4);
  auto o = grab(s, 4);
  CHECK_EQ(o[0], 250);    // 1000 * 0.5 * 0.5
  CHECK_EQ(o[1], -500);   // -2000 * 0.5 * 0.5
  CHECK_EQ(o[2], 250);    // 1001 * 0.25 = 250.25 -> 250
  CHECK_EQ(o[4], 250);    // 1002
  CHECK_EQ(o[6], 250);    // 1003 * 0.25 = 250.75 -> 250
  CHECK_EQ(o[7], -501);   // -2003 * 0.25 = -500.75 -> floor -501
  // A transfer is not data in sound RAM.
  CHECK_EQ(s.ram()[0], 0);
  // Switching AutoDMA off drops what was not played; the memory input is silent again.
  s.write16(C1 + 0x1B0, 0x0);
  frames(s, 2);
  auto q = grab(s, 2);
  CHECK_EQ(q[0], 0);
  CHECK_EQ(q[1], 0);
}

void test_loops_and_endx() {
  // Block A (no flags), B (loop start), C (loop end + repeat): the loop returns to B, not to A.
  Spu2 s;
  setup_out(s);
  put_block(s, 0x1000, 0x00, 0x00, 1);  // 4096
  put_block(s, 0x1008, 0x00, 0x04, 2);  // 8192
  put_block(s, 0x1010, 0x00, 0x03, 3);  // 12288
  setup_voice(s, 1, 0, 0x1000, 0x1000);
  key_on(s, 1, 0);
  frames(s, 28 * 5);
  auto o = grab(s, 28 * 5);
  // chain(x) = ((x*0x7FFF>>15) * 0x4000 >> 15) * 0x4000 >> 15: 4096 -> 1023, 8192 -> 8191/4095/2047, 12288 -> 12287/6143/3071.
  CHECK_EQ(o[2 * 27], 1023);   // last sample of A
  CHECK_EQ(o[2 * 28], 2047);   // first of B
  CHECK_EQ(o[2 * 55], 2047);
  CHECK_EQ(o[2 * 56], 3071);   // C
  CHECK_EQ(o[2 * 83], 3071);
  CHECK_EQ(o[2 * 84], 2047);   // loop back to B (flag 4), not A
  CHECK_EQ(o[2 * 112], 3071);  // and C again
  // ENDX: set when C (flag 1) has played out, i.e. after 84 frames, and the voice keeps running (repeat flag).
  Spu2 t;
  setup_out(t);
  put_block(t, 0x1000, 0x00, 0x00, 1);
  put_block(t, 0x1008, 0x00, 0x04, 2);
  put_block(t, 0x1010, 0x00, 0x03, 3);
  setup_voice(t, 1, 0, 0x1000, 0x1000);
  key_on(t, 1, 0);
  frames(t, 83);
  CHECK_EQ(t.read16(C1 + 0x340), 0);
  frames(t, 1);
  CHECK_EQ(t.read16(C1 + 0x340), 1);
  CHECK(has(t.describe(), "core1=1"));
  // NAX points at the block after the one now playing: B (flag 4) is playing again, C follows.
  CHECK_EQ(t.read16(C1 + 0x1C0 + 8), 0);
  CHECK_EQ(t.read16(C1 + 0x1C0 + 10), 0x1010);
  // A new key-on clears the voice's ENDX bit.
  key_on(t, 1, 0);
  CHECK_EQ(t.read16(C1 + 0x340), 0);
  CHECK_EQ(t.read16(C1 + 0x1C0 + 10), 0x1008);  // A (no end flag) is followed by the block at +8
}

void test_pitch_and_end() {
  // A single block with loop-end and no repeat flag: the voice stops after exactly 28 samples at pitch 0x1000.
  struct Case { std::uint16_t pitch; unsigned frames; } cases[] = {{0x1000, 28}, {0x0800, 56}, {0x2000, 14}, {0x3000, 10}};
  for (const Case& cs : cases) {
    Spu2 s;
    setup_out(s);
    put_block(s, 0x1000, 0x00, 0x01, 1);
    setup_voice(s, 1, 3, 0x1000, cs.pitch);
    key_on(s, 1, 3);
    frames(s, cs.frames - 1);
    CHECK_EQ(s.read16(C1 + 0x340), 0);
    CHECK(has(s.describe(), "core1=1"));
    frames(s, 1);
    CHECK_EQ(s.read16(C1 + 0x340), 1 << 3);
    CHECK(has(s.describe(), "core1=0"));  // muted and released at the end of a non-repeating sample
  }
  // ENDX of voices 16..23 is the second half of the register pair.
  Spu2 t;
  put_block(t, 0x1000, 0x00, 0x01, 1);
  setup_voice(t, 0, 17, 0x1000, 0x2000);
  key_on(t, 0, 17);
  frames(t, 13);
  CHECK_EQ(t.read16(0x342), 0);
  frames(t, 1);
  CHECK_EQ(t.read16(0x340), 0);
  CHECK_EQ(t.read16(0x342), 1 << 1);

  // Linear interpolation at pitch 0x0800 between samples 0 and 4096 (nibbles 0,1 alternating): the in-between frames are the
  // mean, 2048. Output chain from frame 3 (full envelope): 4096 -> 1023, 2048 -> 2047/1023/511, 0 -> 0.
  Spu2 u;
  setup_out(u);
  std::uint8_t* p = u.ram() + 0x1000 * 2;
  p[0] = 0x00;
  p[1] = 0x07;
  for (int i = 2; i < 16; ++i) p[i] = 0x10;
  setup_voice(u, 1, 0, 0x1000, 0x0800);
  key_on(u, 1, 0);
  frames(u, 8);
  auto o = grab(u, 8);
  CHECK_EQ(o[2 * 2], 1023);  // frame 3: sample 1 = 4096
  CHECK_EQ(o[2 * 3], 511);   // frame 4: halfway between 4096 and 0
  CHECK_EQ(o[2 * 4], 0);     // frame 5: sample 2 = 0
  CHECK_EQ(o[2 * 5], 511);   // frame 6: halfway between 0 and 4096
  CHECK_EQ(o[2 * 6], 1023);  // frame 7: sample 3 = 4096
}

void test_adsr_timing() {
  auto envx = [](Spu2& s) { return s.read16(C1 + 0x0A); };
  auto start = [](Spu2& s, std::uint16_t a1, std::uint16_t a2) {
    put_block(s, 0x1000, 0x00, 0x07, 1);
    setup_voice(s, 1, 0, 0x1000, 0x1000, a1, a2);
    key_on(s, 1, 0);
  };
  {  // linear attack, shift 0 step 0: +7<<11 = 0x3800 per frame, clamped at 0x7FFF on the third.
    Spu2 s;
    start(s, 0x000F, 0);
    CHECK_EQ(envx(s), 0);
    frames(s, 1);
    CHECK_EQ(envx(s), 0x3800);
    frames(s, 1);
    CHECK_EQ(envx(s), 0x7000);
    frames(s, 1);
    CHECK_EQ(envx(s), 0x7FFF);
  }
  {  // attack shift 13: one step every 4 frames, step 7 << max(0, 11-13) = 7.
    Spu2 s;
    start(s, (13 << 10) | 0x000F, 0);
    frames(s, 3);
    CHECK_EQ(envx(s), 0);
    frames(s, 1);
    CHECK_EQ(envx(s), 7);
    frames(s, 4);
    CHECK_EQ(envx(s), 14);
  }
  {  // attack step field 3: (7-3) = 4 instead of 7: 4<<11 = 0x2000 per frame.
    Spu2 s;
    start(s, (3 << 8) | 0x000F, 0);
    frames(s, 2);
    CHECK_EQ(envx(s), 0x4000);
  }
  {  // exponential attack: like linear up to 0x6000, then a quarter of the speed: 0x3800, 0x7000, hold 3 frames, 0x7FFF.
    Spu2 s;
    start(s, 0x8000 | 0x000F, 0);
    frames(s, 2);
    CHECK_EQ(envx(s), 0x7000);
    frames(s, 3);
    CHECK_EQ(envx(s), 0x7000);
    frames(s, 1);
    CHECK_EQ(envx(s), 0x7FFF);
  }
  {  // decay (exponential, shift 0) down to sustain level (3+1)*0x800 = 0x2000, then linear sustain increase.
    Spu2 s;
    start(s, 0x0003, 0);
    frames(s, 3);
    CHECK_EQ(envx(s), 0x7FFF);
    frames(s, 1);
    CHECK_EQ(envx(s), 16383);  // 0x7FFF + ((-16384 * 0x7FFF) >> 15) = 32767 - 16384
    frames(s, 1);
    CHECK_EQ(envx(s), 8191);   // 16383 + floor(-16384 * 16383 / 32768) = 16383 - 8192; <= 0x2000 -> sustain
    frames(s, 1);
    CHECK_EQ(envx(s), 8191 + 0x3800);
  }
  {  // release, linear shift 12: one step of -8 every 2 frames.
    Spu2 s;
    start(s, 0x000F, 0x000C);
    frames(s, 10);
    CHECK_EQ(envx(s), 0x7FFF);
    key_off(s, 1, 0);
    frames(s, 1);
    CHECK_EQ(envx(s), 0x7FFF);
    frames(s, 1);
    CHECK_EQ(envx(s), 0x7FF7);
    frames(s, 2);
    CHECK_EQ(envx(s), 0x7FEF);
    CHECK(has(s.describe(), "core1=1"));
  }
  {  // release, linear shift 0: -8<<11 = -0x4000 per frame: 0x3FFF, then 0 and the voice is off.
    Spu2 s;
    start(s, 0x000F, 0x0000);
    frames(s, 10);
    key_off(s, 1, 0);
    frames(s, 1);
    CHECK_EQ(envx(s), 0x3FFF);
    CHECK(has(s.describe(), "core1=1"));
    frames(s, 1);
    CHECK_EQ(envx(s), 0);
    CHECK(has(s.describe(), "core1=0"));
  }
  {  // release, exponential shift 0: step -0x4000 scaled by the level: 0x7FFF -> 0x7FFF - 0x4000 -> ...
    Spu2 s;
    start(s, 0x000F, 0x0020);
    frames(s, 10);
    key_off(s, 1, 0);
    frames(s, 1);
    CHECK_EQ(envx(s), 16383);
    frames(s, 1);
    CHECK_EQ(envx(s), 16383 - 8192);  // (-16384*16383) >> 15 = -8192 (floor of -8191.5)
  }
}

void test_volume_sweep() {
  Spu2 s;
  setup_out(s);
  put_block(s, 0x1000, 0x00, 0x07, 1);
  setup_voice(s, 1, 0, 0x1000, 0x1000);
  // Fixed format readback: 0x3FFF -> 0x7FFE, 0x4000 (sign bit) -> 0x8000.
  s.write16(C1 + 0x00, 0x3FFF);
  CHECK_EQ(s.read16(C1 + 0x0C), 0x7FFE);
  s.write16(C1 + 0x00, 0x4000);
  CHECK_EQ(s.read16(C1 + 0x0C), 0x8000);
  s.write16(C1 + 0x00, 0x0000);
  s.write16(C1 + 0x02, 0x0000);
  // Sweep up, linear, shift 11 step 0: +7 per frame. Negative phase mirrors it.
  s.write16(C1 + 0x00, 0x802C);
  s.write16(C1 + 0x02, 0x902C);
  key_on(s, 1, 0);
  frames(s, 10);
  CHECK_EQ(s.read16(C1 + 0x0C), 70);
  CHECK_EQ(s.read16(C1 + 0x0E), static_cast<std::uint16_t>(-70));
  // Master volume sweeps by itself every frame (no voice needed): same rate.
  Spu2 t;
  t.write16(kMvol1 + 0, 0x0000);
  t.write16(kMvol1 + 0, 0x802C);
  frames(t, 5);
  CHECK_EQ(t.read16(kMvol1 + 0x10), 35);
  // Sweep down (bit 13) with step 0: -8 per frame at shift 11, from the current level.
  t.write16(kMvol1 + 0, 0xA02C);
  frames(t, 2);
  CHECK_EQ(t.read16(kMvol1 + 0x10), 35 - 16);
}

void test_key_on_off() {
  Spu2 s;
  setup_out(s);
  put_block(s, 0x1000, 0x00, 0x07, 1);
  setup_voice(s, 1, 0, 0x1000, 0x1000, kAdsrFull1, 0x0000);
  CHECK(has(s.describe(), "core1=0"));
  key_on(s, 1, 0);
  CHECK(has(s.describe(), "core1=1"));
  frames(s, 5);
  CHECK_EQ(s.read16(C1 + 0x0A), 0x7FFF);
  key_off(s, 1, 0);
  frames(s, 2);
  CHECK(has(s.describe(), "core1=0"));
  auto o = grab(s, 7);
  CHECK_EQ(o[2 * 4], 1023);  // still sounding before the key-off
  CHECK_EQ(o[2 * 5], 511);   // release frame 1: env 0x3FFF -> 4096*0x3FFF>>15 = 2047, *0.5 = 1023, *0.5 = 511
  CHECK_EQ(o[2 * 6], 0);     // release finished
  // KOFF of a voice that is not playing does nothing; KON of a playing one restarts the envelope.
  key_off(s, 1, 5);
  CHECK(has(s.describe(), "core1=0"));
  key_on(s, 1, 0);
  frames(s, 1);
  CHECK_EQ(s.read16(C1 + 0x0A), 0x3800);
  frames(s, 4);
  key_on(s, 1, 0);
  CHECK_EQ(s.read16(C1 + 0x0A), 0);
}

void test_dma() {
  Spu2 s;
  std::uint8_t src[64], dst[64] = {};
  for (int i = 0; i < 64; ++i) src[i] = static_cast<std::uint8_t>(i * 7 + 3);
  // TSA is in 16-bit words: 0x1000 -> byte 0x2000.
  write32(s, 0x1A8, 0x1000);
  s.write16(0x19A, 0x8020);  // DMA write mode
  s.dma_write(0, src, 64);
  CHECK(std::memcmp(s.ram() + 0x2000, src, 64) == 0);
  CHECK_EQ(s.ram()[0x2000 + 64], 0);
  CHECK_EQ(s.read16(0x1A8), 0);
  CHECK_EQ(s.read16(0x1AA), 0x1020);  // TSA advanced by 32 words
  CHECK((s.read16(0x344) & 0x0080) != 0);  // ready
  CHECK((s.read16(0x344) & 0x0400) == 0);  // not busy
  write32(s, 0x1A8, 0x1000);
  s.dma_read(0, dst, 64);
  CHECK(std::memcmp(dst, src, 64) == 0);
  CHECK_EQ(s.read16(0x1AA), 0x1020);
  // The cores have separate transfer addresses.
  write32(s, C1 + 0x1A8, 0x2000);
  s.dma_write(1, src, 8);
  CHECK(std::memcmp(s.ram() + 0x4000, src, 8) == 0);
  CHECK_EQ(s.read16(C1 + 0x1AA), 0x2004);
  CHECK_EQ(s.read16(0x1AA), 0x1020);
  // Wrap at 2 MB: the last word of RAM is 0xFFFFF.
  write32(s, 0x1A8, 0xFFFFF);
  s.dma_write(0, src, 6);
  CHECK_EQ(s.ram()[Spu2::kRamSize - 2], src[0]);
  CHECK_EQ(s.ram()[Spu2::kRamSize - 1], src[1]);
  CHECK_EQ(s.ram()[0], src[2]);
  CHECK_EQ(s.ram()[3], src[5]);
  CHECK_EQ(s.read16(0x1A8), 0);
  CHECK_EQ(s.read16(0x1AA), 2);
  // Manual transfers through the data port go to TSA as well.
  write32(s, 0x1A8, 0x3000);
  s.write16(0x1AC, 0xBEEF);
  s.write16(0x1AC, 0x1234);
  CHECK_EQ(s.ram()[0x6000], 0xEF);
  CHECK_EQ(s.ram()[0x6001], 0xBE);
  CHECK_EQ(s.ram()[0x6002], 0x34);
  CHECK_EQ(s.read16(0x1AA), 0x3002);
}

void test_irqa() {
  struct Ctx {
    Spu2* s;
    int count = 0, core = -1, reason = -1;
    std::uint16_t statx_in_cb = 0;
  } ctx;
  Spu2 s;
  ctx.s = &s;
  s.set_irq_callback([&ctx](int core, int reason) {
    ++ctx.count;
    ctx.core = core;
    ctx.reason = reason;
    ctx.statx_in_cb = ctx.s->read16(0x400 + 0x344);  // must not deadlock: no lock held during the callback
  });
  setup_out(s);
  put_block(s, 0x1000, 0x00, 0x07, 1);
  setup_voice(s, 1, 0, 0x1000, 0x1000);
  write32(s, C1 + 0x19C, 0x1008);  // the block after the one that plays: never read
  s.write16(C1 + 0x19A, 0xC040);
  key_on(s, 1, 0);
  frames(s, 100);
  CHECK_EQ(ctx.count, 0);
  CHECK_EQ(s.read16(C1 + 0x344) & 0x40, 0);

  write32(s, C1 + 0x19C, 0x1004);  // inside the playing block
  key_on(s, 1, 0);                 // a (re)started voice reads its first block again
  frames(s, 100);                  // the voice loops 3+ times over the address
  CHECK_EQ(ctx.count, 1);
  CHECK_EQ(ctx.core, 1);
  CHECK_EQ(ctx.reason, 0);
  CHECK((ctx.statx_in_cb & 0x40) != 0);
  CHECK((s.read16(C1 + 0x344) & 0x40) != 0);
  // Clearing the enable bit clears the flag; no interrupt while disabled.
  s.write16(C1 + 0x19A, 0xC000);
  CHECK_EQ(s.read16(C1 + 0x344) & 0x40, 0);
  frames(s, 60);
  CHECK_EQ(ctx.count, 1);
  // Re-enabled: the next pass over the address raises it again, once.
  s.write16(C1 + 0x19A, 0xC040);
  frames(s, 60);
  CHECK_EQ(ctx.count, 2);

  // A transfer writing the address raises it as well (core 0 this time).
  Spu2 t;
  int n = 0, c = -1;
  t.set_irq_callback([&](int core, int) { ++n; c = core; });
  write32(t, 0x19C, 0x2002);
  t.write16(0x19A, 0x8040);
  write32(t, 0x1A8, 0x2000);
  std::uint8_t buf[16] = {};
  t.dma_write(0, buf, 16);  // words 0x2000..0x2007
  CHECK_EQ(n, 1);
  CHECK_EQ(c, 0);
  write32(t, 0x1A8, 0x2000);
  t.dma_write(0, buf, 16);  // flag still set: no second callback
  CHECK_EQ(n, 1);
  // Not covered by the transfer: no interrupt.
  Spu2 u;
  int m = 0;
  u.set_irq_callback([&](int, int) { ++m; });
  write32(u, 0x19C, 0x2008);
  u.write16(0x19A, 0x8040);
  write32(u, 0x1A8, 0x2000);
  u.dma_write(0, buf, 16);
  CHECK_EQ(m, 0);
}

void test_reverb() {
  // Work area 0x10000..0x1FFFF (ESA 0x10000, EEA register 1), filled with 1000. Only COMB1 contributes (volume 0.5); the
  // allpasses have volume 0 and size 0, so they pass the value on; all other offsets point at disjoint parts of the area.
  Spu2 s;
  setup_out(s);
  const std::int16_t thousand = 1000;
  for (std::uint32_t i = 0x10000; i < 0x20000; ++i) std::memcpy(s.ram() + i * 2, &thousand, 2);
  write32(s, C1 + 0x2E0, 0x10000);
  s.write16(C1 + 0x33C, 1);
  const std::uint32_t offs[] = {
      0, 0,            // APF1_SIZE, APF2_SIZE
      0x400, 0x500,    // SAME_L_DST, SAME_R_DST
      0x100, 0x200,    // COMB1_L_SRC, COMB1_R_SRC
      0x1100, 0x1200,  // COMB2
      0x800, 0x900,    // SAME_L_SRC, SAME_R_SRC
      0x600, 0x700,    // DIFF_L_DST, DIFF_R_DST
      0x1300, 0x1400,  // COMB3
      0x1500, 0x1600,  // COMB4
      0xA00, 0xB00,    // DIFF_L_SRC, DIFF_R_SRC
      0xC00, 0xD00,    // APF1_L_DST, APF1_R_DST
      0xE00, 0xF00};   // APF2_L_DST, APF2_R_DST
  for (int i = 0; i < 22; ++i) write32(s, C1 + 0x2E4 + 4 * i, offs[i]);
  // Volumes of core 1 start at 0x14 in its block: IIR, COMB1..4, WALL, APF1, APF2, IN_L, IN_R.
  for (int i = 0; i < 10; ++i) s.write16(kMvol1 + 0x14 + 2 * i, 0);
  s.write16(kMvol1 + 0x16, 0x4000);  // COMB1_VOL
  s.write16(kMvol1 + 0x04, 0x4000);  // EVOLL
  s.write16(kMvol1 + 0x06, 0x4000);  // EVOLR
  s.write16(C1 + 0x19A, 0xC080);     // effects enabled
  frames(s, 10);
  auto o = grab(s, 10);
  // COMB1 reads 1000: 1000*0x4000>>15 = 500; allpass passes it; EVOL 0.5 -> 250; master 0.5 -> 125. The reverb runs every second
  // frame, so the first frame (input stage only) is silent.
  CHECK_EQ(o[0], 0);
  for (int i = 1; i < 10; ++i) {
    CHECK_EQ(o[2 * i], 125);
    CHECK_EQ(o[2 * i + 1], 125);
  }
  // With the effect bit cleared nothing is added.
  s.write16(C1 + 0x19A, 0xC000);
  frames(s, 4);
  o = grab(s, 4);
  for (int i = 0; i < 4; ++i) CHECK_EQ(o[2 * i], 0);
}

void test_registers() {
  Spu2 s;
  // 32-bit address pairs: high half first.
  s.write16(0x19C, 0x0005);
  s.write16(0x19E, 0x1234);
  CHECK_EQ(s.read16(0x19C), 0x0005);
  CHECK_EQ(s.read16(0x19E), 0x1234);
  // Voice start/loop addresses of voice 3 on core 0 (12 bytes per voice from 0x1C0) and of voice 23 on core 1.
  write32(s, 0x1C0 + 3 * 12, 0x0A1234);
  write32(s, 0x1C4 + 3 * 12, 0x0B5678);
  CHECK_EQ(s.read16(0x1C0 + 3 * 12), 0x000A);
  CHECK_EQ(s.read16(0x1C2 + 3 * 12), 0x1234);
  CHECK_EQ(s.read16(0x1C4 + 3 * 12), 0x000B);
  CHECK_EQ(s.read16(0x1C6 + 3 * 12), 0x5678);
  write32(s, C1 + 0x1C0 + 23 * 12, 0x00ABCD);
  CHECK_EQ(s.read16(C1 + 0x1C0 + 23 * 12 + 2), 0xABCD);
  CHECK_EQ(s.read16(0x1C0 + 23 * 12 + 2), 0);  // not core 0
  // Voice masks: voices 0-15 in the first register, 16-23 in the second.
  s.write16(0x180, 0x1111);
  s.write16(0x182, 0x00AA);
  CHECK_EQ(s.read16(0x180), 0x1111);
  CHECK_EQ(s.read16(0x182), 0x00AA);
  s.write16(0x1A0, 0);  // a key-on with no bits is harmless
  s.write16(0x1A4, 0x0000);
  // TSA, ESA, reverb offsets and EEA.
  write32(s, 0x1A8, 0x00012345);
  CHECK_EQ(s.read16(0x1A8), 1);
  CHECK_EQ(s.read16(0x1AA), 0x2345);
  write32(s, 0x2E0, 0x0003FFFF);
  CHECK_EQ(s.read16(0x2E0), 3);
  CHECK_EQ(s.read16(0x2E2), 0xFFFF);
  write32(s, 0x338, 0x00040008);
  CHECK_EQ(s.read16(0x338), 4);
  CHECK_EQ(s.read16(0x33A), 8);
  s.write16(0x33C, 0x0007);
  CHECK_EQ(s.read16(0x33C), 7);
  // MMIX, ATTR, STATX.
  s.write16(0x198, 0x0FFC);
  CHECK_EQ(s.read16(0x198), 0x0FFC);
  s.write16(0x19A, 0xC830);
  CHECK_EQ(s.read16(0x19A), 0xC830);
  CHECK((s.read16(0x344) & 0x80) != 0);
  // Core 1 and global registers; unknown registers keep what was written.
  s.write16(C1 + 0x198, 0x0AAA);
  CHECK_EQ(s.read16(C1 + 0x198), 0x0AAA);
  CHECK_EQ(s.read16(0x198), 0x0FFC);
  s.write16(0x3F0, 0xBEEF);
  CHECK_EQ(s.read16(0x3F0), 0xBEEF);
  s.write16(0x7C0, 0x0020);  // SPDIF out
  CHECK_EQ(s.read16(0x7C0), 0x0020);
  s.write16(0x784, 0x1357);  // core 0 IN_COEF_L
  CHECK_EQ(s.read16(0x784), 0x1357);
  s.write16(kMvol1 + 4, 0x7FFF);
  CHECK_EQ(s.read16(kMvol1 + 4), 0x7FFF);
  // Odd offsets address the containing register.
  CHECK_EQ(s.read16(0x198 | 1), 0x0FFC);
  // Voice registers read back (ENVX/VOLX are live: they read 0 for a voice that never played).
  s.write16(0x10 * 5 + 4, 0x0400);
  s.write16(0x10 * 5 + 6, 0xAB12);
  s.write16(0x10 * 5 + 8, 0xCD34);
  CHECK_EQ(s.read16(0x10 * 5 + 4), 0x0400);
  CHECK_EQ(s.read16(0x10 * 5 + 6), 0xAB12);
  CHECK_EQ(s.read16(0x10 * 5 + 8), 0xCD34);
  CHECK_EQ(s.read16(0x10 * 5 + 0xA), 0);
}

void test_ring_and_threads() {
  Spu2 s;
  frames(s, 40000);  // more than the ring holds: the oldest frames are dropped and counted
  const std::string d = s.describe();
  CHECK(has(d, "produced=40000"));
  CHECK(has(d, "dropped=7232"));
  std::vector<std::int16_t> buf(2 * 50000);
  CHECK_EQ(s.pull(buf.data(), 50000), 32768u);
  CHECK_EQ(s.pull(buf.data(), 10), 0u);

  // run() on one thread, pull() on another and register writes on a third: nothing is lost or double counted.
  Spu2 t;
  setup_out(t);
  put_block(t, 0x1000, 0x00, 0x07, 1);
  setup_voice(t, 1, 0, 0x1000, 0x1000);
  key_on(t, 1, 0);
  std::atomic<bool> done{false};
  std::atomic<std::uint64_t> pulled{0};
  std::thread runner([&] {
    for (int i = 0; i < 400; ++i) t.run(1000000);  // 1 ms = exactly 48 frames
    done = true;
  });
  std::thread puller([&] {
    std::vector<std::int16_t> b(2 * 256);
    while (!done) pulled += t.pull(b.data(), 256);
  });
  for (int i = 0; i < 2000 && !done; ++i) t.write16(C1 + 0x0 + 0, static_cast<std::uint16_t>(0x2000 + (i & 1)));
  runner.join();
  puller.join();
  pulled += t.pull(buf.data(), 50000);
  const std::string e = t.describe();
  CHECK(has(e, "produced=19200"));
  CHECK(has(e, "dropped=0"));
  CHECK_EQ(pulled.load(), 19200u);
}

}  // namespace

int main() {
  test_adpcm_filters();
  test_voice_chain();
  test_core0_feeds_core1();
  test_loops_and_endx();
  test_pitch_and_end();
  test_adsr_timing();
  test_volume_sweep();
  test_key_on_off();
  test_dma();
  test_autodma();
  test_irqa();
  test_reverb();
  test_registers();
  test_ring_and_threads();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("spu2 tests passed\n");
  return 0;
}
