// SPDX-License-Identifier: GPL-3.0-or-later
// Synthetic MDEC streams only; the IDCT is compared with an independent floating-point reference.
#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846, kSqrt1_2 = 0.70710678118654752440;  // M_PI and M_SQRT1_2 are not in MSVC's <cmath>
}
#include <cstdio>
#include <cstring>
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

namespace {

using H = std::vector<u16>;

const int kZig[64] = {0, 1, 5, 6, 14, 15, 27, 28, 2,  4,  7,  13, 16, 26, 29, 42, 3,  8,  12, 17, 25, 30,
                      41, 43, 9, 11, 18, 24, 31, 40, 44, 53, 10, 19, 23, 32, 39, 45, 52, 54, 20, 22, 33, 38,
                      46, 51, 55, 60, 21, 34, 37, 47, 50, 56, 59, 61, 35, 36, 48, 49, 57, 58, 62, 63};

struct Coef { int zz; int v; };  // zigzag index, signed 10-bit value

// One compressed block: DC (index 0) plus AC coefficients (increasing zigzag index), then EOB.
H block(int qscale, int dc, const std::vector<Coef>& ac = {}, bool eob = true) {
  H h;
  h.push_back(static_cast<u16>(qscale << 10 | (dc & 0x3ff)));
  int k = 0;
  for (const Coef& c : ac) {
    h.push_back(static_cast<u16>((c.zz - k - 1) << 10 | (c.v & 0x3ff)));
    k = c.zz;
  }
  if (eob) h.push_back(0xfe00);
  return h;
}

void append(H& a, const H& b) { a.insert(a.end(), b.begin(), b.end()); }

std::vector<u32> words(H h) {
  if (h.size() & 1) h.push_back(0xfe00);
  std::vector<u32> w;
  for (size_t i = 0; i < h.size(); i += 2) w.push_back(h[i] | static_cast<u32>(h[i + 1]) << 16);
  return w;
}

constexpr u32 kCmdDecode = 1u << 29;
u32 decode_cmd(unsigned depth, bool sgn, bool bit15, u32 nwords) {
  return kCmdDecode | depth << 27 | (sgn ? 1u << 26 : 0) | (bit15 ? 1u << 25 : 0) | nwords;
}

void set_quant(Machine& m, int y, int uv) {  // flat tables
  u32 w = 0x01010101u * static_cast<u32>(y);
  u32 c = 0x01010101u * static_cast<u32>(uv);
  std::vector<u32> t{2u << 29 | 1};
  for (int i = 0; i < 16; ++i) t.push_back(w);
  for (int i = 0; i < 16; ++i) t.push_back(c);
  m.mdec.dma_write(t.data(), static_cast<u32>(t.size()));
}

std::vector<u32> decode(Machine& m, unsigned depth, bool sgn, bool bit15, const H& h, u32 nout) {
  const std::vector<u32> w = words(h);
  m.mdec.write(0, 4, decode_cmd(depth, sgn, bit15, static_cast<u32>(w.size())));
  m.mdec.dma_write(w.data(), static_cast<u32>(w.size()));
  std::vector<u32> out(nout);
  m.mdec.dma_read(out.data(), nout);
  return out;
}

u8 byte(const std::vector<u32>& v, size_t i) { return static_cast<u8>(v[i / 4] >> (8 * (i % 4))); }

// Independent reference: separable floating-point inverse DCT of the dequantised coefficients, then the 9-bit wrap.
void ref_idct(const int zz_vals[64], double out[64]) {
  double F[8][8];
  for (int v = 0; v < 8; ++v)
    for (int u = 0; u < 8; ++u) F[v][u] = zz_vals[kZig[u + v * 8]];
  for (int y = 0; y < 8; ++y)
    for (int x = 0; x < 8; ++x) {
      double s = 0;
      for (int v = 0; v < 8; ++v)
        for (int u = 0; u < 8; ++u)
          s += (u ? 1 : kSqrt1_2) * (v ? 1 : kSqrt1_2) * F[v][u] * std::cos((2 * x + 1) * u * kPi / 16) * std::cos((2 * y + 1) * v * kPi / 16);
      out[x + y * 8] = s / 4;
    }
}

constexpr double kTol = 2.0;  // two 13-bit-truncated matrix passes: observed error stays well below 2 LSB

u32 lcg(u32& s) { return s = s * 1664525u + 1013904223u; }

void test_dc_only() {
  Machine m;
  set_quant(m, 1, 1);
  // DC 80 with qt[0]=1: every pixel is 80/8 = 10 (signed 8-bit mono)
  auto out = decode(m, 1, true, false, block(1, 80), 16);
  for (int i = 0; i < 64; ++i) CHECK(byte(out, i) == 10);
  // unsigned adds 128
  out = decode(m, 1, false, false, block(1, 80), 16);
  for (int i = 0; i < 64; ++i) CHECK(byte(out, i) == 138);
  // negative DC, saturation (DC*qt = 400 -> 50*... use big qt to exceed +127)
  out = decode(m, 1, true, false, block(1, -80), 16);
  for (int i = 0; i < 64; ++i) CHECK(static_cast<s8>(byte(out, i)) == -10);
  set_quant(m, 8, 8);
  out = decode(m, 1, true, false, block(1, 400), 16);  // 3200 clamps to 0x3ff in the RLE stage -> 127.9 -> 127
  for (int i = 0; i < 64; ++i) CHECK(byte(out, i) == 127);
  out = decode(m, 1, true, false, block(1, -400), 16);
  for (int i = 0; i < 64; ++i) CHECK(static_cast<s8>(byte(out, i)) == -128);
}

void test_ac_reference() {
  Machine m;
  set_quant(m, 2, 2);
  u32 seed = 12345;
  double worst = 0;
  for (int t = 0; t < 40; ++t) {
    int vals[64] = {};
    std::vector<Coef> ac;
    const int dc = static_cast<int>(lcg(seed) >> 16) % 61 - 30;
    vals[0] = dc * 2;  // qt[0] = 2
    int k = 0;
    while (true) {
      k += 1 + static_cast<int>(lcg(seed) >> 16) % 9;
      if (k > 63) break;
      const int v = static_cast<int>(lcg(seed) >> 16) % 21 - 10;
      if (v == 0) continue;
      ac.push_back({k, v});
      vals[k] = (v * 2 * 8 + 4) / 8;  // qscale 8: (v*qt*qscale+4)/8
    }
    auto out = decode(m, 1, true, false, block(8, dc, ac), 16);
    double ref[64];
    ref_idct(vals, ref);
    for (int i = 0; i < 64; ++i) {
      const double expect = std::fmax(-128.0, std::fmin(127.0, ref[i]));
      const double err = std::fabs(static_cast<s8>(byte(out, i)) - expect);
      worst = std::fmax(worst, err);
      CHECK(err <= kTol + 0.5);  // +0.5: the reference is not rounded
    }
  }
  std::printf("mdec: worst IDCT deviation from float reference: %.3f\n", worst);
}

void test_quant_tables() {
  Machine m;
  // luma-only table command leaves the chroma table untouched
  u32 w = 0x03030303;
  std::vector<u32> t{2u << 29 | 0};
  for (int i = 0; i < 16; ++i) t.push_back(w);
  set_quant(m, 1, 5);
  m.mdec.dma_write(t.data(), 17);
  // an AC coefficient at zigzag 1 with qscale 16: (v*qt*16+4)/8 = v*qt*2; qt[1]=3 -> coefficient 6v
  auto out = decode(m, 1, true, false, block(16, 0, {{1, 20}}), 16);
  int vals[64] = {};
  vals[1] = 20 * 3 * 2;
  double ref[64];
  ref_idct(vals, ref);
  for (int i = 0; i < 64; ++i) CHECK(std::fabs(static_cast<s8>(byte(out, i)) - std::fmax(-128, std::fmin(127, ref[i]))) <= kTol + 0.5);
  // chroma table (5) is used for Cr/Cb: Cr DC 10*5 = 50 -> 6.25 -> R = 8.7 -> 8; luma DC 0
  H h;
  append(h, block(1, 10));  // Cr
  append(h, block(1, 0));   // Cb
  for (int i = 0; i < 4; ++i) append(h, block(1, 0));
  auto px = decode(m, 2, true, false, h, 192);
  CHECK(static_cast<s8>(byte(px, 0)) == 8);  // R = 1.402 * 6
  CHECK(static_cast<s8>(byte(px, 1)) == -4);  // G = -0.7143 * 6 = -4.28 truncates to -4
  CHECK(static_cast<s8>(byte(px, 2)) == 0);
  // qscale 0: no quantisation, value*2, stored without zigzag: coefficient k is row-major
  set_quant(m, 1, 1);
  out = decode(m, 1, true, false, block(0, 4, {{1, 8}}), 16);
  int v2[64] = {};
  v2[0] = 8;
  v2[1] = 16;  // row-major index 1 == zigzag position 1 in the standard table
  double r2[64];
  ref_idct(v2, r2);
  for (int i = 0; i < 64; ++i) CHECK(std::fabs(static_cast<s8>(byte(out, i)) - std::fmax(-128, std::fmin(127, r2[i]))) <= kTol + 0.5);
}

// Cr/Cb DC are in units of 1/8 pixel, so DC = 8*c / qt[0] with qt = 1 -> c = DC/8.
H macroblock(int y1, int y2, int y3, int y4, int cr, int cb) {
  H h;
  append(h, block(1, cr));
  append(h, block(1, cb));
  append(h, block(1, y1));
  append(h, block(1, y2));
  append(h, block(1, y3));
  append(h, block(1, y4));
  return h;
}

void test_colour() {
  Machine m;
  set_quant(m, 1, 1);
  // neutral grey: Y=0 signed -> 0; unsigned -> 0x80
  auto out = decode(m, 2, false, false, macroblock(0, 0, 0, 0, 0, 0), 192);
  for (int i = 0; i < 768; ++i) CHECK(byte(out, i) == 0x80);
  // Y = +40 (DC 320) in block Y3 only (lower-left quadrant), unsigned
  out = decode(m, 2, false, false, macroblock(0, 0, 320, 0, 0, 0), 192);
  for (int y = 0; y < 16; ++y)
    for (int x = 0; x < 16; ++x)
      for (int c = 0; c < 3; ++c) CHECK(byte(out, (x + y * 16) * 3 + c) == (x < 8 && y >= 8 ? 0x80 + 40 : 0x80));
  // saturation: Y=+127 plus red chroma clamps to 127; Y=-128 plus negative chroma clamps to -128
  out = decode(m, 2, true, false, macroblock(504, 504, 504, 504, 400, -400), 192);
  // Y=63, Cr=50, Cb=-50: R = 63+70 = 133 -> 127; G = 63 + (17.2-35.7 = -18.5 -> trunc -18) = 45; B = 63 - 88 = -25
  CHECK(static_cast<s8>(byte(out, 0)) == 127);
  CHECK(static_cast<s8>(byte(out, 1)) == 45);
  CHECK(static_cast<s8>(byte(out, 2)) == -25);
  // pure red chroma, Y=0: Cr=64 (DC 512) -> R=89 G=-45 B=0, signed; unsigned xor 0x80
  out = decode(m, 2, true, false, macroblock(0, 0, 0, 0, 511, 0), 192);  // 511/8 = 63.875 -> 64 after rounding
  CHECK(static_cast<s8>(byte(out, 0)) == 89);
  CHECK(static_cast<s8>(byte(out, 1)) == -45);
  CHECK(static_cast<s8>(byte(out, 2)) == 0);
  out = decode(m, 2, false, false, macroblock(0, 0, 0, 0, 511, 0), 192);
  CHECK(byte(out, 0) == (89 ^ 0x80) && byte(out, 1) == (0xd3 ^ 0x80) && byte(out, 2) == 0x80);
  // blue: Cb=64 -> B=113 (1.772*64=113.4), G=-22 (-.3437*64 = -21.99 -> -21)
  out = decode(m, 2, true, false, macroblock(0, 0, 0, 0, 0, 511), 192);
  CHECK(static_cast<s8>(byte(out, 2)) == 113);
  CHECK(static_cast<s8>(byte(out, 1)) == -21);
  CHECK(static_cast<s8>(byte(out, 0)) == 0);
  // chroma is shared by 2x2 pixels: AC on Cr varies per chroma sample, so pixels (2n,2n+1) match
  H h;
  append(h, block(1, 0, {{1, 60}}));
  append(h, block(1, 0));
  for (int i = 0; i < 4; ++i) append(h, block(1, 0));
  out = decode(m, 2, true, false, h, 192);
  bool pair_ok = true, varies = false;
  for (int y = 0; y < 16; ++y)
    for (int x = 0; x < 16; x += 2) pair_ok &= byte(out, (x + y * 16) * 3) == byte(out, (x + 1 + y * 16) * 3);
  for (int x = 2; x < 16; x += 2) varies |= byte(out, x * 3) != byte(out, 0);
  CHECK(pair_ok);
  CHECK(varies);
}

void test_packing() {
  Machine m;
  set_quant(m, 1, 1);
  // 15-bit, unsigned, bit15 clear: grey 0x80 per channel -> 0x10 per 5-bit field
  auto out = decode(m, 3, false, false, macroblock(0, 0, 0, 0, 0, 0), 128);
  for (u32 w : out) CHECK(w == 0x42104210u);
  out = decode(m, 3, false, true, macroblock(0, 0, 0, 0, 0, 0), 128);
  for (u32 w : out) CHECK(w == 0xc210c210u);
  // left pixel in the low halfword: quadrant Y1/Y3 bright (+127 clamps) vs dark: Y1=+40 only
  out = decode(m, 3, false, false, macroblock(320, 0, 0, 0, 0, 0), 128);
  // 0x80+40 = 168 -> >>3 = 21 in R,G,B
  const u32 bright = 21 | 21 << 5 | 21 << 10;
  CHECK((out[0] & 0xffff) == bright && (out[0] >> 16) == bright);  // row 0, x=0,1
  CHECK((out[4] & 0xffff) == 0x4210);                               // x=8 is Y2 (dark)
  // 24-bit byte order is R,G,B and Y2 is dark
  out = decode(m, 2, false, false, macroblock(320, 0, 0, 0, 0, 0), 192);
  CHECK(byte(out, 0) == 168 && byte(out, 1) == 168 && byte(out, 2) == 168);
  CHECK(byte(out, 8 * 3) == 128);
  // 8-bit and 4-bit mono (unsigned): Y = +40 -> 168; 4-bit takes the top nibble, first pixel in the low nibble
  out = decode(m, 1, false, false, block(1, 320), 16);
  for (int i = 0; i < 64; ++i) CHECK(byte(out, i) == 168);
  out = decode(m, 0, false, false, block(1, 320), 8);
  for (u32 w : out) CHECK(w == 0xaaaaaaaau);
  // pixel order in 4-bit: AC pattern checked by comparing against the 8-bit decode
  auto a8 = decode(m, 1, false, false, block(1, 0, {{1, 100}}), 16);
  auto a4 = decode(m, 0, false, false, block(1, 0, {{1, 100}}), 8);
  bool same = true;
  for (int i = 0; i < 64; ++i) same &= ((a4[i / 8] >> (4 * (i % 8))) & 15) == byte(a8, i) >> 4;
  CHECK(same);
}

void test_status() {
  Machine m;
  CHECK(m.mdec.read(4, 4) == 0x80040000u);
  m.mdec.write(4, 4, 0x60000000u);  // enable both requests
  CHECK((m.mdec.read(4, 4) & (1u << 28)) != 0);
  CHECK((m.mdec.read(4, 4) & (1u << 27)) == 0);  // nothing to read
  set_quant(m, 1, 1);
  const std::vector<u32> w = words(macroblock(0, 0, 0, 0, 0, 0));
  m.mdec.write(0, 4, decode_cmd(3, false, true, static_cast<u32>(w.size())));
  u32 s = m.mdec.read(4, 4);
  CHECK((s & 0xffff) == w.size() - 1);
  CHECK((s & (1u << 29)) != 0);  // busy while parameters are outstanding
  CHECK(((s >> 23) & 0xf) == (3u << 2 | 1u));  // depth 3, unsigned, bit15
  m.mdec.dma_write(w.data(), 1);
  CHECK((m.mdec.read(4, 4) & 0xffff) == w.size() - 2);
  m.mdec.dma_write(w.data() + 1, static_cast<u32>(w.size() - 1));
  s = m.mdec.read(4, 4);
  CHECK((s & 0xffff) == 0xffff);
  CHECK((s & (1u << 29)) == 0);
  CHECK((s & (1u << 31)) == 0);  // output FIFO has data
  CHECK((s & (1u << 27)) != 0);  // data-out request
  CHECK(((s >> 16) & 7) == 0);   // outputting Y1
  // read the whole macroblock through the data register; the status then shows empty again
  for (int i = 0; i < 128; ++i) (void)m.mdec.read(0, 4);
  s = m.mdec.read(4, 4);
  CHECK((s & (1u << 31)) != 0 && (s & (1u << 27)) == 0 && ((s >> 16) & 7) == 4);
  // MDEC(0): low 16 bits reflected without "minus 1"
  m.mdec.write(0, 4, 0x1e000000u | 0x1234);
  s = m.mdec.read(4, 4);
  CHECK((s & 0xffff) == 0x1234 && ((s >> 23) & 0xf) == 0xf);
  // reset aborts a half-sent command
  m.mdec.write(0, 4, decode_cmd(2, true, false, 40));
  m.mdec.write(4, 4, 0x80000000u);
  CHECK(m.mdec.read(4, 4) == 0x80040000u);
  // after reset a new command word is accepted as a command, not as a parameter
  set_quant(m, 1, 1);
  auto out = decode(m, 1, true, false, block(1, 80), 16);
  CHECK(byte(out, 0) == 10);
}

void test_streams() {
  Machine m;
  set_quant(m, 1, 1);
  // three macroblocks with different luma, padded with FE00 up to a 32-word DMA block, sent whole vs. word by word
  H h;
  append(h, macroblock(80, 160, 240, 320, 0, 0));
  append(h, macroblock(-80, -160, -240, -320, 8, -8));
  append(h, macroblock(0, 0, 0, 0, 40, 40));
  while (h.size() < 64) h.push_back(0xfe00);
  const std::vector<u32> w = words(h);
  CHECK(w.size() == 32);
  m.mdec.write(0, 4, decode_cmd(2, true, false, 32));
  m.mdec.dma_write(w.data(), 32);
  std::vector<u32> whole(3 * 192);
  m.mdec.dma_read(whole.data(), 3 * 192);
  // the three macroblocks come out in order
  CHECK(static_cast<s8>(byte(whole, 0)) == 10);          // Y1 of mb 0
  CHECK(static_cast<s8>(byte(whole, 8 * 3)) == 20);      // Y2
  CHECK(static_cast<s8>(byte(whole, 8 * 16 * 3)) == 30);  // Y3
  CHECK(static_cast<s8>(byte(whole, (8 * 16 + 8) * 3)) == 40);  // Y4
  m.mdec.write(0, 4, decode_cmd(2, true, false, 32));
  std::vector<u32> split(3 * 192);
  for (u32 i = 0; i < 32; ++i) m.mdec.dma_write(w.data() + i, 1);
  // partial reads interleaved with a later command do not lose data
  m.mdec.dma_read(split.data(), 100);
  m.mdec.dma_read(split.data() + 100, 3 * 192 - 100);
  CHECK(whole == split);
  // the FIFO is exhausted: further reads return nothing new and the machine accepts a fresh command
  u32 extra = 0xdeadbeef;
  m.mdec.dma_read(&extra, 1);
  CHECK(extra == 0);
  // data register path equals the DMA path
  m.mdec.write(0, 4, decode_cmd(2, true, false, 32));
  for (u32 i = 0; i < 32; ++i) m.mdec.write(0, 4, w[i]);
  bool same = true;
  for (u32 i = 0; i < 3 * 192; ++i) same &= m.mdec.read(0, 4) == whole[i];
  CHECK(same);
  // a macroblock arriving split across commands' parameter words: 1 halfword at a time is tolerated by word granularity
  H one = macroblock(80, 80, 80, 80, 0, 0);
  const std::vector<u32> ow = words(one);
  m.mdec.write(0, 4, decode_cmd(2, true, false, static_cast<u32>(ow.size())));
  for (size_t i = 0; i + 1 < ow.size(); ++i) m.mdec.dma_write(&ow[i], 1);
  u32 s = m.mdec.read(4, 4);
  CHECK((s & (1u << 29)) != 0);  // still waiting for the last word
  m.mdec.dma_write(&ow.back(), 1);
  CHECK((m.mdec.read(4, 4) & (1u << 29)) == 0);
  std::vector<u32> o2(192);
  m.mdec.dma_read(o2.data(), 192);
  CHECK(static_cast<s8>(byte(o2, 0)) == 10);
}

void test_scale_table() {
  Machine m;
  set_quant(m, 1, 1);
  // a zero scale table yields black (signed 0); resetting to the standard values restores the image
  std::vector<u32> t(33, 0);
  t[0] = 3u << 29;
  m.mdec.dma_write(t.data(), 33);
  auto out = decode(m, 1, true, false, block(1, 80), 16);
  for (int i = 0; i < 64; ++i) CHECK(byte(out, i) == 0);
  // the standard table in 16-bit halves (psx-spx values)
  static const u16 std_tab[64] = {
      0x5A82, 0x5A82, 0x5A82, 0x5A82, 0x5A82, 0x5A82, 0x5A82, 0x5A82, 0x7D8A, 0x6A6D, 0x471C, 0x18F8, 0xE707, 0xB8E3, 0x9592, 0x8275,
      0x7641, 0x30FB, 0xCF04, 0x89BE, 0x89BE, 0xCF04, 0x30FB, 0x7641, 0x6A6D, 0xE707, 0x8275, 0xB8E3, 0x471C, 0x7D8A, 0x18F8, 0x9592,
      0x5A82, 0xA57D, 0xA57D, 0x5A82, 0x5A82, 0xA57D, 0xA57D, 0x5A82, 0x471C, 0x8275, 0x18F8, 0x6A6D, 0x9592, 0xE707, 0x7D8A, 0xB8E3,
      0x30FB, 0x89BE, 0x7641, 0xCF04, 0xCF04, 0x7641, 0x89BE, 0x30FB, 0x18F8, 0xB8E3, 0x6A6D, 0x8275, 0x7D8A, 0x9592, 0x471C, 0xE707};
  for (int i = 0; i < 32; ++i) t[1 + i] = std_tab[2 * i] | static_cast<u32>(std_tab[2 * i + 1]) << 16;
  m.mdec.dma_write(t.data(), 33);
  out = decode(m, 1, true, false, block(1, 80), 16);
  for (int i = 0; i < 64; ++i) CHECK(byte(out, i) == 10);
}

// The default (power-on) table must equal the psx-spx table, i.e. behave as the one uploaded above.
void test_default_scale() {
  Machine a;
  set_quant(a, 3, 3);
  H h = block(5, 30, {{1, 17}, {5, -9}, {20, 30}});
  auto x = decode(a, 1, true, false, h, 16);
  double ref[64];
  int vals[64] = {};
  vals[0] = 90;
  vals[1] = (17 * 3 * 5 + 4) / 8;
  vals[5] = (-9 * 3 * 5 + 4) / 8;
  vals[20] = (30 * 3 * 5 + 4) / 8;
  ref_idct(vals, ref);
  for (int i = 0; i < 64; ++i) CHECK(std::fabs(static_cast<s8>(byte(x, i)) - std::fmax(-128, std::fmin(127, ref[i]))) <= kTol + 0.5);
}

}  // namespace

int main() {
  test_dc_only();
  test_ac_reference();
  test_quant_tables();
  test_colour();
  test_packing();
  test_status();
  test_streams();
  test_scale_table();
  test_default_scale();
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("mdec: all tests passed");
  return 0;
}
