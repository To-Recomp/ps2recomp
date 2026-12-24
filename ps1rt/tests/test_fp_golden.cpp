// SPDX-License-Identifier: GPL-3.0-or-later
// What the PS1 player draws and plays must be the same bits on every build. The MDEC's colour conversion is the one floating point computation of
// ps1rt (the IDCT, the SPU and the GPU are integer); a compiler that contracts a*b+c into an FMA (-march=x86-64-v3 -mfma, arm64) or a C library that
// rounds the tables differently would change a movie frame. Synthetic, reproducible input; the hash of the output is compared with a fixed value. CI runs
// this test in a default build and in one with -march=x86-64-v3 -mfma. `FP_GOLDEN_PRINT=1` prints the values after a deliberate change. The SPU (ADPCM
// voices, envelopes, sweeps, noise, reverb) is hashed too: integer code, a regression guard for the mix.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "ps1rt/machine.hpp"

using namespace ps1rt;

static int g_failures = 0;

namespace {

struct Fnv {
  u64 h = 0xcbf29ce484222325ull;
  void u32v(u32 x) {
    for (int i = 0; i < 4; ++i) h = (h ^ ((x >> (8 * i)) & 0xff)) * 0x100000001b3ull;
  }
};

struct Rng {
  u64 s;
  u32 next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<u32>(s >> 16);
  }
  u32 below(u32 n) { return next() % n; }
};

bool g_print = false;

void expect(const char* what, u64 got, u64 want) {
  if (g_print) {
    std::printf("%s: 0x%016llx\n", what, static_cast<unsigned long long>(got));
    return;
  }
  if (got != want) {
    std::fprintf(stderr, "%s: hash %016llx, expected %016llx\n", what, static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
    ++g_failures;
  }
}

// ---- MDEC ---------------------------------------------------------------------------------------------------------
using H = std::vector<u16>;

// One compressed block: quantiser scale and DC, then `n` random AC coefficients with random run lengths, then the end marker.
void random_block(H& h, Rng& r, int qscale) {
  h.push_back(static_cast<u16>(qscale << 10 | (r.below(1024) & 0x3ff)));
  unsigned k = 0;
  const unsigned n = r.below(12);
  for (unsigned i = 0; i < n; ++i) {
    const unsigned run = r.below(6);
    if (k + run + 1 > 63) break;
    k += run + 1;
    h.push_back(static_cast<u16>(run << 10 | (r.below(1024) & 0x3ff)));
  }
  h.push_back(0xfe00);
}

u64 mdec_hash() {
  Machine m;
  Rng r{0x1badc0de5eedull};
  Fnv f;
  auto send_table = [&](u32 cmd, const std::vector<u32>& words) {
    std::vector<u32> t{cmd};
    t.insert(t.end(), words.begin(), words.end());
    m.mdec.dma_write(t.data(), static_cast<u32>(t.size()));
  };
  for (int round = 0; round < 24; ++round) {
    // Quantisation tables (random weights 1..63) every few rounds, the IDCT table stays the standard one.
    if (round % 4 == 0) {
      std::vector<u32> q;
      for (int i = 0; i < 32; ++i) q.push_back((1 + r.below(63)) | (1 + r.below(63)) << 8 | (1 + r.below(63)) << 16 | (1 + r.below(63)) << 24);
      send_table(2u << 29 | 1, q);
    }
    const unsigned out_depth = round % 2 ? 2 : 3;  // 24-bit and 15-bit colour
    const bool sgn = round % 5 == 0, bit15 = round % 7 == 0;
    H h;
    const int blocks = 6 * (2 + round % 3);  // whole macroblocks: Cr, Cb, Y0..Y3
    for (int b = 0; b < blocks; ++b) random_block(h, r, 1 + r.below(63));
    if (h.size() & 1) h.push_back(0xfe00);
    std::vector<u32> w;
    for (size_t i = 0; i < h.size(); i += 2) w.push_back(h[i] | static_cast<u32>(h[i + 1]) << 16);
    m.mdec.write(0, 4, 1u << 29 | out_depth << 27 | (sgn ? 1u << 26 : 0) | (bit15 ? 1u << 25 : 0) | static_cast<u32>(w.size()));
    m.mdec.dma_write(w.data(), static_cast<u32>(w.size()));
    const u32 words_per_mb = out_depth == 2 ? 192 : 128;
    std::vector<u32> out(words_per_mb * (blocks / 6));
    m.mdec.dma_read(out.data(), static_cast<u32>(out.size()));
    for (u32 x : out) f.u32v(x);
  }
  return f.h;
}

// Every chroma pair a macroblock can carry: Cr and Cb blocks holding only a DC value (quantiser table 8: the DC comes out of the IDCT unchanged) sweep the
// whole 9-bit range, luma flat. The colour conversion's float products and their sum land next to a whole number for 16 of the 262 144 pairs, where
// a fused multiply-add truncates the other way (e.g. Cb -239, Cr 101).
u64 mdec_chroma_hash() {
  Machine m;
  Fnv f;
  std::vector<u32> t{2u << 29 | 1};
  for (int i = 0; i < 32; ++i) t.push_back(0x08080808u);
  m.mdec.dma_write(t.data(), static_cast<u32>(t.size()));
  for (int cr = -256; cr < 256; ++cr)
    for (int cb = -256; cb < 256; ++cb) {
      H h;
      const int dc[6] = {cr, cb, 40, -60, 100, 0};
      for (int b = 0; b < 6; ++b) {
        h.push_back(static_cast<u16>(1 << 10 | (dc[b] & 0x3ff)));  // quantiser scale 1: the first coefficient is the DC times table entry 0
        h.push_back(0xfe00);
      }
      std::vector<u32> w;
      for (size_t i = 0; i < h.size(); i += 2) w.push_back(h[i] | static_cast<u32>(h[i + 1]) << 16);
      m.mdec.write(0, 4, 1u << 29 | 2u << 27 | static_cast<u32>(w.size()));  // 24-bit
      m.mdec.dma_write(w.data(), static_cast<u32>(w.size()));
      u32 out[192];
      m.mdec.dma_read(out, 192);
      for (int i = 0; i < 192; i += 5) f.u32v(out[i]);
    }
  return f.h;
}

// ---- SPU ----------------------------------------------------------------------------------------------------------
u64 spu_hash() {
  Machine m;
  Spu& s = m.spu;
  Rng r{0x5b0ull * 0x10001};
  constexpr u16 kOn = 0xc000;
  auto w = [&](u32 off, u32 v) { s.write(off, 2, v); };
  w(0x1aa, kOn);
  w(0x180, 0x3fff);
  w(0x182, 0x3fff);
  // 24 voices of random ADPCM blocks (looping), uploaded to sound RAM from 0x1000.
  std::vector<u8> ram(16 * 64);
  for (size_t i = 0; i < ram.size(); i += 16) {
    ram[i] = static_cast<u8>(r.below(5) << 4 | r.below(4));  // shift, filter
    ram[i + 1] = (i / 16) % 8 == 7 ? 3 : 0;                   // loop end / repeat every 8 blocks, so the voices never stop
    if ((i / 16) % 8 == 0) ram[i + 1] |= 4;
    for (int j = 2; j < 16; ++j) ram[i + j] = static_cast<u8>(r.next());
  }
  std::vector<u32> words(ram.size() / 4);
  std::memcpy(words.data(), ram.data(), ram.size());
  w(0x1aa, kOn);
  w(0x1a6, 0x1000 / 8);
  w(0x1aa, kOn | 0x20);
  s.dma_write(words.data(), static_cast<u32>(words.size()));
  w(0x1aa, kOn);
  for (unsigned v = 0; v < 24; ++v) {
    w(v * 0x10 + 0x00, 0x1000 + r.below(0x2fff));
    w(v * 0x10 + 0x02, 0x1000 + r.below(0x2fff));
    w(v * 0x10 + 0x04, 0x200 + r.below(0x1800));
    w(v * 0x10 + 0x06, (0x1000 + 128 * r.below(8)) / 8);
    w(v * 0x10 + 0x08, 0x8000 | r.below(0x7fff));
    w(v * 0x10 + 0x0a, r.below(0x10000));
  }
  w(0x188, 0xffff);
  w(0x18a, 0xff);
  w(0x198, 0x3333);  // reverb on some voices
  w(0x190, 0x0aaa);  // pitch modulation
  w(0x194, 0x0100);  // noise
  w(0x1a2, 0xe000);
  w(0x184, 0x3000);
  w(0x186, 0x3000);
  w(0x1aa, kOn | 0x80);  // reverb enabled
  for (u32 reg = 0x1c0; reg < 0x200; reg += 2) w(reg, r.below(0x7000));
  Fnv f;
  std::vector<s16> o(2 * 2000);
  for (int blk = 0; blk < 6; ++blk) {
    s.render(o.data(), 2000);
    for (size_t i = 0; i < o.size(); i += 2) f.u32v(static_cast<u16>(o[i]) | static_cast<u32>(static_cast<u16>(o[i + 1])) << 16);
  }
  return f.h;
}

}  // namespace

int main() {
  g_print = std::getenv("FP_GOLDEN_PRINT") != nullptr;
  expect("mdec", mdec_hash(), 0xea6fb785e5813784ull);
  expect("mdec chroma", mdec_chroma_hash(), 0xd8e29c53fec43c2eull);
  expect("spu", spu_hash(), 0x5073f188f53fd070ull);
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("all tests passed");
  return 0;
}
