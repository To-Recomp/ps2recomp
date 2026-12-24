// SPDX-License-Identifier: GPL-3.0-or-later
// Floating point exposure of the PSP player: everything float that reaches the sound or the picture must give the same bits on every build. Each part
// runs on synthetic, reproducible input and compares a hash of the output bits with a fixed value, so a build that rounds differently (an FMA-contracting
// compiler: -march=x86-64-v3 -mfma, arm64; another C library's sin and pow) fails here instead of changing a player's output. CI runs this test in a
// default build and in one with -march=x86-64-v3 -mfma. `FP_GOLDEN_PRINT=1` prints the values to put into the table after a deliberate change.
//   * detmath: sin, cos, exp2, log2, pow, asin against the C library (accuracy) and as bits (portability);
//   * ATRAC3plus: dequantisation, power compensation, IMDCT, gain control, tones and the polyphase filter bank on random channel units;
//   * VFPU: transforms, dot products, scales and the transcendental unary operations.
// (The GE rasteriser has its own sweep, test_ge_golden; the H.264 decoder, SAS and the mixer are integer code with hashes in their tests.)
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "atrac3plus_internal.hpp"
#include "detmath.hpp"
#include "test_util.hpp"

using namespace psprt;

namespace {

struct Fnv {
  u64 h = 0xcbf29ce484222325ull;
  void bytes(const void* p, size_t n) {
    const u8* b = static_cast<const u8*>(p);
    for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 0x100000001b3ull;
  }
  void f32(float x) { bytes(&x, 4); }
  void u32v(u32 x) { bytes(&x, 4); }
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
  float unit() { return static_cast<float>(next() & 0xffffff) / 16777216.0f; }          // [0, 1)
  float sym() { return unit() * 2.0f - 1.0f; }                                          // [-1, 1)
};

struct Golden {
  const char* name;
  u64 hash;
};
const Golden kGolden[] = {
    {"detmath", 0xbd78bc1909f971d8ull},
    {"atrac3plus_float", 0x6bb1c72adb97ccacull},
    {"atrac3plus_pcm", 0xb02d8fd59fe210f0ull},
    {"vfpu", 0xe23ef9869fe5f407ull},
};

bool g_print = false;

void expect(const char* what, u64 got) {
  u64 want = 0;
  for (const Golden& g : kGolden)
    if (std::strcmp(g.name, what) == 0) want = g.hash;
  if (g_print) {
    std::printf("  {\"%s\", 0x%016llxull},\n", what, static_cast<unsigned long long>(got));
    return;
  }
  if (got != want) {
    std::fprintf(stderr, "%s: hash %016llx, expected %016llx\n", what, static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
    ++g_failures;
  }
}

// ---- detmath -----------------------------------------------------------------------------------------------------
void test_detmath() {
  double worst_sin = 0, worst_exp = 0, worst_log = 0, worst_pow = 0, worst_asin = 0;
  Fnv h;
  for (int i = -4000; i <= 4000; ++i) {
    const double x = i * 0.0173;  // up to +-69 rad: several turns
    worst_sin = std::max({worst_sin, std::fabs(detmath::sin(x) - std::sin(x)), std::fabs(detmath::cos(x) - std::cos(x))});
    const double e = i * 0.0025;
    worst_exp = std::max(worst_exp, std::fabs(detmath::exp2(e) / std::exp2(e) - 1));
    const double v = std::ldexp(1.0 + (i + 4000) * 0.000123, i / 400);
    worst_log = std::max(worst_log, std::fabs(detmath::log2(v) - std::log2(v)) / std::max(1.0, std::fabs(std::log2(v))));
    const double a = i / 4000.0;
    worst_asin = std::max(worst_asin, std::fabs(detmath::asin(a) - std::asin(a)));
    const double base = 0.001 + (i + 4000) * 0.00125, y = (i % 97) * 0.37 - 5;
    worst_pow = std::max(worst_pow, std::fabs(detmath::pow(base, y) / std::pow(base, y) - 1));
    h.f32(detmath::sinf(static_cast<float>(x)));
    h.f32(detmath::cosf(static_cast<float>(x)));
    h.f32(detmath::exp2f(static_cast<float>(e)));
    h.f32(detmath::log2f(static_cast<float>(v)));
    h.f32(detmath::asinf(static_cast<float>(a)));
    h.f32(detmath::powf(static_cast<float>(base), static_cast<float>(y)));
  }
  std::printf("detmath: worst |sin,cos| %.2g, exp2 %.2g, log2 %.2g, pow %.2g, asin %.2g\n", worst_sin, worst_exp, worst_log, worst_pow, worst_asin);
  CHECK(worst_sin < 4e-16);
  CHECK(worst_exp < 4e-16);
  CHECK(worst_log < 4e-16);
  CHECK(worst_pow < 1e-13);
  CHECK(worst_asin < 2e-15);
  // Exact where the exact answer is representable.
  CHECK(detmath::sin(0.0) == 0.0 && detmath::cos(0.0) == 1.0);
  CHECK(detmath::exp2(0.0) == 1.0 && detmath::exp2(10.0) == 1024.0 && detmath::exp2(-3.0) == 0.125);
  CHECK(detmath::log2(1.0) == 0.0 && detmath::log2(8.0) == 3.0 && detmath::log2(0.25) == -2.0);
  CHECK(detmath::pow(2.0, 6.0) == 64.0 && detmath::pow(2.0, -2.0) == 0.25 && detmath::pow(0.0, 3.0) == 0.0 && detmath::pow(5.0, 0.0) == 1.0);
  CHECK(detmath::pow(-2.0, 3.0) == -8.0 && std::isnan(detmath::pow(-2.0, 0.5)));
  CHECK(std::isinf(detmath::exp2(2000.0)) && detmath::exp2(-2000.0) == 0.0 && std::isnan(detmath::log2(-1.0)) && std::isinf(detmath::log2(0.0)));
  expect("detmath", h.h);
}

// ---- ATRAC3plus --------------------------------------------------------------------------------------------------
void randomise_unit(at3p::ChanUnitCtx& u, Rng& r, bool stereo) {
  u.unit_type = stereo ? at3p::kUnitStereo : at3p::kUnitMono;
  u.num_quant_units = u.used_quant_units = 32;
  u.num_subbands = u.num_coded_subbands = 16;
  u.mute_flag = 0;
  for (int sb = 0; sb < at3p::kSubbands; ++sb) {
    u.swap_channels[sb] = r.below(4) == 0;
    u.negate_coeffs[sb] = r.below(4) == 0;
  }
  at3p::WaveSynthParams* w = u.waves_info();
  w->tones_present = 1;
  w->amplitude_mode = static_cast<int>(r.below(2));
  for (int sb = 0; sb < at3p::kSubbands; ++sb) w->invert_phase[sb] = static_cast<u8>(r.below(4));
  for (at3p::WaveParam& p : w->waves) {
    p.freq_index = static_cast<int>(r.below(2048));
    p.amp_sf = static_cast<int>(r.below(64));
    p.amp_index = static_cast<int>(r.below(16));
    p.phase_index = static_cast<int>(r.below(64));
  }
  for (int ch = 0; ch < (stereo ? 2 : 1); ++ch) {
    at3p::ChanParams& c = u.channels[ch];
    for (int qu = 0; qu < 32; ++qu) {
      c.qu_wordlen[qu] = static_cast<int>(r.below(8));
      c.qu_sf_idx[qu] = static_cast<int>(r.below(64));
    }
    for (s16& s : c.spectrum) s = static_cast<s16>(static_cast<int>(r.below(15)) - 7);
    for (u8& p : c.power_levs) p = static_cast<u8>(r.below(16));
    for (int sb = 0; sb < at3p::kSubbands; ++sb) {
      c.wnd_shape()[sb] = static_cast<u8>(r.below(2));
      at3p::GainInfo& g = c.gain_data()[sb];
      g.num_points = r.below(3) == 0 ? static_cast<int>(r.below(8)) : 0;
      for (int i = 0; i < 7; ++i) {
        g.lev_code[i] = static_cast<int>(r.below(16));
        g.loc_code[i] = static_cast<int>(r.below(32));
      }
      at3p::WavesData& t = c.tones_info()[sb];
      t.num_wavs = static_cast<int>(r.below(4));
      t.start_index = sb * 3;
      for (at3p::WaveEnvelope* e : {&t.pend_env}) {
        e->has_start_point = static_cast<int>(r.below(2));
        e->has_stop_point = static_cast<int>(r.below(2));
        e->start_pos = static_cast<int>(r.below(32));
        e->stop_pos = static_cast<int>(r.below(32));
      }
    }
  }
}

void test_atrac3plus() {
  Fnv h, pcm;
  Rng r{0x5eed1234abcdull};
  for (int unit = 0; unit < 2; ++unit) {
    const bool stereo = unit == 1;
    const int nch = stereo ? 2 : 1;
    at3p::ChanUnitCtx* u = new at3p::ChanUnitCtx;
    at3p::init_chan_unit(*u);
    static float spec[2][at3p::kFrameSamples], out[2][at3p::kFrameSamples];
    for (int frame = 0; frame < 12; ++frame) {
      randomise_unit(*u, r, stereo);
      at3p::decode_residual_spectrum(*u, spec, nch);
      at3p::reconstruct_frame(*u, spec, nch, out);
      for (int ch = 0; ch < nch; ++ch)
        for (float x : out[ch]) {
          h.f32(x);
          const int s = static_cast<int>(std::lrintf(x * 32768.0f));
          pcm.u32v(static_cast<u32>(std::min(32767, std::max(-32768, s))));
        }
    }
    delete u;
  }
  // The transforms on their own, over sizes and window kinds.
  for (int n : {16, 32, 64, 128, 256}) {
    static float in[256], out[512];
    for (int round = 0; round < 6; ++round) {
      for (int i = 0; i < n; ++i) in[i] = r.sym() * 3.0f;
      at3p::imdct_full(in, out, n, 0.37f);
      for (int i = 0; i < 2 * n; ++i) h.f32(out[i]);
    }
  }
  for (int wind = 0; wind < 4; ++wind)
    for (int sb : {0, 1, 5, 14, 15}) {
      float in[128], out[256];
      for (float& x : in) x = r.sym() * 5.0f;
      at3p::imdct_subband(in, out, wind, sb);
      for (float x : out) h.f32(x);
    }
  expect("atrac3plus_float", h.h);
  expect("atrac3plus_pcm", pcm.h);
}

// ---- VFPU --------------------------------------------------------------------------------------------------------
void test_vfpu() {
  Env e;
  Cpu& c = e.c;
  Rng r{0x7777beefull};
  Fnv h;
  auto run = [&](u32 raw) { ops::vfpu(c, 0x08804000, raw); };
  auto randomise = [&](float scale) {
    for (float& v : c.v) v = r.sym() * scale;
  };
  for (int round = 0; round < 200; ++round) {
    randomise(round % 5 == 0 ? 400.0f : 3.0f);
    run(0xf188a48c);  // vtfm4.q C300, E100, C200
    run(0xf188848c);  // vtfm4.q C300, M100, C200
    run(0x64808084);  // vdot.q S100, C000, C000
    run(0x65048082);  // vscl.q C020, C000, S100
    for (int i = 0; i < 64; ++i) h.f32(c.v[i]);
  }
  // Unary operations on S003, the operand and the result: vrcp 10, vrsq 11, vsin 12, vcos 13, vexp2 14, vlog2 15, vsqrt 16, vasin 17, vnrcp 18, vnsin 1a, vrexp2 1c.
  for (u32 func : {0x10u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u, 0x1au, 0x1cu})
    for (int i = 0; i < 300; ++i) {
      float x = r.sym() * (func == 0x14 || func == 0x1c ? 20.0f : func == 0x12 || func == 0x13 || func == 0x1a ? 9.0f : 1.0f);
      if (func == 0x11 || func == 0x16 || func == 0x15) x = std::fabs(x) + 0.01f;
      c.v[3] = x;
      run(0xd0000000u | func << 16 | 0x6060);
      h.f32(c.v[3]);
    }
  expect("vfpu", h.h);
}

}  // namespace

int main() {
  g_print = std::getenv("FP_GOLDEN_PRINT") != nullptr;
  test_detmath();
  test_atrac3plus();
  test_vfpu();
  return finish();
}
