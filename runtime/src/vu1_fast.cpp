// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 FMAC instructions on SSE2: the four lanes of ADD/SUB/MUL/MADD/MSUB/MAX/MINI (every operand form) in a handful of vector
// instructions, with the results and the MAC flags the scalar code in vu1_upper.cpp produces, bit for bit. That code takes each operand
// through fpu::in, computes in double precision and truncates with fpu::out; this does the same arithmetic two lanes at a time in
// __m128d and cuts the doubles to float bits with integer operations on their bit patterns (the same truncation, see fpu::out).
// tests/test_vu1_engines.cpp runs both on random programs and operands (denormals, huge values, exponent 255, cancellation) and
// compares everything.
#include "vu1.hpp"

#ifdef PS2RT_VU1_SSE

#include <emmintrin.h>

#include <atomic>
#include <cmath>

#include "ps2rt/fpu.hpp"

// The same arithmetic four lanes at a time on AVX2 where the CPU has it (x86-64 only): the double-precision operations are lane-wise
// IEEE operations either way, so the results and flags are the ones the SSE2 routines give, bit for bit (no FMA is enabled, so no
// multiply-add is ever fused). Selected at run time; vu1::force_sse2() turns it off for the tests that run both.
#if defined(__x86_64__) || defined(_M_X64)
#define PS2RT_VU1_AVX2 1
#include <immintrin.h>
#if defined(_MSC_VER)
#include <intrin.h>
#endif
#if defined(__GNUC__) || defined(__clang__)
#define PS2RT_AVX2_FN __attribute__((target("avx2")))
#else
#define PS2RT_AVX2_FN
#endif
#endif

namespace ps2rt::vu1 {
namespace {

enum class Src { Vec, X, Y, Z, W, Q, I };
enum class Kind { Add, Sub, Mul, Madd, Msub, Max, Mini };

inline __m128i set1_32(u32 v) { return _mm_set1_epi32(static_cast<int>(v)); }
inline __m128i set1_64(u64 v) { return _mm_set1_epi64x(static_cast<long long>(v)); }

alignas(16) const u32 kLaneMask[16][4] = {
    {0, 0, 0, 0},       {0, 0, 0, ~0u},       {0, 0, ~0u, 0},       {0, 0, ~0u, ~0u},       {0, ~0u, 0, 0},       {0, ~0u, 0, ~0u},
    {0, ~0u, ~0u, 0},   {0, ~0u, ~0u, ~0u},   {~0u, 0, 0, 0},       {~0u, 0, 0, ~0u},       {~0u, 0, ~0u, 0},     {~0u, 0, ~0u, ~0u},
    {~0u, ~0u, 0, 0},   {~0u, ~0u, 0, ~0u},   {~0u, ~0u, ~0u, 0},   {~0u, ~0u, ~0u, ~0u}};  // by the instruction's dest field (bit 3 = x)
constexpr unsigned kRev[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};  // reverses the four bits

inline __m128i mask_of(u32 dest) { return _mm_load_si128(reinterpret_cast<const __m128i*>(kLaneMask[dest & 15])); }

// fpu::in on four lanes: exponent 0 is a signed zero, exponent 255 is the largest finite value.
inline __m128i in_bits(__m128i b) {
  const __m128i e = _mm_and_si128(b, set1_32(0x7F800000u));
  const __m128i is0 = _mm_cmpeq_epi32(e, _mm_setzero_si128());
  const __m128i isinf = _mm_cmpeq_epi32(e, set1_32(0x7F800000u));
  const __m128i sgn = _mm_and_si128(b, set1_32(0x80000000u));
  __m128i r = _mm_andnot_si128(is0, b);
  r = _mm_or_si128(r, _mm_and_si128(is0, sgn));
  r = _mm_andnot_si128(isinf, r);
  return _mm_or_si128(r, _mm_and_si128(isinf, _mm_or_si128(sgn, set1_32(0x7F7FFFFFu))));
}

struct Dbl4 {
  __m128d lo, hi;  // lanes x,y and z,w
};
inline Dbl4 widen(__m128i bits) {
  const __m128 f = _mm_castsi128_ps(bits);
  return {_mm_cvtps_pd(f), _mm_cvtps_pd(_mm_movehl_ps(f, f))};
}

struct Out2 {
  __m128i bits;  // float bits in the low 32 bits of each 64-bit lane
  __m128d ovf, ufl;
};
// fpu::out on two lanes.
inline Out2 out2(__m128d r) {
  const __m128i rb = _mm_castpd_si128(r);
  const __m128i sign = _mm_and_si128(_mm_srli_epi64(rb, 32), set1_64(0x80000000ull));
  const __m128i mag = _mm_and_si128(rb, set1_64(0x7FFFFFFFFFFFFFFFull));
  const __m128d a = _mm_castsi128_pd(mag);
  const __m128d ovf = _mm_cmpgt_pd(a, _mm_set1_pd(3.4028234663852886e38));
  const __m128d small = _mm_cmplt_pd(a, _mm_set1_pd(1.1754943508222875e-38));  // below 2^-126: zero or denormal
  const __m128d ufl = _mm_and_pd(small, _mm_cmpneq_pd(a, _mm_setzero_pd()));
  __m128i res = _mm_sub_epi64(_mm_srli_epi64(mag, 29), set1_64(896ull << 23));
  res = _mm_andnot_si128(_mm_castpd_si128(small), res);
  res = _mm_andnot_si128(_mm_castpd_si128(ovf), res);
  res = _mm_or_si128(res, _mm_and_si128(_mm_castpd_si128(ovf), set1_64(0x7F7FFFFFull)));
  res = _mm_or_si128(res, sign);
  return {res, ovf, ufl};
}

inline __m128 pack_lo32(__m128i a, __m128i b) { return _mm_shuffle_ps(_mm_castsi128_ps(a), _mm_castsi128_ps(b), _MM_SHUFFLE(2, 0, 2, 0)); }
inline __m128 pack_mask(__m128d a, __m128d b) { return _mm_shuffle_ps(_mm_castpd_ps(a), _mm_castpd_ps(b), _MM_SHUFFLE(2, 0, 2, 0)); }

template <Src S>
inline __m128i operand_b(Core& c, const Core::Dec& d) {
  if constexpr (S == Src::Vec) return _mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.uft].w));
  else if constexpr (S == Src::X) return _mm_shuffle_epi32(_mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.uft].w)), _MM_SHUFFLE(0, 0, 0, 0));
  else if constexpr (S == Src::Y) return _mm_shuffle_epi32(_mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.uft].w)), _MM_SHUFFLE(1, 1, 1, 1));
  else if constexpr (S == Src::Z) return _mm_shuffle_epi32(_mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.uft].w)), _MM_SHUFFLE(2, 2, 2, 2));
  else if constexpr (S == Src::W) return _mm_shuffle_epi32(_mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.uft].w)), _MM_SHUFFLE(3, 3, 3, 3));
  else if constexpr (S == Src::Q) return _mm_set1_epi32(static_cast<int>(fpu::as_bits(c.read_q())));
  else return _mm_set1_epi32(static_cast<int>(fpu::as_bits(c.i)));
}

template <Kind K, Src S>
void fast_arith(Core& c, const Core::Dec& d) {
  constexpr bool kBroadcast = S >= Src::X && S <= Src::W;
  constexpr bool kFlags = K != Kind::Max && K != Kind::Mini;
  const u32 dest = d.udest;
  c.need_vf(d.ufs, dest);
  if constexpr (S == Src::Vec) c.need_vf(d.uft, dest);
  else if constexpr (kBroadcast) c.need_vf(d.uft, 8u >> (static_cast<int>(S) - 1));
  const __m128i araw = _mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.ufs].w));
  const __m128i braw = operand_b<S>(c, d);
  const __m128i ai = in_bits(araw), bi = in_bits(braw);
  __m128i resbits;
  u32 mac = 0;
  if constexpr (K == Kind::Max || K == Kind::Mini) {
    const __m128 fa = _mm_castsi128_ps(ai), fb = _mm_castsi128_ps(bi);
    const __m128 m = K == Kind::Max ? _mm_cmpgt_ps(fa, fb) : _mm_cmplt_ps(fa, fb);  // the winning operand's own bits
    const __m128i mi = _mm_castps_si128(m);
    resbits = _mm_or_si128(_mm_and_si128(mi, araw), _mm_andnot_si128(mi, braw));
  } else {
    const Dbl4 a = widen(ai), b = widen(bi);
    __m128d rl, rh;
    if constexpr (K == Kind::Add) { rl = _mm_add_pd(a.lo, b.lo); rh = _mm_add_pd(a.hi, b.hi); }
    else if constexpr (K == Kind::Sub) { rl = _mm_sub_pd(a.lo, b.lo); rh = _mm_sub_pd(a.hi, b.hi); }
    else if constexpr (K == Kind::Mul) { rl = _mm_mul_pd(a.lo, b.lo); rh = _mm_mul_pd(a.hi, b.hi); }
    else {
      const Dbl4 acc = widen(in_bits(_mm_loadu_si128(reinterpret_cast<const __m128i*>(c.acc))));
      const __m128d pl = _mm_mul_pd(a.lo, b.lo), ph = _mm_mul_pd(a.hi, b.hi);
      if constexpr (K == Kind::Madd) { rl = _mm_add_pd(acc.lo, pl); rh = _mm_add_pd(acc.hi, ph); }
      else { rl = _mm_sub_pd(acc.lo, pl); rh = _mm_sub_pd(acc.hi, ph); }
    }
    const Out2 ol = out2(rl), oh = out2(rh);
    resbits = _mm_castps_si128(pack_lo32(ol.bits, oh.bits));
    const __m128 rf = _mm_castsi128_ps(resbits);
    const unsigned dl = kRev[dest & 15];  // dest with x as bit 0
    const unsigned sign = static_cast<unsigned>(_mm_movemask_ps(rf));
    const unsigned zero = static_cast<unsigned>(_mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(_mm_and_si128(resbits, set1_32(0x7FFFFFFFu)), _mm_setzero_si128()))));
    const unsigned ufl = static_cast<unsigned>(_mm_movemask_ps(pack_mask(ol.ufl, oh.ufl)));
    const unsigned ovf = static_cast<unsigned>(_mm_movemask_ps(pack_mask(ol.ovf, oh.ovf)));
    mac = kRev[zero & dl] | (kRev[sign & dl] << 4) | (kRev[ufl & dl] << 8) | (kRev[ovf & dl] << 12);
  }
  _mm_store_ps(c.ures, _mm_castsi128_ps(resbits));
  c.umac = mac;
  c.uflags = kFlags;  // queued by commit_fast: the event's time is the cycle after the lower half's stalls
}

#ifdef PS2RT_VU1_AVX2
bool cpu_has_avx2() {
#if defined(__GNUC__) || defined(__clang__)
  __builtin_cpu_init();
  return __builtin_cpu_supports("avx2") != 0;
#elif defined(_MSC_VER)
  int info[4];
  __cpuid(info, 0);
  if (info[0] < 7) return false;
  __cpuid(info, 1);
  if (!(info[2] & (1 << 27)) || !(info[2] & (1 << 28))) return false;  // OSXSAVE and AVX
  if ((_xgetbv(0) & 6) != 6) return false;                              // the OS saves the YMM registers
  __cpuidex(info, 7, 0);
  return (info[1] & (1 << 5)) != 0;
#else
  return false;
#endif
}

struct Out4 {
  __m128i bits;       // the four float results
  unsigned ovf, ufl;  // bit i: lane i (x = bit 0)
};
// fpu::out on four lanes.
PS2RT_AVX2_FN inline Out4 out4(__m256d r) {
  const __m256i rb = _mm256_castpd_si256(r);
  const __m256i sign = _mm256_and_si256(_mm256_srli_epi64(rb, 32), _mm256_set1_epi64x(0x80000000ll));
  const __m256i mag = _mm256_and_si256(rb, _mm256_set1_epi64x(0x7FFFFFFFFFFFFFFFll));
  const __m256d a = _mm256_castsi256_pd(mag);
  const __m256d ovf = _mm256_cmp_pd(a, _mm256_set1_pd(3.4028234663852886e38), _CMP_GT_OQ);
  const __m256d small = _mm256_cmp_pd(a, _mm256_set1_pd(1.1754943508222875e-38), _CMP_LT_OQ);  // below 2^-126: zero or denormal
  const __m256d ufl = _mm256_and_pd(small, _mm256_cmp_pd(a, _mm256_setzero_pd(), _CMP_NEQ_UQ));
  __m256i res = _mm256_sub_epi64(_mm256_srli_epi64(mag, 29), _mm256_set1_epi64x(896ll << 23));
  res = _mm256_andnot_si256(_mm256_castpd_si256(small), res);
  res = _mm256_andnot_si256(_mm256_castpd_si256(ovf), res);
  res = _mm256_or_si256(res, _mm256_and_si256(_mm256_castpd_si256(ovf), _mm256_set1_epi64x(0x7F7FFFFFll)));
  res = _mm256_or_si256(res, sign);
  Out4 o;
  o.bits = _mm256_castsi256_si128(_mm256_permutevar8x32_epi32(res, _mm256_setr_epi32(0, 2, 4, 6, 0, 2, 4, 6)));
  o.ovf = static_cast<unsigned>(_mm256_movemask_pd(ovf));
  o.ufl = static_cast<unsigned>(_mm256_movemask_pd(ufl));
  return o;
}

template <Kind K, Src S>
PS2RT_AVX2_FN void fast_arith_avx2(Core& c, const Core::Dec& d) {
  constexpr bool kBroadcast = S >= Src::X && S <= Src::W;
  constexpr bool kFlags = K != Kind::Max && K != Kind::Mini;
  const u32 dest = d.udest;
  c.need_vf(d.ufs, dest);
  if constexpr (S == Src::Vec) c.need_vf(d.uft, dest);
  else if constexpr (kBroadcast) c.need_vf(d.uft, 8u >> (static_cast<int>(S) - 1));
  const __m128i araw = _mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.ufs].w));
  const __m128i braw = operand_b<S>(c, d);
  const __m128i ai = in_bits(araw), bi = in_bits(braw);
  __m128i resbits;
  u32 mac = 0;
  if constexpr (K == Kind::Max || K == Kind::Mini) {
    const __m128 fa = _mm_castsi128_ps(ai), fb = _mm_castsi128_ps(bi);
    const __m128 m = K == Kind::Max ? _mm_cmpgt_ps(fa, fb) : _mm_cmplt_ps(fa, fb);
    const __m128i mi = _mm_castps_si128(m);
    resbits = _mm_or_si128(_mm_and_si128(mi, araw), _mm_andnot_si128(mi, braw));
  } else {
    const __m256d a = _mm256_cvtps_pd(_mm_castsi128_ps(ai)), b = _mm256_cvtps_pd(_mm_castsi128_ps(bi));
    __m256d r;
    if constexpr (K == Kind::Add) r = _mm256_add_pd(a, b);
    else if constexpr (K == Kind::Sub) r = _mm256_sub_pd(a, b);
    else if constexpr (K == Kind::Mul) r = _mm256_mul_pd(a, b);
    else {
      const __m256d acc = _mm256_cvtps_pd(_mm_castsi128_ps(in_bits(_mm_loadu_si128(reinterpret_cast<const __m128i*>(c.acc)))));
      const __m256d p = _mm256_mul_pd(a, b);
      r = K == Kind::Madd ? _mm256_add_pd(acc, p) : _mm256_sub_pd(acc, p);
    }
    const Out4 o = out4(r);
    resbits = o.bits;
    const unsigned dl = kRev[dest & 15];
    const unsigned sign = static_cast<unsigned>(_mm_movemask_ps(_mm_castsi128_ps(resbits)));
    const unsigned zero = static_cast<unsigned>(_mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(_mm_and_si128(resbits, set1_32(0x7FFFFFFFu)), _mm_setzero_si128()))));
    mac = kRev[zero & dl] | (kRev[sign & dl] << 4) | (kRev[o.ufl & dl] << 8) | (kRev[o.ovf & dl] << 12);
  }
  _mm_store_ps(c.ures, _mm_castsi128_ps(resbits));
  c.umac = mac;
  c.uflags = kFlags;
}
#endif  // PS2RT_VU1_AVX2

// ITOF: the integer lanes as floats divided by 2^shift (a power of two: the multiplication by its inverse is the same result).
template <int Shift>
void fast_itof(Core& c, const Core::Dec& d) {
  c.need_vf(d.ufs, d.udest);
  const __m128i v = _mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.ufs].w));
  _mm_store_ps(c.ures, _mm_mul_ps(_mm_cvtepi32_ps(v), _mm_set1_ps(1.0f / static_cast<float>(1 << Shift))));
  c.umac = 0;
  c.uflags = false;
}

// FTOI: the lanes (as fpu::in reads them) times 2^shift, truncated toward zero and saturated to the 32 bit range.
inline __m128i ftoi_pair(__m128d x) {
  const __m128i r = _mm_cvttpd_epi32(x);  // out of range gives 0x80000000: right for the low end, the high end is set below
  const __m128i big = _mm_shuffle_epi32(_mm_castpd_si128(_mm_cmpge_pd(x, _mm_set1_pd(2147483647.0))), _MM_SHUFFLE(3, 3, 2, 0));
  return _mm_or_si128(_mm_andnot_si128(big, r), _mm_and_si128(big, _mm_set1_epi32(0x7FFFFFFF)));
}
template <int Shift>
void fast_ftoi(Core& c, const Core::Dec& d) {
  c.need_vf(d.ufs, d.udest);
  const Dbl4 x = widen(in_bits(_mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.ufs].w))));
  const __m128d scale = _mm_set1_pd(static_cast<double>(1 << Shift));
  const __m128i res = _mm_unpacklo_epi64(ftoi_pair(_mm_mul_pd(x.lo, scale)), ftoi_pair(_mm_mul_pd(x.hi, scale)));
  _mm_store_si128(reinterpret_cast<__m128i*>(c.ures), res);
  c.umac = 0;
  c.uflags = false;
}

void fast_abs(Core& c, const Core::Dec& d) {
  c.need_vf(d.ufs, d.udest);
  const __m128i v = _mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[d.ufs].w));
  _mm_store_si128(reinterpret_cast<__m128i*>(c.ures), _mm_and_si128(v, set1_32(0x7FFFFFFFu)));
  c.umac = 0;
  c.uflags = false;
}

// CLIP: x, y and z of fs against |w| of ft; two bits per axis, for the clip flag.
void fast_clip(Core& c, const Core::Dec& d) {
  c.need_vf(d.ufs, 0xE);
  c.need_vf(d.uft, 0x1);
  const double w = std::fabs(fpu::in(fpu::as_bits(c.vf[d.uft].f[3])));
  u32 bits = 0;
  for (int i = 0; i < 3; ++i) {
    const double x = fpu::in(fpu::as_bits(c.vf[d.ufs].f[i]));
    if (x > w) bits |= 1u << (2 * i);
    if (x < -w) bits |= 2u << (2 * i);
  }
  c.uclip = true;
  c.uclipbits = bits;
  c.umac = 0;
  c.uflags = false;
}

using FastFn = Core::FastFn;

std::atomic<bool> g_force_sse2{false};

struct FastTable {
  FastFn fn[7][7];
  FastTable() {
    fill<Kind::Add>(0); fill<Kind::Sub>(1); fill<Kind::Mul>(2); fill<Kind::Madd>(3); fill<Kind::Msub>(4); fill<Kind::Max>(5); fill<Kind::Mini>(6);
  }
  template <Kind K>
  void fill(int k) {
    fn[k][0] = &fast_arith<K, Src::Vec>; fn[k][1] = &fast_arith<K, Src::X>; fn[k][2] = &fast_arith<K, Src::Y>; fn[k][3] = &fast_arith<K, Src::Z>;
    fn[k][4] = &fast_arith<K, Src::W>; fn[k][5] = &fast_arith<K, Src::Q>; fn[k][6] = &fast_arith<K, Src::I>;
  }
};

#ifdef PS2RT_VU1_AVX2
struct FastTableAvx2 {
  FastFn fn[7][7];
  FastTableAvx2() {
    fill<Kind::Add>(0); fill<Kind::Sub>(1); fill<Kind::Mul>(2); fill<Kind::Madd>(3); fill<Kind::Msub>(4); fill<Kind::Max>(5); fill<Kind::Mini>(6);
  }
  template <Kind K>
  void fill(int k) {
    fn[k][0] = &fast_arith_avx2<K, Src::Vec>; fn[k][1] = &fast_arith_avx2<K, Src::X>; fn[k][2] = &fast_arith_avx2<K, Src::Y>;
    fn[k][3] = &fast_arith_avx2<K, Src::Z>; fn[k][4] = &fast_arith_avx2<K, Src::W>; fn[k][5] = &fast_arith_avx2<K, Src::Q>;
    fn[k][6] = &fast_arith_avx2<K, Src::I>;
  }
};
#endif

}  // namespace

// The vector routine for an FMAC instruction of kind k (0 add, 1 sub, 2 mul, 3 madd, 4 msub, 5 max, 6 mini) and operand form s (0
// vector, 1..4 x y z w, 5 Q, 6 I), or null (dest with no lane: the scalar code handles it).
Core::FastFn Core::fast_for(int k, int s, u32 dest) {
  static const FastTable table;
  if ((dest & 15) == 0) return nullptr;
#ifdef PS2RT_VU1_AVX2
  static const bool avx2 = cpu_has_avx2();
  if (avx2 && !g_force_sse2.load(std::memory_order_relaxed)) {
    static const FastTableAvx2 wide;
    return wide.fn[k][s];
  }
#endif
  return table.fn[k][s];
}

Core::FastFn Core::fast_special(int idx, u32 dest) {
  if ((dest & 15) == 0) return nullptr;  // no lane: the scalar code handles it
  switch (idx) {
    case 16: return &fast_itof<0>;
    case 17: return &fast_itof<4>;
    case 18: return &fast_itof<12>;
    case 19: return &fast_itof<15>;
    case 20: return &fast_ftoi<0>;
    case 21: return &fast_ftoi<4>;
    case 22: return &fast_ftoi<12>;
    case 23: return &fast_ftoi<15>;
    case 29: return &fast_abs;
    case 31: return &fast_clip;
    default: return nullptr;
  }
}

void force_sse2(bool on) { g_force_sse2.store(on, std::memory_order_relaxed); }
bool avx2_active() {
#ifdef PS2RT_VU1_AVX2
  static const bool avx2 = cpu_has_avx2();
  return avx2 && !g_force_sse2.load(std::memory_order_relaxed);
#else
  return false;
#endif
}

void Core::commit_fast(const Dec& d) {
  const bool flags = uflags;
  uflags = false;
  const bool clip = uclip;
  uclip = false;
  const __m128i m = mask_of(d.udest);
  const __m128i r = _mm_load_si128(reinterpret_cast<const __m128i*>(ures));
  if (d.uacc) {
    const __m128i old = _mm_loadu_si128(reinterpret_cast<const __m128i*>(acc));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(acc), _mm_or_si128(_mm_and_si128(m, r), _mm_andnot_si128(m, old)));
  } else if (d.ufd) {
    __m128i* p = reinterpret_cast<__m128i*>(vf[d.ufd].w);
    _mm_store_si128(p, _mm_or_si128(_mm_and_si128(m, r), _mm_andnot_si128(m, _mm_load_si128(p))));
    vf_written(d.ufd, d.udest);
  }
  if (flags) push_flag(0, umac, 0);
  if (clip) push_flag(1, uclipbits, 0);
}

}  // namespace ps2rt::vu1

#else  // no SSE2: the scalar code in vu1_upper.cpp does everything

namespace ps2rt::vu1 {
Core::FastFn Core::fast_for(int, int, u32) { return nullptr; }
Core::FastFn Core::fast_special(int, u32) { return nullptr; }
void Core::commit_fast(const Dec&) {}
}  // namespace ps2rt::vu1

#endif
