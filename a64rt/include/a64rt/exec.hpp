// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

// The semantics of every straight-line A64 instruction the decoder knows, as one function. Recompiled code calls it with the word known at
// compile time (`E<raw, pc>`, see below) so the compiler folds the dispatch away; the tests and any interpreter call it with a decoded word.
// Branches are not here: the generator turns them into C++ control flow (they are the only instructions that read the pc, apart from the
// pc-relative loads and adr/adrp, which receive it as an argument).

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include "a64rt/cpu.hpp"
#include "ps2recomp/a64.hpp"

#if defined(_MSC_VER)
#include <intrin.h>
#define A64RT_INLINE __forceinline
#else
#define A64RT_INLINE inline __attribute__((always_inline))
#endif

namespace a64rt {

namespace ex_detail {

using ps2recomp::a64::Insn;
using ps2recomp::a64::Op;

A64RT_INLINE u64 mask(bool sf) { return sf ? ~0ull : 0xffffffffull; }
A64RT_INLINE u64 gx(const Cpu& c, unsigned n) { return n == 31 ? 0 : c.x[n]; }                   // zero register
A64RT_INLINE u64 gs(const Cpu& c, unsigned n) { return n == 31 ? c.sp : c.x[n]; }                // stack pointer
A64RT_INLINE void sx(Cpu& c, unsigned n, u64 v) { if (n != 31) c.x[n] = v; }
A64RT_INLINE void ss(Cpu& c, unsigned n, u64 v) { if (n == 31) c.sp = v; else c.x[n] = v; }
A64RT_INLINE u64 rd_w(const Cpu& c, unsigned n, bool sf) { return gx(c, n) & mask(sf); }
A64RT_INLINE void wr_w(Cpu& c, unsigned n, u64 v, bool sf) { sx(c, n, v & mask(sf)); }

A64RT_INLINE bool cond_holds(const Cpu& c, unsigned cond) {
  bool r = false;
  switch (cond >> 1) {
    case 0: r = c.z; break;
    case 1: r = c.c; break;
    case 2: r = c.n; break;
    case 3: r = c.vf; break;
    case 4: r = c.c && !c.z; break;
    case 5: r = c.n == c.vf; break;
    case 6: r = c.n == c.vf && !c.z; break;
    default: r = true; break;
  }
  return (cond & 1) && cond != 15 ? !r : r;
}

A64RT_INLINE u64 add_flags(Cpu& c, u64 a, u64 b, unsigned carry, bool sf, bool set) {
  u64 r;
  bool cout, ov;
  if (sf) {
    r = a + b + carry;
    cout = r < a || (carry && r == a);
    ov = (~(a ^ b) & (a ^ r)) >> 63;
  } else {
    const u64 s = (a & 0xffffffffull) + (b & 0xffffffffull) + carry;
    r = s & 0xffffffffull;
    cout = s >> 32;
    ov = (~(a ^ b) & (a ^ r)) >> 31 & 1;
  }
  if (set) {
    c.n = sf ? (r >> 63) & 1 : (r >> 31) & 1;
    c.z = (r & mask(sf)) == 0;
    c.c = cout;
    c.vf = ov;
  }
  return r & mask(sf);
}

A64RT_INLINE u64 shift_val(u64 v, unsigned type, unsigned amt, bool sf) {
  const unsigned w = sf ? 64 : 32;
  v &= mask(sf);
  amt %= w;
  switch (type) {
    case 0: return (v << amt) & mask(sf);
    case 1: return v >> amt;
    case 2: {
      const i64 s = sf ? static_cast<i64>(v) : static_cast<i64>(static_cast<i32>(v));
      return static_cast<u64>(s >> amt) & mask(sf);
    }
    default: return amt == 0 ? v : (((v >> amt) | (v << (w - amt))) & mask(sf));
  }
}

A64RT_INLINE u64 extend_val(u64 v, unsigned opt, unsigned amt) {
  switch (opt) {
    case 0: v &= 0xff; break;
    case 1: v &= 0xffff; break;
    case 2: v &= 0xffffffffull; break;
    case 3: break;
    case 4: v = static_cast<u64>(static_cast<i64>(static_cast<std::int8_t>(v))); break;
    case 5: v = static_cast<u64>(static_cast<i64>(static_cast<std::int16_t>(v))); break;
    case 6: v = static_cast<u64>(static_cast<i64>(static_cast<i32>(v))); break;
    default: break;
  }
  return v << amt;
}

A64RT_INLINE u64 umulh(u64 a, u64 b) {
#if defined(_MSC_VER)
  return __umulh(a, b);
#else
  return static_cast<u64>((static_cast<unsigned __int128>(a) * b) >> 64);
#endif
}
A64RT_INLINE u64 smulh(u64 a, u64 b) {
#if defined(_MSC_VER)
  return static_cast<u64>(__mulh(static_cast<i64>(a), static_cast<i64>(b)));
#else
  return static_cast<u64>((static_cast<__int128>(static_cast<i64>(a)) * static_cast<i64>(b)) >> 64);
#endif
}

A64RT_INLINE unsigned clz_n(u64 v, unsigned w) {
  v &= (w == 64 ? ~0ull : 0xffffffffull);
  if (!v) return w;
  unsigned n = 0;
  for (u64 m = 1ull << (w - 1); !(v & m); m >>= 1) ++n;
  return n;
}

A64RT_INLINE u64 bswap_n(u64 v, unsigned bytes) {
  u64 r = 0;
  for (unsigned i = 0; i < bytes; ++i) r |= ((v >> (8 * i)) & 0xff) << (8 * (bytes - 1 - i));
  return r;
}

// ---- memory --------------------------------------------------------------------------------------------------------------------------

template <class T>
A64RT_INLINE T load(u64 a) {
  T v;
  std::memcpy(&v, reinterpret_cast<const void*>(a), sizeof v);
  return v;
}
template <class T>
A64RT_INLINE void store(u64 a, T v) {
  std::memcpy(reinterpret_cast<void*>(a), &v, sizeof v);
}

A64RT_INLINE u64 load_n(u64 a, unsigned size) {
  switch (size) {
    case 0: return load<u8>(a);
    case 1: return load<u16>(a);
    case 2: return load<u32>(a);
    default: return load<u64>(a);
  }
}
A64RT_INLINE void store_n(u64 a, u64 v, unsigned size) {
  switch (size) {
    case 0: store<u8>(a, static_cast<u8>(v)); break;
    case 1: store<u16>(a, static_cast<u16>(v)); break;
    case 2: store<u32>(a, static_cast<u32>(v)); break;
    default: store<u64>(a, v); break;
  }
}
A64RT_INLINE V load_v(u64 a, unsigned size) {
  V r;
  if (size == 4) {
    r.lo = load<u64>(a);
    r.hi = load<u64>(a + 8);
  } else {
    r.lo = load_n(a, size);
  }
  return r;
}
A64RT_INLINE void store_v(u64 a, const V& v, unsigned size) {
  if (size == 4) {
    store<u64>(a, v.lo);
    store<u64>(a + 8, v.hi);
  } else {
    store_n(a, v.lo, size);
  }
}

// atomics on guest memory (host atomics of the same width)
template <class T>
A64RT_INLINE std::atomic<T>& at(u64 a) {
  return *reinterpret_cast<std::atomic<T>*>(a);
}
A64RT_INLINE u64 atomic_load_n(u64 a, unsigned size) {
  switch (size) {
    case 0: return at<u8>(a).load(std::memory_order_seq_cst);
    case 1: return at<u16>(a).load(std::memory_order_seq_cst);
    case 2: return at<u32>(a).load(std::memory_order_seq_cst);
    default: return at<u64>(a).load(std::memory_order_seq_cst);
  }
}
A64RT_INLINE void atomic_store_n(u64 a, u64 v, unsigned size) {
  switch (size) {
    case 0: at<u8>(a).store(static_cast<u8>(v), std::memory_order_seq_cst); break;
    case 1: at<u16>(a).store(static_cast<u16>(v), std::memory_order_seq_cst); break;
    case 2: at<u32>(a).store(static_cast<u32>(v), std::memory_order_seq_cst); break;
    default: at<u64>(a).store(v, std::memory_order_seq_cst); break;
  }
}
// store-exclusive: succeeds when the location still holds the value the monitor saw
A64RT_INLINE bool atomic_cas_n(u64 a, u64 expect, u64 v, unsigned size) {
  switch (size) {
    case 0: { u8 e = static_cast<u8>(expect); return at<u8>(a).compare_exchange_strong(e, static_cast<u8>(v)); }
    case 1: { u16 e = static_cast<u16>(expect); return at<u16>(a).compare_exchange_strong(e, static_cast<u16>(v)); }
    case 2: { u32 e = static_cast<u32>(expect); return at<u32>(a).compare_exchange_strong(e, static_cast<u32>(v)); }
    default: { u64 e = expect; return at<u64>(a).compare_exchange_strong(e, v); }
  }
}

// ---- floating point ------------------------------------------------------------------------------------------------------------------

template <class F> A64RT_INLINE F fget(const Cpu& c, unsigned n);
template <> A64RT_INLINE float fget<float>(const Cpu& c, unsigned n) { float f; const u32 b = static_cast<u32>(c.v[n].lo); std::memcpy(&f, &b, 4); return f; }
template <> A64RT_INLINE double fget<double>(const Cpu& c, unsigned n) { double d; std::memcpy(&d, &c.v[n].lo, 8); return d; }
template <class F> A64RT_INLINE void fset(Cpu& c, unsigned n, F f);
template <> A64RT_INLINE void fset<float>(Cpu& c, unsigned n, float f) { u32 b; std::memcpy(&b, &f, 4); c.v[n].lo = b; c.v[n].hi = 0; }
template <> A64RT_INLINE void fset<double>(Cpu& c, unsigned n, double d) { std::memcpy(&c.v[n].lo, &d, 8); c.v[n].hi = 0; }

template <class F>
A64RT_INLINE F fmax_a64(F a, F b, bool num) {
  if (std::isnan(a) || std::isnan(b)) {
    if (num) {  // maxnm: a quiet NaN loses to a number
      if (std::isnan(a) && !std::isnan(b)) return b;
      if (std::isnan(b) && !std::isnan(a)) return a;
    }
    return std::isnan(a) ? a + a : b + b;  // propagate (quiets a signalling NaN)
  }
  if (a == b) return std::signbit(a) ? b : a;  // +0 beats -0
  return a > b ? a : b;
}
template <class F>
A64RT_INLINE F fmin_a64(F a, F b, bool num) {
  if (std::isnan(a) || std::isnan(b)) {
    if (num) {
      if (std::isnan(a) && !std::isnan(b)) return b;
      if (std::isnan(b) && !std::isnan(a)) return a;
    }
    return std::isnan(a) ? a + a : b + b;
  }
  if (a == b) return std::signbit(a) ? a : b;  // -0 beats +0
  return a < b ? a : b;
}

template <class F>
A64RT_INLINE void fcompare(Cpu& c, F a, F b) {
  if (std::isnan(a) || std::isnan(b)) { c.n = 0; c.z = 0; c.c = 1; c.vf = 1; }
  else if (a == b) { c.n = 0; c.z = 1; c.c = 1; c.vf = 0; }
  else if (a < b) { c.n = 1; c.z = 0; c.c = 0; c.vf = 0; }
  else { c.n = 0; c.z = 0; c.c = 1; c.vf = 0; }
}

// float -> integer with the given rounding, saturating; NaN gives 0
template <class F>
A64RT_INLINE u64 fp_to_int(F f, unsigned round, bool is_unsigned, bool sf, i64 fbits) {
  if (std::isnan(f)) return 0;
  long double v = static_cast<long double>(f);
  if (fbits) v = std::ldexp(v, static_cast<int>(fbits));
  long double r;
  switch (round) {
    case ps2recomp::a64::RoundP: r = std::ceil(v); break;
    case ps2recomp::a64::RoundM: r = std::floor(v); break;
    case ps2recomp::a64::RoundZ: r = std::trunc(v); break;
    case ps2recomp::a64::RoundA: r = std::round(v); break;
    default: r = std::nearbyint(v); break;
  }
  if (is_unsigned) {
    const long double hi = sf ? 18446744073709551615.0L : 4294967295.0L;
    if (r <= 0) return 0;
    if (r >= hi) return sf ? ~0ull : 0xffffffffull;
    return static_cast<u64>(r);
  }
  if (sf) {
    if (r >= 9223372036854775808.0L) return 0x7fffffffffffffffull;
    if (r <= -9223372036854775808.0L) return 0x8000000000000000ull;
    return static_cast<u64>(static_cast<i64>(r));
  }
  if (r >= 2147483648.0L) return 0x7fffffffull;
  if (r <= -2147483648.0L) return 0x80000000ull;
  return static_cast<u64>(static_cast<u32>(static_cast<i32>(r)));
}

A64RT_INLINE float half_to_float(u16 h) {
  const u32 s = (h >> 15) & 1, e = (h >> 10) & 0x1f, m = h & 0x3ff;
  float f;
  if (e == 0) f = std::ldexp(static_cast<float>(m), -24);
  else if (e == 31) f = m ? std::numeric_limits<float>::quiet_NaN() : std::numeric_limits<float>::infinity();
  else f = std::ldexp(static_cast<float>(m | 0x400), static_cast<int>(e) - 25);
  return s ? -f : f;
}
A64RT_INLINE u16 float_to_half(double d) {
  const bool neg = std::signbit(d);
  const u16 sign = neg ? 0x8000 : 0;
  if (std::isnan(d)) return sign | 0x7e00;
  d = std::fabs(d);
  if (std::isinf(d) || d >= 65520.0) return sign | 0x7c00;
  if (d < 6.103515625e-05) {  // subnormal half
    return sign | static_cast<u16>(std::nearbyint(std::ldexp(d, 24)));
  }
  int e;
  const double m = std::frexp(d, &e);  // d = m * 2^e, m in [0.5, 1)
  u32 mant = static_cast<u32>(std::nearbyint(std::ldexp(m, 11)));  // 11 bits with the hidden one
  int he = e - 1 + 15;
  if (mant == 0x800) { mant = 0x400; ++he; }
  if (he >= 31) return sign | 0x7c00;
  return sign | static_cast<u16>((he << 10) | (mant & 0x3ff));
}

// ---- the instruction -----------------------------------------------------------------------------------------------------------------

// An invalid operation (inf - inf, 0 * inf, sqrt of a negative ...) gives the default NaN, which on ARM is positive (x86 hardware makes a negative one);
// a NaN operand is propagated as the host does.
template <class F>
A64RT_INLINE F quiet(F r, bool operand_nan) {
  if (std::isnan(r) && !operand_nan) {
    if (sizeof(F) == 4) { const u32 b = 0x7fc00000u; F f; std::memcpy(&f, &b, 4); return f; }
    const u64 b = 0x7ff8000000000000ull;
    F f;
    std::memcpy(&f, &b, sizeof(F) < 8 ? sizeof(F) : 8);
    return f;
  }
  return r;
}

template <class F>
A64RT_INLINE void fp_arith2(Cpu& c, const Insn& i) {
  const F a = fget<F>(c, i.rn), b = fget<F>(c, i.rm);
  F r = 0;
  switch (i.aux) {
    case ps2recomp::a64::F2Mul: r = a * b; break;
    case ps2recomp::a64::F2Div: r = a / b; break;
    case ps2recomp::a64::F2Add: r = a + b; break;
    case ps2recomp::a64::F2Sub: r = a - b; break;
    case ps2recomp::a64::F2Max: r = fmax_a64(a, b, false); break;
    case ps2recomp::a64::F2Min: r = fmin_a64(a, b, false); break;
    case ps2recomp::a64::F2MaxNm: r = fmax_a64(a, b, true); break;
    case ps2recomp::a64::F2MinNm: r = fmin_a64(a, b, true); break;
    case ps2recomp::a64::F2NMul: r = -quiet<F>(a * b, std::isnan(a) || std::isnan(b)); break;  // the sign flip applies to a default NaN too
    default: r = std::fabs(a - b); break;  // fabd
  }
  fset<F>(c, i.rd, quiet<F>(r, std::isnan(a) || std::isnan(b)));
}

template <class F>
A64RT_INLINE void fp_arith1(Cpu& c, const Insn& i) {
  const F a = fget<F>(c, i.rn);
  F r = 0;
  switch (i.aux) {
    case ps2recomp::a64::F1Abs: r = std::fabs(a); break;
    case ps2recomp::a64::F1Neg: r = -a; break;
    case ps2recomp::a64::F1Sqrt: r = std::sqrt(a); break;
    case ps2recomp::a64::F1RIntP: r = std::ceil(a); break;
    case ps2recomp::a64::F1RIntM: r = std::floor(a); break;
    case ps2recomp::a64::F1RIntZ: r = std::trunc(a); break;
    case ps2recomp::a64::F1RIntA: r = std::round(a); break;
    default: r = std::nearbyint(a); break;  // n, x, i: to nearest even under the default rounding mode
  }
  fset<F>(c, i.rd, quiet<F>(r, std::isnan(a)));
}

template <class F>
A64RT_INLINE void fp_arith3(Cpu& c, const Insn& i) {
  const F n = fget<F>(c, i.rn), m = fget<F>(c, i.rm), a = fget<F>(c, i.ra);
  // fmadd a + n*m; fmsub a - n*m; fnmadd -a - n*m; fnmsub -a + n*m: the addend is negated when o1 (aux) is set, the product when o0 (sub) != o1
  const F prod_sign = (i.sub != (i.aux != 0)) ? F(-1) : F(1);
  const F add = i.aux ? -a : a;
  fset<F>(c, i.rd, quiet<F>(std::fma(prod_sign * n, m, add), std::isnan(n) || std::isnan(m) || std::isnan(a)));
}

template <class F>
A64RT_INLINE void fp_int_to_fp(Cpu& c, const Insn& i) {
  const u64 raw = gx(c, i.rn) & mask(i.sf);
  F r;
  if (i.imm == 0) {  // a plain conversion: one rounding
    r = i.aux ? (i.sf ? static_cast<F>(raw) : static_cast<F>(static_cast<u32>(raw))) : (i.sf ? static_cast<F>(static_cast<i64>(raw)) : static_cast<F>(static_cast<i32>(raw)));
  } else {  // fixed point: the exact value scaled by 2^-fbits, rounded once
    long double v;
    if (i.aux) v = static_cast<long double>(raw);
    else v = i.sf ? static_cast<long double>(static_cast<i64>(raw)) : static_cast<long double>(static_cast<i32>(raw));
    r = static_cast<F>(std::ldexp(v, -static_cast<int>(i.imm)));
  }
  fset<F>(c, i.rd, r);
}

template <Op O>
A64RT_INLINE void op(Cpu&, const Insn&, u64) {}  // branches, system and undefined instructions are the generator's business

template <>
A64RT_INLINE void op<Op::Nop>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  return;
}

template <>
A64RT_INLINE void op<Op::Adr>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  sx(c, rd, pc + static_cast<u64>(i.imm)); return;
}

template <>
A64RT_INLINE void op<Op::Adrp>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  sx(c, rd, (pc & ~0xfffull) + static_cast<u64>(i.imm)); return;
}

template <>
A64RT_INLINE void op<Op::Movz>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  wr_w(c, rd, static_cast<u64>(i.imm) << i.amount, sf); return;
}

template <>
A64RT_INLINE void op<Op::Movn>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  wr_w(c, rd, ~(static_cast<u64>(i.imm) << i.amount), sf); return;
}

template <>
A64RT_INLINE void op<Op::Movk>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 old = gx(c, rd);
      wr_w(c, rd, (old & ~(0xffffull << i.amount)) | (static_cast<u64>(i.imm) << i.amount), sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::AddSubImm>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 an = (rn == 31 ? c.sp : c.x[rn]) & mask(sf);
      const u64 b = static_cast<u64>(i.imm);
      u64 r;
      if (i.sub) r = add_flags(c, an, ~b & mask(sf), 1, sf, i.s);
      else r = add_flags(c, an, b, 0, sf, i.s);
      if (i.s) sx(c, rd, r);
      else ss(c, rd, r);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::AddSubShift>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 a = rd_w(c, rn, sf), b = shift_val(rd_w(c, rm, sf), i.shift, i.amount, sf);
      const u64 r = i.sub ? add_flags(c, a, ~b & mask(sf), 1, sf, i.s) : add_flags(c, a, b, 0, sf, i.s);
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::AddSubExt>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 an = (rn == 31 ? c.sp : c.x[rn]) & mask(sf);
      const u64 b = extend_val(gx(c, rm), i.ext, i.amount) & mask(sf);
      const u64 r = i.sub ? add_flags(c, an, ~b & mask(sf), 1, sf, i.s) : add_flags(c, an, b, 0, sf, i.s);
      if (i.s) wr_w(c, rd, r, sf);
      else ss(c, rd, r);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::AddSubCarry>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 a = rd_w(c, rn, sf), b = rd_w(c, rm, sf);
      const u64 r = i.sub ? add_flags(c, a, ~b & mask(sf), c.c, sf, i.s) : add_flags(c, a, b, c.c, sf, i.s);
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::LogicImm>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 a = rd_w(c, rn, sf), m = i.imm2;
      u64 r = i.opc == 1 ? (a | m) : (i.opc == 2 ? (a ^ m) : (a & m));
      r &= mask(sf);
      if (i.opc == 3) {
        c.n = sf ? r >> 63 : (r >> 31) & 1;
        c.z = r == 0;
        c.c = 0;
        c.vf = 0;
        sx(c, rd, r);
      } else {
        ss(c, rd, r);
      }
      return;
    }
}

template <>
A64RT_INLINE void op<Op::LogicShift>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 a = rd_w(c, rn, sf);
      u64 b = shift_val(rd_w(c, rm, sf), i.shift, i.amount, sf);
      if (i.aux) b = ~b & mask(sf);
      u64 r = i.opc == 1 ? (a | b) : (i.opc == 2 ? (a ^ b) : (a & b));
      r &= mask(sf);
      if (i.opc == 3) {
        c.n = sf ? r >> 63 : (r >> 31) & 1;
        c.z = r == 0;
        c.c = 0;
        c.vf = 0;
      }
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::Bitfield>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      using ps2recomp::a64::detail::bit_masks;
      u64 wmask = 0, tmask = 0;
      const unsigned w = sf ? 64 : 32;
      bit_masks(sf ? 1 : 0, static_cast<unsigned>(i.imm2), static_cast<unsigned>(i.imm), false, w, wmask, tmask);
      const unsigned R = static_cast<unsigned>(i.imm), S = static_cast<unsigned>(i.imm2);
      const u64 src = rd_w(c, rn, sf);
      const u64 rot = R == 0 ? src : (((src >> R) | (src << (w - R))) & mask(sf));
      const u64 bot = rot & wmask;
      u64 r;
      if (i.opc == 0) {  // sbfm
        const u64 top = ((src >> S) & 1) ? mask(sf) : 0;
        r = (top & ~tmask) | (bot & tmask);
      } else if (i.opc == 2) {  // ubfm
        r = bot & tmask;
      } else {  // bfm
        const u64 dst = rd_w(c, rd, sf);
        const u64 b2 = (dst & ~wmask) | (rot & wmask);
        r = (dst & ~tmask) | (b2 & tmask);
      }
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::Extr>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const unsigned lsb = static_cast<unsigned>(i.imm);
      const u64 hi = rd_w(c, rn, sf), lo = rd_w(c, rm, sf);
      u64 r;
      if (sf) r = lsb == 0 ? lo : ((lo >> lsb) | (hi << (64 - lsb)));
      else r = ((((hi << 32) | lo) >> lsb) & 0xffffffffull);
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::ShiftVar>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  wr_w(c, rd, shift_val(rd_w(c, rn, sf), i.shift, static_cast<unsigned>(rd_w(c, rm, sf)) & (sf ? 63 : 31), sf), sf); return;
}

template <>
A64RT_INLINE void op<Op::Madd>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 p = rd_w(c, rn, sf) * rd_w(c, rm, sf), a = rd_w(c, ra, sf);
      wr_w(c, rd, i.sub ? a - p : a + p, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::MaddL>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 a = gx(c, ra);
      u64 p;
      if (i.aux) p = static_cast<u64>(static_cast<u32>(gx(c, rn))) * static_cast<u64>(static_cast<u32>(gx(c, rm)));
      else p = static_cast<u64>(static_cast<i64>(static_cast<i32>(gx(c, rn))) * static_cast<i64>(static_cast<i32>(gx(c, rm))));
      sx(c, rd, i.sub ? a - p : a + p);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::MulH>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  sx(c, rd, i.aux ? umulh(gx(c, rn), gx(c, rm)) : smulh(gx(c, rn), gx(c, rm))); return;
}

template <>
A64RT_INLINE void op<Op::Div>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 a = rd_w(c, rn, sf), b = rd_w(c, rm, sf);
      u64 r;
      if (b == 0) r = 0;
      else if (i.aux) {
        if (sf) {
          const i64 x = static_cast<i64>(a), y = static_cast<i64>(b);
          r = (x == std::numeric_limits<i64>::min() && y == -1) ? a : static_cast<u64>(x / y);
        } else {
          const i32 x = static_cast<i32>(a), y = static_cast<i32>(b);
          r = (x == std::numeric_limits<i32>::min() && y == -1) ? a : static_cast<u64>(static_cast<u32>(x / y));
        }
      } else r = a / b;
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::CondSel>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 a = rd_w(c, rn, sf), b = rd_w(c, rm, sf);
      u64 r;
      if (cond_holds(c, i.cond)) r = a;
      else switch (i.aux) {
        case 0: r = b; break;
        case 1: r = b + 1; break;
        case 2: r = ~b; break;
        default: r = 0 - b; break;
      }
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::CondCmp>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      if (cond_holds(c, i.cond)) {
        const u64 a = rd_w(c, rn, sf), b = i.aux ? static_cast<u64>(rm) : rd_w(c, rm, sf);
        if (i.sub) add_flags(c, a, ~b & mask(sf), 1, sf, true);
        else add_flags(c, a, b, 0, sf, true);
      } else {
        c.n = (i.imm2 >> 3) & 1;
        c.z = (i.imm2 >> 2) & 1;
        c.c = (i.imm2 >> 1) & 1;
        c.vf = i.imm2 & 1;
      }
      return;
    }
}

template <>
A64RT_INLINE void op<Op::Clz>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  wr_w(c, rd, clz_n(rd_w(c, rn, sf), sf ? 64 : 32), sf); return;
}

template <>
A64RT_INLINE void op<Op::Cls>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const unsigned w = sf ? 64 : 32;
      const u64 raw = rd_w(c, rn, sf);
      // x ^ (x >> 1, arithmetic): a set bit marks a change from the bit above; the sign bit becomes 0 and is not counted
      const u64 v = sf ? static_cast<u64>(static_cast<i64>(raw) ^ (static_cast<i64>(raw) >> 1))
                       : static_cast<u64>(static_cast<u32>(static_cast<i32>(raw) ^ (static_cast<i32>(raw) >> 1)));
      wr_w(c, rd, clz_n(v, w) - 1, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::Rbit>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const unsigned w = sf ? 64 : 32;
      const u64 v = rd_w(c, rn, sf);
      u64 r = 0;
      for (unsigned b = 0; b < w; ++b) r |= ((v >> b) & 1) << (w - 1 - b);
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::Rev>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 v = rd_w(c, rn, sf);
      u64 r = 0;
      if (i.aux == 0) {  // rev16
        for (unsigned h = 0; h < (sf ? 4u : 2u); ++h) r |= bswap_n((v >> (16 * h)) & 0xffff, 2) << (16 * h);
      } else if (i.aux == 1) {  // rev32
        for (unsigned h = 0; h < (sf ? 2u : 1u); ++h) r |= bswap_n((v >> (32 * h)) & 0xffffffffull, 4) << (32 * h);
      } else {
        r = bswap_n(v, sf ? 8 : 4);
      }
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::Crc32>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      u32 crc = static_cast<u32>(gx(c, rn));
      const u64 data = gx(c, rm);
      const u32 poly = i.aux ? 0x82f63b78u : 0xedb88320u;
      const unsigned bytes = 1u << i.size;
      for (unsigned b = 0; b < bytes; ++b) {
        crc ^= static_cast<u32>((data >> (8 * b)) & 0xff);
        for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ ((crc & 1) ? poly : 0);
      }
      sx(c, rd, crc);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::LoadStore>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 base = gs(c, rn);
      u64 ea;
      switch (i.mode) {
        case 0: ea = base + static_cast<u64>(i.imm); break;
        case 1: ea = base; break;
        case 2: ea = base + static_cast<u64>(i.imm); break;
        default: ea = base + extend_val(gx(c, rm), i.ext, i.amount); break;
      }
      if (i.load) {
        if (i.fp) {
          c.v[rd] = load_v(ea, i.size);
        } else {
          u64 v = load_n(ea, i.size);
          if (i.sgn) {
            const unsigned bitsz = 8u << i.size;
            if (bitsz < 64 && (v >> (bitsz - 1)) & 1) v |= ~0ull << bitsz;
            if (i.sgn == 2) v &= 0xffffffffull;
          }
          sx(c, rd, v);
        }
      } else {
        if (i.fp) store_v(ea, c.v[rd], i.size);
        else store_n(ea, gx(c, rd), i.size);
      }
      if (i.mode == 1) ss(c, rn, base + static_cast<u64>(i.imm));
      else if (i.mode == 2) ss(c, rn, ea);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::LoadLit>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 ea = pc + static_cast<u64>(i.imm);
      if (i.fp) c.v[rd] = load_v(ea, i.size);
      else {
        u64 v = load_n(ea, i.size);
        if (i.aux) v = static_cast<u64>(static_cast<i64>(static_cast<i32>(v)));
        sx(c, rd, v);
      }
      return;
    }
}

template <>
A64RT_INLINE void op<Op::LoadStorePair>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 base = gs(c, rn);
      const u64 ea = i.mode == 1 ? base : base + static_cast<u64>(i.imm);
      const u64 step = 1ull << i.size;
      if (i.load) {
        if (i.fp) {
          const V a = load_v(ea, i.size), b = load_v(ea + step, i.size);
          c.v[rd] = a;
          c.v[ra] = b;
        } else {
          u64 a = load_n(ea, i.size), b = load_n(ea + step, i.size);
          if (i.aux) {
            a = static_cast<u64>(static_cast<i64>(static_cast<i32>(a)));
            b = static_cast<u64>(static_cast<i64>(static_cast<i32>(b)));
          }
          sx(c, rd, a);
          sx(c, ra, b);
        }
      } else if (i.fp) {
        const V a = c.v[rd], b = c.v[ra];
        store_v(ea, a, i.size);
        store_v(ea + step, b, i.size);
      } else {
        const u64 a = gx(c, rd), b = gx(c, ra);
        store_n(ea, a, i.size);
        store_n(ea + step, b, i.size);
      }
      if (i.mode == 1) ss(c, rn, base + static_cast<u64>(i.imm));
      else if (i.mode == 2) ss(c, rn, ea);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::LoadStoreEx>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const u64 ea = gs(c, rn);
      switch (i.aux) {
        case 0: case 1: {
          const u64 v = atomic_load_n(ea, i.size);
          c.ex_addr = ea;
          c.ex_val = v;
          c.ex_size = i.size;
          sx(c, rd, v);
          return;
        }
        case 2: case 3: {
          bool ok = false;
          if (c.ex_addr == ea && c.ex_size == i.size) ok = atomic_cas_n(ea, c.ex_val, gx(c, rd), i.size);
          c.ex_addr = 0;
          sx(c, ra, ok ? 0 : 1);
          return;
        }
        case 4: sx(c, rd, atomic_load_n(ea, i.size)); return;
        default: atomic_store_n(ea, gx(c, rd), i.size); return;
      }
    }
}

template <>
A64RT_INLINE void op<Op::FMovImm>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  if (i.fp_type == 0) { c.v[rd].lo = i.imm2 & 0xffffffffull; } else c.v[rd].lo = i.imm2; c.v[rd].hi = 0; return;
}

template <>
A64RT_INLINE void op<Op::FMovReg>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  c.v[rd] = V{c.v[rn].lo & (i.fp_type == 0 ? 0xffffffffull : (i.fp_type == 3 ? 0xffffull : ~0ull)), 0}; return;
}

template <>
A64RT_INLINE void op<Op::FMovToGen>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  sx(c, rd, sf ? c.v[rn].lo : (c.v[rn].lo & 0xffffffffull)); return;
}

template <>
A64RT_INLINE void op<Op::FMovFromGen>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  c.v[rd] = V{sf ? gx(c, rn) : (gx(c, rn) & 0xffffffffull), 0}; return;
}

template <>
A64RT_INLINE void op<Op::FArith1>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  if (i.fp_type == 0) fp_arith1<float>(c, i); else fp_arith1<double>(c, i);
      return;
}

template <>
A64RT_INLINE void op<Op::FArith2>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  if (i.fp_type == 0) fp_arith2<float>(c, i); else fp_arith2<double>(c, i);
      return;
}

template <>
A64RT_INLINE void op<Op::FArith3>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  if (i.fp_type == 0) fp_arith3<float>(c, i); else fp_arith3<double>(c, i);
      return;
}

template <>
A64RT_INLINE void op<Op::FCmp>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  if (i.fp_type == 0) fcompare<float>(c, fget<float>(c, rn), i.aux ? 0.0f : fget<float>(c, rm));
      else fcompare<double>(c, fget<double>(c, rn), i.aux ? 0.0 : fget<double>(c, rm));
      return;
}

template <>
A64RT_INLINE void op<Op::FCCmp>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  if (cond_holds(c, i.cond)) {
        if (i.fp_type == 0) fcompare<float>(c, fget<float>(c, rn), fget<float>(c, rm));
        else fcompare<double>(c, fget<double>(c, rn), fget<double>(c, rm));
      } else {
        c.n = (i.imm2 >> 3) & 1;
        c.z = (i.imm2 >> 2) & 1;
        c.c = (i.imm2 >> 1) & 1;
        c.vf = i.imm2 & 1;
      }
      return;
}

template <>
A64RT_INLINE void op<Op::FCondSel>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      const V src = cond_holds(c, i.cond) ? c.v[rn] : c.v[rm];
      c.v[rd] = V{src.lo & (i.fp_type == 0 ? 0xffffffffull : ~0ull), 0};
      return;
    }
}

template <>
A64RT_INLINE void op<Op::FCvtPrec>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      double d;
      if (i.fp_type == 0) d = fget<float>(c, rn);
      else if (i.fp_type == 1) d = fget<double>(c, rn);
      else d = half_to_float(static_cast<u16>(c.v[rn].lo));
      if (i.aux == 0) fset<float>(c, rd, static_cast<float>(d));
      else if (i.aux == 1) fset<double>(c, rd, d);
      else c.v[rd] = V{float_to_half(d), 0};
      return;
    }
}

template <>
A64RT_INLINE void op<Op::VIntToFp>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      if (i.fp_type == 0) {
        const u32 raw = static_cast<u32>(c.v[rn].lo);
        fset<float>(c, rd, i.aux ? static_cast<float>(raw) : static_cast<float>(static_cast<i32>(raw)));
      } else {
        const u64 raw = c.v[rn].lo;
        fset<double>(c, rd, i.aux ? static_cast<double>(raw) : static_cast<double>(static_cast<i64>(raw)));
      }
      return;
    }
}

template <>
A64RT_INLINE void op<Op::VFpToInt>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      if (i.fp_type == 0) c.v[rd] = V{fp_to_int<float>(fget<float>(c, rn), ps2recomp::a64::RoundZ, i.sub, false, 0) & 0xffffffffull, 0};
      else c.v[rd] = V{fp_to_int<double>(fget<double>(c, rn), ps2recomp::a64::RoundZ, i.sub, true, 0), 0};
      return;
    }
}

template <>
A64RT_INLINE void op<Op::IntToFp>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  if (i.fp_type == 0) fp_int_to_fp<float>(c, i); else fp_int_to_fp<double>(c, i);
      return;
}

template <>
A64RT_INLINE void op<Op::FpToInt>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  {
      u64 r;
      const i64 fb = i.imm;
      if (i.fp_type == 0) r = fp_to_int<float>(fget<float>(c, rn), i.aux, i.sub, sf, fb);
      else r = fp_to_int<double>(fget<double>(c, rn), i.aux, i.sub, sf, fb);
      wr_w(c, rd, r, sf);
      return;
    }
}

template <>
A64RT_INLINE void op<Op::Movi>(Cpu& c, const Insn& i, u64 pc) {
  (void)pc;
  [[maybe_unused]] const bool sf = i.sf;
  [[maybe_unused]] const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  c.v[rd] = V{i.imm2, i.aux ? i.imm2 : 0}; return;
}

A64RT_INLINE void exec(Cpu& c, const Insn& i, u64 pc) {
  switch (i.op) {
    case Op::Nop: op<Op::Nop>(c, i, pc); return;
    case Op::Adr: op<Op::Adr>(c, i, pc); return;
    case Op::Adrp: op<Op::Adrp>(c, i, pc); return;
    case Op::Movz: op<Op::Movz>(c, i, pc); return;
    case Op::Movn: op<Op::Movn>(c, i, pc); return;
    case Op::Movk: op<Op::Movk>(c, i, pc); return;
    case Op::AddSubImm: op<Op::AddSubImm>(c, i, pc); return;
    case Op::AddSubShift: op<Op::AddSubShift>(c, i, pc); return;
    case Op::AddSubExt: op<Op::AddSubExt>(c, i, pc); return;
    case Op::AddSubCarry: op<Op::AddSubCarry>(c, i, pc); return;
    case Op::LogicImm: op<Op::LogicImm>(c, i, pc); return;
    case Op::LogicShift: op<Op::LogicShift>(c, i, pc); return;
    case Op::Bitfield: op<Op::Bitfield>(c, i, pc); return;
    case Op::Extr: op<Op::Extr>(c, i, pc); return;
    case Op::ShiftVar: op<Op::ShiftVar>(c, i, pc); return;
    case Op::Madd: op<Op::Madd>(c, i, pc); return;
    case Op::MaddL: op<Op::MaddL>(c, i, pc); return;
    case Op::MulH: op<Op::MulH>(c, i, pc); return;
    case Op::Div: op<Op::Div>(c, i, pc); return;
    case Op::CondSel: op<Op::CondSel>(c, i, pc); return;
    case Op::CondCmp: op<Op::CondCmp>(c, i, pc); return;
    case Op::Clz: op<Op::Clz>(c, i, pc); return;
    case Op::Cls: op<Op::Cls>(c, i, pc); return;
    case Op::Rbit: op<Op::Rbit>(c, i, pc); return;
    case Op::Rev: op<Op::Rev>(c, i, pc); return;
    case Op::Crc32: op<Op::Crc32>(c, i, pc); return;
    case Op::LoadStore: op<Op::LoadStore>(c, i, pc); return;
    case Op::LoadLit: op<Op::LoadLit>(c, i, pc); return;
    case Op::LoadStorePair: op<Op::LoadStorePair>(c, i, pc); return;
    case Op::LoadStoreEx: op<Op::LoadStoreEx>(c, i, pc); return;
    case Op::FMovImm: op<Op::FMovImm>(c, i, pc); return;
    case Op::FMovReg: op<Op::FMovReg>(c, i, pc); return;
    case Op::FMovToGen: op<Op::FMovToGen>(c, i, pc); return;
    case Op::FMovFromGen: op<Op::FMovFromGen>(c, i, pc); return;
    case Op::FArith1: op<Op::FArith1>(c, i, pc); return;
    case Op::FArith2: op<Op::FArith2>(c, i, pc); return;
    case Op::FArith3: op<Op::FArith3>(c, i, pc); return;
    case Op::FCmp: op<Op::FCmp>(c, i, pc); return;
    case Op::FCCmp: op<Op::FCCmp>(c, i, pc); return;
    case Op::FCondSel: op<Op::FCondSel>(c, i, pc); return;
    case Op::FCvtPrec: op<Op::FCvtPrec>(c, i, pc); return;
    case Op::VIntToFp: op<Op::VIntToFp>(c, i, pc); return;
    case Op::VFpToInt: op<Op::VFpToInt>(c, i, pc); return;
    case Op::IntToFp: op<Op::IntToFp>(c, i, pc); return;
    case Op::FpToInt: op<Op::FpToInt>(c, i, pc); return;
    case Op::Movi: op<Op::Movi>(c, i, pc); return;
    default: return;  // branches, system and undefined instructions are the generator's business
  }
}


}  // namespace ex_detail

// A condition code (0 eq ... 14 al) against the flags.
A64RT_INLINE bool cond(const Cpu& c, unsigned cc) { return ex_detail::cond_holds(c, cc); }

// One instruction word, as recompiled code calls it: `exec<0x91000400, 0x1234>(c, base)`: the decoding happens at compile time; `pc` is the
// instruction's address in the running image.
template <u32 Raw>
A64RT_INLINE void E(Cpu& c, u64 pc) {
  static constexpr ps2recomp::a64::Insn insn = ps2recomp::a64::decode(Raw);
  ex_detail::op<insn.op>(c, insn, pc);
}

A64RT_INLINE void exec(Cpu& c, const ps2recomp::a64::Insn& insn, u64 pc) { ex_detail::exec(c, insn, pc); }

}  // namespace a64rt
