// SPDX-License-Identifier: GPL-3.0-or-later
// The R5900's single-precision FPU (COP1). It is not IEEE 754: there are no NaNs or infinities (an exponent of 255 is an
// ordinary large value, and results saturate to +-Fmax), denormals read and write as zero, and results are rounded toward
// zero. Operations are computed in double precision on decoded inputs and truncated back, as PCSX2 does.
// FCR31: bit 23 = C (condition), flags I D O U at bits 17..14 are overwritten by each arithmetic instruction, the sticky
// copies SI SD SO SU at bits 6..3 accumulate.
#pragma once

#include <cmath>

#include "ps2rt/ops.hpp"

namespace ps2rt {

namespace fpu {

constexpr u32 kC = 1u << 23, kI = 1u << 17, kD = 1u << 16, kO = 1u << 15, kU = 1u << 14;
constexpr u32 kSI = 1u << 6, kSD = 1u << 5, kSO = 1u << 4, kSU = 1u << 3;
constexpr u32 kFmax = 0x7F7FFFFF;

inline float as_float(u32 b) { float f; std::memcpy(&f, &b, 4); return f; }
inline u32 as_bits(float f) { u32 b; std::memcpy(&b, &f, 4); return b; }

// Input conversion: exponent 255 is the largest normal value, exponent 0 is zero.
inline double in(u32 b) {
  const u32 e = b & 0x7F800000;
  if (e == 0) return (b & 0x80000000) ? -0.0 : 0.0;
  if (e == 0x7F800000) return as_float((b & 0x80000000) | kFmax);
  return static_cast<double>(as_float(b));
}

// Output conversion with truncation toward zero; sets the overflow/underflow flags in `flags`. The double is cut to a float by
// keeping the top 23 bits of its mantissa (truncation is just that), which is what rounding to nearest and stepping back down
// when that rounded up gives, without the libm call.
inline u32 out(double d, u32& flags) {
  u64 db;
  std::memcpy(&db, &d, 8);
  const u32 sign = static_cast<u32>(db >> 32) & 0x80000000u;
  const u64 mag = db & 0x7FFFFFFFFFFFFFFFull;
  double a;
  std::memcpy(&a, &mag, 8);
  if (a > 3.4028234663852886e38) {  // Fmax
    flags |= kO | kSO;
    return sign | kFmax;
  }
  const int e = static_cast<int>(mag >> 52) - 1023 + 127;  // the float's biased exponent; 0 or less: denormal, zero
  if (e <= 0) {
    if (mag != 0) flags |= kU | kSU;
    return sign;
  }
  return sign | (static_cast<u32>(e) << 23) | static_cast<u32>((mag >> 29) & 0x7FFFFFu);
}

inline void commit(Cpu& c, unsigned fd, u32 bits, u32 flags) {
  c.fcr31 = (c.fcr31 & ~(kI | kD | kO | kU)) | (flags & (kI | kD | kO | kU)) | (flags & (kSI | kSD | kSO | kSU));
  if (fd < 32) c.f[fd] = as_float(bits);
}

inline u32 bits(const Cpu& c, unsigned i) { return as_bits(c.f[i]); }

}  // namespace fpu

inline void op_add_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) { u32 fl = 0; const u32 r = fpu::out(fpu::in(fpu::bits(c, fs)) + fpu::in(fpu::bits(c, ft)), fl); fpu::commit(c, fd, r, fl); }
inline void op_sub_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) { u32 fl = 0; const u32 r = fpu::out(fpu::in(fpu::bits(c, fs)) - fpu::in(fpu::bits(c, ft)), fl); fpu::commit(c, fd, r, fl); }
inline void op_mul_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) { u32 fl = 0; const u32 r = fpu::out(fpu::in(fpu::bits(c, fs)) * fpu::in(fpu::bits(c, ft)), fl); fpu::commit(c, fd, r, fl); }
inline void op_div_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) {
  u32 fl = 0, r;
  const u32 a = fpu::bits(c, fs), b = fpu::bits(c, ft);
  const u32 sign = (a ^ b) & 0x80000000u;
  if ((b & 0x7F800000) == 0) {  // division by zero: D flag, or I flag for 0/0
    fl |= ((a & 0x7F800000) == 0) ? (fpu::kI | fpu::kSI) : (fpu::kD | fpu::kSD);
    r = sign | fpu::kFmax;
  } else {
    r = fpu::out(fpu::in(a) / fpu::in(b), fl);
  }
  fpu::commit(c, fd, r, fl);
}
inline void op_sqrt_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) {
  (void)fs;
  u32 fl = 0;
  const u32 b = fpu::bits(c, ft);
  if (b & 0x80000000u) fl |= fpu::kI | fpu::kSI;  // sqrt of a negative number: computed on the magnitude
  const u32 r = fpu::out(std::sqrt(std::fabs(fpu::in(b))), fl);
  fpu::commit(c, fd, r & 0x7FFFFFFFu, fl);
}
inline void op_rsqrt_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) {
  u32 fl = 0, r;
  const u32 a = fpu::bits(c, fs), b = fpu::bits(c, ft);
  if (b & 0x80000000u) fl |= fpu::kI | fpu::kSI;
  if ((b & 0x7F800000) == 0) {
    fl |= fpu::kD | fpu::kSD;
    r = (a & 0x80000000u) | fpu::kFmax;
  } else {
    r = fpu::out(fpu::in(a) / std::sqrt(std::fabs(fpu::in(b))), fl);
  }
  fpu::commit(c, fd, r, fl);
}
inline void op_abs_s(Cpu& c, unsigned fd, unsigned fs) { c.f[fd] = fpu::as_float(fpu::bits(c, fs) & 0x7FFFFFFFu); c.fcr31 &= ~(fpu::kO | fpu::kU); }
inline void op_neg_s(Cpu& c, unsigned fd, unsigned fs) { c.f[fd] = fpu::as_float(fpu::bits(c, fs) ^ 0x80000000u); c.fcr31 &= ~(fpu::kO | fpu::kU); }
inline void op_mov_s(Cpu& c, unsigned fd, unsigned fs) { c.f[fd] = c.f[fs]; }
inline void op_max_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) {
  c.f[fd] = fpu::in(fpu::bits(c, fs)) > fpu::in(fpu::bits(c, ft)) ? c.f[fs] : c.f[ft];
  c.fcr31 &= ~(fpu::kO | fpu::kU);
}
inline void op_min_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) {
  c.f[fd] = fpu::in(fpu::bits(c, fs)) < fpu::in(fpu::bits(c, ft)) ? c.f[fs] : c.f[ft];
  c.fcr31 &= ~(fpu::kO | fpu::kU);
}

// Multiply-accumulate family: ACC is the single accumulator.
inline void op_adda_s(Cpu& c, unsigned fs, unsigned ft) { u32 fl = 0; c.acc = fpu::as_float(fpu::out(fpu::in(fpu::bits(c, fs)) + fpu::in(fpu::bits(c, ft)), fl)); fpu::commit(c, 32, 0, fl); }
inline void op_suba_s(Cpu& c, unsigned fs, unsigned ft) { u32 fl = 0; c.acc = fpu::as_float(fpu::out(fpu::in(fpu::bits(c, fs)) - fpu::in(fpu::bits(c, ft)), fl)); fpu::commit(c, 32, 0, fl); }
inline void op_mula_s(Cpu& c, unsigned fs, unsigned ft) { u32 fl = 0; c.acc = fpu::as_float(fpu::out(fpu::in(fpu::bits(c, fs)) * fpu::in(fpu::bits(c, ft)), fl)); fpu::commit(c, 32, 0, fl); }
inline void op_madd_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) { u32 fl = 0; const u32 r = fpu::out(fpu::in(fpu::as_bits(c.acc)) + fpu::in(fpu::bits(c, fs)) * fpu::in(fpu::bits(c, ft)), fl); fpu::commit(c, fd, r, fl); }
inline void op_msub_s(Cpu& c, unsigned fd, unsigned fs, unsigned ft) { u32 fl = 0; const u32 r = fpu::out(fpu::in(fpu::as_bits(c.acc)) - fpu::in(fpu::bits(c, fs)) * fpu::in(fpu::bits(c, ft)), fl); fpu::commit(c, fd, r, fl); }
inline void op_madda_s(Cpu& c, unsigned fs, unsigned ft) { u32 fl = 0; c.acc = fpu::as_float(fpu::out(fpu::in(fpu::as_bits(c.acc)) + fpu::in(fpu::bits(c, fs)) * fpu::in(fpu::bits(c, ft)), fl)); fpu::commit(c, 32, 0, fl); }
inline void op_msuba_s(Cpu& c, unsigned fs, unsigned ft) { u32 fl = 0; c.acc = fpu::as_float(fpu::out(fpu::in(fpu::as_bits(c.acc)) - fpu::in(fpu::bits(c, fs)) * fpu::in(fpu::bits(c, ft)), fl)); fpu::commit(c, 32, 0, fl); }

inline void op_cvt_w_s(Cpu& c, unsigned fd, unsigned fs) {
  const u32 b = fpu::bits(c, fs);
  s32 r;
  if ((b & 0x7F800000) <= 0x4E800000) r = static_cast<s32>(fpu::as_float(b));
  else r = (b & 0x80000000u) ? INT32_MIN : INT32_MAX;
  c.f[fd] = fpu::as_float(static_cast<u32>(r));
}
inline void op_cvt_s_w(Cpu& c, unsigned fd, unsigned fs) { c.f[fd] = static_cast<float>(static_cast<s32>(fpu::bits(c, fs))); }

inline void fpu_cond(Cpu& c, bool v) { c.fcr31 = (c.fcr31 & ~fpu::kC) | (v ? fpu::kC : 0); }
inline void op_c_f_s(Cpu& c, unsigned, unsigned) { fpu_cond(c, false); }
inline void op_c_eq_s(Cpu& c, unsigned fs, unsigned ft) { fpu_cond(c, fpu::in(fpu::bits(c, fs)) == fpu::in(fpu::bits(c, ft))); }
inline void op_c_lt_s(Cpu& c, unsigned fs, unsigned ft) { fpu_cond(c, fpu::in(fpu::bits(c, fs)) < fpu::in(fpu::bits(c, ft))); }
inline void op_c_le_s(Cpu& c, unsigned fs, unsigned ft) { fpu_cond(c, fpu::in(fpu::bits(c, fs)) <= fpu::in(fpu::bits(c, ft))); }

inline void op_mfc1(Cpu& c, unsigned rt, unsigned fs) { ws(c, rt, static_cast<s32>(fpu::bits(c, fs))); }
inline void op_mtc1(Cpu& c, unsigned rt, unsigned fs) { c.f[fs] = fpu::as_float(W(c, rt)); }
inline void op_cfc1(Cpu& c, unsigned rt, unsigned fs) { ws(c, rt, static_cast<s32>(fs == 31 ? c.fcr31 : (fs == 0 ? 0x2E00u : 0u))); }
inline void op_ctc1(Cpu& c, unsigned rt, unsigned fs) { if (fs == 31) c.fcr31 = W(c, rt) & 0x0183FFFFu; }
inline void op_lwc1(Cpu& c, unsigned ft, unsigned rs, s32 o) { c.f[ft] = fpu::as_float(c.mem->rd<u32>(ea(c, rs, o))); }
inline void op_swc1(Cpu& c, unsigned ft, unsigned rs, s32 o) { c.mem->wr<u32>(ea(c, rs, o), fpu::bits(c, ft)); }

}  // namespace ps2rt
