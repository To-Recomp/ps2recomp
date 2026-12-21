// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Allegrex instruction semantics shared by the generated code (`using namespace psprt::ops`) and the interpreter, so that the two cannot drift
// apart. Only what is not a plain C++ operator lives here.
//
// Deliberate departures from the hardware, shared by both execution engines:
//  * add, addi and sub do not raise the arithmetic-overflow exception: the result wraps exactly like addu/addiu/subu.
//  * Loads and stores at addresses that are not naturally aligned (lh, lhu, lw, sh, sw, lwc1, swc1) do not raise an address error: they
//    access the bytes at the address.
//  * Floating point: exceptions are never raised and flags not set; denormals are not flushed. Conversions to integer saturate.
#include <cmath>

#include "psprt/cpu.hpp"
#include "psprt/dispatch.hpp"

namespace psprt {

// Stops with a message: an instruction the Allegrex has no meaning for here, or code the recompiler could not translate.
[[noreturn]] void bad_code(Cpu& c, u32 pc, const char* what);

namespace ops {

inline u32 slt(u32 a, u32 b) { return static_cast<s32>(a) < static_cast<s32>(b); }
inline u32 sltu(u32 a, u32 b) { return a < b; }
inline u32 sra(u32 a, u32 sa) { return static_cast<u32>(static_cast<s32>(a) >> (sa & 31)); }
inline u32 rotr(u32 a, u32 sa) { sa &= 31; return sa ? (a >> sa) | (a << (32 - sa)) : a; }
inline u32 clz(u32 a) { return a ? static_cast<u32>(__builtin_clz(a)) : 32u; }
inline u32 clo(u32 a) { return clz(~a); }
inline u32 seb(u32 a) { return static_cast<u32>(static_cast<s32>(static_cast<s8>(a))); }
inline u32 seh(u32 a) { return static_cast<u32>(static_cast<s32>(static_cast<s16>(a))); }
inline u32 wsbh(u32 a) { return ((a & 0x00ff00ffu) << 8) | ((a >> 8) & 0x00ff00ffu); }
inline u32 wsbw(u32 a) { return __builtin_bswap32(a); }
inline u32 bitrev(u32 a) {
  a = ((a >> 1) & 0x55555555u) | ((a & 0x55555555u) << 1);
  a = ((a >> 2) & 0x33333333u) | ((a & 0x33333333u) << 2);
  a = ((a >> 4) & 0x0f0f0f0fu) | ((a & 0x0f0f0f0fu) << 4);
  return __builtin_bswap32(a);
}
inline u32 smax(u32 a, u32 b) { return static_cast<s32>(a) > static_cast<s32>(b) ? a : b; }
inline u32 smin(u32 a, u32 b) { return static_cast<s32>(a) < static_cast<s32>(b) ? a : b; }
// ext rt,rs,pos,size: the `size` bits of rs starting at `pos`, zero extended. ins: the low `size` bits of rs replace those of rt at `pos`.
inline u32 ext(u32 rs, u32 pos, u32 size) { return (rs >> pos) & (size >= 32 ? 0xffffffffu : ((1u << size) - 1)); }
inline u32 ins(u32 rt, u32 rs, u32 pos, u32 size) {
  const u32 mask = (size >= 32 ? 0xffffffffu : ((1u << size) - 1)) << pos;
  return (rt & ~mask) | ((rs << pos) & mask);
}

// ---- Multiply and divide: results in HI/LO. The hardware never traps; division by zero gives the values the MIPS manuals leave undefined and the
// Allegrex produces (quotient -1 or 1 by the dividend's sign, remainder the dividend).
inline void mult(Cpu& c, u32 a, u32 b) {
  const s64 p = static_cast<s64>(static_cast<s32>(a)) * static_cast<s64>(static_cast<s32>(b));
  c.lo = static_cast<u32>(p);
  c.hi = static_cast<u32>(static_cast<u64>(p) >> 32);
}
inline void multu(Cpu& c, u32 a, u32 b) {
  const u64 p = static_cast<u64>(a) * b;
  c.lo = static_cast<u32>(p);
  c.hi = static_cast<u32>(p >> 32);
}
inline void madd(Cpu& c, u32 a, u32 b) {
  const s64 acc = static_cast<s64>((static_cast<u64>(c.hi) << 32) | c.lo) + static_cast<s64>(static_cast<s32>(a)) * static_cast<s64>(static_cast<s32>(b));
  c.lo = static_cast<u32>(acc);
  c.hi = static_cast<u32>(static_cast<u64>(acc) >> 32);
}
inline void maddu(Cpu& c, u32 a, u32 b) {
  const u64 acc = ((static_cast<u64>(c.hi) << 32) | c.lo) + static_cast<u64>(a) * b;
  c.lo = static_cast<u32>(acc);
  c.hi = static_cast<u32>(acc >> 32);
}
inline void msub(Cpu& c, u32 a, u32 b) {
  const s64 acc = static_cast<s64>((static_cast<u64>(c.hi) << 32) | c.lo) - static_cast<s64>(static_cast<s32>(a)) * static_cast<s64>(static_cast<s32>(b));
  c.lo = static_cast<u32>(acc);
  c.hi = static_cast<u32>(static_cast<u64>(acc) >> 32);
}
inline void msubu(Cpu& c, u32 a, u32 b) {
  const u64 acc = ((static_cast<u64>(c.hi) << 32) | c.lo) - static_cast<u64>(a) * b;
  c.lo = static_cast<u32>(acc);
  c.hi = static_cast<u32>(acc >> 32);
}
inline void divs(Cpu& c, u32 a, u32 b) {
  const s32 n = static_cast<s32>(a), d = static_cast<s32>(b);
  if (d == 0) {
    c.lo = n < 0 ? 1u : 0xffffffffu;
    c.hi = a;
  } else if (n == INT32_MIN && d == -1) {
    c.lo = 0x80000000u;
    c.hi = 0;
  } else {
    c.lo = static_cast<u32>(n / d);
    c.hi = static_cast<u32>(n % d);
  }
}
inline void divu(Cpu& c, u32 a, u32 b) {
  if (b == 0) {
    c.lo = 0xffffffffu;
    c.hi = a;
  } else {
    c.lo = a / b;
    c.hi = a % b;
  }
}

// ---- Memory ------------------------------------------------------------------------------------------------------------------------
inline u32 lb(Cpu& c, u32 a) { return static_cast<u32>(static_cast<s32>(static_cast<s8>(rd8(c, a)))); }
inline u32 lbu(Cpu& c, u32 a) { return rd8(c, a); }
inline u32 lh(Cpu& c, u32 a) { return static_cast<u32>(static_cast<s32>(static_cast<s16>(rd16(c, a)))); }
inline u32 lhu(Cpu& c, u32 a) { return rd16(c, a); }
inline u32 lw(Cpu& c, u32 a) { return rd32(c, a); }
inline void sb(Cpu& c, u32 a, u32 v) { wr8(c, a, static_cast<u8>(v)); }
inline void sh(Cpu& c, u32 a, u32 v) { wr16(c, a, static_cast<u16>(v)); }
inline void sw(Cpu& c, u32 a, u32 v) { wr32(c, a, v); }
// Unaligned access, little endian (same semantics as the R3000A's lwl/lwr/swl/swr).
inline u32 lwl(Cpu& c, u32 a, u32 reg) {
  const u32 w = rd32(c, a & ~3u);
  switch (a & 3) {
    case 0: return (reg & 0x00ffffffu) | (w << 24);
    case 1: return (reg & 0x0000ffffu) | (w << 16);
    case 2: return (reg & 0x000000ffu) | (w << 8);
    default: return w;
  }
}
inline u32 lwr(Cpu& c, u32 a, u32 reg) {
  const u32 w = rd32(c, a & ~3u);
  switch (a & 3) {
    case 0: return w;
    case 1: return (reg & 0xff000000u) | (w >> 8);
    case 2: return (reg & 0xffff0000u) | (w >> 16);
    default: return (reg & 0xffffff00u) | (w >> 24);
  }
}
inline void swl(Cpu& c, u32 a, u32 v) {
  const unsigned n = (a & 3) + 1;
  for (unsigned k = 0; k < n; ++k) wr8(c, (a & ~3u) + k, static_cast<u8>(v >> (8 * (4 - n + k))));
}
inline void swr(Cpu& c, u32 a, u32 v) {
  const unsigned n = 4 - (a & 3);
  for (unsigned k = 0; k < n; ++k) wr8(c, a + k, static_cast<u8>(v >> (8 * k)));
}

// ---- COP1 --------------------------------------------------------------------------------------------------------------------------
inline float fget(const Cpu& c, unsigned n) { float x; std::memcpy(&x, &c.f[n], 4); return x; }
inline void fset(Cpu& c, unsigned n, float x) { std::memcpy(&c.f[n], &x, 4); }
inline u32 fbits(float x) { u32 u; std::memcpy(&u, &x, 4); return u; }

inline u32 cvt_w(float x, int mode) {  // mode: 0 nearest even, 1 toward zero, 2 toward +inf, 3 toward -inf
  if (std::isnan(x)) return 0x7fffffffu;
  double d = x;
  switch (mode & 3) {
    case 0: d = std::nearbyint(d); break;
    case 1: d = std::trunc(d); break;
    case 2: d = std::ceil(d); break;
    default: d = std::floor(d); break;
  }
  if (d >= 2147483648.0) return 0x7fffffffu;
  if (d <= -2147483648.0) return 0x80000000u;
  return static_cast<u32>(static_cast<s32>(d));
}
// The mode round.w.s uses nearest-even regardless of fcr31; cvt.w.s uses fcr31's rounding mode (bits 0-1).
inline void cvt_w_s(Cpu& c, unsigned fd, unsigned fs) { c.f[fd] = cvt_w(fget(c, fs), static_cast<int>(c.fcr31 & 3)); }
inline void round_w_s(Cpu& c, unsigned fd, unsigned fs) { c.f[fd] = cvt_w(fget(c, fs), 0); }
inline void trunc_w_s(Cpu& c, unsigned fd, unsigned fs) { c.f[fd] = cvt_w(fget(c, fs), 1); }
inline void ceil_w_s(Cpu& c, unsigned fd, unsigned fs) { c.f[fd] = cvt_w(fget(c, fs), 2); }
inline void floor_w_s(Cpu& c, unsigned fd, unsigned fs) { c.f[fd] = cvt_w(fget(c, fs), 3); }
inline void cvt_s_w(Cpu& c, unsigned fd, unsigned fs) { fset(c, fd, static_cast<float>(static_cast<s32>(c.f[fs]))); }
// c.cond.s: `cond` is the instruction's low 4 bits: bit 0 unordered, bit 1 equal, bit 2 less, bit 3 signalling (not modelled).
inline void c_cond_s(Cpu& c, unsigned fs, unsigned ft, unsigned cond) {
  const float a = fget(c, fs), b = fget(c, ft);
  const bool un = std::isnan(a) || std::isnan(b);
  const bool r = ((cond & 1) && un) || ((cond & 2) && !un && a == b) || ((cond & 4) && !un && a < b);
  c.set_fcc(r);
}
inline u32 cfc1(const Cpu& c, unsigned n) { return n == 31 ? c.fcr31 : n == 0 ? 0x00003351u : 0u; }
inline void ctc1(Cpu& c, unsigned n, u32 v) { if (n == 31) c.fcr31 = v & 0x0183ffffu; }
inline void sqrt_s(Cpu& c, unsigned fd, unsigned fs) { fset(c, fd, std::sqrt(fget(c, fs))); }

// ---- VFPU --------------------------------------------------------------------------------------------------------------------------
// Runs one VFPU instruction by its encoding (everything except branches, whose condition is vfpu_cc_any/all/bit, and the loads and stores,
// which are lv_s/lv_q/sv_s/sv_q below). Stops with bad_code() for an encoding that is not implemented.
void vfpu(Cpu& c, u32 pc, u32 raw);
bool vfpu_branch_condition(const Cpu& c, u32 raw);  // bvf/bvt/bvfl/bvtl: true when the branch is taken
void lv_s(Cpu& c, u32 raw, u32 addr);
void sv_s(Cpu& c, u32 raw, u32 addr);
void lv_q(Cpu& c, u32 raw, u32 addr);
void sv_q(Cpu& c, u32 raw, u32 addr);
void lvl_q(Cpu& c, u32 raw, u32 addr);
void lvr_q(Cpu& c, u32 raw, u32 addr);
void svl_q(Cpu& c, u32 raw, u32 addr);
void svr_q(Cpu& c, u32 raw, u32 addr);
u32 mfv(Cpu& c, u32 raw);        // mfv rt,vd
void mtv(Cpu& c, u32 raw, u32 v);  // mtv rt,vd
u32 mfvc(Cpu& c, u32 raw);
void mtvc(Cpu& c, u32 raw, u32 v);

}  // namespace ops
}  // namespace psprt
