// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Allegrex instruction semantics shared by the generated code (`using namespace psprt::ops`).
#include <cmath>
#include <cstdint>

#include "psprt/cpu.hpp"
#include "psprt/dispatch.hpp"

namespace psprt {

[[noreturn]] void bad_code(Cpu& c, u32 pc, const char* what);
void do_syscall(Cpu& c, u32 pc);
void do_break(Cpu& c, u32 pc);
// Called when `c.cycles` passed `c.next_event`: advances the machine's clock (timers, vblank) and may switch threads.
void kernel_tick(Cpu& c);

// The machine's clock: instructions executed by every thread (only one runs at a time) plus the cost of HLE calls.
extern u64 g_cycles, g_next_event;

// Generated with `psp-gen --trace-calls`: every function reports its entry; PSPRT_TRACE_CALLS=1 prints them (see dispatch.cpp).
extern bool g_trace_calls;
void trace_call_slow(Cpu& c, u32 pc);
inline void trace_call(Cpu& c, u32 pc) {
  if (__builtin_expect(g_trace_calls, 0)) trace_call_slow(c, pc);
}

inline void tick(Cpu& c, u32 n) {
  g_cycles += n;
  if (__builtin_expect(g_cycles >= g_next_event, 0)) kernel_tick(c);
}

namespace ops {

inline u32 slt(u32 a, u32 b) { return static_cast<s32>(a) < static_cast<s32>(b); }
inline u32 sltu(u32 a, u32 b) { return a < b; }
inline u32 sra(u32 a, u32 sa) { return static_cast<u32>(static_cast<s32>(a) >> (sa & 31)); }
inline u32 rotr(u32 a, u32 sa) { sa &= 31; return sa ? (a >> sa) | (a << (32 - sa)) : a; }
inline u32 smax(u32 a, u32 b) { return static_cast<s32>(a) > static_cast<s32>(b) ? a : b; }
inline u32 smin(u32 a, u32 b) { return static_cast<s32>(a) < static_cast<s32>(b) ? a : b; }
inline u32 clz(u32 a) { return a ? static_cast<u32>(__builtin_clz(a)) : 32u; }
inline u32 wsbh(u32 a) { return ((a & 0x00ff00ffu) << 8) | ((a >> 8) & 0x00ff00ffu); }
inline u32 wsbw(u32 a) { return __builtin_bswap32(a); }
inline u32 bitrev(u32 a) {
  u32 r = 0;
  for (int i = 0; i < 32; ++i) r |= ((a >> i) & 1u) << (31 - i);
  return r;
}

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
  s64 acc = static_cast<s64>((static_cast<u64>(c.hi) << 32) | c.lo);
  acc += static_cast<s64>(static_cast<s32>(a)) * static_cast<s64>(static_cast<s32>(b));
  c.lo = static_cast<u32>(acc);
  c.hi = static_cast<u32>(static_cast<u64>(acc) >> 32);
}
inline void maddu(Cpu& c, u32 a, u32 b) {
  u64 acc = (static_cast<u64>(c.hi) << 32) | c.lo;
  acc += static_cast<u64>(a) * b;
  c.lo = static_cast<u32>(acc);
  c.hi = static_cast<u32>(acc >> 32);
}
inline void msub(Cpu& c, u32 a, u32 b) {
  s64 acc = static_cast<s64>((static_cast<u64>(c.hi) << 32) | c.lo);
  acc -= static_cast<s64>(static_cast<s32>(a)) * static_cast<s64>(static_cast<s32>(b));
  c.lo = static_cast<u32>(acc);
  c.hi = static_cast<u32>(static_cast<u64>(acc) >> 32);
}
inline void msubu(Cpu& c, u32 a, u32 b) {
  u64 acc = (static_cast<u64>(c.hi) << 32) | c.lo;
  acc -= static_cast<u64>(a) * b;
  c.lo = static_cast<u32>(acc);
  c.hi = static_cast<u32>(acc >> 32);
}
// Division never traps on the Allegrex; by zero the result is -1/1 and the remainder the dividend (as on the R3000A).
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

inline u32 lb(Cpu& c, u32 a) { return static_cast<u32>(static_cast<s32>(static_cast<s8>(rd8(c, a)))); }
inline u32 lbu(Cpu& c, u32 a) { return rd8(c, a); }
inline u32 lh(Cpu& c, u32 a) { return static_cast<u32>(static_cast<s32>(static_cast<s16>(rd16(c, a)))); }
inline u32 lhu(Cpu& c, u32 a) { return rd16(c, a); }
inline u32 lw(Cpu& c, u32 a) { return rd32(c, a); }
inline void sb(Cpu& c, u32 a, u32 v) { wr8(c, a, v); }
inline void sh(Cpu& c, u32 a, u32 v) { wr16(c, a, v); }
inline void sw(Cpu& c, u32 a, u32 v) { wr32(c, a, v); }

// lwl/lwr merge into the register's current value `reg`; swl/swr store the bytes the access reaches. Little endian.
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
  for (unsigned k = 0; k < n; ++k) wr8(c, (a & ~3u) + k, v >> (8 * (4 - n + k)));
}
inline void swr(Cpu& c, u32 a, u32 v) {
  const unsigned n = 4 - (a & 3);
  for (unsigned k = 0; k < n; ++k) wr8(c, a + k, v >> (8 * k));
}

// ---- FPU ---------------------------------------------------------------------------------------------------------------------------
inline float getf(const Cpu& c, unsigned n) {
  float f;
  std::memcpy(&f, &c.fpr[n], 4);
  return f;
}
inline void setf(Cpu& c, unsigned n, float f) { std::memcpy(&c.fpr[n], &f, 4); }
inline bool fpcond(const Cpu& c) { return (c.fcr31 >> 23) & 1; }
inline u32 cfc1(const Cpu& c, unsigned n) { return n == 31 ? c.fcr31 : n == 0 ? 0x00003351u : 0u; }
inline void ctc1(Cpu& c, unsigned n, u32 v) {
  if (n == 31) c.fcr31 = v & 0x0183ffffu;
}
// Float to int with the rounding mode (0 truncate-like handled by w_s; saturating on overflow/NaN as the Allegrex does).
inline u32 sat_int(double d) {
  if (std::isnan(d)) return 0x7fffffffu;
  if (d >= 2147483648.0) return 0x7fffffffu;
  if (d < -2147483648.0) return 0x80000000u;
  return static_cast<u32>(static_cast<s32>(d));
}
inline u32 w_s(float f, int mode) {  // 0 trunc, 1 round to nearest even, 2 ceil, 3 floor
  switch (mode) {
    case 0: return sat_int(std::trunc(static_cast<double>(f)));
    case 1: return sat_int(std::nearbyint(static_cast<double>(f)));
    case 2: return sat_int(std::ceil(static_cast<double>(f)));
    default: return sat_int(std::floor(static_cast<double>(f)));
  }
}
inline u32 cvt_w_s(const Cpu& c, float f) {
  static const int modes[4] = {1, 0, 2, 3};  // RM: nearest, toward zero, +inf, -inf
  return w_s(f, modes[c.fcr31 & 3]);
}
inline void fcmp(Cpu& c, unsigned cond, float a, float b) {
  const bool unordered = std::isnan(a) || std::isnan(b);
  const bool r = (unordered && (cond & 1)) || (!unordered && a == b && (cond & 2)) || (!unordered && a < b && (cond & 4));
  c.fcr31 = r ? (c.fcr31 | (1u << 23)) : (c.fcr31 & ~(1u << 23));
}

}  // namespace ops
}  // namespace psprt
