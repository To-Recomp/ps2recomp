// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// R3000A instruction semantics shared by the generated code (`using namespace ps1rt::ops`) and the interpreter, so that the two cannot
// drift apart. Only what is not a plain C++ operator lives here.
//
// Deliberate departures from the hardware, shared by both execution engines:
//  * add, addi and sub do not raise the arithmetic-overflow exception: the result wraps exactly like addu/addiu/subu. The BIOS exception
//    handler of every game turns that exception into a crash; no shipped code relies on it.
//  * Loads and stores at addresses that are not naturally aligned (lh, lhu, lw, sh, sw) do not raise an address error: they access the
//    bytes at the address.
//  * Writes to EPC, BadVAddr and PRID through mtc0 are ignored (read-only on the hardware); CAUSE keeps all but its two software
//    interrupt bits (8, 9).
#include "ps1rt/cpu.hpp"
#include "ps1rt/dispatch.hpp"
#include "ps1rt/watch.hpp"

namespace ps1rt {

// Stops with a message: an instruction the R3000A has no meaning for, or code the recompiler could not translate.
[[noreturn]] void bad_code(Cpu& c, u32 pc, const char* what);

// A call (jal, jalr, tail jr/j) whose delay slot held a load of register `reg` with the result `value`: on the hardware the first
// instruction of the callee still sees the old value of `reg` and the load completes after it. When that instruction touches `reg` (or
// the callee is not code in RAM) the callee runs in the interpreter, which models exactly that; otherwise the load is completed and the
// callee called through call().
void call_with_load(Cpu& c, u32 target, u32 reg, u32 value);

namespace ops {

inline u32 slt(u32 a, u32 b) { return static_cast<s32>(a) < static_cast<s32>(b); }
inline u32 sltu(u32 a, u32 b) { return a < b; }
inline u32 sra(u32 a, u32 sa) { return static_cast<u32>(static_cast<s32>(a) >> (sa & 31)); }

// ---- Multiply and divide: results in HI/LO. The hardware never traps; division by zero and the one overflowing quotient have fixed
// results (documented in psx-spx "CPU Multiply/Divide"). The unit's latency is not modelled.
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
inline void divs(Cpu& c, u32 a, u32 b) {
  const s32 n = static_cast<s32>(a), d = static_cast<s32>(b);
  if (d == 0) {  // quotient -1 for a non-negative dividend, +1 for a negative one; the remainder is the dividend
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
// Every access reports to the memory watchpoints (watch.hpp) first; with none installed that is one pointer test.
inline void watch_rd(Cpu& c, u32 a, u32 n) { if (PS1RT_UNLIKELY(g_watch != nullptr)) g_watch->read(c, a, n); }
inline void watch_wr(Cpu& c, u32 a, u32 n, u32 v) { if (PS1RT_UNLIKELY(g_watch != nullptr)) g_watch->write(c, a, n, v); }
inline u32 lb(Cpu& c, u32 a) { watch_rd(c, a, 1); return static_cast<u32>(static_cast<s32>(static_cast<s8>(rd8(c, a)))); }
inline u32 lbu(Cpu& c, u32 a) { watch_rd(c, a, 1); return rd8(c, a); }
inline u32 lh(Cpu& c, u32 a) { watch_rd(c, a, 2); return static_cast<u32>(static_cast<s32>(static_cast<s16>(rd16(c, a)))); }
inline u32 lhu(Cpu& c, u32 a) { watch_rd(c, a, 2); return rd16(c, a); }
inline u32 lw(Cpu& c, u32 a) { watch_rd(c, a, 4); return rd32(c, a); }
inline void sb(Cpu& c, u32 a, u32 v) { watch_wr(c, a, 1, v); wr8(c, a, static_cast<u8>(v)); }
inline void sh(Cpu& c, u32 a, u32 v) { watch_wr(c, a, 2, v); wr16(c, a, static_cast<u16>(v)); }
inline void sw(Cpu& c, u32 a, u32 v) { watch_wr(c, a, 4, v); wr32(c, a, v); }

// Unaligned access, little endian: lwl/lwr merge the bytes of the aligned word that the access reaches into the register `reg` (the
// register's current value, which for a consecutive lwl/lwr pair includes the first one's result: the pair has no load delay between
// its halves), swl/swr store just those bytes.
inline u32 lwl(Cpu& c, u32 a, u32 reg) {
  watch_rd(c, a & ~3u, 4);
  const u32 w = rd32(c, a & ~3u);
  switch (a & 3) {
    case 0: return (reg & 0x00ffffffu) | (w << 24);
    case 1: return (reg & 0x0000ffffu) | (w << 16);
    case 2: return (reg & 0x000000ffu) | (w << 8);
    default: return w;
  }
}
inline u32 lwr(Cpu& c, u32 a, u32 reg) {
  watch_rd(c, a & ~3u, 4);
  const u32 w = rd32(c, a & ~3u);
  switch (a & 3) {
    case 0: return w;
    case 1: return (reg & 0xff000000u) | (w >> 8);
    case 2: return (reg & 0xffff0000u) | (w >> 16);
    default: return (reg & 0xffffff00u) | (w >> 24);
  }
}
// swl stores the register's high bytes ending at the addressed byte, swr its low bytes starting there. Byte stores keep the access
// off the neighbouring bytes of device registers.
inline void swl(Cpu& c, u32 a, u32 v) {
  if ((a & 3) == 3) {
    watch_wr(c, a & ~3u, 4, v);
    wr32(c, a & ~3u, v);
    return;
  }
  const unsigned n = (a & 3) + 1;
  watch_wr(c, a & ~3u, n, v >> (8 * (4 - n)));  // bytes written: a-n+1 .. a, the register's top n bytes, lowest address first
  for (unsigned k = 0; k < n; ++k) wr8(c, (a & ~3u) + k, static_cast<u8>(v >> (8 * (4 - n + k))));
}
inline void swr(Cpu& c, u32 a, u32 v) {
  if ((a & 3) == 0) {
    watch_wr(c, a, 4, v);
    wr32(c, a, v);
    return;
  }
  const unsigned n = 4 - (a & 3);
  watch_wr(c, a, n, v);  // bytes written: a .. end of the word, the register's low n bytes
  for (unsigned k = 0; k < n; ++k) wr8(c, a + k, static_cast<u8>(v >> (8 * k)));
}

// ---- COP0 --------------------------------------------------------------------------------------------------------------------------
inline u32 mfc0(Cpu& c, unsigned reg) { return reg == 15 ? 2u : c.cop0[reg & 31]; }  // PRID: R3000A revision 2
inline void mtc0(Cpu& c, unsigned reg, u32 v) {
  switch (reg & 31) {
    case 8: case 14: case 15: break;
    case 13: c.cop0[13] = (c.cop0[13] & ~0x300u) | (v & 0x300u); break;
    default: c.cop0[reg & 31] = v;
  }
}
// rfe: the interrupt-enable / user-mode pairs (IEp,KUp) and (IEo,KUo) move down one level; the oldest is kept.
inline void rfe(Cpu& c) { c.cop0[12] = (c.cop0[12] & ~0xfu) | ((c.cop0[12] >> 2) & 0xfu); }

}  // namespace ops
}  // namespace ps1rt
