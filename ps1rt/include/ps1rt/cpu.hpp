// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstring>
#include <vector>

#include "ps1rt/gte.hpp"
#include "ps1rt/types.hpp"

#if defined(_MSC_VER) && !defined(__clang__)
#define PS1RT_UNLIKELY(x) (x)
#else
#define PS1RT_UNLIKELY(x) __builtin_expect(!!(x), 0)
#endif

namespace ps1rt {

class Machine;

// The R3000A as seen by recompiled code. Generated functions are `void f_XXXXXXXX(Cpu&)`; a direct `jal` is a C++ call, `jr ra` a return,
// every other indirect transfer goes through call(). Registers are architectural; `r[0]` is kept 0 by the generated code.
struct Cpu {
  explicit Cpu(Machine& machine) : m(machine) {}

  u32 r[32] = {};
  u32 hi = 0, lo = 0;
  u32 cop0[32] = {};  // 12 = SR, 13 = CAUSE, 14 = EPC; the others are stored and read back
  Gte gte;
  Machine& m;

  // Time: when control enters a block (the instructions up to the next branch or jump and its delay slot) the whole block is charged
  // at once, by tick(): generated code and interpreter agree on that (ADR 0006). Devices are ticked and interrupts delivered when
  // `cycles` reaches `next_event`, which is checked there and nowhere else.
  u64 cycles = 0;
  u64 next_event = 0;
  // Cycles charged per instruction the generated code reports. The R3000A retires one instruction per cycle only from its instruction
  // cache; with uncached RAM reads, write buffer stalls and cache misses a game runs at roughly 2 to 3 cycles per instruction, and
  // busy-wait loops with timeouts (PsyQ's VSync) are tuned to that speed.
  u32 cycles_per_instruction = 3;

  // Fast memory (owned by the Machine, set at construction).
  u8* ram = nullptr;      // 2 MiB, mirrored four times up to 8 MiB
  u8* scratch = nullptr;  // 1 KiB at 0x1f800000

  // Code overlay window (RAM offsets): a DMA into [ovl_lo, ovl_lo + ovl_len) or a FlushCache (the program flushes the instruction cache after
  // it loads code, as the hardware requires) sets ovl_dirty, so the dispatcher re-identifies the overlay before the next call into it.
  u32 ovl_lo = 0, ovl_len = 0;
  bool ovl_dirty = true;

  // Where the program is when service() is called from a block entry (the generated code and the interpreter both say so): the address of the block
  // whose time was just charged, and a load still in flight into register `pend_reg` (0: none) with its value. A save state resumes there. 0 =
  // unknown (code generated before the address was reported).
  u32 pc = 0, pend_reg = 0, pend_val = 0;

  static constexpr u32 kSrIsolateCache = 1u << 16;  // SR.IsC: stores go to the (absent) cache, not memory
  u32& sr() { return cop0[12]; }
  u32& cause() { return cop0[13]; }
  u32& epc() { return cop0[14]; }
};

// ---- Memory ------------------------------------------------------------------------------------------------------------------------
// Addresses are virtual (KUSEG/KSEG0/KSEG1 alias the same physical memory). RAM and the scratchpad are inline; everything else (hardware
// registers, expansion, BIOS ROM) goes to the Bus. Loads and stores are little endian and must be naturally aligned.
u32 bus_read(Cpu& c, u32 addr, unsigned size);
void bus_write(Cpu& c, u32 addr, unsigned size, u32 value);

namespace detail {
inline u32 phys(u32 a) { return a & 0x1fffffffu; }
template <class T> inline T load(const u8* p) { T v; std::memcpy(&v, p, sizeof v); return v; }
template <class T> inline void store(u8* p, T v) { std::memcpy(p, &v, sizeof v); }
}  // namespace detail

#define PS1RT_RAM_OR_SCRATCH(NAME, T, SIZE)                                                                   \
  inline T NAME(Cpu& c, u32 a) {                                                                              \
    const u32 p = detail::phys(a);                                                                            \
    if (p < 0x800000u) return detail::load<T>(c.ram + (p & 0x1fffffu));                                       \
    if (p - 0x1f800000u < 0x400u) return detail::load<T>(c.scratch + (p - 0x1f800000u));                      \
    return static_cast<T>(bus_read(c, a, SIZE));                                                              \
  }
PS1RT_RAM_OR_SCRATCH(rd8, u8, 1)
PS1RT_RAM_OR_SCRATCH(rd16, u16, 2)
PS1RT_RAM_OR_SCRATCH(rd32, u32, 4)
#undef PS1RT_RAM_OR_SCRATCH

// Debugging aid (PS1RT_DIFF_FUNC, dispatch.cpp): when set, every store to main RAM or the scratchpad is appended here.
struct StoreRecord { u32 addr, value; u8 size; };
extern std::vector<StoreRecord>* g_store_trace;
struct PcSnapshot { u32 pc, r[32]; };
extern std::vector<PcSnapshot>* g_block_trace;  // block entries (and registers) of generated code built with `ps1-gen --trace-blocks`
extern std::vector<PcSnapshot>* g_pc_trace;     // every instruction (and registers) the interpreter runs
// The addresses of the last 4096 instructions the interpreter ran (runner option --pc-ring): where a spinning game spins.
struct PcRing { u32 pcs[4096] = {}; u32 head = 0; };
extern PcRing* g_pc_ring;
// How often the interpreter ran each word of main RAM (runner option --pc-hist), indexed by (address & 0x1fffff) >> 2.
extern std::vector<u32>* g_pc_hist;
inline void trace_block(const Cpu& c, u32 pc) {
  if (PS1RT_UNLIKELY(g_block_trace != nullptr)) {
    PcSnapshot s;
    s.pc = pc;
    std::memcpy(s.r, c.r, sizeof s.r);
    g_block_trace->push_back(s);
  }
}

#define PS1RT_STORE(NAME, T, SIZE)                                                                            \
  inline void NAME(Cpu& c, u32 a, T v) {                                                                      \
    const u32 p = detail::phys(a);                                                                            \
    if (PS1RT_UNLIKELY(g_store_trace != nullptr) && (p < 0x800000u || p - 0x1f800000u < 0x400u))         \
      g_store_trace->push_back({a, static_cast<u32>(v), SIZE});                                               \
    if (p < 0x800000u) {                                                                                      \
      if (c.cop0[12] & Cpu::kSrIsolateCache) return;                                                          \
      const u32 q = p & 0x1fffffu;                                                                            \
      detail::store<T>(c.ram + q, v);                                                                         \
      return;                                                                                                 \
    }                                                                                                         \
    if (p - 0x1f800000u < 0x400u) { detail::store<T>(c.scratch + (p - 0x1f800000u), v); return; }             \
    bus_write(c, a, SIZE, v);                                                                                 \
  }
PS1RT_STORE(wr8, u8, 1)
PS1RT_STORE(wr16, u16, 2)
PS1RT_STORE(wr32, u32, 4)
#undef PS1RT_STORE

// ---- Time --------------------------------------------------------------------------------------------------------------------------
void service(Cpu& c);  // ticks the devices, delivers pending interrupts; defined by the Machine
inline void tick(Cpu& c, u32 instructions) {
  c.cycles += static_cast<u64>(instructions) * c.cycles_per_instruction;
  if (c.cycles >= c.next_event) {
    c.pc = 0;
    service(c);
  }
}
// The block at `pc`, nothing in flight / the load of `pend_reg` (value `pend_val`) still to land. Same time, same events; the address is only
// remembered for the (rare) moments the devices are serviced.
inline void tick(Cpu& c, u32 instructions, u32 pc) {
  c.cycles += static_cast<u64>(instructions) * c.cycles_per_instruction;
  if (c.cycles >= c.next_event) {
    c.pc = pc;
    c.pend_reg = 0;
    service(c);
  }
}
inline void tick(Cpu& c, u32 instructions, u32 pc, u32 pend_reg, u32 pend_val) {
  c.cycles += static_cast<u64>(instructions) * c.cycles_per_instruction;
  if (c.cycles >= c.next_event) {
    c.pc = pc;
    c.pend_reg = pend_reg;
    c.pend_val = pend_val;
    service(c);
  }
}

// ---- Calls -------------------------------------------------------------------------------------------------------------------------
// Calls the code at `addr` as `jalr` or a tail `jr` does, with the registers as they are: resident function table, then the overlay
// that is loaded at the address, then the BIOS entry points 0xA0/0xB0/0xC0 (function number in t1), then the interpreter. Returns when
// the callee returns.
void call(Cpu& c, u32 addr);

// syscall / break instructions (the kernel's EnterCriticalSection etc.).
void do_syscall(Cpu& c, u32 pc);
void do_break(Cpu& c, u32 pc, u32 code);

}  // namespace ps1rt
