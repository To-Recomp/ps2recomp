// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstring>
#include <vector>

#include "psprt/types.hpp"

namespace psprt {

class Machine;
struct Thread;

constexpr u32 kRamBase = 0x08000000u;
constexpr u32 kRamSize = 0x04000000u;       // 64 MiB: the PSP-1000 has 32 MiB (user area from 0x08800000), later models 64 MiB
constexpr u32 kUserBase = 0x08800000u;      // start of the user partition
constexpr u32 kVramBase = 0x04000000u;
constexpr u32 kVramSize = 0x00200000u;      // 2 MiB, mirrored through 0x047fffff
constexpr u32 kScratchBase = 0x00010000u;
constexpr u32 kScratchSize = 0x4000u;

// The Allegrex as seen by recompiled code. Generated functions are `void f_XXXXXXXX(Cpu&)`; a direct `jal` is a C++ call, `jr ra` a return,
// every other indirect transfer goes through call(). Each guest thread has its own Cpu (registers); memory and time belong to the Machine.
struct Cpu {
  explicit Cpu(Machine& machine);

  u32 r[32] = {};
  u32 hi = 0, lo = 0;
  u32 f[32] = {};          // COP1 registers, the bits of single precision floats
  u32 fcr31 = 0;           // rounding mode (bits 0-1), condition bit (23); the exception and flag bits are kept but never raised
  // VFPU: 8 matrices of 4x4 floats. v[m * 16 + col * 4 + row].
  float v[128] = {};
  u32 vpfx[3] = {0xe4, 0xe4, 0};  // source (s), source (t), destination prefixes; 0xe4 = identity swizzle, no constants/abs/negate
  bool vpfx_on[3] = {false, false, false};  // set by vpfxs/vpfxt/vpfxd, consumed by the next prefixable VFPU instruction
  u32 vcc = 0;             // VFPU condition bits 0-5 (cc[0..5]), bit 4: any, bit 5: all
  u32 vrnd[2] = {1, 1};    // vrnd state is not modelled bit-exactly: a simple LCG
  u32 pc = 0;              // the block entered when the machine was last serviced (tick), 0 = unknown: where a save state resumes this thread
  u32 xfer = 0;            // a callee returned (`jr ra`) to this guest address instead of the one it was called with: its host caller continues there (dispatch.hpp)
  Machine& m;
  Thread* th = nullptr;
  u64* clock;        // the machine's instruction clock and the time of its next event (shared by all threads' Cpus)
  u64* next_event;

  u8* ram;      // kRamSize bytes at kRamBase
  u8* vram;     // 2 MiB at kVramBase
  u8* scratch;  // 16 KiB at kScratchBase

  bool fcc() const { return (fcr31 >> 23) & 1; }
  void set_fcc(bool b) { fcr31 = (fcr31 & ~(1u << 23)) | (static_cast<u32>(b) << 23); }
};

// ---- Memory ------------------------------------------------------------------------------------------------------------------------
// Addresses are virtual: the cached (0x08...), uncached (0x48...) and kernel (0x88.../0xA8...) views alias the same physical memory. Main RAM
// and VRAM are inline; everything else goes to the slow path (scratchpad, unmapped addresses reported once).
u32 bus_read(Cpu& c, u32 addr, unsigned size);
void bus_write(Cpu& c, u32 addr, unsigned size, u32 value);

namespace detail {
inline u32 phys(u32 a) { return a & 0x1fffffffu; }
template <class T> inline T load(const u8* p) { T v; std::memcpy(&v, p, sizeof v); return v; }
template <class T> inline void store(u8* p, T v) { std::memcpy(p, &v, sizeof v); }
}  // namespace detail

#define PSPRT_RD(NAME, T, SIZE)                                                                            \
  inline T NAME(Cpu& c, u32 a) {                                                                           \
    const u32 p = detail::phys(a);                                                                         \
    if (PSPRT_LIKELY(p - kRamBase < kRamSize)) return detail::load<T>(c.ram + (p - kRamBase));      \
    if (p - kVramBase < 0x00800000u) return detail::load<T>(c.vram + (p & (kVramSize - 1)));               \
    return static_cast<T>(bus_read(c, a, SIZE));                                                           \
  }
PSPRT_RD(rd8, u8, 1)
PSPRT_RD(rd16, u16, 2)
PSPRT_RD(rd32, u32, 4)
#undef PSPRT_RD

// Debugging aid: when set, every store to main RAM is appended here (see dispatch.cpp, PSPRT_DIFF_FUNC).
struct StoreRecord { u32 addr, value; u8 size; };
extern std::vector<StoreRecord>* g_store_trace;
// Debugging aid (PSPRT_WATCH=0xADDR[:LEN], PSPRT_WATCH_FROM=<frame>): reports every store to [lo, hi) of guest memory with the registers and the last block that ran.
extern u32 g_watch_lo, g_watch_hi;
extern u32 g_interp_pc;
void watch_hit(Cpu& c, u32 addr, u32 value, unsigned size);
struct PcSnapshot { u32 pc, r[32]; };
extern std::vector<PcSnapshot>* g_block_trace;  // block entries (and registers) of generated code built with `psp-gen --trace-blocks`
extern std::vector<PcSnapshot>* g_pc_trace;     // every instruction (and registers) the interpreter runs
// A ring of the last 65536 block entries (PSPRT_BLOCK_RING=1, code built with `psp-gen --trace-blocks`); dumped with the first unmapped access.
constexpr u32 kBlockRing = 65536;
extern PcSnapshot* g_block_ring;
extern u32 g_block_ring_pos;
inline void trace_block(const Cpu& c, u32 pc) {
  if (PSPRT_UNLIKELY(g_block_ring != nullptr)) {
    PcSnapshot& s = g_block_ring[g_block_ring_pos++ & (kBlockRing - 1)];
    s.pc = pc;
    std::memcpy(s.r, c.r, sizeof s.r);
  }
  if (PSPRT_UNLIKELY(g_block_trace != nullptr)) {
    PcSnapshot s;
    s.pc = pc;
    std::memcpy(s.r, c.r, sizeof s.r);
    g_block_trace->push_back(s);
  }
}

#define PSPRT_WR(NAME, T, SIZE)                                                                            \
  inline void NAME(Cpu& c, u32 a, T v) {                                                                   \
    const u32 p = detail::phys(a);                                                                         \
    if (PSPRT_LIKELY(p - kRamBase < kRamSize)) {                                                    \
      if (PSPRT_UNLIKELY(g_store_trace != nullptr)) g_store_trace->push_back({a, static_cast<u32>(v), SIZE}); \
      if (PSPRT_UNLIKELY(g_watch_hi != 0) && p - g_watch_lo < g_watch_hi - g_watch_lo) watch_hit(c, a, static_cast<u32>(v), SIZE); \
      detail::store<T>(c.ram + (p - kRamBase), v);                                                         \
      return;                                                                                              \
    }                                                                                                      \
    if (p - kVramBase < 0x00800000u) { detail::store<T>(c.vram + (p & (kVramSize - 1)), v); return; }      \
    bus_write(c, a, SIZE, v);                                                                              \
  }
PSPRT_WR(wr8, u8, 1)
PSPRT_WR(wr16, u16, 2)
PSPRT_WR(wr32, u32, 4)
#undef PSPRT_WR

// ---- Time --------------------------------------------------------------------------------------------------------------------------
// Both engines charge a whole block when control lands at its start (tick(): the function entry, a jump target, the instruction after a branch or
// call and its delay slot) and for nothing else: the generated code and the interpreter count the same instructions at the same places (docs/adr/0007).
// Timers, vblank and the GE are serviced, and interrupts delivered, when the machine clock reaches `next_event`.
void service(Cpu& c);
inline void tick(Cpu& c, u32 instructions) {
  *c.clock += instructions;
  if (PSPRT_UNLIKELY(*c.clock >= *c.next_event)) {
    c.pc = 0;
    service(c);
  }
}
// The same with the address of the block entered: only remembered for the moments the machine is serviced, where a save state resumes from it.
inline void tick(Cpu& c, u32 instructions, u32 pc) {
  *c.clock += instructions;
  if (PSPRT_UNLIKELY(*c.clock >= *c.next_event)) {
    c.pc = pc;
    service(c);
  }
}

}  // namespace psprt
