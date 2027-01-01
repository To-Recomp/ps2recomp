// SPDX-License-Identifier: GPL-3.0-or-later
// What generated code includes: every instruction semantic plus the entry points for calls it cannot resolve at generation
// time, system calls and traps.
#pragma once

#include <atomic>
#include <cstddef>
#include <vector>

#include "ps2rt/fpu.hpp"
#include "ps2rt/mmi.hpp"
#include "ps2rt/ops.hpp"
#include "ps2rt/vu0.hpp"

namespace ps2rt {

// A debugging aid: with trace_enabled set, every recompiled function records its entry address, the return address and the first
// three arguments in a ring of the last calls (see trace_dump). Costs one predictable branch per call when off.
struct TraceEntry {
  u32 function, ra;
  u64 a0, a1, a2;
};
extern bool trace_enabled;
// Functions whose every entry is printed to stderr as it happens (with --trace); see trace_watch.
void trace_watch(u32 function);
void trace_enter(Cpu& c, u32 function);
std::vector<TraceEntry> trace_dump();  // oldest first
// With tracing on, every function is also recorded the first time it is entered: the order in which a program meets its code.
std::vector<TraceEntry> trace_first_calls();

using Func = void (*)(Cpu&);

struct FuncEntry {
  u32 addr;
  Func fn;
};

// The recompiled program's function table, sorted by address. Replaces any earlier table.
void register_functions(const FuncEntry* table, std::size_t count);
// The function that starts exactly at `addr`, or nullptr.
Func find_function(u32 addr);

// Code that is loaded after start-up (overlays): its functions are registered with the contents of the file they were generated from
// (size and 64-bit FNV-1a hash). A call to an address inside an overlay's range runs the overlay's function once the memory there holds
// exactly that file; loading something else over it (a disc read, a transfer from the IOP) or flushing the instruction cache (after a
// load by the program's own copy) makes it unknown until the memory matches again. Several overlays may share one address range, only the one that matches is active.
struct OverlayInfo {
  const char* name;
  u32 base;
  u32 size;
  u64 hash;
};
void register_overlay(const OverlayInfo& info, const FuncEntry* table, std::size_t count);
// Memory in [lo, hi) may have been overwritten (by a device, or by a program that then flushed the instruction cache).
void invalidate_overlays(u32 lo, u32 hi);
// FNV-1a over `size` bytes: what the generator stores in OverlayInfo::hash.
u64 overlay_hash(const u8* data, std::size_t size);

// Calls of recompiled code that the generator could not bind to a function: jalr, jr through a register, a branch out of
// the function. All three run the function at `addr` and fault when there is none.
void call(Cpu& c, u32 addr);

// Raised by code the generator knew to be invalid (an undecodable word, a fall-through into nothing).
[[noreturn]] void bad_code(Cpu& c, u32 pc, const char* why);
[[noreturn]] void trap(Cpu& c, u32 pc);
[[noreturn]] void do_break(Cpu& c, u32 pc, u32 code);

// The kernel plugs in here (see kernel.hpp). `syscall` runs the system call whose number is in $v1; `preempt` is called
// when the instruction budget runs out and may switch threads or deliver interrupts.
struct Hooks {
  void (*syscall)(Cpu& c, u32 pc) = nullptr;
  void (*preempt)(Cpu& c) = nullptr;
  u64 (*now_ns)(Cpu& c) = nullptr;  // the guest clock, for COP0 Count; null before a kernel runs
};
Hooks& hooks();

inline void do_syscall(Cpu& c, u32 pc) {
  if (!hooks().syscall) bad_code(c, pc, "syscall with no kernel installed");
  hooks().syscall(c, pc);
}
void preempt_slow(Cpu& c);
// The budget counter of the thread that is running (set whenever it reaches the kernel). A read of a device register spends part of
// it: a program that polls a register for a completion must give the kernel, which finishes the device's work, a chance within a
// few polls rather than after thousands.
extern thread_local int* running_budget;
// What a read of a device register spends of the budget besides the poll that counts it (see Memory::slow_read).
constexpr int kDeviceReadCost = 64;
// Polls the thread that entered the kernel through preempt_slow spent since its last slice (device reads count extra): the work the
// kernel charges to the guest clock.
extern thread_local int slice_polls;
// Called on every backward branch and function entry: a counter, and the kernel on the rare overflow.
inline void poll(Cpu& c) {
  if (--c.budget < 0) preempt_slow(c);
}

// The back edge of a loop the generator found can only wait (see Generator::pure_wait_loop: no stores, no calls to known functions,
// no traps): it counts like poll(), and when one pass leaves the registers as they were (and no indirect call ran in it) nothing the
// loop can see changes until the kernel runs again, so the passes that would use up the rest of the time slice are skipped: the
// budget is charged for them at once and the loop is left at the point where it would have yielded. The guest sees the same machine
// at the same guest time, without the host spending the time.
void spin_check(Cpu& c, u32 site);
inline void spin_poll(Cpu& c, u32 site) {
  if (--c.budget < 0) {
    preempt_slow(c);
    return;
  }
  spin_check(c, site);
}
// Passes skipped by spin_poll (diagnostics).
extern std::atomic<unsigned long long> spin_skipped_polls;

}  // namespace ps2rt
