// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The PSP kernel as the recompiled program sees it: threads (one runs at a time, switched cooperatively at blocking calls, at the clock's
// events and when an HLE call wakes a more urgent thread), semaphores, event flags, callbacks, the clock and the user memory heap.
#include <functional>
#include <string>

#include "psprt/machine.hpp"

namespace psprt {

constexpr u32 kErrTimeout = 0x800201a8, kErrBadId = 0x80020190, kErrIllegalAddr = 0x800200d3, kErrNoMemory = 0x80020190 + 0x1c;

inline u32 arg(const Cpu& c, unsigned n) { return c.r[4 + n]; }  // PSP ABI: eight register arguments, $a0..$a3 then $t0..$t3
inline void ret(Cpu& c, u32 v) { c.r[2] = v; }

// Starts the program: creates the main thread at `entry` (gp = `gp`) with the module's arguments and runs the machine until the program
// exits (sceKernelExitGame, the main thread ending, or a deadlock). Returns the exit code.
int run_machine(Machine& m, u32 entry, u32 gp, u32 image_end, const std::string& arg0, const std::function<void()>& main_loop = {});
// True once the program has exited (sceKernelExitGame, no thread left): a `main_loop` of run_machine must return then.
[[noreturn]] void machine_exit(int code);  // sceKernelExitGame
bool machine_exited();
int machine_exit_code();

// The clock in microseconds (the PSP's 222 MHz CPU clock: one executed instruction counts as one cycle).
u64 system_time_us();

// Guest memory for the HLE (sceKernelAllocPartitionMemory, thread stacks): returns 0 when exhausted. `high` allocates from the top.
u32 guest_alloc(u32 size, u32 align, bool high);
void guest_free(u32 addr);

// Registers the HLE functions of each library (hle_*.cpp).
void register_hle_kernel();
void register_hle_io();
void register_hle_system();
void register_hle_utility();
void register_hle_savedata();
void register_hle_audio();  // sceAudio (hle_audio.cpp)
void register_hle_atrac();  // sceAtrac3plus (hle_atrac.cpp)
void register_hle_sas();    // sceSasCore (hle_sas.cpp)
void register_hle_mpeg();   // sceMpeg (hle_mpeg.cpp)
void register_all_hle();

// Blocks the current thread for the vertical blank (sceDisplayWaitVblank*).
void wait_vblank(Cpu& c);
// Prints every thread's state to stderr (debugging; the runner calls it at the frame limit when PSPRT_DUMP_THREADS is set).
void dump_threads();
// Called by the HLE after waking threads or signalling: switches to a more urgent ready thread now.
void reschedule_if_needed(Cpu& c);

// Runs a guest function from the HLE (callbacks, interrupt handlers) on a scratch CPU state and returns $v0.
u32 call_guest(Cpu& c, u32 fn, u32 a0, u32 a1, u32 a2, u32 a3);

}  // namespace psprt
