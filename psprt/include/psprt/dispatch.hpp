// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstddef>

#include "psprt/cpu.hpp"

namespace psprt {

using Fn = void (*)(Cpu&);
struct FuncEntry { u32 addr; Fn fn; };

// One function the module imports through a stub: the stub's address in the image, the library, the NID, and the function's name when the NID
// database knew it (the runtime binds by name, then by the NID of its HLE functions' names).
struct ImportDesc { u32 stub; const char* library; u32 nid; const char* name; };

// What the generator knows about the module it translated; handed to register_module() by the generated `register_<ns>()`.
struct ModuleDesc {
  const char* name;
  u32 base;              // load address of the (relocatable) image
  u32 text_lo, text_hi;  // [lo, hi) of .text; code addresses outside are not generated and run in the interpreter
  u32 start, stop;       // module_start / module_stop
  u32 gp;
  u32 start_priority, start_stack;  // module_start_thread_parameter, 0 when absent
  u64 text_hash;         // FNV-1a of the relocated .text bytes: the player's BOOT.BIN must be the one the code came from
  const FuncEntry* functions;
  std::size_t function_count;
  const ImportDesc* imports;
  std::size_t import_count;
};
void register_module(const ModuleDesc& module);
const ModuleDesc* registered_module();

u64 fnv1a(const u8* data, std::size_t size);

// Calls the code at `addr` as `jalr` or a tail `jr` does, with the registers as they are: the generated function when there is one, else the
// interpreter. Returns when the callee returns.
void call(Cpu& c, u32 addr);
// The part of call() that is not the interpreter: an HLE import stub or generated code. False (nothing ran) when `addr` has to be interpreted.
bool call_native(Cpu& c, u32 addr);
// Whether `addr` is the stub of an imported function (its code is never run: a call or a jump to it is the HLE function).
bool is_import_stub(u32 addr);
// The interpreter: runs the code at `entry` that no generated function covers, as a callee of the current caller: executes until a jump through
// `ra` to the value `ra` held at entry (the return), then returns. Calls to addresses with generated code go through call().
// A `jr ra` to some other address continues there in the same host frame, unless it is the return address of an enclosing interpreter frame
// reached through interpreted calls only (code that returns through a rewritten return address, e.g. a patch hook whose callee runs its caller's
// epilogue): then the frames in between are unwound and that frame returns, so such a return cannot pile up host stack.
void interpret(Cpu& c, u32 entry);
// The entry of the generated function that holds `addr` (0 when `addr` is outside the generated code).
u32 function_start(u32 addr);
// As interpret(), but the run ends at the first `jr ra` to `ra_entry` (instead of the caller's ra). `host_fn` is the function whose host frame
// this run stands for (0: none): in generated mode a `jr ra` into the generated code of any other function is a return into a host frame further
// up the stack; the run ends there with Cpu::xfer set to that address and that frame's owner continues it.
void interpret_until(Cpu& c, u32 entry, u32 ra_entry, u32 host_fn);
// Continues a thread at `pc` in the interpreter until it returns to `ra_entry`: how a save state resumes a thread, with nothing of the generated code's
// host stack above it. `landing`: `pc` starts a block whose time is not charged yet (false: a tick charged it before the state was taken). Calls into
// generated code go through call() as usual.
void interpret_resume(Cpu& c, u32 pc, u32 ra_entry, bool landing);
// A callee of the generated function `fn` returned with Cpu::xfer set (its `jr ra` went to an address other than the one it was called with: a
// patch hook that makes its caller's epilogue run twice, or that pops more frames than it pushed). When the address is in `fn` (or in no
// generated function) the code continues there in the interpreter until `fn` returns to `ra0`; otherwise Cpu::xfer stays set and `fn` returns
// at once, so that the host frames between the callee and the frame that owns the address unwind instead of nesting deeper.
void xfer_resume(Cpu& c, u32 ra0, u32 fn);
// call() for the kernel and the thread start: nothing above to continue a pending Cpu::xfer, so it is run to the end here.
void call_top(Cpu& c, u32 addr);
extern u64 g_interpreted_instructions;  // how many instructions the interpreter has run (statistics)

}  // namespace psprt
