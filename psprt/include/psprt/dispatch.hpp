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
// As interpret(), but the run ends at the first `jr ra` to `ra_entry` (instead of the caller's ra).
void interpret_until(Cpu& c, u32 entry, u32 ra_entry);
// A generated function reached its `jr ra` with ra different from the one it was called with (the code returns through a rewritten return address,
// e.g. a patch hook that makes its caller's epilogue run twice): continue at ra in the interpreter until the code returns to `expected_ra`.
void interpret_return(Cpu& c, u32 expected_ra);
extern u64 g_interpreted_instructions;  // how many instructions the interpreter has run (statistics)

}  // namespace psprt
