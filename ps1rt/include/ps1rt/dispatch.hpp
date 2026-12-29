// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstddef>

#include "ps1rt/cpu.hpp"

namespace ps1rt {

using Fn = void (*)(Cpu&);
struct FuncEntry { u32 addr; Fn fn; };

// Registers the functions generated from the resident executable (`entries` sorted or not; addresses are virtual, KSEG0 form). The
// table must stay valid for the life of the program.
void register_functions(const FuncEntry* entries, std::size_t count);

// A code overlay: the functions generated from a code file that the game loads at [base, base + size) at run time. Overlay files mix code
// with data the program changes while it runs, so the overlay is recognised by its code alone: `hash` is the FNV-1a 64-bit hash of the
// bytes of `ranges` (virtual address ranges inside the overlay, concatenated in order). The dispatcher picks the overlay whose hash matches
// RAM when the game has flushed the instruction cache (FlushCache) or a DMA wrote into the window. Overlays whose windows do not overlap
// (the program's code slots) are all in effect at once; each is looked up only for addresses inside its own window.
struct CodeRange { u32 begin, end; };
struct OverlayDesc { const char* name; u32 base, size; u64 hash; const FuncEntry* entries; std::size_t count; const CodeRange* ranges; std::size_t nranges; };
void register_overlay(const OverlayDesc& overlay);

u64 fnv1a(const u8* data, std::size_t size);
// Whether the overlay called `name` (the `<ns>` of its OverlayDesc) is in RAM now: its code is what the game has loaded.
bool overlay_in_ram(Cpu& c, const char* name);

// The interpreter: runs the code at `entry` that no generated function covers, as a callee of the current caller: executes until a jump
// through a register to the value `ra` held at entry (the return), then returns. Calls to addresses with generated code go through call().
void interpret(Cpu& c, u32 entry);
// Continues the program from the block entry in c.pc (with the load in flight in c.pend_reg / c.pend_val), whose time is already charged: how a save
// state resumes. Runs in the interpreter until the program returns to address 0; calls into generated code go through call().
void interpret_resume(Cpu& c);
// Forgets which code overlays were recognised in RAM (the memory was replaced): the next call identifies them again.
void reset_overlay_state(Cpu& c);

}  // namespace ps1rt
