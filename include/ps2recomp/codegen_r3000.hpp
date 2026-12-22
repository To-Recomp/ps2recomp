// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "ps2recomp/codegen.hpp"

namespace ps2recomp::r3000 {

// Turns every function found by `analyze` (with AnalysisOptions::isa = Isa::R3000) into C++ that runs on the ps1rt library. The files
// are the ones of the PlayStation 2 generator (see codegen.hpp) with these differences:
//   * a function is `void f_XXXXXXXX(ps1rt::Cpu&)`; register_<ns>() hands the table to ps1rt::register_functions, or, in overlay mode
//     (GenOptions::overlay_size != 0), to ps1rt::register_overlay with the name <ns>, the base, size and the FNV-1a hash of the bytes of its functions (an overlay is recognised by its code; its data changes at run time);
//   * `jal` is a C++ call, `jr ra` a return, `jr rX` and `jalr` go through ps1rt::call (a jump table the analysis resolved becomes a
//     switch over the table's targets, which are labels of the function);
//   * the load delay slot is honoured: a load's register keeps its old value for the next executed instruction. In straight-line code
//     that is a rewrite of the pair; for a load in a branch delay slot the instruction at each destination is copied with the load
//     pending (the generator keeps going until the pending load has retired). A load in the delay slot of `jr ra` retires before the
//     return (the caller's first instruction sees the loaded value, a case no compiler emits);
//   * ps1rt::tick(c, n) runs when control enters a block (function entry, a jump or branch landing, the instruction after a branch
//     or call: a block is the instructions up to the next branch or jump and its delay slot) with the number of its instructions. The
//     interpreter charges the same blocks at the same moments, so the cycle counter, the time a device access sees and the moment the
//     devices are ticked and interrupts delivered are identical in both engines (ADR 0006). A label in the middle of a block has two
//     entries: `L_` for a jump (charges the rest of the block), `LB_` for the code falling into it (already charged);
//   * there is no main program: the recompiled library is linked by the runner of the game.
// Output is deterministic and is a translation of the player's executable: never commit or distribute it.
std::vector<GenFile> generate(const Elf& elf, const Analysis& analysis, const GenOptions& options, GenStats* stats = nullptr);

}  // namespace ps2recomp::r3000
