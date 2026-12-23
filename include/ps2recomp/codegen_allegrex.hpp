// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "ps2recomp/codegen.hpp"
#include "ps2recomp/psp_module.hpp"

namespace ps2recomp::allegrex {

// Turns every function found by `analyze` (with AnalysisOptions::isa = Isa::Allegrex) into C++ that runs on the psprt library. The files are the
// ones of the other generators (see codegen.hpp) with these differences:
//   * a function is `void f_XXXXXXXX(psprt::Cpu&)`; register_<ns>() hands the table, the import list and the facts about the module to
//     psprt::register_module();
//   * `jal` is a C++ call, `jr ra` a return, `jr rX` and `jalr` go through psprt::call (a jump table the analysis resolved becomes a switch over
//     the table's targets, which are labels of the function); a call of an import stub is a call of psprt::import_call with the import's index;
//   * there is no load delay slot; branch-likely instructions skip the delay slot when not taken;
//   * psprt::tick(c, n) charges a block where control lands at its start (the function entry, a jump target, the code after a branch or call and
//     its delay slot) with the instructions up to and including the next branch or jump and its delay slot; the interpreter charges the same
//     (docs/adr/0007). With GenOptions::trace_blocks every jump target reports itself to psprt::trace_block;
//   * VFPU instructions are calls of psprt::ops::vfpu with the encoding (a few of them, the loads, stores and moves, have their own helpers).
// Output is deterministic and is a translation of the player's module: never commit or distribute it.
std::vector<GenFile> generate(const PspModule& module, const Analysis& analysis, const GenOptions& options, GenStats* stats = nullptr);

}  // namespace ps2recomp::allegrex
