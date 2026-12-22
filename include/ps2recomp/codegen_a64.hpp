// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "ps2recomp/codegen.hpp"
#include "ps2recomp/nro.hpp"

namespace ps2recomp::a64 {

// Turns every function of an AArch64 NRO module into C++ that runs on the a64rt library. Output files:
//   <ns>.hpp        declarations of every function and register_<ns>()
//   <ns>_table.cpp  the function table, the import thunks and register_<ns>()
//   <ns>_NNN.cpp    function bodies
//   CMakeLists.txt  a static library `<ns>_recomp` linking a64rt
// A function is `void f_XXXXXXXX(a64rt::Cpu&)` (XXXXXXXX: its offset in the image), arguments and results travel in the Cpu's x/v registers as
// in the AArch64 procedure call standard. Direct calls are C++ calls, `ret` is a return, branches inside the function are gotos, a branch to another
// function is a call followed by a return (tail call), `blr` and a branch through a register that leaves the function go through
// a64rt::call_indirect, a jump table the analysis resolved is a switch over its targets. A call through the module's PLT is a call of the import.
// Functions come from the module's dynamic symbols, `bl` targets, pointers in relocated data and the init array; the code of a function is what its
// entry reaches (shared tails are duplicated, not jumped into). Output is deterministic and is a translation of the player's module: never commit or
// distribute it.
std::vector<GenFile> generate(const Nro& module, const GenOptions& options, GenStats* stats = nullptr);

}  // namespace ps2recomp::a64
