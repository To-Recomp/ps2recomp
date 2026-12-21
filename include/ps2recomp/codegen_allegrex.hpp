// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "ps2recomp/codegen.hpp"

namespace ps2recomp::allegrex {

// An import stub of the module: calls to `stub` go to the HLE function of (library, nid).
struct ImportRef {
  std::uint32_t stub = 0;
  std::string library;
  std::uint32_t nid = 0;
  std::string name;  // for the comments of the generated table; may be empty
};

// Turns every function found by `analyze` (with AnalysisOptions::isa = Isa::Allegrex) into C++ that runs on the psprt library. Files as
// for the PS1 generator (codegen_r3000.hpp): <ns>.hpp, <ns>_table.cpp, <ns>_NNN.cpp, CMakeLists.txt (library `<ns>_recomp`), with these
// differences:
//   * the Allegrex has no load delay slot, so a load is a plain assignment; branch-likely runs its delay slot only when taken;
//   * a function is `void f_XXXXXXXX(psprt::Cpu&)`; register_<ns>() hands the function table and the import table (`imports`: stub
//     address, library, NID) to psprt::register_functions / psprt::register_imports; calls to a stub (not a function of the table) go
//     through psprt::call, which reaches the HLE function of the import;
//   * psprt::tick(c, n) runs at the function entry and at the target of every backward branch.
// The output is a translation of the player's module: never commit or distribute it.
std::vector<GenFile> generate(const Elf& elf, const Analysis& analysis, const GenOptions& options, const std::vector<ImportRef>& imports,
                              GenStats* stats = nullptr);

}  // namespace ps2recomp::allegrex
