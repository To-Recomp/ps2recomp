// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/elf.hpp"

namespace ps2recomp {

struct GenOptions {
  std::string ns = "game";                  // namespace of the generated functions
  std::uint32_t instructions_per_file = 12000;  // a translation unit is closed once it holds this many instructions
  // Overlay mode (overlay_size != 0): the functions go into a table registered with ps2rt::register_overlay, together with the size
  // and hash of the image they were generated from; no main program, no CMakeLists.txt.
  std::uint32_t overlay_base = 0, overlay_size = 0;
  std::uint64_t overlay_hash = 0;
  // PS1 only: every `jal` goes through ps1rt::call() instead of a direct C++ call, so that PS1RT_INTERP_RANGE / PS1RT_DIFF_FUNC can single out
  // any function (slower; a debugging aid for code generator bugs).
  bool dispatch_calls = false;
  // PS1 only: every basic block reports its address to ps1rt::trace_block() (PS1RT_DIFF_FUNC compares it with the interpreter).
  bool trace_blocks = false;
  // PS2 only, a debugging aid: every store instruction first records its own address in `c.pc_hint` (the store watch of the runtime, built with
  // PS2RT_STORE_WATCH, then names the instruction that wrote, not only the last function entered).
  bool store_pc = false;
  // Names of functions by entry address (a table the player made, see read_name_table): each generated function gets a `// name` comment line above it.
  // Comments only: function names, symbols and behaviour of the generated code do not change.
  std::map<std::uint32_t, std::string> names;
  // Main program only: sources of the overlays' libraries to add to CMakeLists.txt and their namespaces, registered by register_<ns>().
  std::vector<std::string> overlay_sources, overlay_namespaces;
};

// Function names by entry address: those of the program, and those of each PS1 overlay (whose code reuses the program's addresses).
struct NameTable {
  std::map<std::uint32_t, std::string> program;
  std::map<std::string, std::map<std::uint32_t, std::string>> overlays;
};

// Reads `ADDRESS<TAB>NAME[<TAB>more]` lines (ADDRESS in hex, with or without 0x, or OVERLAY:ADDRESS for the code of a PS1 overlay; `#` starts a
// comment; a first column that is not an address, such as a header line, is skipped). Throws ps2recomp::Error when the file cannot be read.
NameTable read_name_table(const std::string& path);

// `// name` line for a function, empty when the table has none.
std::string name_comment(const GenOptions& o, std::uint32_t entry);

struct GenFile {
  std::string name;  // relative path, '/' separated
  std::string text;
};

struct GenStats {
  std::uint32_t functions = 0;
  std::uint32_t instructions = 0;            // emitted, shared code counted once per function that contains it
  std::uint32_t tail_calls = 0;              // branches and jumps turned into calls of another function
  std::uint32_t indirect_jumps = 0;          // jr through a register that went to the run-time dispatcher
  std::uint32_t invalid_words = 0;           // undecodable words emitted as run-time faults
  std::map<std::string, std::uint32_t> mnemonics;  // how often each instruction was emitted
};

// Turns every function found by `analyze` into C++ that runs on the ps2rt library:
//   <ns>.hpp        declarations of every function and register_<ns>()
//   <ns>_table.cpp  the function table behind register_<ns>()
//   <ns>_NNN.cpp    function bodies, in files of about `instructions_per_file` instructions
//   CMakeLists.txt  a static library `<ns>_recomp` linking ps2rt
// A function becomes `void f_XXXXXXXX(ps2rt::Cpu&)`. Direct calls become C++ calls, branches become gotos, delay slots are
// copied in front of the branch they belong to (before it when the branch condition cannot be affected, otherwise after the
// condition is evaluated). Code reachable from a function's entry belongs to that function even when the analysis
// attributed it to another one, so shared epilogues are duplicated rather than jumped into.
// The output is a translation of the player's executable: it is produced on the player's machine and must never be committed or
// distributed. It is deterministic for a given executable.
std::vector<GenFile> generate(const Elf& elf, const Analysis& analysis, const GenOptions& options, GenStats* stats = nullptr);

}  // namespace ps2recomp
