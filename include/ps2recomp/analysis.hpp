// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <map>
#include <set>
#include <vector>

#include "ps2recomp/elf.hpp"
#include "ps2recomp/r5900.hpp"

namespace ps2recomp {

struct Function {
  std::uint32_t entry = 0;
  std::uint32_t end = 0;  // exclusive: last owned instruction (delay slot included) + 4
  std::uint32_t instructions = 0;
  std::vector<std::uint32_t> calls;         // direct jal / bal targets
  std::vector<std::uint32_t> tail_targets;  // `j` targets outside the function
  unsigned indirect_jumps = 0;              // jr rs (not ra) the analysis could not resolve
  unsigned jump_tables = 0;                 // jr rs resolved to a table of local targets
  std::map<std::uint32_t, std::vector<std::uint32_t>> table_targets;  // address of such a jr -> the targets of its table
  unsigned indirect_calls = 0;              // jalr
};

enum class Origin : std::uint8_t { EntryPoint, DirectCall, CodePointer, DataPointer, JumpTable, Sweep, Leaf };

struct Analysis {
  std::map<std::uint32_t, Function> functions;  // by entry
  std::map<std::uint32_t, Origin> origins;
  std::uint32_t code_lo = 0, code_hi = 0;
  std::vector<std::uint32_t> owner;  // per word of [code_lo, code_hi): entry of the owning function, 0 = unreached
  std::uint32_t reached_words = 0;       // instructions owned by a function
  std::uint32_t invalid_words = 0;       // words reached by control flow that are not R5900 instructions
  std::set<std::uint32_t> invalid_at;    // where
};

// A pointer to something that is not a prologue is still taken for a function when it directly follows a `jr ra` and its delay
// slot (or alignment padding) and everything reachable from it decodes (a leaf function without a stack frame, called only through a pointer): Origin::Leaf.
// Static function discovery without symbols: recursive descent from the entry point, `jal` targets,
// jump tables of `jr` (lui + lw + jr), constants built by lui + addiu/ori and data words that point at
// something that starts like a function. Everything that is only guessed (code and data pointers) must
// look like a prologue (`addiu/daddiu sp,sp,-N` within the first instructions) to be accepted.
// A last pass looks for prologues (`addiu sp,sp,-N`) that nothing reaches (functions called through
// vtables or tables built at run time) inside the span covered by the code found so far; such a candidate
// is kept only when everything reachable from it decodes as valid instructions.
enum class Isa : std::uint8_t { R5900, R3000, Allegrex };

struct AnalysisOptions {
  // The instruction set of the executable (the PlayStation 1's R3000A or the PS2's R5900).
  Isa isa = Isa::R5900;
  // The executable range holds only code (an overlay's text): functions are looked for in all of it, not only in the part the entry
  // point reaches, and the sweep covers it entirely. For a program the range after the reached code is data that merely decodes.
  bool whole_code_range = false;
  // Entry points the program's own code does not reach: targets of direct calls in other images (overlays call back into the program,
  // into functions nothing in the executable calls). Seeds that lie outside the code range are ignored.
  std::vector<std::uint32_t> extra_entries;
};
Analysis analyze(const Elf& elf, const AnalysisOptions& options = {});

}  // namespace ps2recomp
