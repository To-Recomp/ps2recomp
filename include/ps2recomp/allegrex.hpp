// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <string>

#include "ps2recomp/r5900.hpp"

namespace ps2recomp::allegrex {

// Decoder for the PSP's Allegrex core (MIPS32 release 2 subset plus Allegrex extensions, COP0, COP1 single-precision FPU, VFPU).
// Answers with the R5900 decoder's `Insn` so flow classes and the disassembler are shared. There is no load delay slot; branches and
// jumps have one delay slot, branch-likely nullifies it when not taken. Words that are no Allegrex instruction are invalid.
// `rotr`/`rotrv` are the `srl`/`srlv` words with bit 21 set. The whole VFPU, `ext` and `ins` use Fmt::Ext.
r5900::Insn decode(std::uint32_t raw, std::uint32_t pc);

// The operand text of a Fmt::Ext instruction (with its leading space, and a size suffix such as ".q" for VFPU names).
std::string operands(const r5900::Insn& i);

// VFPU instructions carry a vector size in bits 7 and 15: 1 (.s), 2 (.p), 3 (.t) or 4 (.q) elements.
inline unsigned vfpu_size(std::uint32_t raw) { return 1 + ((raw >> 7) & 1) + ((raw >> 14) & 2); }

}  // namespace ps2recomp::allegrex
