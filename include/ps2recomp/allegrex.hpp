// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

#include "ps2recomp/r5900.hpp"

namespace ps2recomp::allegrex {

// Decoder for the PSP's Allegrex core (MIPS32 release 2 subset plus Allegrex extensions, COP0, COP1 single-precision FPU, VFPU).
// Answers with the R5900 decoder's `Insn` so flow classes and the disassembler are shared. There is no load delay slot; branches and
// jumps have one delay slot, branch-likely nullifies it when not taken. Words that are no Allegrex instruction are invalid.
r5900::Insn decode(std::uint32_t raw, std::uint32_t pc);

}  // namespace ps2recomp::allegrex
