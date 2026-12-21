// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

#include "ps2recomp/r5900.hpp"

namespace ps2recomp::r3000 {

// Decoder for the PlayStation 1's R3000A (MIPS I, COP0, the GTE as COP2). It answers with the R5900 decoder's `Insn`: flow
// classes, operand layouts and the disassembler are shared. Opcodes the R3000A lacks (64-bit, MMI, likely branches, COP1, ll/sc,
// traps) are invalid. Branches and jumps have one delay slot; loads have one too, which the code generator has to honour, not the
// discovery.
r5900::Insn decode(std::uint32_t raw, std::uint32_t pc);

}  // namespace ps2recomp::r3000
