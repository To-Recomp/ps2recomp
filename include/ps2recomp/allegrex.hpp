// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <string>

#include "ps2recomp/r5900.hpp"

namespace ps2recomp::allegrex {

// Decoder for the PSP's Allegrex core (MIPS32 release 2 subset plus Allegrex extensions, COP0, COP1 single-precision FPU, VFPU).
// Answers with the R5900 decoder's `Insn` so flow classes and the analysis are shared. There is no load delay slot; branches and
// jumps have one delay slot, branch-likely nullifies it when not taken. Words that are no Allegrex instruction are invalid.
// Names are the assembler's ("addu", "seh", "ext", "c.lt.s", "vadd.q", "lv.q" ...); VFPU instructions carry Fmt::Vfpu.
r5900::Insn decode(std::uint32_t raw, std::uint32_t pc);
// Text without the address, objdump style. VFPU operands are named the way the PSP toolchain does ("S000", "C010", "M100", "E200").
std::string disassemble(const r5900::Insn& insn);
inline bool is_vfpu(const r5900::Insn& i) { return i.fmt == r5900::Fmt::Vfpu; }

// The VFPU operand sizes: 0 single, 1 pair, 2 triple, 3 quad (the instruction's size field), as the number of elements.
inline unsigned vfpu_size(std::uint32_t raw) { return 1 + (((raw >> 7) & 1) | (((raw >> 15) & 1) << 1)); }

}  // namespace ps2recomp::allegrex
