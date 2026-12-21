// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/allegrex.hpp"

namespace ps2recomp::allegrex {

r5900::Insn decode(std::uint32_t raw, std::uint32_t pc) {
  r5900::Insn i;
  i.raw = raw;
  i.pc = pc;
  return i;  // placeholder: every word is invalid until the decoder lands
}

}  // namespace ps2recomp::allegrex
