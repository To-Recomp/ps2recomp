// SPDX-License-Identifier: GPL-3.0-or-later
// VU0 macro mode: the arithmetic instruction words. SPECIAL1 (function 0..0x3B) is handled here, SPECIAL2 in vu0_special2.cpp.
#include "ps2rt/vu0.hpp"
#include "vu0_impl.hpp"

namespace ps2rt::vu0 {

using namespace detail;

void exec_special2(Cpu& c, u32 raw);
void exec_integer(Cpu& c, u32 raw);
void exec_scalar_operand(Cpu& c, u32 raw);

void exec(Cpu& c, u32 raw) {
  const u32 dest = (raw >> 21) & 0xF;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31, fd = (raw >> 6) & 31, f = raw & 63;
  if ((raw >> 26) != 0x12 || !(raw & 0x02000000u)) bad(raw);
  if (f >= 0x3C) {
    exec_special2(c, raw);
    return;
  }
  if (f >= 0x30) {
    exec_integer(c, raw);
    return;
  }
  switch (f) {
    case 0x00: case 0x01: case 0x02: case 0x03: write(c, fd, dest, compute(c, Kind::Add, dest, fs, bc(f), ft)); return;
    case 0x04: case 0x05: case 0x06: case 0x07: write(c, fd, dest, compute(c, Kind::Sub, dest, fs, bc(f), ft)); return;
    case 0x08: case 0x09: case 0x0A: case 0x0B: write(c, fd, dest, compute(c, Kind::Madd, dest, fs, bc(f), ft)); return;
    case 0x0C: case 0x0D: case 0x0E: case 0x0F: write(c, fd, dest, compute(c, Kind::Msub, dest, fs, bc(f), ft)); return;
    case 0x10: case 0x11: case 0x12: case 0x13: write(c, fd, dest, compute(c, Kind::Max, dest, fs, bc(f), ft)); return;
    case 0x14: case 0x15: case 0x16: case 0x17: write(c, fd, dest, compute(c, Kind::Mini, dest, fs, bc(f), ft)); return;
    case 0x18: case 0x19: case 0x1A: case 0x1B: write(c, fd, dest, compute(c, Kind::Mul, dest, fs, bc(f), ft)); return;
    default: break;
  }
  exec_scalar_operand(c, raw);
}

}  // namespace ps2rt::vu0
