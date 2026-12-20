// SPDX-License-Identifier: GPL-3.0-or-later
// VU0 macro mode: arithmetic whose second operand is Q, I or a whole register (SPECIAL1 functions 0x1C..0x2F).
#include "ps2rt/vu0.hpp"
#include "vu0_impl.hpp"

namespace ps2rt::vu0 {

using namespace detail;

void exec_opmsub(Cpu& c, u32 raw);

void exec_scalar_operand(Cpu& c, u32 raw) {
  const u32 dest = (raw >> 21) & 0xF;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31, fd = (raw >> 6) & 31, f = raw & 63;
  switch (f) {
    case 0x1C: write(c, fd, dest, compute(c, Kind::Mul, dest, fs, Src::Q, 0)); return;
    case 0x1D: write(c, fd, dest, compute(c, Kind::Max, dest, fs, Src::I, 0)); return;
    case 0x1E: write(c, fd, dest, compute(c, Kind::Mul, dest, fs, Src::I, 0)); return;
    case 0x1F: write(c, fd, dest, compute(c, Kind::Mini, dest, fs, Src::I, 0)); return;
    case 0x20: write(c, fd, dest, compute(c, Kind::Add, dest, fs, Src::Q, 0)); return;
    case 0x21: write(c, fd, dest, compute(c, Kind::Madd, dest, fs, Src::Q, 0)); return;
    case 0x22: write(c, fd, dest, compute(c, Kind::Add, dest, fs, Src::I, 0)); return;
    case 0x23: write(c, fd, dest, compute(c, Kind::Madd, dest, fs, Src::I, 0)); return;
    case 0x24: write(c, fd, dest, compute(c, Kind::Sub, dest, fs, Src::Q, 0)); return;
    case 0x25: write(c, fd, dest, compute(c, Kind::Msub, dest, fs, Src::Q, 0)); return;
    case 0x26: write(c, fd, dest, compute(c, Kind::Sub, dest, fs, Src::I, 0)); return;
    case 0x27: write(c, fd, dest, compute(c, Kind::Msub, dest, fs, Src::I, 0)); return;
    case 0x28: write(c, fd, dest, compute(c, Kind::Add, dest, fs, Src::Vec, ft)); return;
    case 0x29: write(c, fd, dest, compute(c, Kind::Madd, dest, fs, Src::Vec, ft)); return;
    case 0x2A: write(c, fd, dest, compute(c, Kind::Mul, dest, fs, Src::Vec, ft)); return;
    case 0x2B: write(c, fd, dest, compute(c, Kind::Max, dest, fs, Src::Vec, ft)); return;
    case 0x2C: write(c, fd, dest, compute(c, Kind::Sub, dest, fs, Src::Vec, ft)); return;
    case 0x2D: write(c, fd, dest, compute(c, Kind::Msub, dest, fs, Src::Vec, ft)); return;
    case 0x2E: exec_opmsub(c, raw); return;
    case 0x2F: write(c, fd, dest, compute(c, Kind::Mini, dest, fs, Src::Vec, ft)); return;
    default: bad(raw);
  }
}

}  // namespace ps2rt::vu0
