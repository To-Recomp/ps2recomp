// SPDX-License-Identifier: GPL-3.0-or-later
// VU0 macro mode: SPECIAL2 (function 0x3C..0x3F, the operation is selected by the fd field too). Accumulator forms,
// conversions and moves are here; loads/stores, the divider and the random unit are in vu0_memory.cpp.
#include <cmath>

#include "ps2rt/vu0.hpp"
#include "vu0_impl.hpp"

namespace ps2rt::vu0 {

using namespace detail;

void exec_opmula(Cpu& c, u32 raw);
void exec_memory_divider(Cpu& c, u32 raw, unsigned idx);

namespace {

constexpr int kItofShift[4] = {0, 4, 12, 15};

void convert_itof(Cpu& c, u32 dest, unsigned fs, unsigned ft, int shift) {
  if (ft == 0) return;
  const Reg128 s = c.vu.vf[fs];
  for (int i = 0; i < 4; ++i) {
    if (lane(dest, i)) c.vu.vf[ft].f[i] = static_cast<float>(static_cast<double>(s.sw[i]) / static_cast<double>(1 << shift));
  }
}

void convert_ftoi(Cpu& c, u32 dest, unsigned fs, unsigned ft, int shift) {
  if (ft == 0) return;
  const Reg128 s = c.vu.vf[fs];
  for (int i = 0; i < 4; ++i) {
    if (!lane(dest, i)) continue;
    const double d = din(s.f[i]) * static_cast<double>(1 << shift);
    c.vu.vf[ft].sw[i] = d >= 2147483647.0 ? INT32_MAX : (d <= -2147483648.0 ? INT32_MIN : static_cast<s32>(d));
  }
}

void clip_w(Cpu& c, unsigned fs, unsigned ft) {
  const double w = std::fabs(din(c.vu.vf[ft].f[3]));
  u32 bits = 0;
  for (int i = 0; i < 3; ++i) {
    const double x = din(c.vu.vf[fs].f[i]);
    if (x > w) bits |= 1u << (2 * i);
    if (x < -w) bits |= 2u << (2 * i);
  }
  c.vu.clip = ((c.vu.clip << 6) | bits) & 0xFFFFFF;
}

}  // namespace

void exec_special2(Cpu& c, u32 raw) {
  const u32 dest = (raw >> 21) & 0xF;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31, fd = (raw >> 6) & 31, f = raw & 63;
  Vu0& v = c.vu;
  const unsigned idx = (fd << 2) | (f & 3);
  switch (idx) {
    case 0: case 1: case 2: case 3: write_acc(c, dest, compute(c, Kind::Add, dest, fs, bc(idx), ft)); return;
    case 4: case 5: case 6: case 7: write_acc(c, dest, compute(c, Kind::Sub, dest, fs, bc(idx), ft)); return;
    case 8: case 9: case 10: case 11: write_acc(c, dest, compute(c, Kind::Madd, dest, fs, bc(idx), ft)); return;
    case 12: case 13: case 14: case 15: write_acc(c, dest, compute(c, Kind::Msub, dest, fs, bc(idx), ft)); return;
    case 16: case 17: case 18: case 19: convert_itof(c, dest, fs, ft, kItofShift[idx & 3]); return;
    case 20: case 21: case 22: case 23: convert_ftoi(c, dest, fs, ft, kItofShift[idx & 3]); return;
    case 24: case 25: case 26: case 27: write_acc(c, dest, compute(c, Kind::Mul, dest, fs, bc(idx), ft)); return;
    case 28: write_acc(c, dest, compute(c, Kind::Mul, dest, fs, Src::Q, 0)); return;
    case 29:  // vabs
      for (int i = 0; i < 4 && ft; ++i) if (lane(dest, i)) v.vf[ft].w[i] = v.vf[fs].w[i] & 0x7FFFFFFFu;
      return;
    case 30: write_acc(c, dest, compute(c, Kind::Mul, dest, fs, Src::I, 0)); return;
    case 31: clip_w(c, fs, ft); return;
    case 32: write_acc(c, dest, compute(c, Kind::Add, dest, fs, Src::Q, 0)); return;
    case 33: write_acc(c, dest, compute(c, Kind::Madd, dest, fs, Src::Q, 0)); return;
    case 34: write_acc(c, dest, compute(c, Kind::Add, dest, fs, Src::I, 0)); return;
    case 35: write_acc(c, dest, compute(c, Kind::Madd, dest, fs, Src::I, 0)); return;
    case 36: write_acc(c, dest, compute(c, Kind::Sub, dest, fs, Src::Q, 0)); return;
    case 37: write_acc(c, dest, compute(c, Kind::Msub, dest, fs, Src::Q, 0)); return;
    case 38: write_acc(c, dest, compute(c, Kind::Sub, dest, fs, Src::I, 0)); return;
    case 39: write_acc(c, dest, compute(c, Kind::Msub, dest, fs, Src::I, 0)); return;
    case 40: write_acc(c, dest, compute(c, Kind::Add, dest, fs, Src::Vec, ft)); return;
    case 41: write_acc(c, dest, compute(c, Kind::Madd, dest, fs, Src::Vec, ft)); return;
    case 42: write_acc(c, dest, compute(c, Kind::Mul, dest, fs, Src::Vec, ft)); return;
    case 44: write_acc(c, dest, compute(c, Kind::Sub, dest, fs, Src::Vec, ft)); return;
    case 45: write_acc(c, dest, compute(c, Kind::Msub, dest, fs, Src::Vec, ft)); return;
    case 46: exec_opmula(c, raw); return;
    case 47: return;  // vnop
    case 48:          // vmove ft, fs
      for (int i = 0; i < 4 && ft; ++i) if (lane(dest, i)) v.vf[ft].w[i] = v.vf[fs].w[i];
      return;
    case 49: {  // vmr32: every lane takes its upper neighbour, w takes x
      const Reg128 s = v.vf[fs];
      for (int i = 0; i < 4 && ft; ++i) if (lane(dest, i)) v.vf[ft].w[i] = s.w[(i + 1) & 3];
      return;
    }
    default: exec_memory_divider(c, raw, idx); return;
  }
}

}  // namespace ps2rt::vu0
