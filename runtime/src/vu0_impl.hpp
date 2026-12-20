// SPDX-License-Identifier: GPL-3.0-or-later
// Helpers shared by the VU0 macro-mode sources (not installed).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "ps2rt/fpu.hpp"
#include "ps2rt/vu0.hpp"

namespace ps2rt::vu0::detail {

constexpr u32 kZ = 1, kS = 2, kU = 4, kO = 8, kInvalid = 0x10, kDiv = 0x20;  // status flags; the sticky copies are shifted left 6

inline bool lane(u32 dest, int i) { return (dest >> (3 - i)) & 1; }  // x is the top bit of the dest field
inline double din(float f) { return fpu::in(fpu::as_bits(f)); }

// One instruction's result: the four lanes and the MAC flag they produce.
struct Out {
  float v[4] = {0, 0, 0, 0};
  u32 mac = 0;
};

// Converts one lane's double result and collects its MAC bits (x is the high bit of each nibble: sign 15..12, zero 11..8,
// underflow 7..4, overflow 3..0).
inline float lane_out(Out& o, int i, double d) {
  u32 fl = 0;
  const u32 bits = fpu::out(d, fl);
  const u32 bit = 8u >> i;
  if (bits & 0x80000000u) o.mac |= bit << 12;
  if ((bits & 0x7FFFFFFFu) == 0) o.mac |= bit << 8;
  if (fl & fpu::kU) o.mac |= bit << 4;
  if (fl & fpu::kO) o.mac |= bit;
  return fpu::as_float(bits);
}

// Status flags from a MAC value: Z S U O are the OR over the lanes; the sticky copies accumulate.
inline void set_flags(Vu0& v, u32 mac) {
  v.mac = mac;
  const u32 now = ((mac >> 8) & 0xF ? kZ : 0) | ((mac >> 12) & 0xF ? kS : 0) | ((mac >> 4) & 0xF ? kU : 0) | (mac & 0xF ? kO : 0);
  v.sticky |= now << 6;
  v.status = (v.status & (kInvalid | kDiv)) | now | (v.sticky & 0xFC0);
}

inline void write(Cpu& c, unsigned reg, u32 dest, const Out& o, bool flags = true) {
  if (reg != 0) {
    for (int i = 0; i < 4; ++i) if (lane(dest, i)) c.vu.vf[reg].f[i] = o.v[i];
  }
  if (flags) set_flags(c.vu, o.mac);
}
inline void write_acc(Cpu& c, u32 dest, const Out& o) {
  for (int i = 0; i < 4; ++i) if (lane(dest, i)) c.vu.acc[i] = o.v[i];
  set_flags(c.vu, o.mac);
}

enum class Src { Vec, X, Y, Z, W, Q, I };
enum class Kind { Add, Sub, Mul, Madd, Msub, Max, Mini };

// The second operand of a macro instruction: a register, one broadcast lane, Q or I.
inline double operand(const Cpu& c, Src s, unsigned ft, int i) {
  switch (s) {
    case Src::Vec: return din(c.vu.vf[ft].f[i]);
    case Src::X: return din(c.vu.vf[ft].f[0]);
    case Src::Y: return din(c.vu.vf[ft].f[1]);
    case Src::Z: return din(c.vu.vf[ft].f[2]);
    case Src::W: return din(c.vu.vf[ft].f[3]);
    case Src::Q: return din(c.vu.q);
    case Src::I: return din(c.vu.i);
  }
  return 0;
}

inline Out compute(const Cpu& c, Kind k, u32 dest, unsigned fs, Src s, unsigned ft) {
  Out o;
  for (int i = 0; i < 4; ++i) {
    if (!lane(dest, i)) continue;
    const double a = din(c.vu.vf[fs].f[i]), b = operand(c, s, ft, i), acc = din(c.vu.acc[i]);
    double r = 0;
    switch (k) {
      case Kind::Add: r = a + b; break;
      case Kind::Sub: r = a - b; break;
      case Kind::Mul: r = a * b; break;
      case Kind::Madd: r = acc + a * b; break;
      case Kind::Msub: r = acc - a * b; break;
      case Kind::Max: r = std::max(a, b); break;
      case Kind::Mini: r = std::min(a, b); break;
    }
    o.v[i] = lane_out(o, i, r);
  }
  return o;
}

inline Src bc(unsigned n) { return static_cast<Src>(1 + (n & 3)); }

[[noreturn]] inline void bad(u32 raw) {
  char b[64];
  std::snprintf(b, sizeof b, "VU0: unsupported instruction word 0x%08x", raw);
  throw Fault(b);
}

// Quotient/square-root unit: Q is set, and the I (invalid) and D (divide by zero) status flags are replaced.
inline void set_q(Cpu& c, float q, u32 flag) {
  c.vu.q = q;
  if (flag) c.vu.sticky |= flag << 6;
  c.vu.status = (c.vu.status & 0xF) | flag | (c.vu.sticky & 0xFC0);
}

// The quadword of VU0 data memory addressed by an integer register.
inline u8* quad(Cpu& c, unsigned vi) { return c.mem->vu0_data() + ((static_cast<u32>(c.vu.vi[vi & 15]) * 16) & 0xFFF); }

}  // namespace ps2rt::vu0::detail
