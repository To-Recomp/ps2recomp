// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 upper (FMAC) instructions. Float semantics are those of the EE FPU (fpu.hpp): no NaN/Inf, denormals flush to zero,
// results truncate toward zero and saturate to +-Fmax. MAC bits per lane: zero 3..0, sign 7..4, underflow 11..8, overflow 15..12
// with x as the top bit of each nibble. MAX/MINI/ABS/FTOI/ITOF do not touch the flags.
#include <cmath>
#include <cstdio>

#include "ps2rt/fpu.hpp"
#include "vu1.hpp"

namespace ps2rt::vu1 {
namespace {

enum class Src { Vec, X, Y, Z, W, Q, I };
enum class Kind { Add, Sub, Mul, Madd, Msub, Max, Mini };

inline bool lane(u32 dest, int i) { return (dest >> (3 - i)) & 1; }
inline double din(float f) { return fpu::in(fpu::as_bits(f)); }
inline Src bc(unsigned n) { return static_cast<Src>(1 + (n & 3)); }

float lane_out(Pending& o, int i, double d, bool flags) {
  u32 fl = 0;
  const u32 bits = fpu::out(d, fl);
  if (flags) {
    const u32 bit = 8u >> i;
    if (bits & 0x80000000u) o.mac |= bit << 4;
    if ((bits & 0x7FFFFFFFu) == 0) o.mac |= bit;
    if (fl & fpu::kU) o.mac |= bit << 8;
    if (fl & fpu::kO) o.mac |= bit << 12;
  }
  return fpu::as_float(bits);
}

[[noreturn]] void bad(u32 raw) {
  char b[80];
  std::snprintf(b, sizeof b, "VU1: unsupported upper instruction 0x%08x", raw);
  throw Fault(b);
}

void arith(Core& c, Pending& o, Kind k, u32 dest, unsigned fs, Src s, unsigned ft, bool to_acc, unsigned fd) {
  c.need_vf(fs, dest);
  if (s == Src::Vec) c.need_vf(ft, dest);
  else if (s >= Src::X && s <= Src::W) c.need_vf(ft, 8u >> (static_cast<int>(s) - 1));
  const bool uses_acc = k == Kind::Madd || k == Kind::Msub;  // the accumulator is forwarded inside the FMAC: no stall
  double bq = 0;
  if (s == Src::Q) bq = fpu::in(fpu::as_bits(c.read_q()));
  if (s == Src::I) bq = fpu::in(fpu::as_bits(c.i));
  const bool flags = k != Kind::Max && k != Kind::Mini;
  for (int i = 0; i < 4; ++i) {
    if (!lane(dest, i)) continue;
    const double a = din(c.vf[fs].f[i]);
    double b = bq;
    float braw = s == Src::Q ? c.read_q() : c.i;
    if (s == Src::Vec) braw = c.vf[ft].f[i];
    else if (s >= Src::X && s <= Src::W) braw = c.vf[ft].f[static_cast<int>(s) - 1];
    if (s == Src::Vec || (s >= Src::X && s <= Src::W)) b = din(braw);
    const double ac = uses_acc ? din(c.acc[i]) : 0.0;
    double r = 0;
    switch (k) {
      case Kind::Add: r = a + b; break;
      case Kind::Sub: r = a - b; break;
      case Kind::Mul: r = a * b; break;
      case Kind::Madd: r = ac + a * b; break;
      case Kind::Msub: r = ac - a * b; break;
      case Kind::Max: r = a > b ? a : b; break;
      case Kind::Mini: r = a < b ? a : b; break;
    }
    if (k == Kind::Max || k == Kind::Mini) {
      // The comparison flushes denormals, the result is the winning operand's own bits: MAXi against an integer constant
      // loaded with LOI is how programs move small integers into vector registers.
      const float araw = c.vf[fs].f[i];
      o.v[i] = (k == Kind::Max ? a > b : a < b) ? araw : braw;
      continue;
    }
    o.v[i] = lane_out(o, i, r, flags);
  }
  o.dest = dest;
  o.flags = flags;
  if (to_acc) {
    o.acc = true;
  } else {
    o.vf = true;
    o.fd = fd;
  }
}

constexpr int kFsLane[3] = {1, 2, 0};
constexpr int kFtLane[3] = {2, 0, 1};

void opmul(Core& c, Pending& o, bool sub, unsigned fs, unsigned ft, unsigned fd) {
  c.need_vf(fs, 0xE);
  c.need_vf(ft, 0xE);
  for (int i = 0; i < 3; ++i) {
    const double p = din(c.vf[fs].f[kFsLane[i]]) * din(c.vf[ft].f[kFtLane[i]]);
    o.v[i] = lane_out(o, i, sub ? din(c.acc[i]) - p : p, true);
  }
  o.dest = 0xE;
  o.flags = true;
  if (sub) { o.vf = true; o.fd = fd; } else { o.acc = true; }
}

void convert(Core& c, Pending& o, bool ftoi, u32 dest, unsigned fs, unsigned ft, int shift) {
  c.need_vf(fs, dest);
  const Reg128 s = c.vf[fs];
  for (int i = 0; i < 4; ++i) {
    if (!lane(dest, i)) continue;
    if (ftoi) {
      const double d = din(s.f[i]) * static_cast<double>(1 << shift);
      const s32 r = d >= 2147483647.0 ? INT32_MAX : (d <= -2147483648.0 ? INT32_MIN : static_cast<s32>(d));
      o.v[i] = fpu::as_float(static_cast<u32>(r));
    } else {
      o.v[i] = static_cast<float>(s.sw[i]) / static_cast<float>(1 << shift);
    }
  }
  o.dest = dest;
  o.vf = true;
  o.fd = ft;
}

void clip_op(Core& c, Pending& o, unsigned fs, unsigned ft) {
  c.need_vf(fs, 0xE);
  c.need_vf(ft, 0x1);
  const double w = std::fabs(din(c.vf[ft].f[3]));
  u32 bits = 0;
  for (int i = 0; i < 3; ++i) {
    const double x = din(c.vf[fs].f[i]);
    if (x > w) bits |= 1u << (2 * i);
    if (x < -w) bits |= 2u << (2 * i);
  }
  o.clip = true;
  o.clipbits = bits;
}

constexpr int kShift[4] = {0, 4, 12, 15};

}  // namespace

void Core::upper(u32 raw, Pending& o) {
  const u32 dest = (raw >> 21) & 0xF;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31, fd = (raw >> 6) & 31, f = raw & 63;
  static const Kind kBc[7] = {Kind::Add, Kind::Sub, Kind::Madd, Kind::Msub, Kind::Max, Kind::Mini, Kind::Mul};
  if (f < 0x1C) {
    arith(*this, o, kBc[f >> 2], dest, fs, bc(f), ft, false, fd);
    return;
  }
  if (f < 0x30) {
    static const Kind kK[0x14] = {Kind::Mul, Kind::Max, Kind::Mul, Kind::Mini, Kind::Add, Kind::Madd, Kind::Add, Kind::Madd,
                                  Kind::Sub, Kind::Msub, Kind::Sub, Kind::Msub, Kind::Add, Kind::Madd, Kind::Mul, Kind::Max,
                                  Kind::Sub, Kind::Msub, Kind::Sub, Kind::Mini};
    if (f == 0x2E) { opmul(*this, o, true, fs, ft, fd); return; }
    static const Src kS[0x14] = {Src::Q, Src::I, Src::I, Src::I, Src::Q, Src::Q, Src::I, Src::I, Src::Q, Src::Q, Src::I, Src::I,
                                 Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec};
    const unsigned k = f - 0x1C;
    // table slot 0x12 (function 0x2E) is OPMSUB, handled above; 0x13 is MINI
    arith(*this, o, kK[k], dest, fs, kS[k], ft, false, fd);
    return;
  }
  if (f < 0x3C) bad(raw);
  const unsigned idx = (fd << 2) | (f & 3);
  switch (idx) {
    case 0: case 1: case 2: case 3: arith(*this, o, Kind::Add, dest, fs, bc(idx), ft, true, 0); return;
    case 4: case 5: case 6: case 7: arith(*this, o, Kind::Sub, dest, fs, bc(idx), ft, true, 0); return;
    case 8: case 9: case 10: case 11: arith(*this, o, Kind::Madd, dest, fs, bc(idx), ft, true, 0); return;
    case 12: case 13: case 14: case 15: arith(*this, o, Kind::Msub, dest, fs, bc(idx), ft, true, 0); return;
    case 16: case 17: case 18: case 19: convert(*this, o, false, dest, fs, ft, kShift[idx & 3]); return;
    case 20: case 21: case 22: case 23: convert(*this, o, true, dest, fs, ft, kShift[idx & 3]); return;
    case 24: case 25: case 26: case 27: arith(*this, o, Kind::Mul, dest, fs, bc(idx), ft, true, 0); return;
    case 28: arith(*this, o, Kind::Mul, dest, fs, Src::Q, ft, true, 0); return;
    case 29:  // ABS
      need_vf(fs, dest);
      for (int i = 0; i < 4; ++i) if (lane(dest, i)) o.v[i] = fpu::as_float(fpu::as_bits(vf[fs].f[i]) & 0x7FFFFFFFu);
      o.dest = dest; o.vf = true; o.fd = ft;
      return;
    case 30: arith(*this, o, Kind::Mul, dest, fs, Src::I, ft, true, 0); return;
    case 31: clip_op(*this, o, fs, ft); return;
    case 32: arith(*this, o, Kind::Add, dest, fs, Src::Q, ft, true, 0); return;
    case 33: arith(*this, o, Kind::Madd, dest, fs, Src::Q, ft, true, 0); return;
    case 34: arith(*this, o, Kind::Add, dest, fs, Src::I, ft, true, 0); return;
    case 35: arith(*this, o, Kind::Madd, dest, fs, Src::I, ft, true, 0); return;
    case 36: arith(*this, o, Kind::Sub, dest, fs, Src::Q, ft, true, 0); return;
    case 37: arith(*this, o, Kind::Msub, dest, fs, Src::Q, ft, true, 0); return;
    case 38: arith(*this, o, Kind::Sub, dest, fs, Src::I, ft, true, 0); return;
    case 39: arith(*this, o, Kind::Msub, dest, fs, Src::I, ft, true, 0); return;
    case 40: arith(*this, o, Kind::Add, dest, fs, Src::Vec, ft, true, 0); return;
    case 41: arith(*this, o, Kind::Madd, dest, fs, Src::Vec, ft, true, 0); return;
    case 42: arith(*this, o, Kind::Mul, dest, fs, Src::Vec, ft, true, 0); return;
    case 44: arith(*this, o, Kind::Sub, dest, fs, Src::Vec, ft, true, 0); return;
    case 45: arith(*this, o, Kind::Msub, dest, fs, Src::Vec, ft, true, 0); return;
    case 46: opmul(*this, o, false, fs, ft, 0); return;
    case 47: return;  // NOP
    default: bad(raw);
  }
}

}  // namespace ps2rt::vu1
