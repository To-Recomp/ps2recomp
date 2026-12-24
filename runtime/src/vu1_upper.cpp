// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 upper (FMAC) instructions. Float semantics are those of the EE FPU (fpu.hpp): no NaN/Inf, denormals flush to zero,
// results truncate toward zero and saturate to +-Fmax. MAC bits per lane: zero 3..0, sign 7..4, underflow 11..8, overflow 15..12
// with x as the top bit of each nibble. MAX/MINI/ABS/FTOI/ITOF do not touch the flags.
#include <cmath>
#include <cstdio>
#include <cstdlib>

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

// The instruction's kind and operand form are compile-time here: one instantiation per pair, so the lane loop is straight-line code.
template <Kind K, Src S>
void arith_t(Core& c, Pending& o, u32 dest, unsigned fs, unsigned ft, bool to_acc, unsigned fd) {
  constexpr bool kBroadcast = S >= Src::X && S <= Src::W;
  constexpr bool kUsesAcc = K == Kind::Madd || K == Kind::Msub;  // the accumulator is forwarded inside the FMAC: no stall
  constexpr bool kFlags = K != Kind::Max && K != Kind::Mini;
  c.need_vf(fs, dest);
  if constexpr (S == Src::Vec) c.need_vf(ft, dest);
  else if constexpr (kBroadcast) c.need_vf(ft, 8u >> (static_cast<int>(S) - 1));
  float scalar_raw = 0;
  double scalar = 0;
  if constexpr (S == Src::Q) {
    scalar_raw = c.read_q();
    scalar = din(scalar_raw);
  } else if constexpr (S == Src::I) {
    scalar_raw = c.i;
    scalar = din(scalar_raw);
  } else if constexpr (kBroadcast) {
    scalar_raw = c.vf[ft].f[static_cast<int>(S) - 1];
    scalar = din(scalar_raw);
  }
  for (int i = 0; i < 4; ++i) {
    if (!lane(dest, i)) continue;
    const float araw = c.vf[fs].f[i];
    const double a = din(araw);
    float braw = scalar_raw;
    double b = scalar;
    if constexpr (S == Src::Vec) {
      braw = c.vf[ft].f[i];
      b = din(braw);
    }
    if constexpr (K == Kind::Max || K == Kind::Mini) {
      // The comparison flushes denormals, the result is the winning operand's own bits: MAXi against an integer constant
      // loaded with LOI is how programs move small integers into vector registers.
      o.v[i] = (K == Kind::Max ? a > b : a < b) ? araw : braw;
      continue;
    }
    double r = 0;
    if constexpr (K == Kind::Add) r = a + b;
    else if constexpr (K == Kind::Sub) r = a - b;
    else if constexpr (K == Kind::Mul) r = a * b;
    else if constexpr (K == Kind::Madd) r = din(c.acc[i]) + a * b;
    else r = din(c.acc[i]) - a * b;
    (void)kUsesAcc;
    o.v[i] = lane_out(o, i, r, kFlags);
  }
  o.dest = dest;
  o.flags = kFlags;
  if (to_acc) {
    o.acc = true;
  } else {
    o.vf = true;
    o.fd = fd;
  }
}

using ArithFn = void (*)(Core&, Pending&, u32, unsigned, unsigned, bool, unsigned);

template <Kind K>
constexpr void fill_row(ArithFn* row) {
  row[static_cast<int>(Src::Vec)] = &arith_t<K, Src::Vec>;
  row[static_cast<int>(Src::X)] = &arith_t<K, Src::X>;
  row[static_cast<int>(Src::Y)] = &arith_t<K, Src::Y>;
  row[static_cast<int>(Src::Z)] = &arith_t<K, Src::Z>;
  row[static_cast<int>(Src::W)] = &arith_t<K, Src::W>;
  row[static_cast<int>(Src::Q)] = &arith_t<K, Src::Q>;
  row[static_cast<int>(Src::I)] = &arith_t<K, Src::I>;
}

struct ArithTable {
  ArithFn fn[7][7];
  ArithTable() {
    fill_row<Kind::Add>(fn[static_cast<int>(Kind::Add)]);
    fill_row<Kind::Sub>(fn[static_cast<int>(Kind::Sub)]);
    fill_row<Kind::Mul>(fn[static_cast<int>(Kind::Mul)]);
    fill_row<Kind::Madd>(fn[static_cast<int>(Kind::Madd)]);
    fill_row<Kind::Msub>(fn[static_cast<int>(Kind::Msub)]);
    fill_row<Kind::Max>(fn[static_cast<int>(Kind::Max)]);
    fill_row<Kind::Mini>(fn[static_cast<int>(Kind::Mini)]);
  }
};

void arith(Core& c, Pending& o, Kind k, u32 dest, unsigned fs, Src s, unsigned ft, bool to_acc, unsigned fd) {
  static const ArithTable table;
  table.fn[static_cast<int>(k)][static_cast<int>(s)](c, o, dest, fs, ft, to_acc, fd);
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

void Core::decode(Dec& d, u64 word) {
  const u32 lo = static_cast<u32>(word), hi = static_cast<u32>(word >> 32);
  d = Dec();
  d.raw = word;
  d.unop = (hi & 0x7FFu) == 0x2FFu;
  d.lnop = lo == 0x8000033Cu;
  d.lfcset = (lo >> 25) == 0x11;
  d.lvf = static_cast<u8>(lower_vf_dest(lo));
  // the arithmetic instructions whose operands are simply dest, fs, ft, fd
  const u32 dest = (hi >> 21) & 0xF;
  const unsigned ft = (hi >> 16) & 31, fs = (hi >> 11) & 31, fd = (hi >> 6) & 31, f = hi & 63;
  d.udest = static_cast<u8>(dest); d.ufs = static_cast<u8>(fs); d.uft = static_cast<u8>(ft); d.ufd = static_cast<u8>(fd);
  static const ArithTable table;
  const auto pick = [&](Kind k, Src s, bool acc) {
    d.ufn = table.fn[static_cast<int>(k)][static_cast<int>(s)];
    d.uacc = acc;
    static const bool nofast = std::getenv("NOFAST") != nullptr;  // debugging: the scalar routines only
    d.fast = nofast ? nullptr : fast_for(static_cast<int>(k), static_cast<int>(s), dest);
    d.dropl = d.fast && !acc && fd && d.lvf == fd;
    d.fk = static_cast<s8>(k);
    d.fsrc = static_cast<s8>(s);
    d.urs = static_cast<u8>(dest);
    d.urt = static_cast<u8>(s == Src::Vec ? dest : (s >= Src::X && s <= Src::W ? 8u >> (static_cast<int>(s) - 1) : 0u));
  };
  static const Kind kBc[7] = {Kind::Add, Kind::Sub, Kind::Madd, Kind::Msub, Kind::Max, Kind::Mini, Kind::Mul};
  if (f < 0x1C) {
    pick(kBc[f >> 2], bc(f), false);
  } else if (f < 0x30) {
    if (f == 0x2E) return;  // OPMSUB
    static const Kind kK[0x14] = {Kind::Mul, Kind::Max, Kind::Mul, Kind::Mini, Kind::Add, Kind::Madd, Kind::Add, Kind::Madd,
                                  Kind::Sub, Kind::Msub, Kind::Sub, Kind::Msub, Kind::Add, Kind::Madd, Kind::Mul, Kind::Max,
                                  Kind::Sub, Kind::Msub, Kind::Sub, Kind::Mini};
    static const Src kS[0x14] = {Src::Q, Src::I, Src::I, Src::I, Src::Q, Src::Q, Src::I, Src::I, Src::Q, Src::Q, Src::I, Src::I,
                                 Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec};
    pick(kK[f - 0x1C], kS[f - 0x1C], false);
  } else if (f >= 0x3C) {
    const unsigned idx = (fd << 2) | (f & 3);
    d.ufd = 0;
    if (idx < 16) {
      static const Kind k4[4] = {Kind::Add, Kind::Sub, Kind::Madd, Kind::Msub};
      pick(k4[idx >> 2], bc(idx), true);
    } else if ((idx >= 16 && idx <= 23) || idx == 29 || idx == 31) {
      // conversions, ABS (the result goes to the vf register in the ft field) and CLIP (no register: the clip flag, and an FCSET in the
      // lower half cannot act with it): the vector routines of vu1_fast.cpp
      static const bool nofast_special = std::getenv("NOFAST") != nullptr;
      d.fast = nofast_special ? nullptr : fast_special(idx, dest);
      if (d.fast) {
        d.fspec = static_cast<s16>(idx);
        d.urs = idx == 31 ? 0xE : static_cast<u8>(dest);
        d.urt = idx == 31 ? 1 : 0;
        d.ufd = idx == 31 ? 0 : static_cast<u8>(ft);
        d.dropl = idx == 31 ? d.lfcset : (d.ufd && d.lvf == d.ufd);
      }
    } else if (idx >= 24 && idx <= 27) {
      pick(Kind::Mul, bc(idx), true);
    } else if (idx == 28) {
      pick(Kind::Mul, Src::Q, true);
    } else if (idx == 30) {
      pick(Kind::Mul, Src::I, true);
    } else if (idx >= 32 && idx <= 45 && idx != 43) {
      static const Kind kA[14] = {Kind::Add, Kind::Madd, Kind::Add, Kind::Madd, Kind::Sub, Kind::Msub, Kind::Sub, Kind::Msub,
                                  Kind::Add, Kind::Madd, Kind::Mul, Kind::Mul, Kind::Sub, Kind::Msub};
      static const Src kT[14] = {Src::Q, Src::Q, Src::I, Src::I, Src::Q, Src::Q, Src::I, Src::I,
                                 Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec, Src::Vec};
      if (idx == 43) return;
      pick(kA[idx - 32], kT[idx - 32], true);
    }
  }
}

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
