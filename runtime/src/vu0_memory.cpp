// SPDX-License-Identifier: GPL-3.0-or-later
// VU0 macro mode: quadword loads and stores through the integer registers, the divide/square-root unit, the random-number
// register, and the coprocessor control registers (cfc2/ctc2).
#include <cmath>
#include <cstring>

#include "ps2rt/vu0.hpp"
#include "vu0_impl.hpp"

namespace ps2rt::vu0 {

using namespace detail;

void exec_memory_divider(Cpu& c, u32 raw, unsigned idx) {
  const u32 dest = (raw >> 21) & 0xF;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31;
  const unsigned fsf = (raw >> 21) & 3, ftf = (raw >> 23) & 3;
  Vu0& v = c.vu;
  switch (idx) {
    case 52:    // vlqi
    case 54: {  // vlqd: vf[ft] = quad at vi[fs]; vlqi increments after, vlqd decrements before
      const unsigned r = fs & 15;
      if (idx == 54) v.vi[r] = static_cast<u16>(v.vi[r] - 1);
      Reg128 m;
      std::memcpy(&m, quad(c, r), 16);
      for (int i = 0; i < 4 && ft; ++i) if (lane(dest, i)) v.vf[ft].w[i] = m.w[i];
      if (idx == 52) v.vi[r] = static_cast<u16>(v.vi[r] + 1);
      return;
    }
    case 53:    // vsqi
    case 55: {  // vsqd: the quad at vi[ft] receives vf[fs]; vsqi increments after, vsqd decrements before
      const unsigned r = ft & 15;
      if (idx == 55) v.vi[r] = static_cast<u16>(v.vi[r] - 1);
      u8* p = quad(c, r);
      Reg128 m;
      std::memcpy(&m, p, 16);
      for (int i = 0; i < 4; ++i) if (lane(dest, i)) m.w[i] = v.vf[fs].w[i];
      std::memcpy(p, &m, 16);
      if (idx == 53) v.vi[r] = static_cast<u16>(v.vi[r] + 1);
      return;
    }
    case 56: {  // vdiv: Q = fs.fsf / ft.ftf
      const u32 a = v.vf[fs].w[fsf], b = v.vf[ft].w[ftf];
      if ((b & 0x7F800000) == 0) {
        set_q(c, fpu::as_float(((a ^ b) & 0x80000000u) | fpu::kFmax), ((a & 0x7F800000) == 0) ? kInvalid : kDiv);
      } else {
        u32 fl = 0;
        set_q(c, fpu::as_float(fpu::out(fpu::in(a) / fpu::in(b), fl)), 0);
      }
      return;
    }
    case 57: {  // vsqrt: Q = sqrt(|ft.ftf|)
      const u32 b = v.vf[ft].w[ftf];
      u32 fl = 0;
      set_q(c, fpu::as_float(fpu::out(std::sqrt(std::fabs(fpu::in(b))), fl) & 0x7FFFFFFFu), (b & 0x80000000u) ? kInvalid : 0);
      return;
    }
    case 58: {  // vrsqrt: Q = fs.fsf / sqrt(|ft.ftf|)
      const u32 a = v.vf[fs].w[fsf], b = v.vf[ft].w[ftf];
      u32 fl = 0;
      if ((b & 0x7F800000) == 0) {
        set_q(c, fpu::as_float((a & 0x80000000u) | fpu::kFmax), ((a & 0x7F800000) == 0) ? kInvalid : kDiv);
      } else {
        set_q(c, fpu::as_float(fpu::out(fpu::in(a) / std::sqrt(std::fabs(fpu::in(b))), fl)), (b & 0x80000000u) ? kInvalid : 0);
      }
      return;
    }
    case 59: return;  // vwaitq
    case 60:          // vmtir: vi[ft] = low 16 bits of fs.fsf
      if (ft & 15) v.vi[ft & 15] = static_cast<u16>(v.vf[fs].w[fsf]);
      return;
    case 61:  // vmfir: the sign-extended integer register fills the selected lanes of vf[ft]
      for (int i = 0; i < 4 && ft; ++i) if (lane(dest, i)) v.vf[ft].sw[i] = static_cast<s16>(v.vi[fs & 15]);
      return;
    case 62: {  // vilwr: vi[ft] = the selected lane of the quad at vi[fs]
      Reg128 m;
      std::memcpy(&m, quad(c, fs), 16);
      for (int i = 0; i < 4; ++i) if (lane(dest, i) && (ft & 15)) v.vi[ft & 15] = static_cast<u16>(m.w[i]);
      return;
    }
    case 63: {  // viswr: the selected lanes of the quad at vi[fs] receive vi[ft]
      u8* p = quad(c, fs);
      Reg128 m;
      std::memcpy(&m, p, 16);
      for (int i = 0; i < 4; ++i) if (lane(dest, i)) m.w[i] = v.vi[ft & 15];
      std::memcpy(p, &m, 16);
      return;
    }
    case 64:    // vrnext
    case 65: {  // vrget: vf[ft] lanes = R (vrnext advances the generator first)
      if (idx == 64) {
        const u32 x = (v.r >> 4) & 1, y = (v.r >> 22) & 1;
        v.r = (((v.r << 1) ^ x ^ y) & 0x7FFFFF) | 0x3F800000;
      }
      for (int i = 0; i < 4 && ft; ++i) if (lane(dest, i)) v.vf[ft].w[i] = v.r;
      return;
    }
    case 66: v.r = (v.vf[fs].w[fsf] & 0x7FFFFF) | 0x3F800000; return;  // vrinit
    case 67: v.r = ((v.r ^ v.vf[fs].w[fsf]) & 0x7FFFFF) | 0x3F800000; return;  // vrxor
    default: bad(raw);
  }
}

void cfc2(Cpu& c, unsigned rt, unsigned reg) {
  u32 value = 0;
  if (reg < 16) {
    value = c.vu.vi[reg];
  } else {
    switch (reg) {
      case kStatus: value = c.vu.status; break;
      case kMac: value = c.vu.mac; break;
      case kClip: value = c.vu.clip; break;
      case kR: value = c.vu.r; break;
      case kI: std::memcpy(&value, &c.vu.i, 4); break;
      case kQ: std::memcpy(&value, &c.vu.q, 4); break;
      case kP: std::memcpy(&value, &c.vu.p, 4); break;
      case kCmsar0: value = c.vu.cmsar0; break;
      case kFbrst: value = c.vu.fbrst; break;
      default: break;  // TPC, VPU_STAT and the rest read as zero: no micro program ever runs
    }
  }
  ws(c, rt, static_cast<s32>(value));
}

void ctc2(Cpu& c, unsigned rt, unsigned reg) {
  const u32 value = W(c, rt);
  if (reg < 16) {
    if (reg) c.vu.vi[reg] = static_cast<u16>(value);
    return;
  }
  switch (reg) {
    case kStatus: c.vu.status = value & 0xFFF; c.vu.sticky = value & 0xFC0; break;
    case kMac: c.vu.mac = value & 0xFFFF; break;
    case kClip: c.vu.clip = value & 0xFFFFFF; break;
    case kR: c.vu.r = (value & 0x7FFFFF) | 0x3F800000; break;
    case kI: std::memcpy(&c.vu.i, &value, 4); break;
    case kQ: std::memcpy(&c.vu.q, &value, 4); break;
    case kCmsar0: c.vu.cmsar0 = value & 0xFFFF; break;
    case kFbrst: c.vu.fbrst = value & 0x0C0C; break;
    default: break;
  }
}

}  // namespace ps2rt::vu0
