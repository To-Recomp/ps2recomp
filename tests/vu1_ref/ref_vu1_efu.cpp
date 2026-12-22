// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 extended functional unit: results go to P after the instruction's latency (WAITP waits for it, MFP before it reads the
// old P). The transcendental functions use the C library (the hardware uses polynomial approximations; the difference is in the
// last bits of the mantissa and is not reproduced).
#include <cmath>

#include "ps2rt/fpu.hpp"
#include "ref_vu1.hpp"

namespace ps2rt::vu1ref {

void Core::efu(unsigned idx, u32 raw) {
  const unsigned fs = (raw >> 11) & 31, fsf = (raw >> 21) & 3;
  // The vf lanes the instruction reads; a new EFU instruction waits for the one before.
  unsigned lanes = 8u >> fsf;
  if (idx >= 112 && idx <= 115) lanes = 0xE;
  else if (idx == 116) lanes = 0xC;
  else if (idx == 117) lanes = 0xA;
  else if (idx == 118) lanes = 0xF;
  need_vf(fs, lanes);
  wait_p();
  auto in = [&](int k) { return fpu::in(fpu::as_bits(vf[fs].f[k])); };
  const double x = in(0), y = in(1), z = in(2), w = in(3), s = in(static_cast<int>(fsf));
  const double len2 = x * x + y * y + z * z;
  const double fmax = fpu::as_float(fpu::kFmax);
  auto atan_div = [&](double num, double den) {
    if (den == 0.0) return num == 0.0 ? 0.0 : (num > 0 ? 1.5707963267948966 : -1.5707963267948966);
    return std::atan(num / den);
  };
  double d = 0;
  int lat = 0;
  switch (idx) {
    case 112: d = len2; lat = 11; break;                                         // ESADD
    case 113: d = len2 == 0.0 ? fmax : 1.0 / len2; lat = 18; break;              // ERSADD
    case 114: d = std::sqrt(len2); lat = 18; break;                              // ELENG
    case 115: d = len2 == 0.0 ? fmax : 1.0 / std::sqrt(len2); lat = 24; break;   // ERLENG
    case 116: d = atan_div(y, x); lat = 54; break;                               // EATANxy
    case 117: d = atan_div(z, x); lat = 54; break;                               // EATANxz
    case 118: d = x + y + z + w; lat = 12; break;                                // ESUM
    case 120: d = std::sqrt(std::fabs(s)); lat = 12; break;                      // ESQRT
    case 121: d = s == 0.0 ? fmax : 1.0 / std::sqrt(std::fabs(s)); lat = 18; break;  // ERSQRT
    case 122: d = s == 0.0 ? fmax : 1.0 / s; lat = 12; break;                    // ERCPR
    case 124: d = std::sin(s); lat = 29; break;                                  // ESIN
    case 125: d = std::atan(s); lat = 54; break;                                 // EATAN
    case 126: d = std::exp(-s); lat = 44; break;                                 // EEXP
    default: throw Fault("VU1: unsupported EFU instruction");
  }
  u32 fl = 0;
  p_new = fpu::as_float(fpu::out(d, fl));
  p_pend = true;
  p_ready = cycle + static_cast<u64>(lat);
}

}  // namespace ps2rt::vu1ref
