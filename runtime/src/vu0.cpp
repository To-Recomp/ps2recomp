// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/vu0.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "ps2rt/fpu.hpp"
#include "vu0_impl.hpp"

namespace ps2rt::vu0 {

void qmfc2(Cpu& c, unsigned rt, unsigned vf) { if (rt) c.r[rt] = c.vu.vf[vf & 31]; }
void qmtc2(Cpu& c, unsigned rt, unsigned vf) { if (vf & 31) c.vu.vf[vf & 31] = c.r[rt]; }

void lqc2(Cpu& c, unsigned vt, unsigned rs, s32 off) {
  const Reg128 m = c.mem->rd128(ea(c, rs, off));
  if (vt & 31) c.vu.vf[vt & 31] = m;
}
void sqc2(Cpu& c, unsigned vt, unsigned rs, s32 off) { c.mem->wr128(ea(c, rs, off), c.vu.vf[vt & 31]); }

}  // namespace ps2rt::vu0
