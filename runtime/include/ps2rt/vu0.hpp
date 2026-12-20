// SPDX-License-Identifier: GPL-3.0-or-later
// VU0 as a coprocessor of the EE ("macro mode"): COP2 arithmetic, moves and loads/stores. Micro programs (vcallms) are not
// supported and fault. Arithmetic uses the same non-IEEE float rules as the FPU (see fpu.hpp); MAC and status flags are
// updated by the instructions that update them on the hardware.
#pragma once

#include "ps2rt/ops.hpp"

namespace ps2rt {
namespace vu0 {

// Control register numbers of cfc2/ctc2 (0..15 are the integer registers).
constexpr unsigned kStatus = 16, kMac = 17, kClip = 18, kR = 20, kI = 21, kQ = 22, kP = 23, kTpc = 26, kCmsar0 = 27, kFbrst = 28,
                   kVpuStat = 29, kCmsar1 = 31;

// Runs one COP2 arithmetic or move instruction word (opcode COP2 with the CO bit set). Faults on vcallms/vcallmsr and on
// words that are not VU0 instructions.
void exec(Cpu& c, u32 raw);

void qmfc2(Cpu& c, unsigned rt, unsigned vf);
void qmtc2(Cpu& c, unsigned rt, unsigned vf);
void cfc2(Cpu& c, unsigned rt, unsigned reg);
void ctc2(Cpu& c, unsigned rt, unsigned reg);
void lqc2(Cpu& c, unsigned vt, unsigned rs, s32 off);
void sqc2(Cpu& c, unsigned vt, unsigned rs, s32 off);

}  // namespace vu0

inline void op_vu0(Cpu& c, u32 raw) { vu0::exec(c, raw); }
inline void op_qmfc2(Cpu& c, unsigned rt, unsigned vf) { vu0::qmfc2(c, rt, vf); }
inline void op_qmtc2(Cpu& c, unsigned rt, unsigned vf) { vu0::qmtc2(c, rt, vf); }
inline void op_cfc2(Cpu& c, unsigned rt, unsigned reg) { vu0::cfc2(c, rt, reg); }
inline void op_ctc2(Cpu& c, unsigned rt, unsigned reg) { vu0::ctc2(c, rt, reg); }
inline void op_lqc2(Cpu& c, unsigned vt, unsigned rs, s32 off) { vu0::lqc2(c, vt, rs, off); }
inline void op_sqc2(Cpu& c, unsigned vt, unsigned rs, s32 off) { vu0::sqc2(c, vt, rs, off); }

}  // namespace ps2rt
