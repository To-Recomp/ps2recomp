// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "ps1rt/types.hpp"

namespace ps1rt {

// The Geometry Transformation Engine (COP2). Register numbering is the hardware's: data registers 0..31 (mfc2/mtc2/lwc2/swc2) and
// control registers 0..31 (cfc2/ctc2). Reads return the value the hardware returns (sign extensions, the "IRGB/ORGB" and "SXYP"
// special cases, LZCR computed from LZCS); writes apply the hardware's side effects.
class Gte {
public:
  u32 mfc2(unsigned reg) const;
  void mtc2(unsigned reg, u32 value);
  u32 cfc2(unsigned reg) const;
  void ctc2(unsigned reg, u32 value);
  // `command` is the 25-bit COP2 command word (instruction bits 24..0, bit 24 set). Executes RTPS, RTPT, NCLIP, OP, DPCS, INTPL, MVMVA,
  // NCDS, CDP, NCDT, NCCS, CC, NCS, NCT, SQR, DCPL, DPCT, AVSZ3, AVSZ4, GPF, GPL, NCCT with the saturation flags (FLAG, control 31).
  void command(u32 command);

  u32 data[32] = {};
  u32 ctrl[32] = {};
};

}  // namespace ps1rt
