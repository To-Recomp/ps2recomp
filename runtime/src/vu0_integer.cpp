// SPDX-License-Identifier: GPL-3.0-or-later
// VU0 macro mode: the integer-register instructions of SPECIAL1 (functions 0x30..0x3B).
#include "ps2rt/vu0.hpp"
#include "vu0_impl.hpp"

namespace ps2rt::vu0 {

using namespace detail;

void exec_integer(Cpu& c, u32 raw) {
  const unsigned ft = (raw >> 16) & 15, fs = (raw >> 11) & 15, fd = (raw >> 6) & 31, f = raw & 63;
  Vu0& v = c.vu;
  switch (f) {
    case 0x30:  // viadd
      if (fd & 15) v.vi[fd & 15] = static_cast<u16>(v.vi[fs] + v.vi[ft]);
      return;
    case 0x31:  // visub
      if (fd & 15) v.vi[fd & 15] = static_cast<u16>(v.vi[fs] - v.vi[ft]);
      return;
    case 0x32: {  // viaddi: the 5-bit immediate sits in the fd field
      const s32 imm = static_cast<s32>(fd << 27) >> 27;
      if (ft) v.vi[ft] = static_cast<u16>(v.vi[fs] + imm);
      return;
    }
    case 0x34:  // viand
      if (fd & 15) v.vi[fd & 15] = v.vi[fs] & v.vi[ft];
      return;
    case 0x35:  // vior
      if (fd & 15) v.vi[fd & 15] = v.vi[fs] | v.vi[ft];
      return;
    case 0x38:
    case 0x39:
      throw Fault("VU0: micro programs (vcallms) are not supported");
    default:
      bad(raw);
  }
}

}  // namespace ps2rt::vu0
