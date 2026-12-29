// SPDX-License-Identifier: GPL-3.0-or-later
// Save states of the whole machine (see Machine::save_state in machine.hpp).
#include "ps1rt/dispatch.hpp"
#include "ps1rt/machine.hpp"

namespace ps1rt {


void Machine::sync(Ar& ar) {
  ar.tag(0x4d414331);
  Cpu& c = cpu;
  ar(c.r)(c.hi)(c.lo)(c.cop0)(c.gte.data)(c.gte.ctrl)(c.cycles)(c.next_event)(c.pc)(c.pend_reg)(c.pend_val);
  ar(ram)(scratch)(i_stat)(i_mask);
  dma.sync(ar);
  timers.sync(ar);
  gpu.sync(ar);
  spu.sync(ar);
  cdrom.sync(ar);
  mdec.sync(ar);
  sio.sync(ar);
  kernel.sync(ar);
  ar.tag(0x454e4431);
}

bool Machine::save_state(std::vector<u8>& out) {
  if (!state_safe()) return false;
  Ar ar(out);
  sync(ar);
  return true;
}

bool Machine::load_state(const u8* data, std::size_t size) {
  Ar ar(data, size);
  sync(ar);
  if (!ar.ok() || ar.left() != 0) return false;
  delivering = false;  // (hle_depth is not touched: the HLE scopes the load unwinds give it back)
  reset_overlay_state(cpu);
  return true;
}

void Machine::resume() { interpret_resume(cpu); }

}  // namespace ps1rt
