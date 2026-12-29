// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps1rt/machine.hpp"
#include "ps1rt/watch.hpp"

namespace ps1rt {

namespace {
constexpr u64 kQuantum = 2048;  // cycles between device ticks
}

Machine* g_machine = nullptr;

Machine::Machine()
    : cpu(*this), ram(0x200000, 0), scratch(0x400, 0), rom(0x80000, 0), dma(*this), timers(*this), gpu(*this), spu(*this), cdrom(*this),
      mdec(*this), sio(*this), kernel(*this) {
  cpu.ram = ram.data();
  cpu.scratch = scratch.data();
  cpu.next_event = kQuantum;
  g_machine = this;
}

Machine::~Machine() {
  if (g_machine == this) g_machine = nullptr;
}

void Machine::run_events() {
  // The devices are ticked on a fixed grid of kQuantum cycles, at the grid point itself rather than at the cycle count the CPU happens
  // to have reached when it noticed: generated code charges a whole block at once and overshoots by up to a block, the interpreter by
  // an instruction, and the SPU's sample clock, the vertical blank and the timers must not depend on which of the two runs the game.
  const u64 due = cpu.cycles - cpu.cycles % kQuantum;
  cpu.next_event = due + kQuantum;
  timers.tick(due);
  gpu.tick(due);
  cdrom.tick(due);
  spu.tick(due);
  sio.tick(due);
  if ((i_stat & i_mask) != 0) cpu.cop0[13] |= 0x400; else cpu.cop0[13] &= ~0x400u;
  // Hardware interrupt 0 (IP2) is delivered when SR.IE and SR.IM2 allow it, and not from inside a handler.
  if (!delivering && (i_stat & i_mask) != 0 && (cpu.cop0[12] & 1) && (cpu.cop0[12] & 0x400)) {
    // The handlers run guest code whose blocks report their own addresses: the block that was interrupted is the one a save state resumes.
    const u32 pc = cpu.pc, pend_reg = cpu.pend_reg, pend_val = cpu.pend_val;
    delivering = true;
    kernel.interrupt(cpu);
    delivering = false;
    cpu.pc = pc;
    cpu.pend_reg = pend_reg;
    cpu.pend_val = pend_val;
  }
  if (on_event) on_event();
}

void Machine::ram_written(u32 addr, u32 len) {
  if (PS1RT_UNLIKELY(g_watch != nullptr)) g_watch->external_write(cpu, addr, len);
  const u32 lo = addr & 0x1fffff;
  if (lo - cpu.ovl_lo < cpu.ovl_len || cpu.ovl_lo - lo < len) cpu.ovl_dirty = true;
}

void service(Cpu& c) { c.m.run_events(); }

}  // namespace ps1rt
