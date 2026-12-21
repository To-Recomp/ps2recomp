// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps1rt/machine.hpp"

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
  cpu.next_event = cpu.cycles + kQuantum;
  timers.tick(cpu.cycles);
  gpu.tick(cpu.cycles);
  cdrom.tick(cpu.cycles);
  spu.tick(cpu.cycles);
  sio.tick(cpu.cycles);
  if ((i_stat & i_mask) != 0) cpu.cop0[13] |= 0x400; else cpu.cop0[13] &= ~0x400u;
  // Hardware interrupt 0 (IP2) is delivered when SR.IE and SR.IM2 allow it, and not from inside a handler.
  if (!delivering && (i_stat & i_mask) != 0 && (cpu.cop0[12] & 1) && (cpu.cop0[12] & 0x400)) {
    delivering = true;
    kernel.interrupt(cpu);
    delivering = false;
  }
  if (on_event) on_event();
}

void Machine::ram_written(u32 addr, u32 len) {
  const u32 lo = addr & 0x1fffff;
  if (lo - cpu.ovl_lo < cpu.ovl_len || cpu.ovl_lo - lo < len) cpu.ovl_dirty = true;
}

void service(Cpu& c) { c.m.run_events(); }

}  // namespace ps1rt
