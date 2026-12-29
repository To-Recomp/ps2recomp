// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps1rt/machine.hpp"

namespace ps1rt {

namespace {
// Counter clock sources: 0 = system clock; counter 0 also the dot clock (about sysclock / 6 for 320 pixels), counter 1 hblank,
// counter 2 sysclock / 8.
u32 divisor(unsigned i, u32 mode, u32 scanline) {
  const u32 src = (mode >> 8) & 3;
  if (i == 0) return (src & 1) ? 6 : 1;
  if (i == 1) return (src & 1) ? (scanline ? scanline : 2146) : 1;
  return (src & 2) ? 8 : 1;
}
}  // namespace

void Timers::sync(Ar& ar) {
  ar.tag(0x54494d31);
  ar(t_)(last_);
}

u32 Timers::current(unsigned i) const { return t_[i].value; }

u32 Timers::read(u32 off, unsigned size) {
  const unsigned i = off >> 4;
  if (i > 2) return 0;
  tick(m_.cpu.cycles);
  u32 v = 0;
  switch (off & 0xc) {
    case 0: v = t_[i].value & 0xffff; break;
    case 4:
      v = t_[i].mode;
      t_[i].mode &= ~((1u << 11) | (1u << 12));  // the "reached" flags clear on read
      break;
    case 8: v = t_[i].target; break;
  }
  v >>= 8 * (off & 3);
  return size >= 4 ? v : v & ((1u << (8 * size)) - 1);
}

void Timers::write(u32 off, unsigned size, u32 value) {
  (void)size;
  const unsigned i = off >> 4;
  if (i > 2) return;
  tick(m_.cpu.cycles);
  switch (off & 0xc) {
    case 0: t_[i].value = value & 0xffff; break;
    case 4:
      t_[i].mode = (value & 0x3ff) | (1u << 10);  // bit 10 = 1: no interrupt request
      t_[i].value = 0;
      t_[i].fired = false;
      break;
    case 8: t_[i].target = value & 0xffff; break;
  }
}

void Timers::tick(u64 now) {
  if (now <= last_) return;  // a register access already caught up to the CPU's cycle count, past the device grid point
  const u64 elapsed = now - last_;
  last_ = now;
  for (unsigned i = 0; i < 3; ++i) {
    Counter& t = t_[i];
    const u32 div = divisor(i, t.mode, m_.gpu.cycles_per_scanline());
    // Counter 2 with synchronisation mode 0 or 3 is stopped.
    if (i == 2 && (t.mode & 1) && (((t.mode >> 1) & 3) == 0 || ((t.mode >> 1) & 3) == 3)) continue;
    t.base += elapsed;
    const u64 ticks = t.base / div;
    t.base %= div;
    u64 v = t.value + ticks;
    const bool reset_at_target = t.mode & 8;
    if (t.target != 0 || reset_at_target) {
      const u32 limit = reset_at_target ? t.target + 1 : 0x10000;
      if (t.value <= t.target && v > t.target) {
        t.mode |= 1u << 11;
        if ((t.mode & (1u << 4)) && (!t.fired || (t.mode & (1u << 6)))) { m_.raise(static_cast<Irq>(static_cast<u32>(Irq::Timer0) + i)); t.fired = true; }
      }
      if (reset_at_target && v >= limit) v %= limit;
    }
    if (v > 0xffff) {
      t.mode |= 1u << 12;
      if ((t.mode & (1u << 5)) && (!t.fired || (t.mode & (1u << 6)))) { m_.raise(static_cast<Irq>(static_cast<u32>(Irq::Timer0) + i)); t.fired = true; }
      v &= 0xffff;
    }
    t.value = static_cast<u32>(v);
  }
}

}  // namespace ps1rt
