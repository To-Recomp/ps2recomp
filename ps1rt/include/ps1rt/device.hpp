// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "ps1rt/types.hpp"

namespace ps1rt {

// A block of the hardware register window 0x1f801000..0x1f802fff. `offset` is relative to the device's own base address (given where
// the device documents it); `size` is 1, 2 or 4 bytes. Reads of registers a device does not implement return 0; writes are ignored.
class Device {
public:
  virtual ~Device() = default;
  virtual u32 read(u32 offset, unsigned size) = 0;
  virtual void write(u32 offset, unsigned size, u32 value) = 0;
  // Called with the CPU cycle counter (monotonic, 33.8688 MHz) every few thousand cycles, in order. A device keeps its own deadlines
  // against `now`; it must catch up if it is called late.
  virtual void tick(u64 now) { (void)now; }
};

}  // namespace ps1rt
