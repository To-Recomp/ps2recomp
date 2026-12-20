// SPDX-License-Identifier: GPL-3.0-or-later
// The memory-mapped hardware registers of the EE that programs touch directly: timers, interrupt controller, DMA controller
// channels, the SIF bus registers and the GS's privileged registers. DMA transfers complete at once; the ones that carry data
// to a device (GIF, VIF) are handed to the device when there is one.
#pragma once

#include <map>
#include <mutex>

#include "ps2rt/cpu.hpp"

namespace ps2rt {

class Kernel;
class Iop;

class EeHardware : public Hardware {
public:
  EeHardware(Memory& mem, Kernel& kernel, Iop& iop) : mem_(mem), kernel_(kernel), iop_(iop) {}
  u64 read(u32 addr, unsigned bytes) override;
  void write(u32 addr, unsigned bytes, u64 value) override;

private:
  void dma_start(unsigned channel, u32 base);
  Memory& mem_;
  Kernel& kernel_;
  Iop& iop_;
  std::mutex mu_;
  std::map<u32, u32> regs_;  // registers that only hold what was written
  u32 timer_mode_[4] = {};
  u64 timer_base_[4] = {};
  u32 dma_stat_ = 0;
};

}  // namespace ps2rt
