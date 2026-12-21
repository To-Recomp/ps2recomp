// SPDX-License-Identifier: GPL-3.0-or-later
// The memory-mapped hardware registers of the EE that programs touch directly: timers, interrupt controller, DMA controller
// channels (their data goes to the GIF and VIF1 through chain-mode transfers), the SIF bus registers, the GIF/VIF1 FIFOs and
// registers, VU1 memories and the GS's privileged registers. DMA transfers complete at once, in the call that starts them.
#pragma once

#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "ps2rt/cpu.hpp"

namespace ps2rt {

class Kernel;
class Iop;
class Gs;
class Gif;
class Vif1;

class EeHardware : public Hardware {
public:
  EeHardware(Memory& mem, Kernel& kernel, Iop& iop, Gs& gs, Gif& gif, Vif1& vif1);
  u64 read(u32 addr, unsigned bytes) override;
  void write(u32 addr, unsigned bytes, u64 value) override;
  Reg128 read128(u32 addr) override;
  void write128(u32 addr, const Reg128& value) override;
  // Counts of what the program did, for diagnostics: DMA starts per channel and quadwords they moved.
  std::string stats();
  bool log = false;  // print accesses to registers nothing emulates (they only hold what was written)

private:
  void dma_start(unsigned channel, u32 base);
  // The four EE timers (counter, mode, compare); they raise INTC causes 9..12 on compare and overflow.
  struct Timer {
    u32 mode = 0, comp = 0;
    u32 base_count = 0;   // counter value at base_ns
    u64 base_ns = 0;
  };
  u32 timer_count(unsigned t, u64 now_ns) const;
  u64 timers_tick(u64 now_ns, std::vector<std::pair<int, u32>>& raised);
  void timers_advance(u64 now_ns, std::vector<std::pair<int, u32>>* raised, u64& next);
  u32 timer_div(unsigned t) const;
  // A DMA transfer moves its data when it starts but finishes (STR clears, the interrupt is raised) a little later, as on the bus.
  struct DmaDone {
    u64 due_ns;
    unsigned channel;
    u32 base;
    std::uint64_t gif_mark;  // the transfer is not over before the GIF has taken its data
  };
  std::vector<DmaDone> dma_done_;
  // Hands `qwords` quadwords at `addr` to the device behind a channel (GIF, VIF1) or drops them (channels nobody listens to).
  void dma_feed(unsigned channel, u32 addr, u32 qwords);
  u32 chain(unsigned channel, u32 base);  // source-chain transfer; returns the number of quadwords moved
  void gs_events();
  Memory& mem_;
  Kernel& kernel_;
  Iop& iop_;
  Gs& gs_;
  Gif& gif_;
  Vif1& vif1_;
  std::mutex mu_;
  std::map<u32, u32> regs_;  // registers that only hold what was written
  Timer timers_[4];
  u32 dma_stat_ = 0;
  std::string sio_line_;
  u64 dma_starts_[10] = {};
  u64 dma_qwords_[10] = {};
};

}  // namespace ps2rt
