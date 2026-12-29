// SPDX-License-Identifier: GPL-3.0-or-later
// The memory-mapped hardware registers of the EE that programs touch directly: timers, interrupt controller, DMA controller
// channels (their data goes to the GIF and VIF1 through chain-mode transfers), the SIF bus registers, the GIF/VIF1 FIFOs and
// registers, VU1 memories, the GS's privileged registers and the IPU's registers and FIFOs. DMA transfers move their data at once, in the
// call that starts them (channels 3 and 4 wait for the IPU to produce or take it); the channel reports completion a little later.
#pragma once

#include <atomic>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "ps2rt/cpu.hpp"
#include "ps2rt/ipu.hpp"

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
  void trace_ipu(const std::string& path);  // --ipu-trace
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
  void timers_advance(u64 now_ns, std::vector<std::pair<int, u32>>& raised, u64& next);
  void timers_catch_up(u64 now_ns);
  u32 timer_div(unsigned t) const;
  // A DMA transfer moves its data when it starts but finishes (STR clears, the interrupt is raised) a little later, as on the bus.
  struct DmaDone {
    u64 due_ns;
    unsigned channel;
    u32 base;
    // Channels 3 and 4 are not over before the IPU has delivered / taken everything queued up to this transfer (cumulative
    // quadword counts, compared with ipu_out_delivered_ / ipu_in_taken_).
    std::uint64_t ipu_out_mark = 0, ipu_in_mark = 0;
    u32 qwords = 0;  // moved by the transfer (GIF_STAT.FQC counts the channel 2 ones while they are in flight)
  };
  std::vector<DmaDone> dma_done_;
  // Hands `qwords` quadwords at `addr` to the device behind a channel (GIF, VIF1) or drops them (channels nobody listens to).
  // `tadr_after` is, for a source-chain transfer, the address of the tag that follows the one these quadwords came from.
  bool path3_masked();  // MSKPATH3 (VIF1) or GIF_MODE.M3R
  void dma_feed(unsigned channel, u32 addr, u32 qwords, u32 tadr_after = 0, bool chained = false, u32 tag_hi = 0);
  u32 chain(unsigned channel, u32 base);  // source-chain transfer; returns the number of quadwords moved
  // The IPU's side of channels 3 and 4. A transfer is queued as segments of guest memory and pumped between the IPU and memory
  // whenever something could make progress (a command, a FIFO access, a new transfer): channel 4 segments enter the input FIFO
  // as it has room, channel 3 segments receive the output as it is produced. Called with ipu_mu_ held.
  void ipu_pump();
  struct IpuSegment {
    u32 addr;  // resolved physical or scratchpad address
    u32 qwords;
    u32 vaddr = 0;       // the address as the program gave it, advanced as the quadwords move (D4_MADR)
    u32 tadr_after = 0;  // D4_TADR while this segment moves: the next tag of a source chain
    bool chained = false;
    u32 tag_hi = 0;  // the tag's upper half as CHCR shows it (TAG field)
  };
  // A running channel 4 transfer shows its progress in D4_MADR, D4_QWC and D4_TADR, as the hardware does: programs size their
  // stream buffers from them. Once everything moved they hold the values a finished transfer leaves.
  void ipu_sync_regs();
  void ipu_stop();  // STR of channel 4 cleared
  void ipu_abandon();  // STR of channel 4 set again while a transfer runs: the old one is dropped
  struct { bool set = false, chained = false; u32 madr = 0, tadr = 0; } ipu_final_;
  // Channel 3 (from the IPU) shows its progress the same way: D3_MADR and D3_QWC follow the quadwords that arrived, and once all of them
  // did, MADR is the end of the buffer and QWC 0. `madr` is the end of the last transfer started.
  struct { bool set = false; u32 madr = 0; } ipu_out_final_;
  void ipu_stop_from();
  std::mutex ipu_mu_;  // guards ipu_ and the queues below; taken before (never inside) the kernel's lock
  Ipu ipu_;
  std::vector<IpuSegment> ipu_to_, ipu_from_;
  std::vector<u8> ipu_spill_;  // quadwords written to the input FIFO window while the FIFO was full, in order
  std::atomic<std::uint64_t> ipu_in_queued_{0}, ipu_in_taken_{0}, ipu_out_requested_{0}, ipu_out_delivered_{0};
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
