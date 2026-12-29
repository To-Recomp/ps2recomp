// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/hardware.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "ps2rt/gif.hpp"
#include "ps2rt/gs.hpp"
#include "ps2rt/guest_log.hpp"
#include "ps2rt/iop.hpp"
#include "ps2rt/kernel.hpp"
#include "ps2rt/vif.hpp"

namespace ps2rt {

namespace {

constexpr u32 kIpuRegs = 0x10002000, kIpuRegsEnd = 0x10002100, kIpuFifoOut = 0x10007000, kIpuFifoIn = 0x10007010;
constexpr u32 kTimers = 0x10000000, kGifRegs = 0x10003000, kVif1Regs = 0x10003C00, kVif0Fifo = 0x10004000, kVif1Fifo = 0x10005000,
              kGifFifo = 0x10006000, kIntcStat = 0x1000F000, kIntcMask = 0x1000F010, kSbus = 0x1000F200, kDStat = 0x1000E010,
              kDEnabler = 0x1000F520, kDEnablew = 0x1000F590, kVu1Micro = 0x11008000, kVu1Data = 0x1100C000, kGsPriv = 0x12000000;
constexpr double kBusHz = 147456000.0;

// CHCR address of each DMA channel, in channel order.
constexpr u32 kChcr[10] = {0x10008000, 0x10009000, 0x1000A000, 0x1000B000, 0x1000B400,
                           0x1000C000, 0x1000C400, 0x1000C800, 0x1000D000, 0x1000D400};

int channel_of(u32 addr) {
  for (int i = 0; i < 10; ++i) {
    if ((addr & ~0xFFu) == kChcr[i]) return i;
  }
  return -1;
}

// DMA addresses: bit 31 selects the scratchpad, the rest is a physical address.
// The scratchpad is also reached by its own address (0x70000000), which is how programs usually hand it to a channel.
u32 resolve(u32 a) {
  if ((a & 0x80000000u) || (a & 0xF0000000u) == 0x70000000u) return 0x70000000u | (a & 0x3FF0u);
  return a & 0x0FFFFFF0u;
}

// A transfer that runs off the end of the scratchpad continues at its start: the DMA address counter of the scratchpad is 14 bits wide
// (a stream buffer there is a ring that the program refills behind the reader).
void wrap_scratchpad(u32& addr) {
  if (addr == 0x70000000u + Memory::kScratchSize) addr = 0x70000000u;
}

// Quadwords from `addr` (a resolved address) to the end of the memory it lies in; 0 when it is not plain memory.
u32 quadwords_to_end(u32 addr) {
  if ((addr & 0xFFFFC000u) == 0x70000000u) return (Memory::kScratchSize - (addr & (Memory::kScratchSize - 1))) / 16;
  return addr < Memory::kRamSize ? (Memory::kRamSize - addr) / 16 : 0;
}

}  // namespace

std::string EeHardware::stats() {
  std::string ipu_line;  // taken before mu_: ipu_mu_ is never acquired while mu_ is held
  {
    std::lock_guard<std::mutex> ig(ipu_mu_);
    const Ipu::Stats& is = ipu_.stats();
    u64 ipu_cmds = 0;
    for (u64 c : is.commands) ipu_cmds += c;
    if (ipu_cmds || is.dropped_commands) {
      ipu_line = ipu_.describe();
      ipu_line += ", DMA 4 holds " + std::to_string(ipu_to_.size()) + " segments (" + std::to_string(ipu_spill_.size() / 16) + " spilled quadwords), DMA 3 expects " +
                  std::to_string(ipu_from_.size()) + " segments\n";
    }
  }
  std::lock_guard<std::mutex> g(mu_);
  std::string out;
  for (int i = 0; i < 10; ++i) {
    if (dma_starts_[i]) out += "DMA channel " + std::to_string(i) + ": " + std::to_string(dma_starts_[i]) + " transfers, " + std::to_string(dma_qwords_[i]) + " quadwords\n";
  }
  return out + ipu_line;
}

EeHardware::EeHardware(Memory& mem, Kernel& kernel, Iop& iop, Gs& gs, Gif& gif, Vif1& vif1)
    : mem_(mem), kernel_(kernel), iop_(iop), gs_(gs), gif_(gif), vif1_(vif1) {
  ipu_.set_irq([this] { kernel_.raise_intc(8); });
  kernel_.add_device([this](u64 now, std::vector<std::pair<int, u32>>& raised) {
    std::lock_guard<std::mutex> g(mu_);
    return timers_tick(now, raised);
  });
  // The VU1 thread (Vif1::enable_async) owes the program the GS events of the packets it sent. They are brought in when nothing can
  // run (the program would otherwise wait for an interrupt that cannot come before the clock has jumped) and, for a program that
  // spins, every 128th time the kernel looks at time (one slice of recompiled code is 4096 polls, 41 us of guest time).
  kernel_.add_idle_device([this](u64, std::vector<std::pair<int, u32>>& raised) {
    if (vif1_.sync() && gs_.take_interrupt()) raised.push_back({0, 0});
    return ~0ull;
  });
  kernel_.add_device([this, n = 0u](u64, std::vector<std::pair<int, u32>>& raised) mutable {
    if ((++n & 127) == 0 && vif1_.sync() && gs_.take_interrupt()) raised.push_back({0, 0});
    return ~0ull;
  });
}

u32 EeHardware::timer_div(unsigned t) const {
  switch (timers_[t].mode & 3) {
    case 0: return 1;
    case 1: return 16;
    case 2: return 256;
    default: return 9400;  // the horizontal blank
  }
}

u32 EeHardware::timer_count(unsigned t, u64 now_ns) const {
  const Timer& tm = timers_[t];
  if (!(tm.mode & 0x80)) return tm.base_count;  // CUE: the counter is stopped
  const double ticks = static_cast<double>(now_ns - tm.base_ns) * 1e-9 * kBusHz / timer_div(t);
  return static_cast<u32>((tm.base_count + static_cast<u64>(ticks)) & 0xFFFF);
}

// Brings the timers' compare and overflow flags up to date and puts the interrupts the timers have enabled into `raised`.
// The flags are set whether or not their interrupt is enabled (programs poll OVFF to extend the 16-bit counter); only enabled
// interrupts wake the kernel at their time (`next`), the flags of the others are caught up when the program looks at the timer.
void EeHardware::timers_advance(u64 now, std::vector<std::pair<int, u32>>& raised, u64& next) {
  for (unsigned t = 0; t < 4; ++t) {
    Timer& tm = timers_[t];
    if (!(tm.mode & 0x80)) continue;
    const double tick_ns = 1e9 * timer_div(t) / kBusHz;
    const double period_ns = 65536.0 * tick_ns;
    if (!(tm.mode & 0x40) && static_cast<double>(now - tm.base_ns) > 4 * period_ns) {  // whole turns of the counter: flags only
      const u64 turns = static_cast<u64>(static_cast<double>(now - tm.base_ns) / period_ns) - 1;
      tm.base_ns += static_cast<u64>(static_cast<double>(turns) * period_ns);
      tm.mode |= 0xC00;
    }
    for (int guard = 0; guard < 64; ++guard) {
      // Ticks from the base until the compare match and until the overflow.
      const u64 k_cmp = ((tm.comp + 0x10000u - tm.base_count - 1) & 0xFFFF) + 1;
      const u64 k_ovf = 0x10000u - tm.base_count;
      const u64 k = k_cmp < k_ovf ? k_cmp : k_ovf;
      const bool irq_cmp = (tm.mode & 0x100) != 0, irq_ovf = (tm.mode & 0x200) != 0;
      const u64 due = tm.base_ns + static_cast<u64>(static_cast<double>(k) * tick_ns);
      if (due > now) {
        if ((k == k_cmp && irq_cmp) || (k == k_ovf && irq_ovf)) next = due < next ? due : next;
        break;
      }
      if (k == k_cmp) {
        tm.mode |= 0x400;  // EQUF
        if (irq_cmp) raised.push_back({0, 9 + t});
      }
      if (k == k_ovf) {
        tm.mode |= 0x800;  // OVFF
        if (irq_ovf) raised.push_back({0, 9 + t});
      }
      tm.base_ns = due;
      tm.base_count = (k == k_cmp && (tm.mode & 0x40)) ? 0 : static_cast<u32>((tm.base_count + k) & 0xFFFF);
    }
  }
}

// What happened up to `now` is settled before the program reads or changes a timer: the events whose time has passed set their flags
// and raise their interrupts (an interrupt is only held by the INTC, so a handler that is late still gets it). A program that re-arms
// the compare relative to the counter and then clears EQUF (Tales of the Abyss' timer 0 handler does, 4 clocks ahead) re-bases the
// counter with that write; an event that fell between the last device tick and the write must not vanish with the old base, or the
// compare only matches again one turn of the counter later (4.2 s with the HBLANK clock) and the program's tick stops that long.
void EeHardware::timers_catch_up(u64 now) {
  std::vector<std::pair<int, u32>> raised;
  u64 unused = ~0ull;
  {
    std::lock_guard<std::mutex> g(mu_);
    timers_advance(now, raised, unused);
  }
  for (const auto& r : raised) kernel_.raise_intc(r.second);
}

// Raises the timers' compare and overflow interrupts and returns the time of the next one. With ZRET the counter restarts at zero on
// the compare match.
u64 EeHardware::timers_tick(u64 now, std::vector<std::pair<int, u32>>& raised) {
  u64 next = ~0ull;
  for (std::size_t i = 0; i < dma_done_.size();) {
    if (dma_done_[i].due_ns <= now && ipu_in_taken_.load() >= dma_done_[i].ipu_in_mark &&
        ipu_out_delivered_.load() >= dma_done_[i].ipu_out_mark) {
      regs_[dma_done_[i].base] &= ~0x100u;
      dma_stat_ |= 1u << dma_done_[i].channel;
      if (log) std::fprintf(stderr, "[hw] dma %u done at %llu ns\n", dma_done_[i].channel, static_cast<unsigned long long>(now));
      raised.push_back({1, dma_done_[i].channel});
      dma_done_.erase(dma_done_.begin() + static_cast<std::ptrdiff_t>(i));
    } else {
      next = std::min(next, std::max(dma_done_[i].due_ns, now + 200000));  // the GS is still busy: look again shortly
      ++i;
    }
  }
  timers_advance(now, raised, next);
  return next;
}

void EeHardware::gs_events() {
  if (gs_.take_interrupt()) kernel_.raise_intc(0);
  if (vif1_.take_interrupt()) kernel_.raise_intc(5);
}

u64 EeHardware::read(u32 addr, unsigned bytes) {
  if (addr >= kIpuRegs && addr < kIpuRegsEnd) {
    std::lock_guard<std::mutex> g(ipu_mu_);
    const u64 rv = ipu_.read(addr, bytes);
    if (log) std::fprintf(stderr, "[hw] ipu read  0x%08x -> 0x%llx\n", addr, static_cast<unsigned long long>(rv));
    return rv;
  }
  if (addr >= kTimers && addr < kTimers + 0x2000 && (addr & 0xF) == 0) {
    const unsigned t = (addr - kTimers) >> 11;
    const u64 now = kernel_.now_ns();
    timers_catch_up(now);
    std::lock_guard<std::mutex> g(mu_);
    switch ((addr >> 4) & 0xF) {
      case 0: return timer_count(t, now);
      case 1: return timers_[t].mode;
      case 2: return timers_[t].comp;
      default: return 0;
    }
  }
  if (addr == kIntcStat) return kernel_.intc_stat();
  if (addr == kIntcMask) return kernel_.intc_mask();
  if (addr >= kSbus && addr < kSbus + 0x40) return iop_.sbus_read(addr - kSbus);
  if (addr >= kGsPriv && addr < kGsPriv + 0x2000) {
    const u32 off = addr - kGsPriv;
    if (vif1_.sync()) gs_events();  // the events of what the VU1 thread has sent so far are part of what the program reads
    u64 v = gs_.priv_read(off);
    if (off == 0x1000) v = (v & ~0x2000ull & ~0x8ull) | (kernel_.gs_csr() & (0x2000u | 0x8u)) | 0x2B000000ull;
    return v;
  }
  if (addr >= kVif1Regs && addr < kVif1Regs + 0x400) return vif1_.reg_read(addr - kVif1Regs);
  if (addr >= kVu1Micro && addr < kVu1Micro + 0x4000) {
    u64 v = 0;
    std::memcpy(&v, vif1_.vu1_micro() + (addr - kVu1Micro), bytes);
    return v;
  }
  if (addr >= kVu1Data && addr < kVu1Data + 0x4000) {
    u64 v = 0;
    std::memcpy(&v, vif1_.vu1_data() + (addr - kVu1Data), bytes);
    return v;
  }
  if (addr == kGifRegs + 0x20) {  // GIF_STAT: M3R and IMT echo GIF_MODE, M3P is the VIF1's MSKPATH3, FQC (the FIFO's quadword count, at most 16) is what channel 2 transfers
    // still in flight hold; no path is ever active
    std::uint32_t mode, fqc = 0;
    {
      std::lock_guard<std::mutex> g(mu_);
      const auto m = regs_.find(kGifRegs + 0x10);
      mode = m == regs_.end() ? 0 : static_cast<std::uint32_t>(m->second);
      for (const DmaDone& d : dma_done_) {
        if (d.channel == 2) fqc += d.qwords;
      }
    }
    return (mode & 5u) | (vif1_.path3_masked() ? 2u : 0u) | (std::min<std::uint32_t>(fqc, 16) << 24);
  }
  std::lock_guard<std::mutex> g(mu_);
  if (log && !(addr >= 0x10008000 && addr < 0x1000F000)) std::fprintf(stderr, "[hw] read  0x%08x\n", addr);
  if (log && addr >= 0x1000B000 && addr < 0x1000B100) std::fprintf(stderr, "[hw] ipu channel read 0x%08x -> 0x%x\n", addr, regs_.count(addr) ? static_cast<u32>(regs_[addr]) : 0u);
  if (addr == kDStat) return dma_stat_;
  if (addr == kDEnabler) return regs_.count(kDEnablew) ? regs_[kDEnablew] : 0x1201;
  const auto it = regs_.find(addr);
  return it == regs_.end() ? 0 : it->second;
}

void EeHardware::write(u32 addr, unsigned bytes, u64 value) {
  const u32 v = static_cast<u32>(value);
  if (addr >= kIpuRegs && addr < kIpuRegsEnd) {
    std::lock_guard<std::mutex> g(ipu_mu_);
    if (log) std::fprintf(stderr, "[hw] ipu write 0x%08x = 0x%llx\n", addr, static_cast<unsigned long long>(value));
    ipu_.write(addr, bytes, value);
    ipu_pump();  // a command that ended (or a reset) lets queued channel 3/4 data move
    return;
  }
  if (addr >= kTimers && addr < kTimers + 0x2000 && (addr & 0xF) == 0) {
    const unsigned t = (addr - kTimers) >> 11;
    const u64 now = kernel_.now_ns();
    timers_catch_up(now);
    std::lock_guard<std::mutex> g(mu_);
    Timer& tm = timers_[t];
    if (log) std::fprintf(stderr, "[hw] timer %u reg 0x%x = 0x%x\n", t, (addr >> 4) & 0xF, v);
    switch ((addr >> 4) & 0xF) {
      case 0:
        tm.base_count = v & 0xFFFF;
        tm.base_ns = now;
        break;
      case 1: {
        const u32 cur = timer_count(t, now);  // the counter keeps its value across a mode change
        tm.base_count = cur;
        tm.base_ns = now;
        tm.mode = (v & ~0xC00u) | (tm.mode & 0xC00u & ~v);  // EQUF and OVFF clear when a one is written
        break;
      }
      case 2:
        tm.comp = v & 0xFFFF;
        break;
      default:
        break;
    }
    return;
  }
  if (addr == kIntcStat) {
    kernel_.intc_ack(v);
    return;
  }
  if (addr == kIntcMask) {
    kernel_.intc_toggle_mask(v);
    return;
  }
  if (addr >= kSbus && addr < kSbus + 0x40) {
    iop_.sbus_write(addr - kSbus, v);
    return;
  }
  if (addr == 0x1000F180) {  // SIO_TXFIFO: the program's text output (printf)
    sio_line_.push_back(static_cast<char>(v));
    if (v == '\n' || sio_line_.size() > 400) {
      guest_log().emit(v == '\n' ? sio_line_.substr(0, sio_line_.size() - 1) : sio_line_, kernel_.now_ns());
      sio_line_.clear();
    }
    return;
  }
  if (addr >= kGsPriv && addr < kGsPriv + 0x2000) {
    const u32 off = addr - kGsPriv;
    if (off == 0x1000) kernel_.gs_csr_ack(v & 0x8u);
    gs_.priv_write(off, value);
    gs_events();
    return;
  }
  if (addr >= kVif1Regs && addr < kVif1Regs + 0x400) {
    vif1_.reg_write(addr - kVif1Regs, v);
    gs_events();
    return;
  }
  if (addr >= kVu1Micro && addr < kVu1Micro + 0x4000) {
    std::memcpy(vif1_.vu1_micro() + (addr - kVu1Micro), &value, bytes);
    return;
  }
  if (addr >= kVu1Data && addr < kVu1Data + 0x4000) {
    std::memcpy(vif1_.vu1_data() + (addr - kVu1Data), &value, bytes);
    return;
  }
  if (addr == kDStat) {  // the low half is status (write one to clear), the high half the mask (write one to toggle)
    {
      std::lock_guard<std::mutex> g(mu_);
      dma_stat_ = (dma_stat_ & ~(v & 0xFFFF)) ^ (v & 0xFFFF0000u);
    }
    kernel_.dmac_acknowledge(v & 0xFFFF);  // outside mu_: the kernel's lock comes first
    return;
  }
  {
    std::lock_guard<std::mutex> g(mu_);
    if (log && !(addr >= 0x10008000 && addr < 0x1000F000)) std::fprintf(stderr, "[hw] write 0x%08x = 0x%08x\n", addr, v);
    regs_[addr] = v;
  }
  if (addr == kGifRegs + 0x10 && !path3_masked()) vif1_.release_path3(true);  // M3R cleared: PATH3 runs again
  const int ch = channel_of(addr);
  if (ch == 4 && (addr & 0xFF) == 0 && !(v & 0x100)) ipu_stop();
  if (ch == 3 && (addr & 0xFF) == 0 && !(v & 0x100)) ipu_stop_from();
  if (ch >= 0 && (addr & 0xFF) == 0 && (v & 0x100)) dma_start(static_cast<unsigned>(ch), addr & ~0xFFu);
}

Reg128 EeHardware::read128(u32 addr) {
  if (addr >= kIpuFifoOut && addr < kIpuFifoOut + 0x10) {
    std::lock_guard<std::mutex> g(ipu_mu_);
    ipu_pump();
    const Reg128 r = ipu_.read128(addr);
    ipu_pump();
    return r;
  }
  if (addr >= kIpuRegs && addr < kIpuRegsEnd) {
    Reg128 r;
    r.d[0] = read(addr, 8);
    r.d[1] = 0;
    return r;
  }
  return Hardware::read128(addr);
}

void EeHardware::write128(u32 addr, const Reg128& v) {
  if (addr >= kIpuFifoIn && addr < kIpuFifoIn + 0x10) {
    std::lock_guard<std::mutex> g(ipu_mu_);
    if (!ipu_spill_.empty() || !ipu_.write128(addr, v)) ipu_spill_.insert(ipu_spill_.end(), v.b, v.b + 16);  // the bus would wait for room: keep the order
    ipu_pump();
    return;
  }
  if (addr >= kGifFifo && addr < kGifFifo + 0x1000) {
    gif_.submit(3, v.b, 1);
    gs_events();
    return;
  }
  if (addr >= kVif1Fifo && addr < kVif1Fifo + 0x1000) {
    vif1_.write(v.b, 1);
    gs_events();
    return;
  }
  if (addr >= kVif0Fifo && addr < kVif0Fifo + 0x1000) return;  // VU0 programs run in macro mode only
  Hardware::write128(addr, v);
}

void EeHardware::trace_ipu(const std::string& path) {
  std::lock_guard<std::mutex> g(ipu_mu_);
  ipu_.set_trace(path, [this] { return kernel_.now_ns(); }, [this] { return kernel_.sample_pc(); });
}

void EeHardware::ipu_pump() {
  bool progress = true;
  bool receiving = false;  // which queue a bus error belongs to
  while (progress) {
    progress = false;
    receiving = false;
    try {
      if (!ipu_spill_.empty()) {
        const u32 q = static_cast<u32>(ipu_spill_.size() / 16);
        const u32 took = ipu_.dma_to_ipu(ipu_spill_.data(), q);
        if (took) {
          ipu_spill_.erase(ipu_spill_.begin(), ipu_spill_.begin() + static_cast<std::ptrdiff_t>(took) * 16);
          progress = true;
        }
      }
      while (ipu_spill_.empty() && !ipu_to_.empty()) {
        IpuSegment& s = ipu_to_.front();
        wrap_scratchpad(s.addr);
        // As for channel 3: a program may hand over more than lies in memory from the address (a stream buffer in the scratchpad) and stop
        // the channel when it has what it needs; only what the IPU reads has to be there.
        const u32 room = quadwords_to_end(s.addr);
        if (room == 0) throw Fault("channel 4 address is not memory");
        const u32 took = ipu_.dma_to_ipu(mem_.ptr(s.addr, static_cast<std::size_t>(std::min(s.qwords, room)) * 16), std::min(s.qwords, room));
        if (!took) break;
        ipu_in_taken_.fetch_add(took);
        s.addr += took * 16;
        s.vaddr += took * 16;
        s.qwords -= took;
        progress = true;
        if (s.qwords == 0) {
          ipu_final_.madr = s.vaddr;
          ipu_to_.erase(ipu_to_.begin());
        }
      }
      receiving = true;
      while (!ipu_from_.empty()) {
        IpuSegment& s = ipu_from_.front();
        if (ipu_.output_qwords() == 0) break;
        wrap_scratchpad(s.addr);
        // A program often asks for far more than it will ever receive (a stream's whole buffer, up to 1 MB) and stops the channel when
        // it has enough: only what the IPU delivers has to fit. The data moves as long as it lies in memory; the rest is a bus error.
        const u32 room = quadwords_to_end(s.addr);
        if (room == 0) throw Fault("channel 3 address 0x" + [&] { char b[16]; std::snprintf(b, sizeof b, "%08x", s.addr); return std::string(b); }() + " is not memory");
        const u32 want = std::min(s.qwords, room);
        const u32 got = ipu_.dma_from_ipu(mem_.wptr(s.addr, static_cast<std::size_t>(want) * 16, "IPU DMA 3"), want);
        if (!got) break;
        if (log) {
          const u16* h = static_cast<const u16*>(static_cast<const void*>(mem_.ptr(s.addr, 16)));
          std::fprintf(stderr, "[hw] ipu out %u qw to 0x%08x: %04x %04x %04x %04x %04x %04x %04x %04x\n", got, s.addr, h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7]);
        }
        ipu_out_delivered_.fetch_add(got);
        s.addr += got * 16;
        s.vaddr += got * 16;
        s.qwords -= got;
        progress = true;
        if (s.qwords == 0) ipu_from_.erase(ipu_from_.begin());
      }
    } catch (const Fault& e) {  // a segment points outside memory: the transfer is cut short with a bus error
      std::fprintf(stderr, "[hw] IPU DMA stopped by a bus error: %s\n", e.what());
      if (!receiving) {
        ipu_in_taken_.fetch_add(ipu_to_.front().qwords);
        ipu_to_.erase(ipu_to_.begin());
      } else {
        ipu_out_delivered_.fetch_add(ipu_from_.front().qwords);
        ipu_from_.erase(ipu_from_.begin());
      }
      progress = true;
    }
  }
  ipu_sync_regs();
}

// Clearing STR of channel 4 stops the transfer where it is: D4_MADR, D4_QWC and D4_TADR keep the position, the quadwords that did not
// move are not delivered, and writing them back with STR set resumes from there.
void EeHardware::ipu_stop() {
  std::lock_guard<std::mutex> ig(ipu_mu_);
  if (ipu_to_.empty()) return;
  ipu_sync_regs();
  std::uint64_t left = 0;
  for (const IpuSegment& s : ipu_to_) left += s.qwords;
  ipu_to_.clear();
  ipu_final_.set = false;  // the registers keep the position the transfer stopped at
  ipu_in_queued_.fetch_sub(left);
  std::lock_guard<std::mutex> g(mu_);
  for (std::size_t i = 0; i < dma_done_.size();) {
    if (dma_done_[i].channel == 4) dma_done_.erase(dma_done_.begin() + static_cast<std::ptrdiff_t>(i));
    else ++i;
  }
}

// Writing CHCR of channel 4 with STR set while a transfer is still running starts a new one in its place: what the old one had not yet
// moved is dropped, not delivered ahead of the new data (a movie player that has seen all it wanted of a frame it sent for colour
// conversion rewinds the stream this way, and the rest of the frame must not reach the bitstream parser). The registers are the new
// transfer's, so they are left alone.
void EeHardware::ipu_abandon() {
  std::lock_guard<std::mutex> ig(ipu_mu_);
  if (ipu_to_.empty()) return;
  std::uint64_t left = 0;
  for (const IpuSegment& s : ipu_to_) left += s.qwords;
  ipu_to_.clear();
  ipu_final_.set = false;
  ipu_in_queued_.fetch_sub(left);
  std::lock_guard<std::mutex> g(mu_);
  for (std::size_t i = 0; i < dma_done_.size();) {
    if (dma_done_[i].channel == 4) dma_done_.erase(dma_done_.begin() + static_cast<std::ptrdiff_t>(i));
    else ++i;
  }
}

// Clearing STR of channel 3 likewise stops it where it is: what was not delivered stays unmoved and its registers keep the position.
void EeHardware::ipu_stop_from() {
  std::lock_guard<std::mutex> ig(ipu_mu_);
  if (ipu_from_.empty()) return;
  ipu_sync_regs();
  std::uint64_t left = 0;
  for (const IpuSegment& s : ipu_from_) left += s.qwords;
  ipu_from_.clear();
  ipu_out_final_.set = false;  // the registers keep the position the transfer stopped at
  ipu_out_requested_.fetch_sub(left);
  std::lock_guard<std::mutex> g(mu_);
  for (std::size_t i = 0; i < dma_done_.size();) {
    if (dma_done_[i].channel == 3) dma_done_.erase(dma_done_.begin() + static_cast<std::ptrdiff_t>(i));
    else ++i;
  }
}

// The registers of channels 3 and 4 show the progress of a transfer while one runs and where it ended once it has (a program reads
// MADR/TADR after a transfer to learn how far the IPU got). They are published once: after that they are plain registers again, so
// what the program writes for its next transfer stays (a movie started after another one set up D4_MADR and D4_TADR and had them
// overwritten with the previous movie's end position on the next IPU activity, which sent its stream through stale tags).
void EeHardware::ipu_sync_regs() {
  if (ipu_out_final_.set) {
    std::lock_guard<std::mutex> g(mu_);
    const u32 base = kChcr[3];
    if (!ipu_from_.empty()) {
      regs_[base + 0x10] = ipu_from_.front().vaddr;
      regs_[base + 0x20] = ipu_from_.front().qwords;
    } else {
      regs_[base + 0x10] = ipu_out_final_.madr;
      regs_[base + 0x20] = 0;
      ipu_out_final_.set = false;
    }
  }
  if (!ipu_final_.set) return;
  std::lock_guard<std::mutex> g(mu_);
  const u32 base = kChcr[4];
  if (!ipu_to_.empty()) {
    const IpuSegment& s = ipu_to_.front();
    regs_[base + 0x10] = s.vaddr;
    regs_[base + 0x20] = s.qwords;
    if (s.chained) {
      regs_[base + 0x30] = s.tadr_after;
      regs_[base] = (regs_[base] & 0xFFFFu) | s.tag_hi;
    }
  } else {
    regs_[base + 0x10] = ipu_final_.madr;
    regs_[base + 0x20] = 0;
    if (ipu_final_.chained) regs_[base + 0x30] = ipu_final_.tadr;
    ipu_final_.set = false;
  }
}

bool EeHardware::path3_masked() {
  if (vif1_.path3_masked()) return true;
  std::lock_guard<std::mutex> g(mu_);
  const auto m = regs_.find(kGifRegs + 0x10);
  return m != regs_.end() && (m->second & 1) != 0;
}

void EeHardware::dma_feed(unsigned channel, u32 addr, u32 qwords, u32 tadr_after, bool chained, u32 tag_hi) {
  if (qwords == 0) return;
  {
    std::lock_guard<std::mutex> g(mu_);
    dma_qwords_[channel] += qwords;
  }
  const u32 p = resolve(addr);
  switch (channel) {
    case 1:
      vif1_.write(mem_.ptr(p, static_cast<std::size_t>(qwords) * 16), qwords);
      break;
    case 2: {
      const u8* src = mem_.ptr(p, static_cast<std::size_t>(qwords) * 16);
      if (path3_masked() || gif_.path3_held()) {  // MSKPATH3 / GIF_MODE.M3R: the VIF code that lifts the mask lets the packets through
        gif_.hold_path3(src, qwords);
        if (!path3_masked()) vif1_.release_path3(true);
      } else {
        gif_.submit(3, src, qwords);
      }
      break;
    }
    case 8:    // scratchpad to memory
    case 9: {  // memory to scratchpad
      u32 sadr;
      {
        std::lock_guard<std::mutex> g(mu_);
        sadr = regs_[kChcr[channel] + 0x80];
        regs_[kChcr[channel] + 0x80] = sadr + qwords * 16;
      }
      const std::size_t n = static_cast<std::size_t>(qwords) * 16;
      const u32 spr = 0x70000000u | (sadr & 0x3FF0u);
      if (channel == 9) std::memcpy(mem_.wptr(spr, n, "SPR DMA"), mem_.ptr(p, n), n);
      else std::memcpy(mem_.wptr(p, n, "SPR DMA"), mem_.ptr(spr, n), n);
      break;
    }
    case 3:    // fromIPU: `addr` is where the decoded data goes
    case 4: {  // toIPU: `addr` is the source
      std::lock_guard<std::mutex> g(ipu_mu_);
      if (channel == 4) ipu_final_.set = true;
      if (channel == 3) {
        ipu_out_final_.set = true;
        ipu_out_final_.madr = addr + qwords * 16;
      }
      if (channel == 4) ipu_.trace_segment(addr, qwords);
      (channel == 3 ? ipu_from_ : ipu_to_).push_back({p, qwords, addr, tadr_after, chained, tag_hi});
      (channel == 3 ? ipu_out_requested_ : ipu_in_queued_).fetch_add(qwords);
      ipu_pump();
      break;
    }
    default:  // VIF0: nothing listens
      break;
  }
}

u32 EeHardware::chain(unsigned channel, u32 base) {
  u32 chcr, tadr;
  {
    std::lock_guard<std::mutex> g(mu_);
    chcr = regs_[base];
    tadr = regs_[base + 0x30];
  }
  const bool tte = (chcr & 0x40) != 0, tie = (chcr & 0x80) != 0;
  u32 asr[2] = {0, 0};
  int depth = 0;
  u32 moved = 0;
  bool finished = false;
  u32 tag_at = 0, tag_qwc = 0, tag_id = 0, tag_data = 0;  // the tag being run, for the report of a bus error
  struct Seen {
    u32 at, qwc, id, addr;
  } seen[8] = {};  // the last tags, oldest overwritten
  unsigned nseen = 0;
  try {
  if (channel == 4) {  // a chain stopped in the middle of a tag resumes with the rest of that tag's data (QWC at MADR)
    u32 madr, qwc;
    {
      std::lock_guard<std::mutex> g(mu_);
      madr = regs_[base + 0x10];
      qwc = regs_[base + 0x20] & 0xFFFF;
    }
    if (qwc) {
      dma_feed(channel, madr, qwc, tadr, true, chcr & 0xFFFF0000u);
      moved += qwc;
      const unsigned id = (chcr >> 28) & 7;
      finished = id == 0 || id == 7;  // the interrupted tag was the last one
    }
  }
  while (!finished) {
    const u32 t = resolve(tadr);
    u64 tag;
    std::memcpy(&tag, mem_.ptr(t, 8), 8);
    const u32 qwc = static_cast<u32>(tag & 0xFFFF), id = static_cast<u32>((tag >> 28) & 7), addr = static_cast<u32>(tag >> 32);
    const bool irq = ((tag >> 31) & 1) != 0;
    if (log) std::fprintf(stderr, "[hw]   tag at 0x%08x: qwc %u id %u irq %d addr 0x%08x\n", tadr, qwc, id, irq ? 1 : 0, addr);
    chcr = (chcr & 0xFFFFu) | static_cast<u32>(tag & 0xFFFF0000u);
    tag_at = tadr, tag_qwc = qwc, tag_id = id, tag_data = id == 0 || id >= 3 ? addr : tadr + 16;
    seen[nseen++ % 8] = {tadr, qwc, id, addr};
    if (tte) {
      if (channel == 1) {
        vif1_.write_words(mem_.ptr(t + 8, 8), 2);
      } else {
        dma_feed(channel, tadr, 1);
        ++moved;
      }
    }
    u32 data = tadr + 16, next = tadr + 16 + qwc * 16;
    bool end = false;
    switch (id) {
      case 0: data = addr; next = tadr + 16; end = true; break;  // refe: the data lies at ADDR, TADR moves to the tag after this one
      case 1: break;                                         // cnt
      case 2: next = addr; break;                            // next
      case 3: case 4: data = addr; next = tadr + 16; break;  // ref, refs
      case 5:                                                // call
        if (depth < 2) asr[depth++] = tadr + 16 + qwc * 16;
        next = addr;
        break;
      case 6:  // ret
        if (depth > 0) next = asr[--depth];
        else end = true;
        break;
      default: end = true; break;  // end
    }
    if (log && channel == 1 && qwc) {
      std::fprintf(stderr, "[hw]   vif1 data at 0x%08x (%u qw):", data, qwc);
      for (u32 q = 0; q < qwc && q < 64; ++q) {
        u32 w[4];
        std::memcpy(w, mem_.ptr(resolve(data) + q * 16, 16), 16);
        std::fprintf(stderr, " | %08x %08x %08x %08x", w[0], w[1], w[2], w[3]);
      }
      std::fputc('\n', stderr);
    }
    dma_feed(channel, data, qwc, next, true, static_cast<u32>(tag & 0xFFFF0000u));
    moved += qwc;
    tadr = next;
    if (end || (irq && tie)) break;
  }
  } catch (const Fault& e) {  // a tag or its data lies outside memory: the transfer stops with a bus error
    std::fprintf(stderr, "[hw] DMA channel %u stopped by a bus error: %s (tag at 0x%08x: qwc %u id %u data 0x%08x)\n", channel, e.what(), tag_at, tag_qwc, tag_id, tag_data);
    for (unsigned k = nseen > 8 ? nseen - 8 : 0; k < nseen; ++k) {
      const Seen& t = seen[k % 8];
      std::fprintf(stderr, "[hw]   tag at 0x%08x: qwc %u id %u addr 0x%08x\n", t.at, t.qwc, t.id, t.addr);
    }
  }
  if (channel == 4) {  // D4_TADR follows the transfer (ipu_sync_regs)
    {
      std::lock_guard<std::mutex> ig(ipu_mu_);
      ipu_final_.chained = true;
      ipu_final_.tadr = tadr;
      ipu_final_.set = true;  // the end of the chain is published by the caller (the queue may have drained already)
    }
    std::lock_guard<std::mutex> g(mu_);
    regs_[base] = chcr;
    return moved;
  }
  std::lock_guard<std::mutex> g(mu_);
  regs_[base] = chcr;
  regs_[base + 0x30] = tadr;
  return moved;
}

void EeHardware::dma_start(unsigned channel, u32 base) {
  u32 chcr, madr, qwc;
  {
    std::lock_guard<std::mutex> g(mu_);
    ++dma_starts_[channel];
    chcr = regs_[base];
    madr = regs_[base + 0x10];
    qwc = regs_[base + 0x20] & 0xFFFF;
  }
  if (log) {
    u32 tadr;
    {
      std::lock_guard<std::mutex> g(mu_);
      tadr = regs_[base + 0x30];
    }
    std::fprintf(stderr, "[hw] dma %u start chcr 0x%08x madr 0x%08x qwc 0x%x tadr 0x%08x\n", channel, chcr, madr, qwc, tadr);
  }
  u32 moved_qwords = 0;
  if (channel == 4) ipu_abandon();
  if (channel != 5 && channel != 6) {  // the SIF channels are the IOP layer's business
    if (((chcr >> 2) & 3) == 1) {
      moved_qwords = chain(channel, base);
      if (channel == 1) vif1_.end_of_chain();
    } else {
      if (channel == 4) {
        std::lock_guard<std::mutex> ig(ipu_mu_);
        ipu_final_.chained = false;  // before the feed: it may drain the queue, which publishes the end position
      }
      dma_feed(channel, madr, qwc);
      moved_qwords = qwc;
      if (channel != 3 && channel != 4) {  // channel 3 shows its progress (ipu_sync_regs)
        std::lock_guard<std::mutex> g(mu_);
        regs_[base + 0x10] = madr + qwc * 16;
        regs_[base + 0x20] = 0;
      }
    }
    if (channel == 3 || channel == 4) {
      std::lock_guard<std::mutex> ig(ipu_mu_);
      ipu_sync_regs();
    }
    gs_events();
  }
  if (channel == 5 || channel == 6) {
    std::lock_guard<std::mutex> g(mu_);
    regs_[base] &= ~0x100u;
    dma_stat_ |= 1u << channel;
    return;
  }
  if (channel == 8 || channel == 9) {  // the copy is done: programs poll STR in tight loops (Sofdec does it for every block it moves)
    {
      std::lock_guard<std::mutex> g(mu_);
      regs_[base] &= ~0x100u;
      dma_stat_ |= 1u << channel;
    }
    kernel_.raise_dmac(channel);
    return;
  }
  const u64 now = kernel_.now_ns();
  std::lock_guard<std::mutex> g(mu_);
  dma_done_.push_back({now + 3000 + static_cast<u64>(moved_qwords) * 12, channel, base,
                       channel == 3 ? ipu_out_requested_.load() : 0, channel == 4 ? ipu_in_queued_.load() : 0, moved_qwords});
}

}  // namespace ps2rt
