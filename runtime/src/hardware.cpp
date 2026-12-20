// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/hardware.hpp"

#include <cstring>

#include "ps2rt/iop.hpp"
#include "ps2rt/kernel.hpp"

namespace ps2rt {

namespace {

constexpr u32 kTimers = 0x10000000, kIntcStat = 0x1000F000, kIntcMask = 0x1000F010, kSbus = 0x1000F200, kDStat = 0x1000E010,
              kGsCsr = 0x12001000;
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

}  // namespace

u64 EeHardware::read(u32 addr, unsigned bytes) {
  (void)bytes;
  if (addr >= kTimers && addr < kTimers + 0x2000 && (addr & 0xF) == 0) {
    const unsigned t = (addr - kTimers) >> 11;
    const unsigned reg = (addr >> 4) & 0xF;
    if (reg == 0) {  // COUNT: a 16-bit counter running at the clock the mode selects
      const unsigned clk = timer_mode_[t] & 3;
      const double ticks = static_cast<double>(kernel_.now_ns()) * 1e-9 * kBusHz;
      const u64 div = clk == 0 ? 1 : clk == 1 ? 16 : clk == 2 ? 256 : 9400;  // 3: the horizontal blank
      return static_cast<u64>(ticks / static_cast<double>(div)) & 0xFFFF;
    }
    if (reg == 1) return timer_mode_[t];
  }
  if (addr == kIntcStat) return kernel_.intc_stat();
  if (addr == kIntcMask) return kernel_.intc_mask();
  if (addr >= kSbus && addr < kSbus + 0x40) return iop_.sbus_read(addr - kSbus);
  if (addr == kGsCsr) return kernel_.gs_csr() | 0x2B000000u;
  std::lock_guard<std::mutex> g(mu_);
  if (addr == kDStat) return dma_stat_;
  const auto it = regs_.find(addr);
  return it == regs_.end() ? 0 : it->second;
}

void EeHardware::write(u32 addr, unsigned bytes, u64 value) {
  (void)bytes;
  const u32 v = static_cast<u32>(value);
  if (addr >= kTimers && addr < kTimers + 0x2000 && (addr & 0xF) == 0) {
    const unsigned t = (addr - kTimers) >> 11;
    if (((addr >> 4) & 0xF) == 1) timer_mode_[t] = v & ~(0x3u << 10);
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
  if (addr == kGsCsr) {
    kernel_.gs_csr_ack(v & 0x1F);
    return;
  }
  {
    std::lock_guard<std::mutex> g(mu_);
    if (addr == kDStat) {  // the low half is status (write one to clear), the high half the mask (write one to toggle)
      dma_stat_ = ((dma_stat_ & ~(v & 0xFFFF)) ^ (v & 0xFFFF0000u)) ;
      return;
    }
    regs_[addr] = v;
  }
  const int ch = channel_of(addr);
  if (ch >= 0 && (addr & 0xFF) == 0 && (v & 0x100)) dma_start(static_cast<unsigned>(ch), addr & ~0xFFu);
}

void EeHardware::dma_start(unsigned channel, u32 base) {
  u32 madr, qwc, sadr;
  {
    std::lock_guard<std::mutex> g(mu_);
    madr = regs_[base + 0x10];
    qwc = regs_[base + 0x20] & 0xFFFF;
    sadr = regs_[base + 0x80];
    regs_[base] &= ~0x100u;  // the transfer is over before anyone looks
    dma_stat_ |= 1u << channel;
  }
  if (channel == 8 || channel == 9) {  // scratchpad transfers, normal mode
    const std::size_t n = static_cast<std::size_t>(qwc) * 16;
    if (n) {
      const u32 spr = 0x70000000u | (sadr & 0x3FF0);
      if (channel == 9) std::memcpy(mem_.ptr(spr, n), mem_.ptr(madr, n), n);
      else std::memcpy(mem_.ptr(madr, n), mem_.ptr(spr, n), n);
    }
  }
  if (channel != 5 && channel != 6) kernel_.raise_dmac(channel);
}

}  // namespace ps2rt
