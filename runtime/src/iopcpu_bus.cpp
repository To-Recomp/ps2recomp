// SPDX-License-Identifier: GPL-3.0-or-later
// The IOP's bus: RAM, scratchpad, interrupt controller, root counters, DMA controller and the SPU2 register window.
//
// Hardware facts used here (psx-spx / ps2tek): I_STAT is acknowledged by writing zeros (the write ANDs), I_CTRL is cleared by
// reading it, the DMA channels' registers sit at 0x1F801080 + 0x10*n (n < 7) and 0x1F801500 + 0x10*(n-7), DICR keeps enables in
// bits 16-22, a master enable in bit 23 and write-one-to-clear flags in bits 24-30; DICR2 has the same layout for channels 7-13
// (its master enable is not modelled: the enable bits alone decide). The counter mode bits are those of ps2sdk's timrman.h.
//
// Approximations (also listed in the final report): DMA transfers happen instantly at the start and the channel stays busy for
// 4 clocks per word (the real SPU2 DMA rate depends on the chip's FIFO); DPCR channel enables are not checked; counter gating
// (mode bits 0-2) is ignored; the pixel and horizontal-line clock sources run at their nominal NTSC rates, not locked to the GS.
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "ps2rt/iop_cpu.hpp"

namespace ps2rt {

namespace {

constexpr u32 kScratchBase = 0x1F800000, kScratchSize = 1024;
constexpr u32 kHwBase = 0x1F801000, kHwEnd = 0x1F802000;
constexpr u32 kSpu2Base = 0x1F900000, kSpu2End = 0x1F900800;
constexpr u32 kIStat = 0x1F801070, kIMask = 0x1F801074, kICtrl = 0x1F801078;
constexpr u32 kDpcr = 0x1F8010F0, kDicr = 0x1F8010F4;
constexpr u32 kDpcr2 = 0x1F801570, kDicr2 = 0x1F801574, kDmacen = 0x1F801578, kDmacinten = 0x1F80157C;
constexpr u32 kDma0 = 0x1F801080, kDma7 = 0x1F801500;
constexpr unsigned kTimerLine[6] = {kIrqRtc0, kIrqRtc1, kIrqRtc2, kIrqRtc3, kIrqRtc4, kIrqRtc5};

u32 timer_reg_base(int i) { return i < 3 ? 0x1F801100u + 0x10u * i : 0x1F801480u + 0x10u * (i - 3); }

}  // namespace

IopBus::IopBus(u8* ram, u32 ram_size) : ram_(ram), ram_size_(ram_size) {}

void IopBus::set_spu2(Spu2Port* spu) {
  spu2_ = spu;
  if (spu2_) spu2_->set_irq_callback([this](int, int) { raise(kIrqSpu); });
}

void IopBus::raise(unsigned line) {
  istat_ |= 1u << (line & 31);
  update_irq();
}

void IopBus::note_unmapped(u32 pa, bool write) {
  if (!log_unmapped_) return;
  for (const auto& e : unmapped_) {
    if (e.first == pa && e.second == write) return;
  }
  if (unmapped_.size() >= 256) return;
  unmapped_.push_back({pa, write});
  std::fprintf(stderr, "[iopcpu] unmapped %s 0x%08x\n", write ? "write" : "read", pa);
}

// ---- timers -------------------------------------------------------------------------------------------------------------

void IopBus::rate(int i, u32& num, u64& den) const {
  const Timer& t = timers_[i];
  num = 1;
  den = 1;
  if (t.mode & 0x100) {
    if (i == 0) {  // the pixel clock, 13.5 MHz
      num = 3375;
      den = 9216;
    } else if (i == 1 || i == 3) {  // horizontal blanking, 15.734 kHz
      num = 7867;
      den = 18432000;
    }
  }
  if (i < 3) {
    if (t.mode & 0x200) den *= 8;
  } else {
    switch ((t.mode >> 13) & 3) {
      case 1: den *= 8; break;
      case 2: den *= 16; break;
      case 3: den *= 256; break;
      default: break;
    }
  }
}

void IopBus::settle(int i, u64 now) {
  Timer& t = timers_[i];
  if (now <= t.last) return;
  u32 num;
  u64 den;
  rate(i, num, den);
  const u64 total = (now - t.last) * num + t.rem;
  u64 ticks = total / den;
  t.rem = total % den;
  t.last = now;
  if (!(t.mode & 0x80000000u)) return;  // not started: the counter holds
  const u64 cap = static_cast<u64>(width_mask(i)) + 1;
  auto fire = [&] {
    if (!t.armed) return;
    t.mode |= 0x400;
    raise(kTimerLine[i]);
    if (!(t.mode & 0x40)) t.armed = false;  // one-shot unless the repeat bit is set
  };
  while (ticks) {
    if (t.pend_reset) {
      t.count = 0;
      t.pend_reset = false;
      --ticks;
      continue;
    }
    const u64 dt_o = cap - t.count;
    const u64 dt_t = t.target > t.count ? static_cast<u64>(t.target) - t.count : ~0ull;
    const u64 step = std::min({ticks, dt_o, dt_t});
    t.count = static_cast<u32>(t.count + step);
    ticks -= step;
    if (step == dt_t) {
      t.mode |= 0x800;
      if (t.mode & 0x10) fire();
      if (t.mode & 0x08) t.pend_reset = true;
    }
    if (step == dt_o) {  // the counter wrapped (a 32-bit count has already truncated to 0)
      t.count = 0;
      t.mode |= 0x1000;
      if (t.mode & 0x20) fire();
    }
  }
}

u64 IopBus::timer_next(int i) const {
  const Timer& t = timers_[i];
  if (!(t.mode & 0x80000000u) || !t.armed || !(t.mode & 0x30)) return ~0ull;
  const u64 cap = static_cast<u64>(width_mask(i)) + 1;
  const u64 lead = t.pend_reset ? 1 : 0;  // the restart tick
  const u64 base = t.pend_reset ? 0 : t.count;
  u64 best = ~0ull;
  if (t.mode & 0x10) {
    u64 d;
    if (t.target > base) d = t.target - base;
    else d = (cap - base) + t.target;  // after the wrap
    if (t.target == 0 && t.target <= base) d = ~0ull;
    if (d != ~0ull) best = std::min(best, lead + d);
  }
  if (t.mode & 0x20) best = std::min(best, lead + (cap - base));
  if (best == ~0ull) return best;
  u32 num;
  u64 den;
  rate(i, num, den);
  const u64 need = best * den;
  const u64 cyc = need > t.rem ? (need - t.rem + num - 1) / num : 0;
  return t.last + std::max<u64>(cyc, 1);
}

// ---- DMA ----------------------------------------------------------------------------------------------------------------

void IopBus::dma_start(int ch) {
  Dma& d = dma_[ch];
  const u32 bs = d.bcr & 0xFFFF, bc = d.bcr >> 16;
  const u32 words = bc ? bs * bc : bs;
  const u32 bytes = words * 4;
  if ((ch == 4 || ch == 7) && spu2_) {
    const int core = ch == 4 ? 0 : 1;
    u32 avail = bytes;
    const u32 pa = d.madr & 0x1FFFFFFFu;
    if (pa >= ram_size_) avail = 0;
    else avail = std::min(avail, ram_size_ - pa);
    if (avail) {
      if (d.chcr & 1) spu2_->dma_write(core, ram_ + pa, avail);
      else spu2_->dma_read(core, ram_ + pa, avail);
    }
  }
  d.madr += bytes;
  const u64 now = clock_ ? *clock_ : 0;
  if ((ch == 4 || ch == 7) && spu2_ && spu2_->autodma(ch == 4 ? 0 : 1)) {
    // AutoDMA: the chip requests the data as it plays it, 48000 frames of 4 bytes a second, so a transfer ends when its last byte has
    // been consumed and the next one continues where the previous one stopped.
    const u64 start = std::max(now, adma_tail_[ch == 4 ? 0 : 1]);
    adma_tail_[ch == 4 ? 0 : 1] = d.done_at = start + static_cast<u64>(bytes) * (kIopClockHz / (48000 * 4));
    return;
  }
  d.done_at = now + std::max<u64>(16, static_cast<u64>(words) * 4);
}

void IopBus::dma_flag(int ch) {
  if (ch < 7) {
    if (dicr_ & (1u << (16 + ch))) {
      dicr_ |= 1u << (24 + ch);
      dma_flags_ |= 1u << ch;
      raise(kIrqDma);
    }
  } else {
    const int k = ch - 7;
    if (dicr2_ & (1u << (16 + k))) {
      dicr2_ |= 1u << (24 + k);
      dma_flags_ |= 1u << ch;
      raise(kIrqDma);
    }
  }
}

void IopBus::dma_finish(int ch) {
  Dma& d = dma_[ch];
  d.chcr &= ~0x11000000u;  // start/busy and trigger bits clear when the transfer is done
  d.bcr &= 0xFFFFu;
  dma_flag(ch);
}

u32 IopBus::take_dma_flags() {
  const u32 f = dma_flags_;
  dma_flags_ = 0;
  for (int ch = 0; ch < kDmaChannels; ++ch) {
    if (!(f & (1u << ch))) continue;
    if (ch < 7) dicr_ &= ~(1u << (24 + ch));
    else dicr2_ &= ~(1u << (24 + (ch - 7)));
  }
  return f;
}

u32 IopBus::dicr_read(int bank) const {
  if (bank == 0) {
    const u32 flags = (dicr_ >> 24) & 0x7F, en = (dicr_ >> 16) & 0x7F;
    const bool master = (dicr_ & 0x8000) || ((dicr_ & 0x800000) && (flags & en));
    return (dicr_ & 0x7FFFFFFFu) | (master ? 0x80000000u : 0u);
  }
  return dicr2_;
}

void IopBus::advance(u64 now) {
  for (int i = 0; i < 6; ++i) settle(i, now);
  for (int ch = 0; ch < kDmaChannels; ++ch) {
    Dma& d = dma_[ch];
    if ((d.chcr & 0x01000000u) && d.done_at <= now) dma_finish(ch);
  }
}

u64 IopBus::next_event() const {
  u64 best = ~0ull;
  for (int i = 0; i < 6; ++i) best = std::min(best, timer_next(i));
  for (const Dma& d : dma_) {
    if (d.chcr & 0x01000000u) best = std::min(best, d.done_at);
  }
  return best;
}

// ---- registers ----------------------------------------------------------------------------------------------------------

u32 IopBus::read_reg(u32 pa) {
  const u64 now = clock_ ? *clock_ : 0;
  switch (pa) {
    case kIStat: return istat_;
    case kIMask: return imask_;
    case kICtrl: {
      const u32 v = ictrl_;  // reading acknowledges: the controller's master enable drops
      ictrl_ = 0;
      update_irq();
      return v;
    }
    case kDpcr: return dpcr_;
    case kDicr: return dicr_read(0);
    case kDpcr2: return dpcr2_;
    case kDicr2: return dicr_read(1);
    case kDmacen: return dmacen_;
    case kDmacinten: return dmacinten_;
    default: break;
  }
  for (int i = 0; i < 6; ++i) {
    const u32 base = timer_reg_base(i);
    if (pa < base || pa >= base + 0x10) continue;
    settle(i, now);
    Timer& t = timers_[i];
    switch (pa - base) {
      case 0: return t.count;
      case 4: {
        const u32 v = t.mode & 0x7FFFFFFFu;
        t.mode &= ~0x1800u;  // the "target reached" and "overflow" flags clear when read
        return v;
      }
      case 8: return t.target;
      default: return 0;
    }
  }
  int ch = -1;
  u32 reg = 0;
  if (pa >= kDma0 && pa < kDma0 + 7 * 0x10) {
    ch = static_cast<int>((pa - kDma0) / 0x10);
    reg = (pa - kDma0) & 0xF;
  } else if (pa >= kDma7 && pa < kDma7 + 7 * 0x10) {
    ch = 7 + static_cast<int>((pa - kDma7) / 0x10);
    reg = (pa - kDma7) & 0xF;
  }
  if (ch >= 0) {
    const Dma& d = dma_[ch];
    switch (reg) {
      case 0: return d.madr;
      case 4: return d.bcr;
      case 8: return d.chcr;
      case 12: return d.tadr;
      default: return 0;
    }
  }
  note_unmapped(pa, false);
  return 0;
}

void IopBus::write_reg(u32 pa, u32 v) {
  const u64 now = clock_ ? *clock_ : 0;
  switch (pa) {
    case kIStat:
      istat_ &= v;
      update_irq();
      return;
    case kIMask:
      imask_ = v;
      update_irq();
      return;
    case kICtrl:
      ictrl_ = v & 1;
      update_irq();
      return;
    case kDpcr: dpcr_ = v; return;
    case kDpcr2: dpcr2_ = v; return;
    case kDicr:
      dicr_ = (v & 0x00FFFFFFu) | (dicr_ & 0x7F000000u & ~(v & 0x7F000000u));
      dma_flags_ &= ~((v >> 24) & 0x7Fu);
      return;
    case kDicr2:
      dicr2_ = (v & 0x00FFFFFFu) | (dicr2_ & 0x7F000000u & ~(v & 0x7F000000u));
      dma_flags_ &= ~(((v >> 24) & 0x7Fu) << 7);
      return;
    case kDmacen: dmacen_ = v; return;
    case kDmacinten: dmacinten_ = v; return;
    default: break;
  }
  for (int i = 0; i < 6; ++i) {
    const u32 base = timer_reg_base(i);
    if (pa < base || pa >= base + 0x10) continue;
    settle(i, now);
    Timer& t = timers_[i];
    switch (pa - base) {
      case 0: t.count = v & width_mask(i); t.rem = 0; t.pend_reset = false; break;
      case 4:  // a mode write restarts the counter from zero and re-arms the interrupt
        t.mode = (v & 0x7FFFu & ~0x1C00u) | 0x80000000u;
        t.count = 0;
        t.rem = 0;
        t.pend_reset = false;
        t.armed = true;
        break;
      case 8: t.target = v & width_mask(i); break;
      default: break;
    }
    return;
  }
  int ch = -1;
  u32 reg = 0;
  if (pa >= kDma0 && pa < kDma0 + 7 * 0x10) {
    ch = static_cast<int>((pa - kDma0) / 0x10);
    reg = (pa - kDma0) & 0xF;
  } else if (pa >= kDma7 && pa < kDma7 + 7 * 0x10) {
    ch = 7 + static_cast<int>((pa - kDma7) / 0x10);
    reg = (pa - kDma7) & 0xF;
  }
  if (ch >= 0) {
    Dma& d = dma_[ch];
    switch (reg) {
      case 0: d.madr = v & 0x00FFFFFFu; break;
      case 4: d.bcr = v; break;
      case 8: {
        const bool was_busy = (d.chcr & 0x01000000u) != 0;
        d.chcr = v;
        if ((v & 0x01000000u) && !was_busy) dma_start(ch);
        break;
      }
      case 12: d.tadr = v; break;
      default: break;
    }
    return;
  }
  note_unmapped(pa, true);
}

u32 IopBus::read(u32 vaddr, unsigned size) {
  if (vaddr >= 0xFFFE0000u) {  // kseg2: cache control and the like
    return vaddr == 0xFFFE0130u ? membuf_[0] : 0;
  }
  const u32 pa = vaddr >= 0x80000000u ? (vaddr & 0x1FFFFFFFu) : vaddr;
  if (pa < 0x00800000u) {  // 2 MB of RAM, mirrored in the first 8 MB
    const u32 off = pa & (ram_size_ - 1);
    u32 v = 0;
    std::memcpy(&v, ram_ + off, std::min<u32>(size, ram_size_ - off));
    return v;
  }
  if (pa >= kScratchBase && pa < kScratchBase + kScratchSize) {
    u32 v = 0;
    std::memcpy(&v, scratch_ + (pa - kScratchBase), std::min<u32>(size, kScratchSize - (pa - kScratchBase)));
    return v;
  }
  if (pa >= kSpu2Base && pa < kSpu2End) {
    if (!spu2_) return 0;
    const u32 off = pa - kSpu2Base;
    if (size == 2) return spu2_->read16(off);
    if (size == 4) return static_cast<u32>(spu2_->read16(off)) | (static_cast<u32>(spu2_->read16(off + 2)) << 16);
    const u16 h = spu2_->read16(off & ~1u);
    return (off & 1) ? (h >> 8) & 0xFF : h & 0xFF;
  }
  if (pa >= kHwBase && pa < kHwEnd) {
    const u32 word = read_reg(pa & ~3u);
    return size == 4 ? word : (word >> ((pa & 3) * 8)) & (size == 2 ? 0xFFFFu : 0xFFu);
  }
  note_unmapped(pa, false);
  return 0;
}

void IopBus::write(u32 vaddr, unsigned size, u32 value) {
  if (vaddr >= 0xFFFE0000u) {
    if (vaddr == 0xFFFE0130u) membuf_[0] = value;
    return;
  }
  const u32 pa = vaddr >= 0x80000000u ? (vaddr & 0x1FFFFFFFu) : vaddr;
  if (pa < 0x00800000u) {
    const u32 off = pa & (ram_size_ - 1);
    std::memcpy(ram_ + off, &value, std::min<u32>(size, ram_size_ - off));
    return;
  }
  if (pa >= kScratchBase && pa < kScratchBase + kScratchSize) {
    std::memcpy(scratch_ + (pa - kScratchBase), &value, std::min<u32>(size, kScratchSize - (pa - kScratchBase)));
    return;
  }
  if (pa >= kSpu2Base && pa < kSpu2End) {
    if (!spu2_) return;
    const u32 off = pa - kSpu2Base;
    if (size == 2) {
      spu2_->write16(off, static_cast<u16>(value));
    } else if (size == 4) {
      spu2_->write16(off, static_cast<u16>(value));
      spu2_->write16(off + 2, static_cast<u16>(value >> 16));
    } else {
      const u16 old = spu2_->read16(off & ~1u);
      const u32 sh = (off & 1) * 8;
      spu2_->write16(off & ~1u, static_cast<u16>((old & ~(0xFFu << sh)) | ((value & 0xFFu) << sh)));
    }
    return;
  }
  if (pa >= kHwBase && pa < kHwEnd) {
    const u32 al = pa & ~3u;
    if (size == 4) {
      write_reg(al, value);
    } else {
      // Sub-word store: merge into the current register value. The I_STAT-style "write ANDs" registers see the untouched half
      // as all ones, so a halfword write acknowledges only its own lines.
      const u32 sh = (pa & 3) * 8, m = (size == 2 ? 0xFFFFu : 0xFFu) << sh;
      u32 cur;
      if (al == kIStat) cur = 0xFFFFFFFFu;
      else if (al == kICtrl) cur = ictrl_;  // reading would clear it
      else cur = read_reg(al);
      write_reg(al, (cur & ~m) | ((value << sh) & m));
    }
    return;
  }
  note_unmapped(pa, true);
}

}  // namespace ps2rt
