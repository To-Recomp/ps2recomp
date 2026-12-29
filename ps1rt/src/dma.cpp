// SPDX-License-Identifier: GPL-3.0-or-later
#include <vector>

#include "ps1rt/machine.hpp"

namespace ps1rt {

void Dma::sync(Ar& ar) {
  ar.tag(0x444d4131);
  ar(madr_)(bcr_)(chcr_)(dpcr_)(dicr_);
}

u32 Dma::read(u32 off, unsigned size) {
  u32 v = 0;
  if (off < 0x70) {
    const unsigned ch = off >> 4;
    switch (off & 0xc) {
      case 0: v = madr_[ch]; break;
      case 4: v = bcr_[ch]; break;
      case 8: v = chcr_[ch]; break;
    }
  } else if ((off & ~3u) == 0x70) {  // sub-word reads (libcd reads DICR's byte 2) see their lane of the register
    v = dpcr_;
  } else if ((off & ~3u) == 0x74) {
    const bool master = (dicr_ & (1u << 15)) || ((dicr_ & (1u << 23)) && (dicr_ & 0x7f000000u & ((dicr_ & 0x7f0000u) << 8)));
    v = (dicr_ & 0x7fffffffu) | (master ? 0x80000000u : 0);
  }
  const unsigned shift = 8 * (off & 3);
  v >>= shift;
  return size >= 4 ? v : v & ((1u << (8 * size)) - 1);
}

void Dma::write(u32 off, unsigned size, u32 value) {
  if (off >= 0x74 && off < 0x78) {  // DICR: byte lanes act on their own bits; the flags (24..30) clear only through writes to their lane
    const u32 shift = 8 * (off & 3), lane = (size >= 4 ? 0xffffffffu : ((1u << (8 * size)) - 1)) << shift, v = value << shift;
    const bool was = ((dicr_ & (1u << 15)) || ((dicr_ & (1u << 23)) && (dicr_ & 0x7f000000u & ((dicr_ & 0x7f0000u) << 8))));
    constexpr u32 kControl = 0x00ff803fu;
    dicr_ = (dicr_ & ~(lane & kControl)) | (v & lane & kControl);
    dicr_ &= ~(v & lane & 0x7f000000u);
    const bool now = ((dicr_ & (1u << 15)) || ((dicr_ & (1u << 23)) && (dicr_ & 0x7f000000u & ((dicr_ & 0x7f0000u) << 8))));
    if (now && !was) m_.raise(Irq::Dma);
    return;
  }
  if (size < 4) {  // sub-word accesses merge into the word
    const u32 old = read(off & ~3u, 4), shift = 8 * (off & 3), lane = ((1u << (8 * size)) - 1) << shift;
    value = (old & ~lane) | ((value << shift) & lane);
    off &= ~3u;
  }
  if (off < 0x70) {
    const unsigned ch = off >> 4;
    switch (off & 0xc) {
      case 0: madr_[ch] = value & 0xffffff; break;
      case 4: bcr_[ch] = value; break;
      case 8:
        // Only the start/busy, trigger and the mode bits are writable; channel 6 (OTC) has just the start and trigger bits.
        chcr_[ch] = ch == 6 ? (value & 0x51000000u) | 2 : value & 0x71770703u;
        if ((chcr_[ch] & (1u << 24)) && (dpcr_ & (8u << (4 * ch))) && (((chcr_[ch] >> 9) & 3) != 0 || (chcr_[ch] & (1u << 28)) || ch == 6)) run(ch);
        break;
    }
  } else if (off == 0x70) {
    dpcr_ = value;
  } else if (off == 0x74) {
    const bool was = ((dicr_ & (1u << 15)) || ((dicr_ & (1u << 23)) && (dicr_ & 0x7f000000u & ((dicr_ & 0x7f0000u) << 8))));
    dicr_ = (value & 0x00ff803fu) | (dicr_ & ~value & 0x7f000000u);  // bits 24..30 are write-1-to-clear
    const bool now = ((dicr_ & (1u << 15)) || ((dicr_ & (1u << 23)) && (dicr_ & 0x7f000000u & ((dicr_ & 0x7f0000u) << 8))));
    if (now && !was) m_.raise(Irq::Dma);
  }
}

void Dma::run(unsigned ch) {
  Cpu& c = m_.cpu;
  const u32 chcr = chcr_[ch];
  const bool from_ram = chcr & 1, backwards = chcr & 2;
  const unsigned sync = (chcr >> 9) & 3;
  const u32 step = backwards ? static_cast<u32>(-4) : 4;
  auto ram_word = [&](u32 a) { return detail::load<u32>(m_.ram.data() + (a & 0x1ffffc)); };

  std::vector<u32> buf;
  auto sink = [&](const u32* w, u32 n) {  // RAM -> device
    switch (ch) {
      case 0: m_.mdec.dma_write(w, n); break;
      case 2: m_.gpu.dma_write(w, n); break;
      case 4: m_.spu.dma_write(w, n); break;
      default: break;
    }
  };
  auto source = [&](u32* w, u32 n) {  // device -> RAM
    switch (ch) {
      case 1: m_.mdec.dma_read(w, n); break;
      case 2: m_.gpu.dma_read(w, n); break;
      case 3: m_.cdrom.dma_read(w, n); break;
      case 4: m_.spu.dma_read(w, n); break;
      default: for (u32 i = 0; i < n; ++i) w[i] = 0; break;
    }
  };

  if (ch == 6) {  // ordering table: a backwards linked list of empty packets
    u32 n = bcr_[6] & 0xffff;
    if (n == 0) n = 0x10000;
    u32 a = madr_[6] & 0x1ffffc;
    for (u32 i = 0; i < n; ++i, a = (a - 4) & 0x1ffffc) {
      detail::store<u32>(m_.ram.data() + a, i + 1 == n ? 0xffffffu : ((a - 4) & 0x1fffff));
    }
    m_.ram_written(madr_[6] & 0x1ffffc, n * 4);
  } else if (sync == 2) {  // linked list (GPU)
    u32 a = madr_[ch] & 0x1ffffc;
    for (u32 guard = 0; guard < 0x40000; ++guard) {
      const u32 header = ram_word(a);
      const u32 count = header >> 24;
      if (count) {
        buf.resize(count);
        for (u32 i = 0; i < count; ++i) buf[i] = ram_word(a + 4 + 4 * i);
        sink(buf.data(), count);
      }
      const u32 next = header & 0xffffff;
      if (next == 0xffffff || (next & 0x800000)) break;
      a = next & 0x1ffffc;
    }
  } else {
    u32 words = sync == 0 ? (bcr_[ch] & 0xffff) : (bcr_[ch] & 0xffff) * (bcr_[ch] >> 16);
    if (sync == 0 && words == 0) words = 0x10000;
    u32 a = madr_[ch];
    buf.resize(words);
    if (from_ram) {
      for (u32 i = 0; i < words; ++i, a += step) buf[i] = ram_word(a);
      sink(buf.data(), words);
    } else {
      source(buf.data(), words);
      u32 w = madr_[ch];
      for (u32 i = 0; i < words; ++i, w += step) detail::store<u32>(m_.ram.data() + (w & 0x1ffffc), buf[i]);
      m_.ram_written(backwards ? w + 4 : madr_[ch], words * 4);
    }
  }
  (void)c;
  chcr_[ch] &= ~((1u << 24) | (1u << 28));
  if (dicr_ & (1u << (16 + ch))) {  // channel IRQ enabled: flag it
    const bool was = ((dicr_ & (1u << 15)) || ((dicr_ & (1u << 23)) && (dicr_ & 0x7f000000u & ((dicr_ & 0x7f0000u) << 8))));
    dicr_ |= 1u << (24 + ch);
    const bool now = ((dicr_ & (1u << 15)) || ((dicr_ & (1u << 23)) && (dicr_ & 0x7f000000u & ((dicr_ & 0x7f0000u) << 8))));
    if (now && !was) m_.raise(Irq::Dma);
  }
}

}  // namespace ps1rt
