// SPDX-License-Identifier: GPL-3.0-or-later
// SPU2: register file, DMA, interrupts and the public interface. The signal path is in spu2_mix.cpp.
// Register layout: PCSX2's SPU2/regs.h and the ps2sdk libsd headers.
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "ps2rt/spu2.hpp"
#include "spu2_impl.hpp"

namespace ps2rt {

using namespace spu2;

namespace {

void set_hi(std::uint32_t& x, std::uint16_t v) { x = (x & 0xFFFFu) | (static_cast<std::uint32_t>(v & 0xF) << 16); }
void set_lo(std::uint32_t& x, std::uint16_t v) { x = (x & 0xF0000u) | v; }
// Voice-mask registers: low half = voices 0-15, high half = voices 16-23.
void set_mask_lo(std::uint32_t& x, std::uint16_t v) { x = (x & 0xFF0000u) | v; }
void set_mask_hi(std::uint32_t& x, std::uint16_t v) { x = (x & 0xFFFFu) | (static_cast<std::uint32_t>(v & 0xFF) << 16); }

// Writes a (hi, lo) address pair or a (lo, hi) mask pair given the offset of the first half.
bool pair_write(std::uint32_t r, std::uint32_t base, bool hi_first, std::uint16_t v, std::uint32_t& x, bool mask) {
  if (r != base && r != base + 2) return false;
  const bool is_hi = hi_first ? (r == base) : (r == base + 2);
  if (mask) {
    if (is_hi) set_mask_hi(x, v); else set_mask_lo(x, v);
  } else {
    if (is_hi) set_hi(x, v); else set_lo(x, v);
  }
  return true;
}

bool pair_read(std::uint32_t r, std::uint32_t base, bool hi_first, std::uint32_t x, std::uint16_t& out) {
  if (r != base && r != base + 2) return false;
  const bool is_hi = hi_first ? (r == base) : (r == base + 2);
  out = is_hi ? static_cast<std::uint16_t>(x >> 16) : static_cast<std::uint16_t>(x & 0xFFFF);
  return true;
}

}  // namespace

void spu2_decode_adpcm(const std::uint8_t block[16], std::int16_t out[28], int& h1, int& h2) {
  // Filter coefficients (Nocash PSX-SPX, "SPU ADPCM"); filters 5-7 are unused by the hardware's encoder and decode as 0.
  static const int kF0[8] = {0, 60, 115, 98, 122, 0, 0, 0};
  static const int kF1[8] = {0, 0, -52, -55, -60, 0, 0, 0};
  unsigned shift = block[0] & 0xFu;
  if (shift > 12) shift = 9;  // out-of-range shifts behave like 9 on the real chip
  const unsigned filter = (block[0] >> 4) & 7u;
  for (int i = 0; i < 28; ++i) {
    const unsigned nib = (block[2 + (i >> 1)] >> ((i & 1) * 4)) & 0xFu;
    int s = static_cast<std::int16_t>(static_cast<std::uint16_t>(nib << 12));
    s >>= shift;
    s += (h1 * kF0[filter] + h2 * kF1[filter] + 32) >> 6;
    s = std::max(-32768, std::min(32767, s));
    out[i] = static_cast<std::int16_t>(s);
    h2 = h1;
    h1 = s;
  }
}

Spu2::Impl::Impl() : ram(kRamSize, 0), ring(spu2::kRingFrames * 2, 0) {}

std::int16_t Spu2::Impl::rd16(std::uint32_t word_addr) const {
  std::int16_t v;
  std::memcpy(&v, &ram[(word_addr & kAddrMask) * 2], 2);
  return v;
}

void Spu2::Impl::wr16(std::uint32_t word_addr, std::int16_t value) {
  std::memcpy(&ram[(word_addr & kAddrMask) * 2], &value, 2);
}

void Spu2::Impl::raise_irq(int ci) {
  Core& c = core[ci];
  // The interrupt flag stays set until software clears the IRQ-enable bit; the callback fires on the 0 -> 1 transition only
  // so a voice looping over IRQA does not flood the IOP.
  if (!(c.attr & kAttrIrqEnable) || (c.statx & kStatxIrq)) return;
  c.statx |= kStatxIrq;
  pending_irq.emplace_back(ci, 0);
}

void Spu2::Impl::check_irq(int ci, std::uint32_t start, std::uint32_t words) {
  const Core& c = core[ci];
  if (!(c.attr & kAttrIrqEnable)) return;
  if (((c.irqa - start) & kAddrMask) < words) raise_irq(ci);
}

void Spu2::Impl::transfer(int ci, std::uint8_t* host, std::uint32_t bytes, bool to_spu) {
  (to_spu ? dma_to_spu : dma_from_spu)[ci & 1] += bytes;
  Core& c = core[ci];
  const std::uint32_t words = (bytes + 1) / 2;
  check_irq(ci, c.tsa, words);
  std::uint32_t pos = (c.tsa & kAddrMask) * 2;
  std::uint32_t left = bytes;
  while (left) {
    const std::uint32_t n = std::min(left, kRamSize - pos);
    if (to_spu) std::memcpy(&ram[pos], host, n); else std::memcpy(host, &ram[pos], n);
    host += n;
    left -= n;
    pos = (pos + n) % kRamSize;
  }
  c.tsa = (c.tsa + words) & kAddrMask;
  // The transfer is instantaneous here: the DMA-busy bit is never visible and "ready" is set, which is what the SDK polls.
  c.statx = static_cast<std::uint16_t>((c.statx & ~kStatxBusy) | kStatxReady);
}

void Spu2::Impl::adma_write(int ci, const std::uint8_t* host, std::uint32_t bytes) {
  Core& c = core[ci];
  c.adma_bytes += bytes;
  dma_to_spu[ci & 1] += bytes;
  c.adma_partial.insert(c.adma_partial.end(), host, host + bytes);
  const std::size_t units = c.adma_partial.size() / kAdmaUnitBytes;
  for (std::size_t u = 0; u < units; ++u) {
    const std::uint8_t* base = c.adma_partial.data() + u * kAdmaUnitBytes;
    for (std::uint32_t i = 0; i < kAdmaUnitBytes / 4; ++i) {
      std::int16_t l, r;
      std::memcpy(&l, base + 2 * i, 2);
      std::memcpy(&r, base + kAdmaUnitBytes / 2 + 2 * i, 2);
      c.adma_fifo.emplace_back(l, r);
    }
  }
  c.adma_partial.erase(c.adma_partial.begin(), c.adma_partial.begin() + static_cast<std::ptrdiff_t>(units * kAdmaUnitBytes));
  while (c.adma_fifo.size() > kAdmaFifoFrames) c.adma_fifo.pop_front();
}

void Spu2::Impl::write_voice_reg(int ci, int v, std::uint32_t sub, std::uint16_t value) {
  Voice& vo = core[ci].v[v];
  switch (sub) {
    case 0x0: vo.vol[0].write(value); break;
    case 0x2: vo.vol[1].write(value); break;
    case 0x4: vo.pitch = value; break;
    case 0x6: vo.adsr1 = value; break;
    case 0x8: vo.adsr2 = value; break;
    default: break;  // ENVX / VOLXL / VOLXR are live read-only values
  }
}

void Spu2::Impl::write_global_reg(std::uint32_t off, std::uint16_t value) {
  if (off >= kRegGlobal + 2 * kGlobalStride) return;  // SPDIF block: stored in raw only
  const int ci = static_cast<int>((off - kRegGlobal) / kGlobalStride);
  const std::uint32_t rel = (off - kRegGlobal) % kGlobalStride;
  Core& c = core[ci];
  switch (rel) {
    case 0x00: c.mvol[0].write(value); break;
    case 0x02: c.mvol[1].write(value); break;
    case 0x04: c.evol[0] = static_cast<std::int16_t>(value); break;
    case 0x06: c.evol[1] = static_cast<std::int16_t>(value); break;
    case 0x08: c.avol[0] = static_cast<std::int16_t>(value); break;
    case 0x0A: c.avol[1] = static_cast<std::int16_t>(value); break;
    case 0x0C: c.bvol[0] = static_cast<std::int16_t>(value); break;
    case 0x0E: c.bvol[1] = static_cast<std::int16_t>(value); break;
    default:
      if (rel >= 0x14 && rel < 0x14 + 2 * kRevVolCount) c.rv[(rel - 0x14) / 2] = static_cast<std::int16_t>(value);
      break;
  }
}

void Spu2::Impl::write_reg(std::uint32_t off, std::uint16_t value) {
  off &= 0x7FE;
  raw[off >> 1] = value;
  if (off >= kRegGlobal) {
    write_global_reg(off, value);
    return;
  }
  const int ci = off >= 0x400 ? 1 : 0;
  const std::uint32_t r = off & 0x3FF;
  Core& c = core[ci];

  if (r < 0x180) {
    write_voice_reg(ci, static_cast<int>(r >> 4), r & 0xF, value);
    return;
  }
  if (r >= kRegVoiceAddr && r < kRegVoiceAddr + 12 * kVoices) {
    const std::uint32_t k = r - kRegVoiceAddr;
    Voice& vo = c.v[k / 12];
    switch (k % 12) {
      case 0: set_hi(vo.ssa, value); break;
      case 2: set_lo(vo.ssa, value); break;
      case 4: set_hi(vo.lsax, value); vo.lsax_pending = true; break;
      case 6: set_lo(vo.lsax, value); vo.lsax_pending = true; break;
      case 8: set_hi(vo.nax, value); break;
      case 10: set_lo(vo.nax, value); break;
      default: break;
    }
    return;
  }
  if (r >= kRegReverbFirst && r < kRegReverbFirst + 4 * kRevAddrCount) {
    pair_write(r, r & ~3u, true, value, c.rva[(r - kRegReverbFirst) / 4], false);
    return;
  }

  if (pair_write(r, 0x180, false, value, c.pmon, true) || pair_write(r, 0x184, false, value, c.non, true) ||
      pair_write(r, 0x188, false, value, c.vmix[0], true) || pair_write(r, 0x18C, false, value, c.vmix[1], true) ||
      pair_write(r, 0x190, false, value, c.vmix[2], true) || pair_write(r, 0x194, false, value, c.vmix[3], true) ||
      pair_write(r, kRegReverbEsa, true, value, c.esa, false)) {
    if (r == kRegReverbEsa || r == kRegReverbEsa + 2) c.rev_cursor = 0;  // restarting the work area restarts the delay lines
    return;
  }
  if (pair_write(r, 0x19C, true, value, c.irqa, false)) return;
  if (pair_write(r, 0x1A8, true, value, c.tsa, false)) return;
  if (r == 0x1A0 || r == 0x1A2) {
    const std::uint32_t mask = r == 0x1A0 ? value : static_cast<std::uint32_t>(value & 0xFF) << 16;
    for (int v = 0; v < kVoices; ++v)
      if (mask >> v & 1) key_on(ci, v);
    return;
  }
  if (r == 0x1A4 || r == 0x1A6) {
    const std::uint32_t mask = r == 0x1A4 ? value : static_cast<std::uint32_t>(value & 0xFF) << 16;
    for (int v = 0; v < kVoices; ++v)
      if (mask >> v & 1) key_off(ci, v);
    return;
  }
  switch (r) {
    case 0x198: c.mmix = value; break;
    case 0x1B0:  // ADMAS: bit `core` starts the core's AutoDMA input; clearing it drops what has not been played
      c.adma = (value >> ci & 1) != 0;
      if (!c.adma) {
        c.adma_fifo.clear();
        c.adma_partial.clear();
      }
      break;
    case 0x19A:
      c.attr = value;
      if (!(value & kAttrIrqEnable)) c.statx &= static_cast<std::uint16_t>(~kStatxIrq);
      break;
    case 0x1AC:  // manual transfer data port
      check_irq(ci, c.tsa, 1);
      wr16(c.tsa, static_cast<std::int16_t>(value));
      c.tsa = (c.tsa + 1) & kAddrMask;
      break;
    case kRegEea: c.eea = value & 0xF; break;
    default: break;
  }
}

std::uint16_t Spu2::Impl::read_reg(std::uint32_t off) {
  off &= 0x7FE;
  const std::uint16_t stored = raw[off >> 1];
  if (off >= kRegGlobal) {
    if (off >= kRegGlobal + 2 * kGlobalStride) return stored;
    const Core& c = core[(off - kRegGlobal) / kGlobalStride];
    const std::uint32_t rel = (off - kRegGlobal) % kGlobalStride;
    if (rel == 0x10) return static_cast<std::uint16_t>(c.mvol[0].cur);
    if (rel == 0x12) return static_cast<std::uint16_t>(c.mvol[1].cur);
    return stored;
  }
  const int ci = off >= 0x400 ? 1 : 0;
  const std::uint32_t r = off & 0x3FF;
  const Core& c = core[ci];
  if (r < 0x180) {
    const Voice& vo = c.v[r >> 4];
    switch (r & 0xF) {
      case 0xA: return static_cast<std::uint16_t>(vo.env);
      case 0xC: return static_cast<std::uint16_t>(vo.vol[0].cur);
      case 0xE: return static_cast<std::uint16_t>(vo.vol[1].cur);
      default: return stored;
    }
  }
  if (r >= kRegVoiceAddr && r < kRegVoiceAddr + 12 * kVoices) {
    const std::uint32_t k = r - kRegVoiceAddr;
    const Voice& vo = c.v[k / 12];
    switch (k % 12) {
      case 8: return static_cast<std::uint16_t>(vo.nax >> 16);
      case 10: return static_cast<std::uint16_t>(vo.nax & 0xFFFF);
      default: return stored;
    }
  }
  std::uint16_t out = 0;
  if (pair_read(r, 0x1A8, true, c.tsa, out)) return out;  // TSA reads back the advancing address
  if (r == kRegEndx) return static_cast<std::uint16_t>(c.endx & 0xFFFF);
  if (r == kRegEndx + 2) return static_cast<std::uint16_t>(c.endx >> 16);
  if (r == kRegStatx) return c.statx;
  return stored;
}

Spu2::Spu2() : impl_(new Impl()) {}
Spu2::~Spu2() = default;

namespace {
// Runs `body` under the lock, then delivers the interrupts it raised after unlocking.
template <class F>
void with_lock(Spu2::Impl& s, F&& body) {
  std::vector<std::pair<int, int>> irqs;
  std::function<void(int, int)> cb;
  {
    std::lock_guard<std::mutex> lk(s.m);
    body();
    if (s.pending_irq.empty()) return;
    irqs.swap(s.pending_irq);
    cb = s.irq_cb;
  }
  if (cb)
    for (const auto& i : irqs) cb(i.first, i.second);
}
}  // namespace

std::uint16_t Spu2::read16(std::uint32_t off) {
  std::lock_guard<std::mutex> lk(impl_->m);
  return impl_->read_reg(off);
}

void Spu2::write16(std::uint32_t off, std::uint16_t value) {
  with_lock(*impl_, [&] { impl_->write_reg(off, value); });
}

void Spu2::dma_write(int core, const std::uint8_t* data, std::uint32_t bytes) {
  with_lock(*impl_, [&] {
    if (impl_->core[core & 1].adma) impl_->adma_write(core & 1, data, bytes);
    else impl_->transfer(core & 1, const_cast<std::uint8_t*>(data), bytes, true);
  });
}

bool Spu2::autodma(int core) const {
  std::lock_guard<std::mutex> lk(impl_->m);
  return impl_->core[core & 1].adma;
}

void Spu2::dma_read(int core, std::uint8_t* out, std::uint32_t bytes) {
  with_lock(*impl_, [&] { impl_->transfer(core & 1, out, bytes, false); });
}

void Spu2::set_irq_callback(std::function<void(int core, int reason)> cb) {
  std::lock_guard<std::mutex> lk(impl_->m);
  impl_->irq_cb = std::move(cb);
}

void Spu2::run(std::uint64_t ns) {
  // Frames are accounted in units of 1e-9 frame so no time is lost: ns * 48000 / 1e9 frames, remainder carried.
  std::uint64_t frames;
  {
    std::lock_guard<std::mutex> lk(impl_->m);
    impl_->frame_acc += ns * kFrameRate;
    frames = impl_->frame_acc / 1000000000ull;
    impl_->frame_acc %= 1000000000ull;
  }
  // Chunks keep the lock short so pull() and register accesses from other threads are never starved by a long run().
  while (frames) {
    const std::uint64_t n = std::min<std::uint64_t>(frames, 256);
    with_lock(*impl_, [&] {
      for (std::uint64_t i = 0; i < n; ++i) impl_->step_frame();
    });
    frames -= n;
  }
}

std::size_t Spu2::pull(std::int16_t* out, std::size_t frames) {
  std::lock_guard<std::mutex> lk(impl_->m);
  Impl& s = *impl_;
  const std::size_t n = std::min(frames, s.ring_count);
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t p = ((s.ring_head + i) % kRingFrames) * 2;
    out[2 * i] = s.ring[p];
    out[2 * i + 1] = s.ring[p + 1];
  }
  s.ring_head = (s.ring_head + n) % kRingFrames;
  s.ring_count -= n;
  return n;
}

std::string Spu2::describe() const {
  std::lock_guard<std::mutex> lk(impl_->m);
  const Impl& s = *impl_;
  int on[2] = {0, 0};
  for (int c = 0; c < 2; ++c)
    for (const Voice& v : s.core[c].v)
      if (v.phase != Phase::Off) ++on[c];
  char buf[400];
  std::snprintf(buf, sizeof buf,
                "spu2: keyed-on voices core0=%d core1=%d, AutoDMA core0=%s core1=%s (%llu+%llu bytes, %llu+%llu underrun frames), DMA to the chip %llu+%llu bytes, frames produced=%llu dropped=%llu queued=%zu",
                on[0], on[1], s.core[0].adma ? "on" : "off", s.core[1].adma ? "on" : "off", static_cast<unsigned long long>(s.core[0].adma_bytes),
                static_cast<unsigned long long>(s.core[1].adma_bytes), static_cast<unsigned long long>(s.core[0].adma_underruns),
                static_cast<unsigned long long>(s.core[1].adma_underruns), static_cast<unsigned long long>(s.dma_to_spu[0]),
                static_cast<unsigned long long>(s.dma_to_spu[1]),
                static_cast<unsigned long long>(s.produced), static_cast<unsigned long long>(s.dropped), s.ring_count);
  return buf;
}

std::uint8_t* Spu2::ram() { return impl_->ram.data(); }

}  // namespace ps2rt
