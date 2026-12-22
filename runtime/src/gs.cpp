// SPDX-License-Identifier: GPL-3.0-or-later
// GS register file, image transfers, privileged registers, interrupts and the video output composition.
#include <cstdio>
#include <algorithm>
#include <cstring>

#include <cstdlib>

#include "gs_impl.hpp"
#include "ps2rt/replay.hpp"

namespace ps2rt {

using Impl = Gs::Impl;

Impl::Impl(u8* vram_ptr) : vram(vram_ptr) {}

struct Gs::Capture {
  replay::CaptureSpec spec;
  replay::GsWriter writer;
  std::uint64_t seen = 0, written = 0;
  bool started = false;
  explicit Capture(const replay::CaptureSpec& s) : spec(s), writer(s.path) {}
};

Gs::Gs() : vram_(kVramSize, 0), impl_(new Impl(vram_.data())) {
  replay::CaptureSpec spec;
  if (spec.parse(std::getenv("PS2RT_CAPTURE_GS"))) {
    cap_ = new Capture(spec);
    if (!cap_->writer.ok()) {
      delete cap_;
      cap_ = nullptr;
    }
  }
}
Gs::~Gs() {
  delete cap_;
  delete impl_;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Drawing registers

void Impl::event(u8 reg, u64 v) {
  std::lock_guard<std::mutex> pg(pmu);
  switch (reg) {
    case 0x60: {  // SIGNAL: SIGID = (SIGID & ~mask) | (id & mask)
      const u32 id = static_cast<u32>(v), mask = static_cast<u32>(v >> 32);
      u32 cur = static_cast<u32>(siglblid);
      cur = (cur & ~mask) | (id & mask);
      siglblid = (siglblid & 0xFFFFFFFF00000000ull) | cur;
      csr |= 1;
      if (!(imr & 0x100)) irq = true;
      break;
    }
    case 0x61:  // FINISH
      csr |= 2;
      if (!(imr & 0x200)) irq = true;
      break;
    default: {  // LABEL
      const u32 id = static_cast<u32>(v), mask = static_cast<u32>(v >> 32);
      u32 cur = static_cast<u32>(siglblid >> 32);
      cur = (cur & ~mask) | (id & mask);
      siglblid = (siglblid & 0xFFFFFFFFull) | (static_cast<u64>(cur) << 32);
      break;
    }
  }
}

void Impl::write_reg(u8 reg, u64 v) {
  // Vertex data and PRIM do not change what a queued primitive looks like (it carries the attributes it was kicked with), the rest of
  // the drawing state does.
  switch (reg) {
    case 0x00: case 0x01: case 0x02: case 0x03: case 0x04: case 0x05: case 0x0A: case 0x0C: case 0x0D: break;
    default:
      if (pending()) flush_batch();
      ++state_ver;
      break;
  }
  switch (reg) {
    case 0x00: prim = v & 0x7FF; vn = 0; break;
    case 0x01: rgba = static_cast<u32>(v); q_bits = static_cast<u32>(v >> 32); break;
    case 0x02: s_bits = static_cast<u32>(v); t_bits = static_cast<u32>(v >> 32); break;
    case 0x03: uv = v; break;
    case 0x04: kick(v, true, true); break;
    case 0x05: kick(v, false, true); break;
    case 0x06: case 0x07: ctx[reg - 6].tex0 = v; load_clut(ctx[reg - 6]); break;
    case 0x08: case 0x09: ctx[reg - 8].clamp = v; break;
    case 0x0A: fog = v; break;
    case 0x0C: kick(v, true, false); break;
    case 0x0D: kick(v, false, false); break;
    case 0x14: case 0x15: ctx[reg - 0x14].tex1 = v; break;
    case 0x16: case 0x17: {
      Context& c = ctx[reg - 0x16];
      // TEX2 replaces PSM and the CLUT fields of TEX0 (bits 20-25 and 37-63).
      const u64 mask = (0x3Full << 20) | (~0ull << 37);
      c.tex0 = (c.tex0 & ~mask) | (v & mask);
      load_clut(c);
      break;
    }
    case 0x18: case 0x19: ctx[reg - 0x18].xyoffset = v; break;
    case 0x1A: prmodecont = v & 1; break;
    case 0x1B: prmode = v; break;
    case 0x1C: texclut = v; break;
    case 0x22: scanmsk = v; break;
    case 0x34: case 0x35: ctx[reg - 0x34].miptbp1 = v; break;
    case 0x36: case 0x37: ctx[reg - 0x36].miptbp2 = v; break;
    case 0x3B: texa = v; clut_dirty = true; break;
    case 0x3D: fogcol = v; break;
    case 0x3F: break;  // TEXFLUSH: texture fetch reads local memory directly, nothing is cached
    case 0x40: case 0x41: ctx[reg - 0x40].scissor = v; break;
    case 0x42: case 0x43: ctx[reg - 0x42].alpha = v; break;
    case 0x44: dimx = v; break;
    case 0x45: dthe = v & 1; break;
    case 0x46: colclamp = v & 1; break;
    case 0x47: case 0x48: ctx[reg - 0x47].test = v; break;
    case 0x49: pabe = v & 1; break;
    case 0x4A: case 0x4B: ctx[reg - 0x4A].fba = v & 1; break;
    case 0x4C: case 0x4D: ctx[reg - 0x4C].frame = v; break;
    case 0x4E: case 0x4F: ctx[reg - 0x4E].zbuf = v; break;
    case 0x50: bitbltbuf = v; break;
    case 0x51: trxpos = v; break;
    case 0x52: trxreg = v; break;
    case 0x53: trxdir = v; start_transfer(static_cast<int>(v & 3)); break;
    case 0x54: {
      u8 b[8];
      std::memcpy(b, &v, 8);
      host_write(b, 8);
      break;
    }
    case 0x60: case 0x61: case 0x62: event(reg, v); break;
    default: break;
  }
}

void Gs::write_reg(u8 reg, u64 value) {
  std::lock_guard<std::recursive_mutex> g(mu_);
  ++stat_regs_[reg & 0x7F];
  stat_last_[reg & 0x7F] = value;
  impl_->write_reg(reg, value);
}
void Gs::set_raster_threads(int n) {
  std::lock_guard<std::recursive_mutex> g(mu_);
  impl_->flush_batch();
  impl_->raster_threads = n;
}
void Gs::write_event(u8 reg, u64 value) {
  ++stat_regs_[reg & 0x7F];  // the drawing thread never writes these registers, so it does not touch these two elements
  stat_last_[reg & 0x7F] = value;
  impl_->event(reg, value);
}
void Gs::execute(const Op* ops, std::size_t count) {
  std::lock_guard<std::recursive_mutex> g(mu_);
  if (cap_) {
    Capture& c = *cap_;
    const bool in_window = c.seen >= c.spec.skip && (!c.spec.count || c.written < c.spec.count);
    if (in_window) {
      if (!c.started) {
        impl_->flush_batch();
        std::vector<u8> st;
        save_state(st);
        c.writer.snapshot(vram_.data(), vram_.size(), st);
        c.started = true;
      }
      c.writer.ops(ops, count);
      c.written += count;
    }
    c.seen += count;
  }
  u8 run[4096];  // consecutive image quadwords reach the transfer as one write
  std::size_t run_bytes = 0;
  const auto put_run = [&] {
    if (run_bytes) impl_->host_write(run, run_bytes);
    run_bytes = 0;
  };
  for (std::size_t i = 0; i < count; ++i) {
    const Op& op = ops[i];
    if (op.kind == Op::kImage) {
      std::memcpy(run + run_bytes, &op.a, 8);
      std::memcpy(run + run_bytes + 8, &op.b, 8);
      run_bytes += 16;
      stat_image_bytes_ += 16;
      if (run_bytes == sizeof run) put_run();
      continue;
    }
    put_run();
    if (op.kind == Op::kSetQ) {
      impl_->q_bits = static_cast<u32>(op.a);
    } else {
      ++stat_regs_[op.reg & 0x7F];
      stat_last_[op.reg & 0x7F] = op.a;
      impl_->write_reg(op.reg, op.a);
    }
  }
  put_run();
}
void Gs::write_image(const u8* data, std::size_t bytes) {
  std::lock_guard<std::recursive_mutex> g(mu_);
  stat_image_bytes_ += bytes;
  impl_->host_write(data, bytes);
}
std::string Gs::stats() const {
  std::lock_guard<std::recursive_mutex> g(mu_);
  impl_->flush_batch();
  std::string out = "GS: image bytes " + std::to_string(stat_image_bytes_) + ", register writes:";
  for (int i = 0; i < 128; ++i) {
    if (stat_regs_[i]) out += " 0x" + std::to_string(i) + "(dec)=" + std::to_string(stat_regs_[i]);
  }
  out += "\nGS: " + std::to_string(impl_->stat_prims) + " primitives, " + std::to_string(impl_->stat_pixels.load()) + " pixels\nGS: last values:";
  char b[64];
  for (const unsigned r : {0x00u, 0x18u, 0x19u, 0x40u, 0x41u, 0x42u, 0x43u, 0x45u, 0x47u, 0x48u, 0x4Cu, 0x4Du, 0x4Eu, 0x4Fu}) {
    std::snprintf(b, sizeof b, " [%02x]=%llx", r, static_cast<unsigned long long>(stat_last_[r]));
    out += b;
  }
  return out + "\n";
}
void Gs::read_image(u8* out, std::size_t bytes) {
  if (drain_) drain_();
  std::lock_guard<std::recursive_mutex> g(mu_);
  impl_->host_read(out, bytes);
}
Gs::u32 Gs::q() const {
  std::lock_guard<std::recursive_mutex> g(mu_);
  return impl_->q_bits;
}
void Gs::set_q(u32 bits) {
  std::lock_guard<std::recursive_mutex> g(mu_);
  impl_->q_bits = bits;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Image transfers

namespace {
inline void xfer_pos(std::uint64_t i, std::uint32_t w, std::uint32_t h, std::uint32_t order, std::uint32_t sax, std::uint32_t say,
                     std::uint32_t& x, std::uint32_t& y) {
  std::uint32_t ix = static_cast<std::uint32_t>(i % w), iy = static_cast<std::uint32_t>(i / w);
  x = sax + ((order & 2) ? w - 1 - ix : ix);
  y = say + ((order & 1) ? h - 1 - iy : iy);
}
}  // namespace

void Impl::start_transfer(int dir) {
  xfer_active = false;
  ncarry = 0;
  rpos = rlen = 0;
  if (dir == 2) { local_copy(); return; }
  if (dir > 2) return;
  if (dir == 0) {
    xbp = static_cast<u32>((bitbltbuf >> 32) & 0x3FFF);
    xbw = static_cast<u32>((bitbltbuf >> 48) & 0x3F);
    xpsm = static_cast<int>((bitbltbuf >> 56) & 0x3F);
    xsax = static_cast<u32>((trxpos >> 32) & 0x7FF);
    xsay = static_cast<u32>((trxpos >> 48) & 0x7FF);
  } else {
    xbp = static_cast<u32>(bitbltbuf & 0x3FFF);
    xbw = static_cast<u32>((bitbltbuf >> 16) & 0x3F);
    xpsm = static_cast<int>((bitbltbuf >> 24) & 0x3F);
    xsax = static_cast<u32>(trxpos & 0x7FF);
    xsay = static_cast<u32>((trxpos >> 16) & 0x7FF);
  }
  xw = static_cast<u32>(trxreg & 0xFFF);
  xh = static_cast<u32>((trxreg >> 32) & 0xFFF);
  xorder = static_cast<u32>((trxpos >> 59) & 3);
  xtotal = static_cast<u64>(xw) * xh;
  xdone = 0;
  xfer_dir = dir;
  xfer_active = gsmem::psm_valid(xpsm) && xtotal != 0;
}

void Impl::host_write(const u8* data, std::size_t bytes) {
  flush_batch();
  if (!xfer_active || xfer_dir != 0) return;
  const int bits = gsmem::psm_bits(xpsm);
  auto put = [&](u32 raw) {
    if (xdone >= xtotal) return;
    u32 x, y;
    xfer_pos(xdone, xw, xh, xorder, xsax, xsay, x, y);
    gsmem::write_pixel(vram, xpsm, xbp, xbw, x, y, raw);
    ++xdone;
  };
  std::size_t i = 0;
  if (bits == 4) {
    for (; i < bytes && xdone < xtotal; ++i) {
      put(data[i] & 0xF);
      put(data[i] >> 4);
    }
  } else {
    const int bpp = bits / 8;
    while (i < bytes && xdone < xtotal) {
      int take = std::min<std::size_t>(static_cast<std::size_t>(bpp - ncarry), bytes - i);
      std::memcpy(carry + ncarry, data + i, static_cast<std::size_t>(take));
      ncarry += take;
      i += static_cast<std::size_t>(take);
      if (ncarry == bpp) {
        u32 raw = 0;
        for (int k = 0; k < bpp; ++k) raw |= static_cast<u32>(carry[k]) << (8 * k);
        ncarry = 0;
        put(raw);
      }
    }
  }
  if (xdone >= xtotal) xfer_active = false;
}

void Impl::host_read(u8* out, std::size_t bytes) {
  flush_batch();
  const int bits = gsmem::psm_bits(xpsm);
  auto fetch = [&]() -> u32 {
    u32 x, y;
    xfer_pos(xdone, xw, xh, xorder, xsax, xsay, x, y);
    ++xdone;
    return gsmem::read_pixel(vram, xpsm, xbp, xbw, x, y);
  };
  for (std::size_t k = 0; k < bytes; ++k) {
    if (rpos >= rlen) {
      if (xfer_active && xfer_dir == 1 && xdone < xtotal) {
        if (bits == 4) {
          u32 lo = fetch();
          u32 hi = xdone < xtotal ? fetch() : 0;
          rbuf[0] = static_cast<u8>(lo | (hi << 4));
          rlen = 1;
        } else {
          u32 raw = fetch();
          rlen = bits / 8;
          for (int b = 0; b < rlen; ++b) rbuf[b] = static_cast<u8>(raw >> (8 * b));
        }
        rpos = 0;
        if (xdone >= xtotal) xfer_active = false;
      } else {
        out[k] = 0;
        continue;
      }
    }
    out[k] = rbuf[rpos++];
  }
}

void Impl::local_copy() {
  flush_batch();
  const u32 sbp = static_cast<u32>(bitbltbuf & 0x3FFF), sbw = static_cast<u32>((bitbltbuf >> 16) & 0x3F);
  const int spsm = static_cast<int>((bitbltbuf >> 24) & 0x3F);
  const u32 dbp = static_cast<u32>((bitbltbuf >> 32) & 0x3FFF), dbw = static_cast<u32>((bitbltbuf >> 48) & 0x3F);
  const int dpsm = static_cast<int>((bitbltbuf >> 56) & 0x3F);
  if (!gsmem::psm_valid(spsm) || !gsmem::psm_valid(dpsm)) return;
  const u32 ssax = static_cast<u32>(trxpos & 0x7FF), ssay = static_cast<u32>((trxpos >> 16) & 0x7FF);
  const u32 dsax = static_cast<u32>((trxpos >> 32) & 0x7FF), dsay = static_cast<u32>((trxpos >> 48) & 0x7FF);
  const u32 order = static_cast<u32>((trxpos >> 59) & 3);
  const u32 w = static_cast<u32>(trxreg & 0xFFF), h = static_cast<u32>((trxreg >> 32) & 0xFFF);
  const u64 total = static_cast<u64>(w) * h;
  for (u64 i = 0; i < total; ++i) {
    u32 sx, sy, dx, dy;
    xfer_pos(i, w, h, order, ssax, ssay, sx, sy);
    xfer_pos(i, w, h, order, dsax, dsay, dx, dy);
    gsmem::write_pixel(vram, dpsm, dbp, dbw, dx, dy, gsmem::read_pixel(vram, spsm, sbp, sbw, sx, sy));
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Privileged registers

Gs::u64 Gs::priv_read(u32 offset) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> g(s.pmu);
  switch (offset) {
    case 0x1000: return s.csr | 0x2000u | (0x1Bu << 16) | (0x55u << 24);  // FIFO empty, revision, GS id
    case 0x1010: return s.imr;
    case 0x1080: return s.siglblid;
    default: break;
  }
  if (offset < 0x100) return s.priv[offset >> 4];
  return 0;
}

void Gs::priv_write(u32 offset, u64 value) {
  Impl& s = *impl_;
  if (offset == 0x1000 && (value & 0x100) && drain_) drain_();  // a RESET also stops a transfer in progress: the drawing state is the worker's
  std::unique_lock<std::recursive_mutex> dg(mu_, std::defer_lock);
  if (offset == 0x1000 && (value & 0x100)) dg.lock();
  std::lock_guard<std::mutex> g(s.pmu);
  switch (offset) {
    case 0x1000:
      s.csr &= ~static_cast<u32>(value & 0x1F);
      if (value & 0x100) {  // RESET
        s.csr = 0;
        s.irq = false;
        s.vn = 0;
        s.xfer_active = false;
      }
      return;
    case 0x1010:
      s.imr = static_cast<u32>(value & 0x7F00);
      if ((s.csr & ~(s.imr >> 8)) & 3) s.irq = true;
      return;
    case 0x1080: s.siglblid = value; return;
    default: break;
  }
  if (offset < 0x100) s.priv[offset >> 4] = value;
}

Gs::u32 Gs::csr_bits() const {
  std::lock_guard<std::mutex> g(impl_->pmu);
  return impl_->csr;
}

bool Gs::take_interrupt() {
  std::lock_guard<std::mutex> g(impl_->pmu);
  bool r = impl_->irq;
  impl_->irq = false;
  return r;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Video output

namespace {
using u32 = std::uint32_t;
struct Circuit {
  bool on = false;
  int psm = 0;
  u32 fbp = 0, fbw = 0, dbx = 0, dby = 0;
  int x = 0, y = 0, w = 0, h = 0;  // placement on the canvas (after magnification division)
};

inline u32 expand_pixel(const std::uint8_t* vram, int psm, u32 bp, u32 bw, u32 x, u32 y, u32& alpha) {
  u32 raw = gsmem::read_pixel(vram, psm, bp, bw, x, y);
  if (psm == gsmem::kCT32) {
    alpha = raw >> 24;
    return raw & 0xFFFFFFu;
  }
  if (psm == gsmem::kCT24) {
    alpha = 0x80;
    return raw;
  }
  alpha = (raw & 0x8000u) ? 0x80u : 0u;
  return ((raw & 31u) << 3) | (((raw >> 5) & 31u) << 11) | (((raw >> 10) & 31u) << 19);
}
}  // namespace

bool Impl::frame_compose(Frame& out) {
  flush_batch();
  u64 priv[0x10];
  {
    std::lock_guard<std::mutex> pg(pmu);
    std::memcpy(priv, this->priv, sizeof priv);
  }
  const u64 pmode = priv[0];
  // SMODE2 INT and FFMD both set: the display reads each frame-buffer line for two output lines (a field's worth of lines per field).
  const bool double_lines = (priv[0x20 >> 4] & 3) == 3;
  Circuit c[2];
  int left = 1 << 30, top = 1 << 30;
  for (int i = 0; i < 2; ++i) {
    const u64 fb = priv[(i == 0 ? 0x70 : 0x90) >> 4];
    const u64 dp = priv[(i == 0 ? 0x80 : 0xA0) >> 4];
    Circuit& k = c[i];
    k.psm = static_cast<int>((fb >> 15) & 0x1F);
    if (!((pmode >> i) & 1)) continue;
    if (k.psm != gsmem::kCT32 && k.psm != gsmem::kCT24 && k.psm != gsmem::kCT16 && k.psm != gsmem::kCT16S) continue;
    k.fbp = static_cast<u32>(fb & 0x1FF) * 32;
    k.fbw = static_cast<u32>((fb >> 9) & 0x3F);
    k.dbx = static_cast<u32>((fb >> 32) & 0x7FF);
    k.dby = static_cast<u32>((fb >> 43) & 0x7FF);
    const int magh = static_cast<int>((dp >> 23) & 0xF) + 1, magv = static_cast<int>((dp >> 27) & 3) + 1;
    k.w = std::min(2048, (static_cast<int>((dp >> 32) & 0xFFF) + 1) / magh);
    k.h = std::min(2048, (static_cast<int>((dp >> 44) & 0x7FF) + 1) / magv);
    k.x = static_cast<int>(dp & 0xFFF) / magh;
    k.y = static_cast<int>((dp >> 12) & 0x7FF) / magv;
    if (k.w <= 0 || k.h <= 0) continue;
    k.on = true;
    left = std::min(left, k.x);
    top = std::min(top, k.y);
  }
  if (!c[0].on && !c[1].on) return false;
  int W = 0, H = 0;
  for (auto& k : c)
    if (k.on) {
      k.x -= left;
      k.y -= top;
      W = std::max(W, k.x + k.w);
      H = std::max(H, k.y + k.h);
    }
  W = std::min(W, 2048);
  H = std::min(H, 2048);
  const u64 bgc = priv[0xE0 >> 4];
  const u32 bg = static_cast<u32>(bgc & 0xFFFFFFu);
  out.width = W;
  out.height = H;
  out.rgba.assign(static_cast<std::size_t>(W) * static_cast<std::size_t>(H), 0xFF000000u | bg);
  const bool mmod = (pmode >> 5) & 1, amod = (pmode >> 6) & 1, slbg = (pmode >> 7) & 1;
  const u32 alp = static_cast<u32>((pmode >> 8) & 0xFF);
  for (int y = 0; y < H; ++y) {
    u32* row = &out.rgba[static_cast<std::size_t>(y) * static_cast<std::size_t>(W)];
    for (int x = 0; x < W; ++x) {
      u32 col[2] = {0, 0}, al[2] = {0x80, 0x80};
      bool has[2] = {false, false};
      for (int i = 0; i < 2; ++i) {
        const Circuit& k = c[i];
        if (!k.on || x < k.x || y < k.y || x >= k.x + k.w || y >= k.y + k.h) continue;
        col[i] = expand_pixel(vram, k.psm, k.fbp, k.fbw, k.dbx + static_cast<u32>(x - k.x),
                            k.dby + static_cast<u32>((y - k.y) >> (double_lines ? 1 : 0)), al[i]);
        has[i] = true;
      }
      u32 base = (has[0] && !slbg) ? col[0] : bg;
      u32 res = base;
      if (has[1] && c[0].on) {  // with a single read circuit enabled its picture is shown as it is, without blending
        u32 a = mmod ? alp : (amod ? al[1] : al[0]);
        if (a > 0x80) a = 0x80;
        res = 0;
        for (int sh = 0; sh < 24; sh += 8) {
          u32 s = (col[1] >> sh) & 0xFF, d = (base >> sh) & 0xFF;
          res |= ((s * a + d * (128 - a)) >> 7) << sh;
        }
      } else if (has[1]) {
        res = col[1];
      } else if (has[0]) {
        res = col[0];
      }
      row[x] = 0xFF000000u | res;
    }
  }
  return true;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// State save / load (replay.hpp): every field that decides what later ops do, except local memory and the privileged registers.

namespace {
constexpr std::uint32_t kStateMagic = 0x47535331;  // "GSS1"
struct StateOut {
  std::vector<std::uint8_t>& o;
  template <class T> void put(const T& v) {
    const std::uint8_t* p = reinterpret_cast<const std::uint8_t*>(&v);
    o.insert(o.end(), p, p + sizeof v);
  }
};
struct StateIn {
  const std::uint8_t* p;
  std::size_t left;
  bool bad = false;
  template <class T> void get(T& v) {
    if (left < sizeof v) { bad = true; return; }
    std::memcpy(&v, p, sizeof v);
    p += sizeof v;
    left -= sizeof v;
  }
};
// One list for both directions.
template <class IO, class I> void state_fields(IO& io, I& m) {
  for (auto& c : m.ctx) {
    io(c.tex0); io(c.tex1); io(c.clamp); io(c.xyoffset); io(c.scissor); io(c.alpha); io(c.test); io(c.fba); io(c.frame); io(c.zbuf);
    io(c.miptbp1); io(c.miptbp2);
  }
  io(m.prim); io(m.prmodecont); io(m.prmode); io(m.rgba); io(m.q_bits); io(m.s_bits); io(m.t_bits);
  io(m.uv); io(m.fog); io(m.texclut); io(m.scanmsk); io(m.texa); io(m.fogcol); io(m.dimx); io(m.dthe); io(m.colclamp); io(m.pabe);
  io(m.bitbltbuf); io(m.trxpos); io(m.trxreg); io(m.trxdir);
  for (auto& v : m.vq) io(v);
  io(m.vn);
  io(m.clut_raw); io(m.clut_is16); io(m.clut_rgba); io(m.clut_dirty); io(m.cbp0); io(m.cbp1);
  io(m.xfer_active); io(m.xfer_dir); io(m.xpsm); io(m.xbp); io(m.xbw); io(m.xsax); io(m.xsay); io(m.xw); io(m.xh); io(m.xorder);
  io(m.xtotal); io(m.xdone); io(m.carry); io(m.ncarry); io(m.rbuf); io(m.rpos); io(m.rlen);
}
}  // namespace

void Gs::save_state(std::vector<u8>& out) {
  std::lock_guard<std::recursive_mutex> g(mu_);
  impl_->flush_batch();
  out.clear();
  StateOut so{out};
  so.put(kStateMagic);
  auto io = [&](const auto& v) { so.put(v); };
  state_fields(io, *impl_);
}

bool Gs::load_state(const u8* data, std::size_t bytes) {
  std::lock_guard<std::recursive_mutex> g(mu_);
  impl_->flush_batch();
  StateIn si{data, bytes};
  std::uint32_t magic = 0;
  si.get(magic);
  if (si.bad || magic != kStateMagic) return false;
  auto io = [&](auto& v) { si.get(v); };
  state_fields(io, *impl_);
  ++impl_->state_ver;
  return !si.bad;
}

Gs::u8* Gs::vram() {
  if (drain_) drain_();
  std::lock_guard<std::recursive_mutex> g(mu_);
  impl_->flush_batch();
  return vram_.data();
}

void Gs::read_image(int psm, u32 bp, u32 bw, u32 x, u32 y, u32 w, u32 h, std::vector<u32>& rgba) {
  if (drain_) drain_();
  std::lock_guard<std::recursive_mutex> g(mu_);
  impl_->flush_batch();
  rgba.assign(static_cast<std::size_t>(w) * h, 0);
  for (u32 j = 0; j < h; ++j)
    for (u32 i = 0; i < w; ++i) {
      u32 alpha;
      rgba[static_cast<std::size_t>(j) * w + i] = 0xFF000000u | expand_pixel(vram_.data(), psm, bp, bw, x + i, y + j, alpha);
    }
}

bool Gs::read_frame(Frame& out) {
  std::lock_guard<std::recursive_mutex> g(mu_);
  return impl_->frame_compose(out);
}

}  // namespace ps2rt
