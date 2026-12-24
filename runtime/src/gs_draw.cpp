// SPDX-License-Identifier: GPL-3.0-or-later
// GS drawing: vertex queue, primitive set-up, rasterization and the per-pixel pipeline (texture, fog, tests, blend, dither, write).
//
// Conventions (document of what this software GS does, in the terms of the GS manual):
//  * Vertex coordinates are 12.4 fixed point. XYOFFSET is subtracted, the result is in 1/16 pixel units, and a vertex at an integer
//    coordinate lies on the centre of a pixel: pixel (ix, iy) is sampled at 12.4 coordinate 16*ix (after the offset). The code below
//    works with the unit square [ix, ix+1) x [iy, iy+1) sampled at its centre 16*ix + 8, so half a pixel is added to every vertex.
//  * Triangles: a pixel is drawn when its centre is inside; a centre exactly on an edge is drawn only for top and left edges (top:
//    horizontal edge with the interior below it, left: edge with the interior to its right), so shared edges are drawn exactly once.
//    Degenerate (zero area) triangles are not drawn. Attributes are interpolated at the pixel centre (exact plane equations in double
//    precision), colours and fog are truncated to 8 bits, Z is truncated to an integer and clamped to the Z format range.
//  * Sprites cover the pixels whose centre lies in [min, max) in both axes. Colour, fog and Z come from the second vertex, texture
//    coordinates are linear between the two vertices.
//  * Lines are one pixel wide and drawn with a DDA along the major axis: the pixels of the major axis from floor(start) up to but
//    excluding floor(end) (a single pixel when both are equal), the minor coordinate floor()ed at the pixel centre. Points cover
//    pixel (floor(x), floor(y)). AA1 (antialiasing) is ignored: primitives are drawn as if AA1 were 0.
//  * Flat shading (IIP=0) takes colour and fog from the last vertex of the primitive.
//  * Texture: texel i covers [i, i+1) in texture space; nearest takes floor(u). Bilinear takes the four texels around u - 0.5 with the
//    fraction quantized to 1/16 (the weights are 4 bit). TEX1.MMAG/MMIN select nearest or linear (mipmap minification modes use their
//    base filter on mipmap level 0: MIPMAP selection is NOT implemented, level 0 is always sampled). LOD for the mag/min decision is
//    log2(1/|Q|) * 2^L + K (LCM=0, STQ) or K (LCM=1 or FST); LOD > 0 is minification.
//  * Fog: Cv = (C*F + FOGCOL*(256-F)) >> 8. Alpha blend: Cv = ((A-B)*C >> 7) + D. FBMSK on 16-bit frames: the 32-bit mask is
//    interpreted in RGBA8888 and reduced bit-wise to RGBA5551. A frame/Z buffer with ZTE=0 is treated as ZTST=ALWAYS.
//  * PSMCT24/PSMZ24 destinations read back with alpha 0x80; their top byte is never modified.
#include <atomic>
#include <cstdint>
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "gs_impl.hpp"
#include "gs_pool.hpp"

namespace ps2rt {

using Impl = Gs::Impl;
using u8 = std::uint8_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using i32 = std::int32_t;
using i64 = std::int64_t;

namespace {
inline u32 rd32(const u8* p) { u32 v; std::memcpy(&v, p, 4); return v; }
inline u32 rd16(const u8* p) { std::uint16_t v; std::memcpy(&v, p, 2); return v; }
inline void wr32(u8* p, u32 v) { std::memcpy(p, &v, 4); }
inline void wr16(u8* p, u32 v) { std::uint16_t w = static_cast<std::uint16_t>(v); std::memcpy(p, &w, 2); }

inline int ifloor(double x) {
  if (!(x == x)) return 0;
  if (x > 1e6) x = 1e6;
  if (x < -1e6) x = -1e6;
  return static_cast<int>(std::floor(x));
}
inline int to8(double c) {
  if (!(c > 0)) return 0;
  if (c >= 255.0) return 255;
  return static_cast<int>(c + 1e-4);
}
inline i64 floor_div(i64 a, i64 b) { i64 q = a / b; return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q; }
inline i64 ceil_div(i64 a, i64 b) { return -floor_div(-a, b); }
inline u32 swap34(u32 i) { return (i & 0xE7u) | ((i & 8u) << 1) | ((i & 0x10u) >> 1); }

inline u32 decode16(u32 v, u32 ta0, u32 ta1, bool aem) {
  u32 a = (aem && (v & 0x7FFF) == 0) ? 0 : ((v & 0x8000) ? ta1 : ta0);
  return ((v & 31u) << 3) | (((v >> 5) & 31u) << 11) | (((v >> 10) & 31u) << 19) | (a << 24);
}
inline u32 decode24(u32 v, u32 ta0, bool aem) {
  u32 a = (aem && (v & 0xFFFFFF) == 0) ? 0 : ta0;
  return (v & 0xFFFFFFu) | (a << 24);
}
}  // namespace

struct Impl::Frag {
  int x = 0, y = 0;
  u32 z = 0;
  double r = 0, g = 0, b = 0, a = 0, f = 0;
  double u = 0, v = 0, q = 1;
};

// ---------------------------------------------------------------------------------------------------------------------------------
// CLUT

void Impl::rebuild_clut() {
  const u32 ta0 = static_cast<u32>(texa & 0xFF), ta1 = static_cast<u32>((texa >> 32) & 0xFF);
  const bool aem = (texa >> 15) & 1;
  for (int i = 0; i < 512; ++i) clut_rgba[i] = clut_is16[i] ? decode16(clut_raw[i], ta0, ta1, aem) : clut_raw[i];
  clut_dirty = false;
  ++clut_gen;
}

void Impl::load_clut(const Context& c) {
  const int psm = static_cast<int>((c.tex0 >> 20) & 0x3F);
  const bool is4 = psm == gsmem::kT4 || psm == gsmem::kT4HL || psm == gsmem::kT4HH;
  if (!(is4 || psm == gsmem::kT8 || psm == gsmem::kT8H)) return;
  const u32 cld = static_cast<u32>(c.tex0 >> 61);
  const u32 cbp = static_cast<u32>((c.tex0 >> 37) & 0x3FFF);
  const int cpsm = static_cast<int>((c.tex0 >> 51) & 0xF);
  const bool csm2 = (c.tex0 >> 55) & 1;
  const u32 csa = static_cast<u32>((c.tex0 >> 56) & 0x1F);
  switch (cld) {
    case 0: return;
    case 1: break;
    case 2: cbp0 = cbp; break;
    case 3: cbp1 = cbp; break;
    case 4: if (cbp == cbp0) return; cbp0 = cbp; break;
    case 5: if (cbp == cbp1) return; cbp1 = cbp; break;
    default: return;
  }
  if (cpsm != gsmem::kCT32 && cpsm != gsmem::kCT16 && cpsm != gsmem::kCT16S) return;
  const u32 n = is4 ? 16 : 256;
  const u32 base = is4 ? csa * 16 : 0;
  const u32 cbw = static_cast<u32>(texclut & 0x3F), cou = static_cast<u32>((texclut >> 6) & 0x3F), cov = static_cast<u32>((texclut >> 12) & 0x3FF);
  for (u32 i = 0; i < n; ++i) {
    u32 raw;
    if (!csm2) {
      u32 r = swap34(i);
      raw = gsmem::read_pixel(vram, cpsm, cbp, 1, r & 15, r >> 4);
    } else {
      raw = gsmem::read_pixel(vram, cpsm, cbp, cbw, cou * 16 + i, cov);
    }
    u32 idx = (base + i) & 0x1FF;
    clut_raw[idx] = raw;
    clut_is16[idx] = cpsm != gsmem::kCT32;
  }
  clut_dirty = true;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Texture fetch

u32 Impl::tex_fetch(const Draw& d, int u, int v) const {
  switch (d.wms) {
    case 0: u &= d.tw - 1; break;
    case 1: u = u < 0 ? 0 : (u > d.tw - 1 ? d.tw - 1 : u); break;
    case 2: u = u < d.minu ? d.minu : (u > d.maxu ? d.maxu : u); break;
    default: u = (u & d.minu) | d.maxu; break;
  }
  switch (d.wmt) {
    case 0: v &= d.th - 1; break;
    case 1: v = v < 0 ? 0 : (v > d.th - 1 ? d.th - 1 : v); break;
    case 2: v = v < d.minv ? d.minv : (v > d.maxv ? d.maxv : v); break;
    default: v = (v & d.minv) | d.maxv; break;
  }
  const u32 idx = gsmem::index_of(*d.tfmt, d.tbp, d.tbw, static_cast<u32>(u), static_cast<u32>(v));
  switch (d.tpsm) {
    case gsmem::kCT32: case gsmem::kZ32: return rd32(vram + idx * 4);
    case gsmem::kCT24: case gsmem::kZ24: return decode24(rd32(vram + idx * 4), d.ta0, d.aem);
    case gsmem::kCT16: case gsmem::kCT16S: case gsmem::kZ16: case gsmem::kZ16S: return decode16(rd16(vram + idx * 2), d.ta0, d.ta1, d.aem);
    case gsmem::kT8: return clut_rgba[vram[idx]];
    case gsmem::kT4: return clut_rgba[(d.csa * 16 + ((vram[idx >> 1] >> ((idx & 1) * 4)) & 0xF)) & 0x1FF];
    case gsmem::kT8H: return clut_rgba[rd32(vram + idx * 4) >> 24];
    case gsmem::kT4HL: return clut_rgba[(d.csa * 16 + ((rd32(vram + idx * 4) >> 24) & 0xF)) & 0x1FF];
    case gsmem::kT4HH: return clut_rgba[(d.csa * 16 + (rd32(vram + idx * 4) >> 28)) & 0x1FF];
    default: return 0;
  }
}

u32 Impl::tex_sample(const Draw& d, double u, double v, bool linear) const {
  if (!linear) return tex_fetch(d, ifloor(u), ifloor(v));
  const int fu = ifloor(u * 16.0) - 8, fv = ifloor(v * 16.0) - 8;
  const int u0 = fu >> 4, v0 = fv >> 4;
  const int wu = fu & 15, wv = fv & 15;
  const u32 c00 = tex_fetch(d, u0, v0), c10 = tex_fetch(d, u0 + 1, v0);
  const u32 c01 = tex_fetch(d, u0, v0 + 1), c11 = tex_fetch(d, u0 + 1, v0 + 1);
  u32 out = 0;
  for (int sh = 0; sh < 32; sh += 8) {
    int a = static_cast<int>((c00 >> sh) & 0xFF), b = static_cast<int>((c10 >> sh) & 0xFF);
    int c = static_cast<int>((c01 >> sh) & 0xFF), e = static_cast<int>((c11 >> sh) & 0xFF);
    int top = a * (16 - wu) + b * wu, bot = c * (16 - wu) + e * wu;
    out |= static_cast<u32>((top * (16 - wv) + bot * wv) >> 8) << sh;
  }
  return out;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Pixel pipeline

void Impl::pixel(const Draw& d, const Frag& f, u64& count) {
  ++count;
  const u32 x = static_cast<u32>(f.x), y = static_cast<u32>(f.y);
  const u32 fidx = gsmem::index_of(*d.ffmt, d.fbp, d.fbw, x, y);
  u8* fp = vram + static_cast<std::size_t>(fidx) * static_cast<std::size_t>(d.fbits / 8);
  const bool f16 = d.fbits == 16;
  const u32 old = f16 ? rd16(fp) : rd32(fp);

  // dest alpha (DATE, blending)
  u32 ad;
  if (f16) ad = (old & 0x8000) ? 0x80 : 0;
  else if (d.fpsm == gsmem::kCT24) ad = 0x80;
  else ad = old >> 24;
  if (d.date && static_cast<bool>(ad >> 7) != d.datm) return;

  // Z test
  u8* zp = nullptr;
  u32 zraw = 0;
  bool zread = d.ztst >= 2;
  const bool zwrite_possible = !d.zmsk;
  if (zread || zwrite_possible) {
    const u32 zidx = gsmem::index_of(*d.zfmt, d.zbp, d.fbw, x, y);
    zp = vram + static_cast<std::size_t>(zidx) * static_cast<std::size_t>(d.zbits / 8);
    zraw = d.zbits == 16 ? rd16(zp) : rd32(zp);
  }
  if (d.ztst != 1) {
    u32 zold = d.zpsm == gsmem::kZ24 ? (zraw & 0xFFFFFFu) : zraw;
    bool pass = d.ztst == 2 ? f.z >= zold : (d.ztst == 3 ? f.z > zold : false);
    if (!pass) return;
  }

  int r = to8(f.r), g = to8(f.g), b = to8(f.b), a = to8(f.a);
  if (d.tme) {
    bool lin = d.mag_lin;
    if (d.filt_differs) {
      double lod = d.lod_k;
      if (!d.lcm && !d.fst) {
        double q = std::fabs(f.q);
        if (q > 0) lod = -std::log2(q) * static_cast<double>(1 << d.lod_l) + d.lod_k;
      }
      lin = lod > 0 ? d.min_lin : d.mag_lin;
    }
    const u32 t = tex_sample(d, f.u, f.v, lin);
    const int tr = static_cast<int>(t & 0xFF), tg = static_cast<int>((t >> 8) & 0xFF), tb = static_cast<int>((t >> 16) & 0xFF), ta = static_cast<int>(t >> 24);
    switch (d.tfx) {
      case 0:
        r = std::min(255, (tr * r) >> 7); g = std::min(255, (tg * g) >> 7); b = std::min(255, (tb * b) >> 7);
        if (d.tcc) a = std::min(255, (ta * a) >> 7);
        break;
      case 1:
        r = tr; g = tg; b = tb;
        if (d.tcc) a = ta;
        break;
      case 2: case 3:
        r = std::min(255, ((tr * r) >> 7) + a); g = std::min(255, ((tg * g) >> 7) + a); b = std::min(255, ((tb * b) >> 7) + a);
        if (d.tcc) a = d.tfx == 2 ? std::min(255, ta + a) : ta;
        break;
    }
  }
  if (d.fge) {
    const int F = to8(f.f);
    r = (r * F + d.fogr * (256 - F)) >> 8;
    g = (g * F + d.fogg * (256 - F)) >> 8;
    b = (b * F + d.fogb * (256 - F)) >> 8;
  }

  // alpha test
  bool wfb = true, wz = true, rgb_only = false;
  if (d.ate) {
    const u32 A = static_cast<u32>(a);
    bool pass;
    switch (d.atst) {
      case 0: pass = false; break;
      case 1: pass = true; break;
      case 2: pass = A < d.aref; break;
      case 3: pass = A <= d.aref; break;
      case 4: pass = A == d.aref; break;
      case 5: pass = A >= d.aref; break;
      case 6: pass = A > d.aref; break;
      default: pass = A != d.aref; break;
    }
    if (!pass) {
      switch (d.afail) {
        case 0: return;
        case 1: wz = false; break;
        case 2: wfb = false; break;
        default: wz = false; rgb_only = true; break;
      }
    }
  }

  if (wfb) {
    // destination colour for blending
    if (d.abe && !(d.pabe && !(a & 0x80))) {
      int cd[3];
      if (f16) {
        cd[0] = static_cast<int>(old & 31) << 3; cd[1] = static_cast<int>((old >> 5) & 31) << 3; cd[2] = static_cast<int>((old >> 10) & 31) << 3;
      } else {
        cd[0] = static_cast<int>(old & 0xFF); cd[1] = static_cast<int>((old >> 8) & 0xFF); cd[2] = static_cast<int>((old >> 16) & 0xFF);
      }
      const int cs[3] = {r, g, b};
      int res[3];
      const int C = d.bc == 0 ? a : (d.bc == 1 ? static_cast<int>(ad) : d.fix);
      for (int k = 0; k < 3; ++k) {
        int A = d.ba == 0 ? cs[k] : (d.ba == 1 ? cd[k] : 0);
        int B = d.bb == 0 ? cs[k] : (d.bb == 1 ? cd[k] : 0);
        int D = d.bd == 0 ? cs[k] : (d.bd == 1 ? cd[k] : 0);
        int v = (((A - B) * C) >> 7) + D;
        res[k] = d.colclamp ? (v < 0 ? 0 : (v > 255 ? 255 : v)) : (v & 0xFF);
      }
      r = res[0]; g = res[1]; b = res[2];
    }
    u32 val, wmask;
    if (f16) {
      if (d.dthe) {
        const int dm = d.dither[((y & 3) << 2) | (x & 3)];
        r = std::max(0, std::min(255, r + dm)); g = std::max(0, std::min(255, g + dm)); b = std::max(0, std::min(255, b + dm));
      }
      val = static_cast<u32>(r >> 3) | (static_cast<u32>(g >> 3) << 5) | (static_cast<u32>(b >> 3) << 10) | ((static_cast<u32>(a >> 7) | d.fba) << 15);
      wmask = ((d.fbmsk >> 3) & 0x1F) | ((d.fbmsk >> 6) & 0x3E0) | ((d.fbmsk >> 9) & 0x7C00) | ((d.fbmsk >> 16) & 0x8000);
      if (rgb_only) wmask |= 0x8000;
      wr16(fp, (old & wmask) | (val & ~wmask));
    } else {
      val = static_cast<u32>(r) | (static_cast<u32>(g) << 8) | (static_cast<u32>(b) << 16) | ((static_cast<u32>(a) | (d.fba << 7)) << 24);
      wmask = d.fbmsk;
      if (d.fpsm == gsmem::kCT24 || rgb_only) wmask |= 0xFF000000u;
      wr32(fp, (old & wmask) | (val & ~wmask));
    }
  }
  if (wz && !d.zmsk) {
    if (d.zbits == 16) wr16(zp, f.z);
    else if (d.zpsm == gsmem::kZ24) wr32(zp, (zraw & 0xFF000000u) | (f.z & 0xFFFFFFu));
    else wr32(zp, f.z);
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Primitive set-up

namespace {
constexpr int kNA = 9;  // z, r, g, b, a, fog, u|s, v|t, q

void vertex_attrs(const Impl::Draw& d, const Impl::Vtx& v, const Impl::Vtx& prov, double* a) {
  const Impl::Vtx& c = d.iip ? v : prov;
  a[0] = static_cast<double>(v.z);
  a[1] = static_cast<double>(c.rgba & 0xFF);
  a[2] = static_cast<double>((c.rgba >> 8) & 0xFF);
  a[3] = static_cast<double>((c.rgba >> 16) & 0xFF);
  a[4] = static_cast<double>(c.rgba >> 24);
  a[5] = static_cast<double>(c.fog);
  if (d.fst) {
    a[6] = v.u / 16.0;
    a[7] = v.v / 16.0;
    a[8] = 1.0;
  } else {
    a[6] = v.s;
    a[7] = v.t;
    a[8] = v.q;
  }
}

void to_frag(const Impl::Draw& d, const double* a, Impl::Frag& f) {
  double z = a[0];
  f.z = z <= 0 ? 0u : (z >= static_cast<double>(d.zmax) ? d.zmax : static_cast<u32>(z));
  f.r = a[1]; f.g = a[2]; f.b = a[3]; f.a = a[4]; f.f = a[5];
  if (d.tme) {
    if (d.fst) {
      f.u = a[6]; f.v = a[7]; f.q = 1;
    } else {
      f.q = a[8];
      if (a[8] != 0) { f.u = a[6] / a[8] * d.tw; f.v = a[7] / a[8] * d.th; }
      else { f.u = 0; f.v = 0; }
    }
  }
}
}  // namespace

void Impl::draw_point(const Draw& d, const Vtx& v) {
  const int x = static_cast<int>(floor_div(static_cast<i64>(v.x) - d.ofx, 16)), y = static_cast<int>(floor_div(static_cast<i64>(v.y) - d.ofy, 16));
  if (x < d.sx0 || x > d.sx1 || y < d.sy0 || y > d.sy1) return;
  double a[kNA];
  vertex_attrs(d, v, v, a);
  Frag f;
  f.x = x; f.y = y;
  to_frag(d, a, f);
  u64 count = 0;
  pixel(d, f, count);
  stat_pixels += count;
}

void Impl::draw_line(const Draw& d, const Vtx& va, const Vtx& vb) {
  const double X0 = (static_cast<i64>(va.x) - d.ofx) / 16.0, Y0 = (static_cast<i64>(va.y) - d.ofy) / 16.0;
  const double X1 = (static_cast<i64>(vb.x) - d.ofx) / 16.0, Y1 = (static_cast<i64>(vb.y) - d.ofy) / 16.0;
  double A0[kNA], A1[kNA], A[kNA];
  vertex_attrs(d, va, vb, A0);
  vertex_attrs(d, vb, vb, A1);
  const double dx = X1 - X0, dy = Y1 - Y0;
  const bool xmajor = std::fabs(dx) >= std::fabs(dy);
  const double p0 = xmajor ? X0 : Y0, p1 = xmajor ? X1 : Y1;
  const int i0 = ifloor(p0), i1 = ifloor(p1);
  const int step = p1 >= p0 ? 1 : -1;
  int n = std::abs(i1 - i0);
  if (n == 0) n = 1;
  if (n > 4096) n = 4096;
  u64 count = 0;
  for (int k = 0; k < n; ++k) {
    const int i = i0 + step * k;
    double t = p1 == p0 ? 0.0 : ((i + 0.5) - p0) / (p1 - p0);
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    const int m = ifloor(xmajor ? Y0 + t * dy : X0 + t * dx);
    const int x = xmajor ? i : m, y = xmajor ? m : i;
    if (x < d.sx0 || x > d.sx1 || y < d.sy0 || y > d.sy1) continue;
    for (int j = 0; j < kNA; ++j) A[j] = A0[j] + (A1[j] - A0[j]) * t;
    Frag f;
    f.x = x; f.y = y;
    to_frag(d, A, f);
    pixel(d, f, count);
  }
  stat_pixels += count;
}

void Impl::draw_sprite(const Draw& d, const Vtx& va, const Vtx& vb, int mode) {
  const i64 xa = static_cast<i64>(va.x) - d.ofx, ya = static_cast<i64>(va.y) - d.ofy;
  const i64 xb = static_cast<i64>(vb.x) - d.ofx, yb = static_cast<i64>(vb.y) - d.ofy;
  const i64 minx = std::min(xa, xb), maxx = std::max(xa, xb), miny = std::min(ya, yb), maxy = std::max(ya, yb);
  // pixels whose centre 16*i+8 lies in [min, max)
  const i64 ix0 = std::max<i64>(d.sx0, ceil_div(minx - 8, 16)), ix1 = std::min<i64>(d.sx1, ceil_div(maxx - 8, 16) - 1);
  const i64 iy0 = std::max<i64>(d.sy0, ceil_div(miny - 8, 16)), iy1 = std::min<i64>(d.sy1, ceil_div(maxy - 8, 16) - 1);
  if (ix0 > ix1 || iy0 > iy1) return;
  double a[kNA];
  vertex_attrs(d, vb, vb, a);
  Frag f;
  f.q = vb.q;
  // texture coordinates at both vertices (texels)
  double u0 = 0, v0 = 0, u1 = 0, v1 = 0;
  if (d.tme) {
    if (d.fst) {
      u0 = va.u / 16.0; v0 = va.v / 16.0; u1 = vb.u / 16.0; v1 = vb.v / 16.0;
    } else {
      if (va.q != 0) { u0 = va.s / va.q * d.tw; v0 = va.t / va.q * d.th; }
      if (vb.q != 0) { u1 = vb.s / vb.q * d.tw; v1 = vb.t / vb.q * d.th; }
    }
  }
  const double X0 = xa / 16.0, Y0 = ya / 16.0;
  const double rw = xb != xa ? 16.0 / static_cast<double>(xb - xa) : 0.0, rh = yb != ya ? 16.0 / static_cast<double>(yb - ya) : 0.0;
  Frag base;
  to_frag(d, a, base);
  base.q = vb.q;
  // The common blit: a textured sprite into a 32-bit frame, with or without alpha blending, without alpha test, fog or a destination
  // alpha test. Same arithmetic as pixel() for these states, without its generality.
  const bool fast = d.tme && d.fst && !d.filt_differs && !d.ate && !d.date && !d.fge && d.ztst >= 1 && d.zmsk && d.fbits == 32 &&
                    (d.tfx == 0 || d.tfx == 1) && (d.tpsm == gsmem::kCT32 || d.tpsm == gsmem::kCT24);
  if (fast && mode == 1 && defer_sprite(d, va, vb, ix0, iy0, ix1, iy1)) return;
  if (mode == 1) flush_batch();  // (sprites already in the batch and triangles in the other)
  if (fast) {
    const int cr = to8(base.r), cg = to8(base.g), cb = to8(base.b), ca = to8(base.a);
    const u32 wmask = d.fbmsk | (d.fpsm == gsmem::kCT24 ? 0xFF000000u : 0u);
    // A bilinear 1:1 blit (the texel grid moves one texel per pixel): the filter weights are the same for every pixel, and each row of
    // texels is read once for the two pixel rows that use it.
    const bool unit = d.mag_lin && std::fabs((u1 - u0) * rw - 1.0) < 1e-9 && std::fabs((v1 - v0) * rh - 1.0) < 1e-9;
    const int cols = static_cast<int>(ix1 - ix0) + 2;
    int fu0 = 0, wu = 0, iu0 = 0;
    if (unit) {
      fu0 = ifloor((u0 + (static_cast<double>(ix0) + 0.5 - X0)) * 16.0) - 8;
      wu = fu0 & 15;
      iu0 = fu0 >> 4;
    }
    // A scaled blit (the movie picture, effects at another resolution): the texel column and filter weight of every pixel column are
    // the same on every row, so they are computed once, and each row of texels is read once for all the pixel rows that use it.
    const bool lin = d.mag_lin;
    std::vector<int> col_u, col_w;
    int scaled_u0 = 0, scaled_cols = 0;
    bool scaled = false;
    if (!unit) {
      const std::size_t n = static_cast<std::size_t>(ix1 - ix0 + 1);
      col_u.resize(n);
      if (lin) col_w.resize(n);
      int lo = INT32_MAX, hi = INT32_MIN;
      for (std::size_t i = 0; i < n; ++i) {
        const double tu = ((static_cast<double>(ix0 + static_cast<i64>(i)) + 0.5) - X0) * rw;
        const double u = u0 + (u1 - u0) * tu;
        int ui;
        if (lin) {
          const int fu = ifloor(u * 16.0) - 8;
          ui = fu >> 4;
          col_w[i] = fu & 15;
        } else {
          ui = ifloor(u);
        }
        col_u[i] = ui;
        lo = std::min(lo, ui);
        hi = std::max(hi, lin ? ui + 1 : ui);
      }
      scaled_u0 = lo;
      scaled_cols = hi - lo + 1;
      scaled = scaled_cols > 0 && scaled_cols <= 4096;
    }
    // Rows are independent, so a big sprite is split between threads, unless the texture and the frame share memory (a copy of the
    // picture onto itself must see the rows in drawing order).
    const std::int64_t tex_lo = static_cast<std::int64_t>(d.tbp) * 256, tex_hi = tex_lo + static_cast<std::int64_t>(d.tbw) * 64 * d.th * 4;
    const std::int64_t fb_lo = static_cast<std::int64_t>(d.fbp) * 256, fb_hi = fb_lo + static_cast<std::int64_t>(d.fbw) * 64 * (iy1 + 1) * 4;
    const bool disjoint = tex_hi <= fb_lo || fb_hi <= tex_lo;
    const auto rows_fn = [&](i64 ya, i64 yb) {
      thread_local std::vector<u32> rows[2];
      int have_row = INT32_MIN, cur = 0;
      // The texels iu0 .. iu0+cols-1 of row v. Plain 32-bit textures that lie inside their size skip the wrapping and format switches.
      const bool cached = unit || scaled;
      const int row_u0 = unit ? iu0 : scaled_u0, row_cols = unit ? cols : scaled_cols;
      const bool inside = d.tpsm == gsmem::kCT32 && row_u0 >= 0 && row_u0 + row_cols <= d.tw;
      const auto fetch_row = [&](std::vector<u32>& out, int v) {
        if (inside && v >= 0 && v < d.th) {
          for (int i = 0; i < row_cols; ++i) out[static_cast<std::size_t>(i)] = rd32(vram + static_cast<std::size_t>(gsmem::index_of(*d.tfmt, d.tbp, d.tbw, static_cast<u32>(row_u0 + i), static_cast<u32>(v))) * 4);
        } else {
          for (int i = 0; i < row_cols; ++i) out[static_cast<std::size_t>(i)] = tex_fetch(d, row_u0 + i, v);
        }
      };
      if (cached) {
        rows[0].resize(static_cast<std::size_t>(row_cols));
        rows[1].resize(static_cast<std::size_t>(row_cols));
      }
      for (i64 y = ya; y < yb; ++y) {
        const double tv = ((static_cast<double>(y) + 0.5) - Y0) * rh;
        int wv = 0;
        if (cached) {
          int iv;
          if (unit) {
            const int fv = ifloor((v0 + (static_cast<double>(y) + 0.5 - Y0)) * 16.0) - 8;
            wv = fv & 15;
            iv = fv >> 4;
          } else if (d.mag_lin) {
            const int fv = ifloor((v0 + (v1 - v0) * tv) * 16.0) - 8;
            wv = fv & 15;
            iv = fv >> 4;
          } else {
            iv = ifloor(v0 + (v1 - v0) * tv);
          }
          const bool two = unit || d.mag_lin;  // the filter reads the row below as well
          if (two && have_row == iv - 1) {
            cur ^= 1;  // the lower row of the previous pixel row is the upper row of this one
          } else if (have_row != iv) {
            fetch_row(rows[cur], iv);
          }
          if (have_row != iv) {
            if (two) fetch_row(rows[cur ^ 1], iv + 1);
            have_row = iv;
          }
        }
        for (i64 x = ix0; x <= ix1; ++x) {
          if (d.ztst != 1) {  // depth test against the frame's constant sprite depth; Z writes are masked on this path
            const u8* zp = vram + static_cast<std::size_t>(gsmem::index_of(*d.zfmt, d.zbp, d.fbw, static_cast<u32>(x), static_cast<u32>(y))) * static_cast<std::size_t>(d.zbits / 8);
            const u32 zraw = d.zbits == 16 ? rd16(zp) : rd32(zp);
            const u32 zold = d.zpsm == gsmem::kZ24 ? (zraw & 0xFFFFFFu) : zraw;
            if (!(d.ztst == 2 ? base.z >= zold : base.z > zold)) continue;
          }
          u32 t;
          if (unit || (scaled && lin)) {
            const std::size_t i = static_cast<std::size_t>(x - ix0);
            const std::size_t k = unit ? i : static_cast<std::size_t>(col_u[i] - scaled_u0);
            const int pwu = unit ? wu : col_w[i];
            const u32 c00 = rows[cur][k], c10 = rows[cur][k + 1], c01 = rows[cur ^ 1][k], c11 = rows[cur ^ 1][k + 1];
            t = 0;
            for (int sh = 0; sh < 32; sh += 8) {
              const int top = static_cast<int>((c00 >> sh) & 0xFF) * (16 - pwu) + static_cast<int>((c10 >> sh) & 0xFF) * pwu;
              const int bot = static_cast<int>((c01 >> sh) & 0xFF) * (16 - pwu) + static_cast<int>((c11 >> sh) & 0xFF) * pwu;
              t |= static_cast<u32>((top * (16 - wv) + bot * wv) >> 8) << sh;
            }
          } else if (scaled) {
            t = rows[cur][static_cast<std::size_t>(col_u[static_cast<std::size_t>(x - ix0)] - scaled_u0)];
          } else {
            const double tu = ((static_cast<double>(x) + 0.5) - X0) * rw;
            t = tex_sample(d, u0 + (u1 - u0) * tu, v0 + (v1 - v0) * tv, d.mag_lin);
          }
          int r = static_cast<int>(t & 0xFF), g = static_cast<int>((t >> 8) & 0xFF), b = static_cast<int>((t >> 16) & 0xFF), a2 = static_cast<int>(t >> 24);
          if (d.tfx == 0) {
            r = std::min(255, (r * cr) >> 7); g = std::min(255, (g * cg) >> 7); b = std::min(255, (b * cb) >> 7);
            if (d.tcc) a2 = std::min(255, (a2 * ca) >> 7); else a2 = ca;
          } else if (!d.tcc) {
            a2 = ca;
          }
          u8* fp = vram + static_cast<std::size_t>(gsmem::index_of(*d.ffmt, d.fbp, d.fbw, static_cast<u32>(x), static_cast<u32>(y))) * 4;
          const u32 old = rd32(fp);
          if (d.abe && !(d.pabe && !(a2 & 0x80))) {
            const int cd[3] = {static_cast<int>(old & 0xFF), static_cast<int>((old >> 8) & 0xFF), static_cast<int>((old >> 16) & 0xFF)};
            const int cs[3] = {r, g, b};
            const int ad = d.fpsm == gsmem::kCT24 ? 0x80 : static_cast<int>(old >> 24);
            const int C = d.bc == 0 ? a2 : (d.bc == 1 ? ad : d.fix);
            static const int zero[3] = {0, 0, 0};
            const int* const pa = d.ba == 0 ? cs : (d.ba == 1 ? cd : zero);
            const int* const pb = d.bb == 0 ? cs : (d.bb == 1 ? cd : zero);
            const int* const pd = d.bd == 0 ? cs : (d.bd == 1 ? cd : zero);
            int res[3];
            for (int k = 0; k < 3; ++k) {
              const int v = (((pa[k] - pb[k]) * C) >> 7) + pd[k];
              res[k] = d.colclamp ? (v < 0 ? 0 : (v > 255 ? 255 : v)) : (v & 0xFF);
            }
            r = res[0]; g = res[1]; b = res[2];
          }
          const u32 val = static_cast<u32>(r) | (static_cast<u32>(g) << 8) | (static_cast<u32>(b) << 16) | ((static_cast<u32>(a2) | (d.fba << 7)) << 24);
          wr32(fp, (old & wmask) | (val & ~wmask));
        }
      }
    };
    if (mode == 0 && disjoint && (ix1 - ix0 + 1) * (iy1 - iy0 + 1) >= 16384) RowPool::instance().run(iy0, iy1 + 1, rows_fn);
    else rows_fn(iy0, iy1 + 1);
    stat_pixels += static_cast<u64>(ix1 - ix0 + 1) * static_cast<u64>(iy1 - iy0 + 1);
    return;
  }
  u64 count = 0;
  for (i64 y = iy0; y <= iy1; ++y) {
    const double tv = ((static_cast<double>(y) + 0.5) - Y0) * rh;
    for (i64 x = ix0; x <= ix1; ++x) {
      f = base;
      f.x = static_cast<int>(x);
      f.y = static_cast<int>(y);
      if (d.tme) {
        const double tu = ((static_cast<double>(x) + 0.5) - X0) * rw;
        f.u = u0 + (u1 - u0) * tu;
        f.v = v0 + (v1 - v0) * tv;
      }
      pixel(d, f, count);
    }
  }
  stat_pixels += count;
}

struct Impl::Batch {
  struct Job {
    Draw d;
    Vtx a, b;
  };
  // Sprites whose pixels overlap form a group and run in the order they were drawn, one after another; groups touch different
  // pixels and run in parallel. A blit and the blend over it (the usual way to apply an effect tile by tile) are one group.
  struct Group {
    i64 x0, y0, x1, y1;
    std::vector<Job> jobs;
  };
  std::vector<Group> groups;
  std::size_t count = 0;
};

bool Impl::defer_sprite(const Draw& d, const Vtx& va, const Vtx& vb, i64 x0, i64 y0, i64 x1, i64 y1) {
  // Reading the texture while another sprite of the batch writes the frame would make the result depend on the order of the
  // threads: sprites whose texture and frame share memory are drawn in order, one by one.
  const i64 tex_lo = static_cast<i64>(d.tbp) * 256, tex_hi = tex_lo + static_cast<i64>(d.tbw) * 64 * d.th * 4;
  const i64 fb_lo = static_cast<i64>(d.fbp) * 256, fb_hi = fb_lo + static_cast<i64>(d.fbw) * 64 * (y1 + 1) * 4;
  if (!(tex_hi <= fb_lo || fb_hi <= tex_lo)) return false;
  if (!batch) batch = new Batch;
  if (batch->count >= 2048) flush_batch();
  Batch::Group* home = nullptr;
  for (auto& g : batch->groups) {
    if (x0 <= g.x1 && g.x0 <= x1 && y0 <= g.y1 && g.y0 <= y1) {
      if (home) {  // it would join two groups: their order is no longer free
        flush_batch();
        home = nullptr;
        break;
      }
      home = &g;
    }
  }
  if (!home) {
    batch->groups.push_back({x0, y0, x1, y1, {}});
    home = &batch->groups.back();
  } else {
    home->x0 = std::min(home->x0, x0); home->y0 = std::min(home->y0, y0);
    home->x1 = std::max(home->x1, x1); home->y1 = std::max(home->y1, y1);
  }
  home->jobs.push_back({d, va, vb});
  ++batch->count;
  batch_has = true;
  return true;
}

void Impl::flush_batch() {
  flush_tris();
  flush_sprites();
}

void Impl::flush_sprites() {
  if (!batch_has) return;
  batch_has = false;
  std::vector<Batch::Group> groups;
  groups.swap(batch->groups);
  batch->count = 0;
  const auto run = [&](i64 lo, i64 hi) {
    for (i64 i = lo; i < hi; ++i) {
      for (const auto& j : groups[static_cast<std::size_t>(i)].jobs) draw_sprite(j.d, j.a, j.b, 2);
    }
  };
  if (groups.size() >= 8) RowPool::instance().run(0, static_cast<i64>(groups.size()), run);
  else run(0, static_cast<i64>(groups.size()));
}

// A triangle after set-up: the integer edge functions of its first pixel and the attribute planes, enough to draw any rows of it.
struct Impl::TriJob {
  u32 draw = 0;  // index into TriBatch::draws once queued
  int ix0 = 0, ix1 = 0, iy0 = 0, iy1 = 0;
  i64 erow[3] = {}, estepx[3] = {}, estepy[3] = {};
  double rowv[kNA] = {}, dadx[kNA] = {}, dady[kNA] = {};
  int na = 0;
};

void Impl::draw_triangle(const Draw& d, const Vtx& va, const Vtx& vb, const Vtx& vc) {
  const Vtx* v[3] = {&va, &vb, &vc};
  i64 X[3], Y[3];
  for (int i = 0; i < 3; ++i) { X[i] = static_cast<i64>(v[i]->x) - d.ofx; Y[i] = static_cast<i64>(v[i]->y) - d.ofy; }
  i64 den = (X[1] - X[0]) * (Y[2] - Y[0]) - (X[2] - X[0]) * (Y[1] - Y[0]);
  if (den == 0) return;
  if (den < 0) {
    std::swap(v[1], v[2]);
    std::swap(X[1], X[2]);
    std::swap(Y[1], Y[2]);
    den = -den;
  }
  const i64 minx = std::min({X[0], X[1], X[2]}), maxx = std::max({X[0], X[1], X[2]});
  const i64 miny = std::min({Y[0], Y[1], Y[2]}), maxy = std::max({Y[0], Y[1], Y[2]});
  const i64 ix0 = std::max<i64>(d.sx0, ceil_div(minx - 8, 16)), ix1 = std::min<i64>(d.sx1, floor_div(maxx - 8, 16));
  const i64 iy0 = std::max<i64>(d.sy0, ceil_div(miny - 8, 16)), iy1 = std::min<i64>(d.sy1, floor_div(maxy - 8, 16));
  if (ix0 > ix1 || iy0 > iy1) return;

  TriJob job;
  job.ix0 = static_cast<int>(ix0); job.ix1 = static_cast<int>(ix1); job.iy0 = static_cast<int>(iy0); job.iy1 = static_cast<int>(iy1);
  // edge functions (exact, integer): e_k is zero on the edge opposite to vertex k and positive inside
  const int ea[3] = {1, 2, 0}, eb[3] = {2, 0, 1};
  const i64 px0 = ix0 * 16 + 8, py0 = iy0 * 16 + 8;
  for (int k = 0; k < 3; ++k) {
    const int a = ea[k], b = eb[k];
    const i64 dx = X[b] - X[a], dy = Y[b] - Y[a];
    const bool tl = dy < 0 || (dy == 0 && dx > 0);
    job.erow[k] = dx * (py0 - Y[a]) - dy * (px0 - X[a]) + (tl ? 0 : -1);
    job.estepx[k] = -dy * 16;
    job.estepy[k] = dx * 16;
  }

  // attribute planes
  double av[3][kNA];
  vertex_attrs(d, *v[0], vc, av[0]);
  vertex_attrs(d, *v[1], vc, av[1]);
  vertex_attrs(d, *v[2], vc, av[2]);
  const int na = d.tme ? (d.fst ? 8 : 9) : 6;
  job.na = na;
  const double Dd = static_cast<double>(den) / 256.0;
  const double X0 = X[0] / 16.0, Y0 = Y[0] / 16.0, X1 = X[1] / 16.0, Y1 = Y[1] / 16.0, X2 = X[2] / 16.0, Y2 = Y[2] / 16.0;
  const double cx0 = static_cast<double>(ix0) + 0.5, cy0 = static_cast<double>(iy0) + 0.5;
  for (int k = 0; k < na; ++k) {
    const double d1 = av[1][k] - av[0][k], d2 = av[2][k] - av[0][k];
    job.dadx[k] = (d1 * (Y2 - Y0) - d2 * (Y1 - Y0)) / Dd;
    job.dady[k] = (d2 * (X1 - X0) - d1 * (X2 - X0)) / Dd;
    job.rowv[k] = av[0][k] + job.dadx[k] * (cx0 - X0) + job.dady[k] * (cy0 - Y0);
  }
  for (int k = na; k < kNA; ++k) { job.dadx[k] = job.dady[k] = 0; job.rowv[k] = av[0][k]; }

  if (defer_tri(d, job)) return;
  flush_tris();  // what is queued comes first
  u64 count = 0;
  raster_tri(d, job, job.iy0, job.iy1, count);
  stat_pixels += count;
}

// Draws rows y0..y1 of a triangle. The attributes of a pixel are those of its left neighbour plus one step, from the first pixel of
// the bounding box on, and the first pixel of a row is the first pixel of the row above plus one step: both are sums that are not
// the same when taken in another order, so every row is walked from the left end of the box, and the rows above y0 are stepped over.
void Impl::raster_tri(const Draw& d, const TriJob& t, int y0, int y1, u64& count) {
  const int na = t.na;
  double rowv[kNA], cur[kNA];
  std::memcpy(rowv, t.rowv, sizeof rowv);
  for (int y = t.iy0; y < y0; ++y)
    for (int k = 0; k < na; ++k) rowv[k] += t.dady[k];
  Frag f;
  for (int y = y0; y <= y1; ++y) {
    const i64 rows = y - t.iy0;
    i64 e0 = t.erow[0] + rows * t.estepy[0], e1 = t.erow[1] + rows * t.estepy[1], e2 = t.erow[2] + rows * t.estepy[2];
    std::memcpy(cur, rowv, sizeof cur);
    for (int x = t.ix0; x <= t.ix1; ++x) {
      if ((e0 | e1 | e2) >= 0) {
        f.x = x;
        f.y = y;
        to_frag(d, cur, f);
        pixel(d, f, count);
      }
      e0 += t.estepx[0]; e1 += t.estepx[1]; e2 += t.estepx[2];
      for (int k = 0; k < na; ++k) cur[k] += t.dadx[k];
    }
    for (int k = 0; k < na; ++k) rowv[k] += t.dady[k];
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Triangle batches

struct Impl::TriBatch {
  struct Region {  // memory the pixels of the batch are written to or read from by position: all jobs map a pixel to the same address
    const gsmem::Fmt* fmt;
    u32 bp, bw;
    i64 lo, hi;
  };
  std::vector<Draw> draws;
  u64 last_key = ~0ull;
  std::vector<TriJob> jobs;
  Region regions[4];
  int nregions = 0;
  i64 tex_lo = 0, tex_hi = 0;  // union of the textures read (empty when tex_hi <= tex_lo)
  i64 area = 0;                 // pixels of the bounding boxes, to decide whether threads pay
  int min_y = 1 << 30, max_y = -1;
  static constexpr int kBand = 16;  // rows per band, a multiple of every frame format's block height
  void reset() {
    draws.clear();
    jobs.clear();
    last_key = ~0ull;
    nregions = 0;
    tex_lo = tex_hi = 0;
    area = 0;
    min_y = 1 << 30;
    max_y = -1;
  }
};

Impl::~Impl() {
  delete batch;
  delete tris;
}

namespace {
// The bytes a buffer or texture of this format can occupy when rows up to `maxy` are used, to whole pages.
i64 pages_end(const gsmem::Fmt& f, u32 bp, u32 bw, int maxy) {
  u32 ppr = f.wide ? ((bw + 1) >> 1) : bw;
  if (ppr == 0) ppr = 1;
  const i64 rows = (static_cast<i64>(maxy) >> f.ph_sh) + 1;
  return static_cast<i64>(bp) * 256 + (rows * ppr + 1) * 8192;
}
}  // namespace

bool Impl::defer_tri(const Draw& d, const TriJob& job) {
  if (raster_threads == 0 || RowPool::instance().threads() < 2) return false;
  // A job reads its texture and reads/writes its frame and depth buffers by pixel position. Bands run in parallel, so a texel must
  // never be a pixel of a buffer that the batch writes, and a pixel's address must not be reached by two different positions.
  using Region = TriBatch::Region;
  Region need[2];
  int nneed = 0;
  need[nneed++] = {d.ffmt, d.fbp, d.fbw, static_cast<i64>(d.fbp) * 256, pages_end(*d.ffmt, d.fbp, d.fbw, job.iy1)};
  if (d.ztst >= 2 || !d.zmsk) need[nneed++] = {d.zfmt, d.zbp, d.fbw, static_cast<i64>(d.zbp) * 256, pages_end(*d.zfmt, d.zbp, d.fbw, job.iy1)};
  if (nneed == 2 && need[0].lo < need[1].hi && need[1].lo < need[0].hi) return false;  // a frame that overlaps its own depth buffer
  i64 tlo = 0, thi = 0;
  if (d.tme) {
    const int th = (d.wmt == 3 || d.wms == 3) ? 1024 : d.th;
    tlo = static_cast<i64>(d.tbp) * 256;
    thi = pages_end(*d.tfmt, d.tbp, d.tbw, th - 1);
    for (int i = 0; i < nneed; ++i)
      if (tlo < need[i].hi && need[i].lo < thi) return false;  // a texture that lies in the buffer being drawn
  }
  if (!tris) tris = new TriBatch;
  TriBatch& b = *tris;
  // against what the batch holds: the same buffer, or none of it
  const auto conflicts = [&]() {
    int added = 0;
    for (int i = 0; i < nneed; ++i) {
      bool same = false;
      for (int r = 0; r < b.nregions; ++r) {
        const Region& o = b.regions[r];
        if (o.fmt == need[i].fmt && o.bp == need[i].bp && o.bw == need[i].bw) { same = true; continue; }
        if (need[i].lo < o.hi && o.lo < need[i].hi) return true;
      }
      if (!same) ++added;
      if (b.tex_hi > b.tex_lo && need[i].lo < b.tex_hi && b.tex_lo < need[i].hi) return true;
    }
    if (b.nregions + added > 4) return true;
    if (d.tme && b.nregions) {
      for (int r = 0; r < b.nregions; ++r)
        if (tlo < b.regions[r].hi && b.regions[r].lo < thi) return true;
    }
    return false;
  };
  if (b.nregions && conflicts()) {
    flush_tris();
    return defer_tri(d, job);
  }
  for (int i = 0; i < nneed; ++i) {
    bool same = false;
    for (int r = 0; r < b.nregions; ++r) {
      Region& o = b.regions[r];
      if (o.fmt == need[i].fmt && o.bp == need[i].bp && o.bw == need[i].bw) {
        o.hi = std::max(o.hi, need[i].hi);
        same = true;
      }
    }
    if (!same) b.regions[b.nregions++] = need[i];
  }
  if (d.tme) {
    if (b.tex_hi <= b.tex_lo) { b.tex_lo = tlo; b.tex_hi = thi; }
    else { b.tex_lo = std::min(b.tex_lo, tlo); b.tex_hi = std::max(b.tex_hi, thi); }
  }
  if (b.last_key != draw_key || b.draws.empty()) {
    b.draws.push_back(d);
    b.last_key = draw_key;
  }
  b.jobs.push_back(job);
  b.jobs.back().draw = static_cast<u32>(b.draws.size() - 1);
  b.area += static_cast<i64>(job.ix1 - job.ix0 + 1) * (job.iy1 - job.iy0 + 1);
  b.min_y = std::min(b.min_y, job.iy0);
  b.max_y = std::max(b.max_y, job.iy1);
  tris_has = true;
  return true;
}

void Impl::flush_tris() {
  if (!tris_has) return;
  tris_has = false;
  TriBatch& b = *tris;
  const int band = TriBatch::kBand;
  const int first = b.min_y / band, last = b.max_y / band;
  const int nb = last - first + 1;
  // the jobs of each band, in the order they were kicked
  std::vector<u32> start(static_cast<std::size_t>(nb) + 1, 0), list;
  for (const TriJob& j : b.jobs)
    for (int k = j.iy0 / band; k <= j.iy1 / band; ++k) ++start[static_cast<std::size_t>(k - first) + 1];
  for (int k = 0; k < nb; ++k) start[static_cast<std::size_t>(k) + 1] += start[static_cast<std::size_t>(k)];
  list.resize(start[static_cast<std::size_t>(nb)]);
  {
    std::vector<u32> fill(start.begin(), start.end() - 1);
    for (std::size_t i = 0; i < b.jobs.size(); ++i) {
      const TriJob& j = b.jobs[i];
      for (int k = j.iy0 / band; k <= j.iy1 / band; ++k) list[fill[static_cast<std::size_t>(k - first)]++] = static_cast<u32>(i);
    }
  }
  std::atomic<u64> total{0};
  const auto run = [&](i64 lo, i64 hi) {
    u64 count = 0;
    for (i64 k = lo; k < hi; ++k) {
      const int y0 = static_cast<int>(first + k) * band, y1 = y0 + band - 1;
      for (u32 i = start[static_cast<std::size_t>(k)]; i < start[static_cast<std::size_t>(k) + 1]; ++i) {
        const TriJob& j = b.jobs[list[i]];
        raster_tri(b.draws[j.draw], j, std::max(y0, j.iy0), std::min(y1, j.iy1), count);
      }
    }
    total += count;
  };
  if (b.area >= 16384 && nb > 1 && raster_threads != 0) RowPool::instance().run(0, nb, run, 1);
  else run(0, nb);
  stat_pixels += total.load();
  b.reset();
}

void Impl::kick(u64 v, bool has_f, bool do_kick) {
  Vtx t;
  t.x = static_cast<i32>(v & 0xFFFF);
  t.y = static_cast<i32>((v >> 16) & 0xFFFF);
  if (has_f) {
    t.z = static_cast<u32>((v >> 32) & 0xFFFFFF);
    t.fog = static_cast<u32>(v >> 56);
  } else {
    t.z = static_cast<u32>(v >> 32);
    t.fog = static_cast<u32>(fog >> 56);
  }
  t.rgba = rgba;
  std::memcpy(&t.s, &s_bits, 4);
  std::memcpy(&t.t, &t_bits, 4);
  std::memcpy(&t.q, &q_bits, 4);
  t.u = static_cast<u32>(uv & 0x3FFF);
  t.v = static_cast<u32>((uv >> 16) & 0x3FFF);

  const int type = static_cast<int>(prim & 7);
  if (type == 7) { vn = 0; return; }
  if (vn == 3) { vq[0] = vq[1]; vq[1] = vq[2]; vn = 2; }
  vq[vn++] = t;
  if (!do_kick) return;
  static const int need[7] = {1, 2, 2, 3, 3, 3, 2};
  if (vn < need[type]) return;
  draw_primitive();
  switch (type) {
    case 2: vq[0] = vq[vn - 1]; vn = 1; break;
    case 4: vq[0] = vq[1]; vq[1] = vq[2]; vn = 2; break;
    case 5: vq[1] = vq[2]; vn = 2; break;
    default: vn = 0; break;
  }
}

void Impl::note_features(const Draw& d) {
  char b[512];
  static const char* kType[8] = {"point", "line", "linestrip", "tri", "tristrip", "trifan", "sprite", "?"};
  int n = std::snprintf(b, sizeof b, "%s fb=%02x z=%02x%s ztst=%d", kType[d.type & 7], d.fpsm, d.zpsm, d.zmsk ? "(mask)" : "", d.ztst);
  if (d.abe) n += std::snprintf(b + n, sizeof b - n, " blend=%d%d%d%d fix=%d", d.ba, d.bb, d.bc, d.bd, d.fix);
  if (d.tme) n += std::snprintf(b + n, sizeof b - n, " tex=%02x tfx=%d tcc=%d mag=%d min=%d wrap=%d,%d%s", d.tpsm, d.tfx, d.tcc, d.mag_lin, d.min_lin, d.wms, d.wmt, d.fst ? " fst" : " stq");
  if (d.ate) n += std::snprintf(b + n, sizeof b - n, " atest=%d,%d fail=%d", d.atst, d.aref, d.afail);
  if (d.date) n += std::snprintf(b + n, sizeof b - n, " date=%d", d.datm);
  if (d.fge) n += std::snprintf(b + n, sizeof b - n, " fog");
  if (d.fbmsk) n += std::snprintf(b + n, sizeof b - n, " fbmsk=%08x", d.fbmsk);
  if (d.pabe) n += std::snprintf(b + n, sizeof b - n, " pabe");
  if (!d.colclamp) n += std::snprintf(b + n, sizeof b - n, " noclamp");
  if (d.dthe) n += std::snprintf(b + n, sizeof b - n, " dither");
  if (d.fba) n += std::snprintf(b + n, sizeof b - n, " fba");
  if (!d.iip) n += std::snprintf(b + n, sizeof b - n, " flat");
  ++features[b];
  (void)n;
}

void Impl::draw_primitive() {
  ++stat_prims;
  switch (prim & 7) {
    case 6: flush_tris(); break;
    case 3: case 4: case 5: flush_sprites(); break;
    default: flush_batch(); break;
  }
  Draw d;
  const u64 attr = (prmodecont & 1) ? prim : prmode;
  d.type = static_cast<int>(prim & 7);
  d.iip = (attr >> 3) & 1;
  d.tme = (attr >> 4) & 1;
  d.fge = (attr >> 5) & 1;
  d.abe = (attr >> 6) & 1;
  d.fst = (attr >> 8) & 1;
  const Context& c = ctx[(attr >> 9) & 1];

  d.sx0 = static_cast<int>(c.scissor & 0x7FF);
  d.sx1 = static_cast<int>((c.scissor >> 16) & 0x7FF);
  d.sy0 = static_cast<int>((c.scissor >> 32) & 0x7FF);
  d.sy1 = static_cast<int>((c.scissor >> 48) & 0x7FF);
  // A vertex at an integer coordinate hits the centre of a pixel (a sprite from x to x+63.5 covers 64 pixels, which is how games lay
  // out their tiles). The rasterizer below samples a pixel at the centre of its unit square, so the origin moves by half a pixel.
  d.ofx = static_cast<i32>(c.xyoffset & 0xFFFF) - 8;
  d.ofy = static_cast<i32>((c.xyoffset >> 32) & 0xFFFF) - 8;

  d.fpsm = static_cast<int>((c.frame >> 24) & 0x3F);
  if (d.fpsm != gsmem::kCT32 && d.fpsm != gsmem::kCT24 && d.fpsm != gsmem::kCT16 && d.fpsm != gsmem::kCT16S) return;
  d.fbits = (d.fpsm == gsmem::kCT16 || d.fpsm == gsmem::kCT16S) ? 16 : 32;
  d.ffmt = &gsmem::fmt_of(d.fpsm);
  d.fbp = static_cast<u32>(c.frame & 0x1FF) * 32;
  d.fbw = static_cast<u32>((c.frame >> 16) & 0x3F);
  d.fbmsk = static_cast<u32>(c.frame >> 32);
  d.fba = static_cast<u32>(c.fba & 1);

  d.zpsm = 0x30 | static_cast<int>((c.zbuf >> 24) & 0xF);
  if (d.zpsm != gsmem::kZ32 && d.zpsm != gsmem::kZ24 && d.zpsm != gsmem::kZ16 && d.zpsm != gsmem::kZ16S) return;
  d.zbits = (d.zpsm == gsmem::kZ16 || d.zpsm == gsmem::kZ16S) ? 16 : 32;
  d.zfmt = &gsmem::fmt_of(d.zpsm);
  d.zbp = static_cast<u32>(c.zbuf & 0x1FF) * 32;
  d.zmsk = (c.zbuf >> 32) & 1;
  d.zmax = d.zbits == 16 ? 0xFFFFu : (d.zpsm == gsmem::kZ24 ? 0xFFFFFFu : 0xFFFFFFFFu);

  d.ate = c.test & 1;
  d.atst = static_cast<int>((c.test >> 1) & 7);
  d.aref = static_cast<u32>((c.test >> 4) & 0xFF);
  d.afail = static_cast<int>((c.test >> 12) & 3);
  d.date = (c.test >> 14) & 1;
  d.datm = (c.test >> 15) & 1;
  d.ztst = ((c.test >> 16) & 1) ? static_cast<int>((c.test >> 17) & 3) : 1;

  d.ba = static_cast<int>(c.alpha & 3);
  d.bb = static_cast<int>((c.alpha >> 2) & 3);
  d.bc = static_cast<int>((c.alpha >> 4) & 3);
  d.bd = static_cast<int>((c.alpha >> 6) & 3);
  d.fix = static_cast<int>((c.alpha >> 32) & 0xFF);
  d.pabe = pabe;
  d.colclamp = colclamp;
  d.dthe = dthe && d.fbits == 16;
  d.fogr = static_cast<int>(fogcol & 0xFF);
  d.fogg = static_cast<int>((fogcol >> 8) & 0xFF);
  d.fogb = static_cast<int>((fogcol >> 16) & 0xFF);
  if (d.dthe)
    for (int i = 0; i < 16; ++i) {
      int m = static_cast<int>((dimx >> (i * 4)) & 7);
      d.dither[i] = m >= 4 ? m - 8 : m;
    }

  if (d.tme) {
    d.tpsm = static_cast<int>((c.tex0 >> 20) & 0x3F);
    if (!gsmem::psm_valid(d.tpsm)) return;
    d.tfmt = &gsmem::fmt_of(d.tpsm);
    d.tbp = static_cast<u32>(c.tex0 & 0x3FFF);
    d.tbw = static_cast<u32>((c.tex0 >> 14) & 0x3F);
    d.tw = 1 << std::min<int>(10, static_cast<int>((c.tex0 >> 26) & 0xF));
    d.th = 1 << std::min<int>(10, static_cast<int>((c.tex0 >> 30) & 0xF));
    d.tcc = (c.tex0 >> 34) & 1;
    d.tfx = static_cast<int>((c.tex0 >> 35) & 3);
    d.csa = static_cast<u32>((c.tex0 >> 56) & 0x1F);
    d.wms = static_cast<int>(c.clamp & 3);
    d.wmt = static_cast<int>((c.clamp >> 2) & 3);
    d.minu = static_cast<int>((c.clamp >> 4) & 0x3FF);
    d.maxu = static_cast<int>((c.clamp >> 14) & 0x3FF);
    d.minv = static_cast<int>((c.clamp >> 24) & 0x3FF);
    d.maxv = static_cast<int>((c.clamp >> 34) & 0x3FF);
    d.lcm = c.tex1 & 1;
    d.lod_l = static_cast<int>((c.tex1 >> 19) & 3);
    int k = static_cast<int>((c.tex1 >> 32) & 0xFFF);
    if (k & 0x800) k -= 0x1000;
    d.lod_k = k / 16.0;
    const int mmag = static_cast<int>((c.tex1 >> 5) & 1), mmin = static_cast<int>((c.tex1 >> 6) & 7);
    d.mag_lin = mmag == 1;
    d.min_lin = mmin == 1 || mmin >= 4;
    d.filt_differs = d.mag_lin != d.min_lin;
    d.ta0 = static_cast<u32>(texa & 0xFF);
    d.ta1 = static_cast<u32>((texa >> 32) & 0xFF);
    d.aem = (texa >> 15) & 1;
    if (clut_dirty) {
      flush_batch();  // queued primitives read the CLUT being replaced
      ++state_ver;
      rebuild_clut();
    }
  }
  draw_key = (state_ver << 8) | ((attr >> 3) & 0x7F);
  if (feature_stats) note_features(d);

  if (track_buffers) note_buffer(d);
  d.clut = clut_rgba;
  d.clut_gen = clut_gen;
  d.key = draw_key;
  if (backend) dispatch_backend(d);
  else draw_software(d);
}

// The last row the primitive can change: its vertices inside the scissor (games leave the scissor at its largest, so the scissor alone
// says nothing of what is drawn).
int Impl::last_row(const Draw& d, int n) const {
  int reach = 0;
  for (int i = vn - n; i < vn; ++i) reach = std::max(reach, static_cast<int>(((static_cast<i64>(vq[i].y) - d.ofy) >> 4) + 1));
  return std::min(std::min(std::max(d.sy1, 0), 2047), reach);
}

void Impl::note_buffer(const Draw& d) {
  const int maxy = last_row(d, d.type == 0 ? 1 : (d.type <= 2 || d.type == 6 ? 2 : 3));
  for (auto& b : buffers)
    if (b.psm == d.fpsm && b.bp == d.fbp && b.bw == d.fbw) { b.maxy = std::max(b.maxy, maxy); return; }
  buffers.push_back({d.fpsm, d.fbp, d.fbw, maxy});
}

void Impl::draw_software(const Draw& d) {
  const Vtx* q = vq;
  switch (d.type) {
    case 0: draw_point(d, q[vn - 1]); break;
    case 1: case 2: draw_line(d, q[vn - 2], q[vn - 1]); break;
    case 3: case 4: case 5: draw_triangle(d, q[vn - 3], q[vn - 2], q[vn - 1]); break;
    case 6: draw_sprite(d, q[vn - 2], q[vn - 1], 1); break;
    default: break;
  }
}

namespace {
// The bytes of local memory of a buffer or texture whose rows 0..maxy are used (whole pages, one more than needed at most).
void buffer_range(const gsmem::Fmt& f, u32 bp, u32 bw, int maxy, u64& lo, u64& hi) {
  lo = static_cast<u64>(bp) * 256;
  hi = static_cast<u64>(pages_end(f, bp, bw, maxy));
}
}  // namespace

void Impl::dispatch_backend(const Draw& d) {
  const int n = d.type == 0 ? 1 : (d.type <= 2 || d.type == 6 ? 2 : 3);
  if (backend->draw(d, vq + (vn - n), n)) return;
  // Not drawn by the backend: the software rasterizer draws into local memory, with everything it touches current there.
  ++stat_fallbacks;
  u64 lo, hi;
  const int maxy = last_row(d, n);
  buffer_range(*d.ffmt, d.fbp, d.fbw, maxy, lo, hi);
  mem_read(lo, hi);
  const bool uses_z = d.ztst >= 2 || !d.zmsk;
  u64 zlo = 0, zhi = 0;
  if (uses_z) {
    buffer_range(*d.zfmt, d.zbp, d.fbw, maxy, zlo, zhi);
    mem_read(zlo, zhi);
  }
  if (d.tme) {
    u64 tlo, thi;
    buffer_range(*d.tfmt, d.tbp, d.tbw, (d.wmt == 3 || d.wms == 3) ? 1023 : d.th - 1, tlo, thi);
    mem_read(tlo, thi);
  }
  draw_software(d);
  flush_batch();
  mem_write(lo, hi);
  if (uses_z && !d.zmsk) mem_write(zlo, zhi);
}

}  // namespace ps2rt
