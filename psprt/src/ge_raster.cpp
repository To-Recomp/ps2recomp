// SPDX-License-Identifier: GPL-3.0-or-later
// Software GE, part 2: render target and texture setup, texel decoding, the per-pixel pipeline and the primitive rasterizers.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#include <vector>

#include "psprt/cpu.hpp"
#include "psprt/ge.hpp"
#include "psprt/profile.hpp"
#include "detmath.hpp"
#include "ge_pixels.hpp"
#include "ge_pool.hpp"

namespace psprt {

namespace {

inline int x5(u32 v) { return static_cast<int>((v << 3) | (v >> 2)); }
inline int x6(u32 v) { return static_cast<int>((v << 2) | (v >> 4)); }
inline u32 rgba(int r, int g, int b, int a) { return static_cast<u32>(r) | static_cast<u32>(g) << 8 | static_cast<u32>(b) << 16 | static_cast<u32>(a) << 24; }

// 16-bit colour formats 0 = 565, 1 = 5551, 2 = 4444 to 8888.
inline u32 unpack16(u32 v, int fmt) {
  switch (fmt) {
    case 0: return rgba(x5(v & 31), x6((v >> 5) & 63), x5(v >> 11), 255);
    case 1: return rgba(x5(v & 31), x5((v >> 5) & 31), x5((v >> 10) & 31), (v & 0x8000) ? 255 : 0);
    default: return rgba((v & 15) * 17, ((v >> 4) & 15) * 17, ((v >> 8) & 15) * 17, ((v >> 12) & 15) * 17);
  }
}
inline u32 pack16(u32 c, int fmt) {
  const u32 r = c & 255, g = (c >> 8) & 255, b = (c >> 16) & 255, a = c >> 24;
  switch (fmt) {
    case 0: return (r >> 3) | (g >> 2) << 5 | (b >> 3) << 11;
    case 1: return (r >> 3) | (g >> 3) << 5 | (b >> 3) << 10 | (a >> 7) << 15;
    default: return (r >> 4) | (g >> 4) << 4 | (b >> 4) << 8 | (a >> 4) << 12;
  }
}

inline bool cmp(u32 func, int a, int b) {
  switch (func) {
    case 0: return false;
    case 1: return true;
    case 2: return a == b;
    case 3: return a != b;
    case 4: return a < b;
    case 5: return a <= b;
    case 6: return a > b;
    default: return a >= b;
  }
}

using pix::mul255;

// Stencil operations on the alpha channel in the buffer's own precision (as the hardware: PPSSPP's ApplyStencilOp): a 5551 buffer has a single stencil bit
// (increment sets it, decrement clears it, replace keeps bit 7 of the reference), a 4444 buffer steps by 0x10, a 565 buffer has none.
inline int stencil_op(u32 op, int v, int ref, int fmt) {
  switch (op) {
    case 1: return 0;
    case 2: return ref;
    case 3: return ~v & 255;
    case 4: return fmt == 1 ? 255 : fmt == 2 ? (v < 0xf0 ? v + 0x10 : v) : fmt == 3 ? std::min(v + 1, 255) : v;
    case 5: return fmt == 1 ? 0 : fmt == 2 ? (v >= 0x10 ? v - 0x10 : v) : std::max(v - 1, 0);
    default: return v;
  }
}

inline float edge(float ax, float ay, float bx, float by, float px, float py) { return (bx - ax) * (py - ay) - (px - ax) * (by - ay); }

inline int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

// Draws the rows [ya, yb) of a primitive of about `pixels` pixels: in bands on the pool's threads when it is worth waking them (1500 pixels and up: the
// swirl of a battle entry is thousands of small quads, and waking the workers for each is still cheaper than drawing it on one thread).
u64 parallel_pixels() {  // PSPRT_GE_PAR_MIN=n: the least size (tests use 1)
  static const u64 n = [] {
    const char* e = std::getenv("PSPRT_GE_PAR_MIN");
    return e ? static_cast<u64>(std::strtoull(e, nullptr, 10)) : 1500ull;
  }();
  return n;
}
template <class F> inline void draw_rows(u64 pixels, bool independent, int ya, int yb, F&& fn) {
  if (!independent || pixels < parallel_pixels() || yb - ya < 8) {
    fn(ya, yb);
    return;
  }
  RowPool& pool = RowPool::instance();
  const int parts = (pool.workers() + 1) * 3;
  pool.run(ya, yb, std::max(4, (yb - ya + parts - 1) / parts), fn);
}

}  // namespace

// ---- Targets and textures -------------------------------------------------------------------------------------------------------------
bool Ge::setup_target() {
  Target& T = t_;
  T = Target();
  T.fmt = reg_[0xd2] & 3;
  const int bpp = T.fmt == 3 ? 4 : 2;
  T.fb_stride = static_cast<int>(reg_[0x9d] & 0x7ff);
  // The frame and depth buffers are VRAM offsets (pspgu passes offsets; the upper address byte in the buffer width command is 0x04), except when
  // that byte names main RAM (0x08..0x0b, cached or not): then the buffer is rendered there.
  auto buffer_addr = [&](u32 ptr, u32 width) {
    const u32 hi = ((width >> 16) & 0xffu) << 24;
    if ((hi & 0x1f000000u) >= kRamBase && (hi & 0x1f000000u) < 0x0c000000u) return (hi & 0x1f000000u) | (ptr & 0x00ffffffu);
    return kVramBase | (ptr & 0x001fffffu);
  };
  const u32 fb = buffer_addr(reg_[0x9c], reg_[0x9d]);
  T.fb_addr = fb;
  T.sx1 = static_cast<int>(reg_[0xd4] & 0x3ff);
  T.sy1 = static_cast<int>((reg_[0xd4] >> 10) & 0x3ff);
  T.sx2 = static_cast<int>(reg_[0xd5] & 0x3ff) + 1;
  T.sy2 = static_cast<int>((reg_[0xd5] >> 10) & 0x3ff) + 1;
  if (T.fb_stride == 0) return false;
  // Shrink the scissor to the rows the memory behind the buffer really has.
  while (T.sy2 > T.sy1) {
    T.fb = mem(fb, static_cast<u32>(T.sy2 * T.fb_stride * bpp));
    if (T.fb) break;
    T.sy2 -= std::max(1, T.sy2 / 8);
  }
  if (!T.fb) return false;
  if (T.sx2 > T.fb_stride) T.sx2 = T.fb_stride;
  T.through = (reg_[0x12] >> 23) & 1;
  T.clear = reg_[0xd3] & 1;
  T.clear_color = T.clear && (reg_[0xd3] & 0x100);
  T.clear_alpha = T.clear && (reg_[0xd3] & 0x200);
  T.clear_depth = T.clear && (reg_[0xd3] & 0x400);
  T.ztest = (reg_[0x23] & 1) && !T.clear;
  T.zwrite = T.ztest && !(reg_[0xe7] & 1);
  T.z_stride = static_cast<int>(reg_[0x9f] & 0x7ff);
  if (T.ztest || T.clear_depth) {
    const u32 zb = buffer_addr(reg_[0x9e], reg_[0x9f]);
    T.zb_addr = zb;
    if (T.z_stride) T.zb = mem(zb, static_cast<u32>(T.sy2 * T.z_stride * 2));
    if (!T.zb) {
      T.ztest = T.zwrite = false;
      T.clear_depth = false;
    }
  }
  T.blend = (reg_[0x21] & 1) && !T.clear;
  T.atest = (reg_[0x22] & 1) && !T.clear;
  T.stest = (reg_[0x24] & 1) && !T.clear;
  T.logic = (reg_[0x28] & 1) && !T.clear;
  T.tex = (reg_[0x1e] & 1) && !T.clear;
  T.fog = (reg_[0x1f] & 1) && !T.clear && !T.through;
  T.flat = !(reg_[0x50] & 1);
  T.tfunc = reg_[0xc9] & 7;
  T.talpha = (reg_[0xc9] >> 8) & 1;
  T.tdouble = (reg_[0xc9] >> 16) & 1;
  T.wmask = (reg_[0xe8] & 0x00ffffffu) | (reg_[0xe9] & 0xff) << 24;
  T.pm16 = T.fmt == 3 ? 0 : pack16(T.wmask, T.fmt);
  for (int i = 0; i < 3; i++) {
    T.env[i] = static_cast<int>((reg_[0xca] >> (8 * i)) & 255);
    T.fogc[i] = static_cast<int>((reg_[0xcf] >> (8 * i)) & 255);
  }
  T.ctest = reg_[0x27] & 1;
  T.cmask = reg_[0xda] & 0xffffffu;
  T.cfunc = reg_[0xd8] & 3;
  T.cref = reg_[0xd9];
  T.afunc = reg_[0xdb] & 7;
  T.amask = static_cast<int>((reg_[0xdb] >> 16) & 255);
  T.aref = static_cast<int>((reg_[0xdb] >> 8) & 255) & T.amask;
  T.sref = static_cast<int>((reg_[0xdc] >> 8) & 255);
  T.smask = static_cast<int>((reg_[0xdc] >> 16) & 255);
  T.sfunc = reg_[0xdc] & 7;
  T.sop_fail = reg_[0xdd] & 7;
  T.sop_zfail = (reg_[0xdd] >> 8) & 7;
  T.sop_pass = (reg_[0xdd] >> 16) & 7;
  T.zfunc = reg_[0xde] & 7;
  T.bsrc = reg_[0xdf] & 15;
  T.bdst = (reg_[0xdf] >> 4) & 15;
  T.beq = (reg_[0xdf] >> 8) & 7;
  for (int i = 0; i < 3; i++) {
    T.fixa[i] = static_cast<int>((reg_[0xe0] >> (8 * i)) & 255);
    T.fixb[i] = static_cast<int>((reg_[0xe1] >> (8 * i)) & 255);
  }
  T.lop = reg_[0xe6] & 15;
  return true;
}

bool Ge::setup_tex() {
  if (!t_.tex) return true;
  Tex& X = tex_;
  X = Tex();
  X.addr = (reg_[0xa0] & 0x00ffffffu) | ((reg_[0xa8] & 0x00ff0000u) << 8);
  X.bufw = static_cast<int>(reg_[0xa8] & 0x7ff);
  X.w = 1 << std::min<u32>(reg_[0xb8] & 15, 10);
  X.h = 1 << std::min<u32>((reg_[0xb8] >> 8) & 15, 10);
  X.fmt = static_cast<int>(reg_[0xc3] & 15);
  if (X.fmt > 10) X.fmt = 0;
  X.swizzle = reg_[0xc2] & 1;
  X.clamp_u = reg_[0xc7] & 1;
  X.clamp_v = (reg_[0xc7] >> 8) & 1;
  X.linear = !t_.through && ((reg_[0xc6] >> 8) & 1);
  X.clut_fmt = static_cast<int>(reg_[0xc5] & 3);
  X.clut_shift = static_cast<int>((reg_[0xc5] >> 2) & 31);
  X.clut_mask = static_cast<int>((reg_[0xc5] >> 8) & 0xff);
  X.clut_start = static_cast<int>((reg_[0xc5] >> 16) & 31);
  if (X.bufw < X.w && X.fmt < 8) X.bufw = std::max(X.bufw, 1);
  const int bits = X.fmt == 3 || X.fmt == 7 ? 32 : X.fmt == 5 ? 8 : X.fmt == 4 ? 4 : X.fmt == 8 ? 4 : X.fmt >= 9 ? 8 : 16;
  const u32 rows = static_cast<u32>(X.fmt >= 8 ? (X.h + 3) & ~3 : X.h);
  X.mem = mem(X.addr, static_cast<u32>(X.bufw) * rows * bits / 8);
  X.vrows = static_cast<int>(rows);
  if (!X.mem) {
    // The buffer width of a texture can exceed what is mapped for the last row: fall back to the visible part.
    X.mem = mem(X.addr, static_cast<u32>(std::max(X.w, 1)) * rows * bits / 8);
  }
  if (!X.mem) {
    // A texture that runs past the end of VRAM (e.g. a 512x512 texture at 0x04154000 of which only the first rows are used): keep the rows that fit.
    const u32 rowbytes = static_cast<u32>(std::max(X.bufw, 1)) * bits / 8;
    for (u32 r = rows; r > 0 && !X.mem; r = r > 16 ? r - 16 : 0) {
      X.mem = mem(X.addr, rowbytes * r);
      X.vrows = static_cast<int>(r);
    }
  }
  if (!X.mem) return false;
  X.levels[0] = {X.bufw, X.w, X.h, X.vrows, X.mem, static_cast<u32>(X.bufw) * rows * static_cast<u32>(bits) / 8};
  X.min_filter = static_cast<int>(reg_[0xc6] & 7);
  X.lod_mode = static_cast<int>(reg_[0xc8] & 3);
  X.lod_bias = static_cast<float>(static_cast<int8_t>((reg_[0xc8] >> 16) & 0xff)) / 16.0f;
  const int maxl = std::min<int>(static_cast<int>((reg_[0xc2] >> 16) & 7), 7);
  for (int k = 1; k <= maxl; k++) {
    TexLevel& L = X.levels[k];
    L.bufw = static_cast<int>(reg_[0xa8 + k] & 0x7ff);
    L.w = 1 << std::min<u32>(reg_[0xb8 + k] & 15, 10);
    L.h = 1 << std::min<u32>((reg_[0xb8 + k] >> 8) & 15, 10);
    L.vrows = X.fmt >= 8 ? (L.h + 3) & ~3 : L.h;
    L.mem = mem((reg_[0xa0 + k] & 0x00ffffffu) | ((reg_[0xa8 + k] & 0x00ff0000u) << 8), static_cast<u32>(L.bufw) * static_cast<u32>(L.vrows) * bits / 8);
    if (!L.mem) break;
    L.bytes = static_cast<u32>(L.bufw) * static_cast<u32>(L.vrows) * static_cast<u32>(bits) / 8;
    X.levels_n = k + 1;
  }
  if (X.fmt >= 4 && X.fmt <= 7) ensure_clut();
  return true;
}

// ---- Texture sampling -----------------------------------------------------------------------------------------------------------------
// The CLUT in 8888, made when a texture that needs it is set up (and again after the CLUT was loaded or its format changed).
void Ge::ensure_clut() {
  const int fmt = tex_.clut_fmt;
  if (clut_ok_ && clut_dec_fmt_ == fmt) return;
  if (fmt == 3) {
    for (int i = 0; i < 256; ++i) clut_dec_[i] = detail::load<u32>(clut_raw_ + i * 4);
  } else {
    for (int i = 0; i < 512; ++i) clut_dec_[i] = unpack16(detail::load<u16>(clut_raw_ + i * 2), fmt);
  }
  clut_dec_fmt_ = fmt;
  clut_ok_ = true;
}

// floor() as an int, with the result a plain cast of std::floor(f) gives (out of range and NaN included), without a call to the C library.
inline int floor_i(float f) {
  const int i = static_cast<int>(f);
  return (f < static_cast<float>(i) && i > INT32_MIN) ? i - 1 : i;
}

PSPRT_FORCE_INLINE u32 Ge::texel(const TexLevel& L, int x, int y) const {
  const Tex& T = tex_;
  if (T.fmt >= 8) return texel_dxt(L, x, y);
  if (y >= L.vrows && L.vrows > 0) y = L.vrows - 1;
  const u8* m = L.mem;
  const u32 bw = static_cast<u32>(L.bufw);
  const u32 uy = static_cast<u32>(y);
  auto off = [&](u32 bx, u32 rowbytes) -> u32 {
    if (!T.swizzle) return uy * rowbytes + bx;
    return ((uy >> 3) * (rowbytes >> 4) + (bx >> 4)) * 128 + ((uy & 7) << 4) + (bx & 15);
  };
  auto clut = [&](u32 idx) -> u32 {
    const u32 e = ((idx >> T.clut_shift) & static_cast<u32>(T.clut_mask)) + static_cast<u32>(T.clut_start) * 16;
    return clut_dec_[T.clut_fmt == 3 ? (e & 0xff) : (e & 0x1ff)];
  };
  switch (T.fmt) {
    case 0: case 1: case 2: return unpack16(detail::load<u16>(m + off(static_cast<u32>(x) * 2, bw * 2)), T.fmt);
    case 3: return detail::load<u32>(m + off(static_cast<u32>(x) * 4, bw * 4));
    case 4: {
      const u32 b = m[off(static_cast<u32>(x) >> 1, bw / 2)];
      return clut((x & 1) ? b >> 4 : b & 15);
    }
    case 5: return clut(m[off(static_cast<u32>(x), bw)]);
    case 6: return clut(detail::load<u16>(m + off(static_cast<u32>(x) * 2, bw * 2)));
    default: return clut(detail::load<u32>(m + off(static_cast<u32>(x) * 4, bw * 4)));  // 7
  }
}

// DXT1, DXT3 and DXT5: 4x4 blocks, row-major.
u32 Ge::texel_dxt(const TexLevel& L, int x, int y) const {
  const Tex& T = tex_;
  if (y >= L.vrows && L.vrows > 0) y = L.vrows - 1;
  const u8* m = L.mem;
  const u32 bw = static_cast<u32>(L.bufw);
  // DXT: 4x4 blocks, row-major.
  const bool dxt1 = T.fmt == 8;
  const u32 bsz = dxt1 ? 8 : 16;
  const u8* blk = m + (static_cast<u32>(y >> 2) * (bw >> 2) + static_cast<u32>(x >> 2)) * bsz;
  const int px = x & 3, py = y & 3;
  const u8* cb = dxt1 ? blk : blk + 8;
  const u32 c0 = detail::load<u16>(cb), c1 = detail::load<u16>(cb + 2);
  u32 col[4];
  // DXT blocks hold RGB565 with red in the high bits (unlike PSP's 16-bit pixel format).
  auto rgb565 = [](u32 v) { return rgba(x5(v >> 11), x6((v >> 5) & 63), x5(v & 31), 255); };
  col[0] = rgb565(c0);
  col[1] = rgb565(c1);
  auto mix = [&](int num0, int num1, int den) {
    u32 o = 0;
    for (int s = 0; s < 24; s += 8) {
      const int a = static_cast<int>((col[0] >> s) & 255), b = static_cast<int>((col[1] >> s) & 255);
      o |= static_cast<u32>((a * num0 + b * num1) / den) << s;
    }
    return o | 0xff000000u;
  };
  if (c0 > c1 || !dxt1) {
    col[2] = mix(2, 1, 3);
    col[3] = mix(1, 2, 3);
  } else {
    col[2] = mix(1, 1, 2);
    col[3] = 0;  // transparent black
  }
  u32 r = col[(cb[4 + py] >> (px * 2)) & 3];
  if (T.fmt == 9) {
    const u32 a4 = (blk[py * 2 + (px >> 1)] >> ((px & 1) * 4)) & 15;
    r = (r & 0x00ffffffu) | (a4 * 17) << 24;
  } else if (T.fmt == 10) {
    const int a0 = blk[0], a1 = blk[1];
    u64 bitsv = 0;
    for (int i = 0; i < 6; i++) bitsv |= static_cast<u64>(blk[2 + i]) << (8 * i);
    const int idx = static_cast<int>((bitsv >> (3 * (py * 4 + px))) & 7);
    int a;
    if (idx == 0) a = a0;
    else if (idx == 1) a = a1;
    else if (a0 > a1) a = ((8 - idx) * a0 + (idx - 1) * a1) / 7;
    else if (idx == 6) a = 0;
    else if (idx == 7) a = 255;
    else a = ((6 - idx) * a0 + (idx - 1) * a1) / 5;
    r = (r & 0x00ffffffu) | static_cast<u32>(a) << 24;
  }
  return r;
}

// The texels of the rows of one level as 8888 (the same values as texel()): n of them from x0 on (a run that stays inside the image: no wrap or clamp
// needed), or, when xs is given, those at the columns xs[0 .. n - 1] (already wrapped or clamped). Built once per primitive.
struct Ge::RowDecoder {
  const Ge& g;
  const TexLevel& L;
  const u8* m;
  u32 bw, cshift, cmask, cstart, cm;
  int fmt, vrows;
  bool swz, palette;  // palette: the usual 256 colour table whose index is the entry
  RowDecoder(const Ge& ge, const TexLevel& level) : g(ge), L(level), m(level.mem), bw(static_cast<u32>(level.bufw)), fmt(ge.tex_.fmt), vrows(level.vrows), swz(ge.tex_.swizzle) {
    const Tex& T = ge.tex_;
    cshift = static_cast<u32>(T.clut_shift);
    cmask = static_cast<u32>(T.clut_mask);
    cstart = static_cast<u32>(T.clut_start) * 16;
    cm = T.clut_fmt == 3 ? 0xffu : 0x1ffu;
    palette = !swz && cshift == 0 && cstart == 0 && (cmask & 0xffu) == 0xffu;
  }
  void row(int ty, int n, u32* out, int x0i, const int* xs) const {
    if (fmt >= 8) {
      for (int i = 0; i < n; i++) out[i] = g.texel(L, xs ? xs[i] : x0i + i, ty);
      return;
    }
    if (ty >= vrows && vrows > 0) ty = vrows - 1;
    if (xs) body(ty, n, out, [xs](u32 i) { return static_cast<u32>(xs[i]); });
    else body(ty, n, out, [x0 = static_cast<u32>(x0i)](u32 i) { return x0 + i; });
  }

 private:
  template <class X> void body(int ty, int n, u32* out, X xof) const {
    const u32 uy = static_cast<u32>(ty), cnt = static_cast<u32>(n);
    // The byte offset of the pixel column bx (in bytes) of this row.
    auto off = [&](u32 bx, u32 rowbytes) -> u32 {
      if (!swz) return uy * rowbytes + bx;
      return ((uy >> 3) * (rowbytes >> 4) + (bx >> 4)) * 128 + ((uy & 7) << 4) + (bx & 15);
    };
    const u32* const cl = g.clut_dec_;
    auto clut = [&](u32 idx) -> u32 { return cl[(((idx >> cshift) & cmask) + cstart) & cm]; };
    switch (fmt) {
      case 0: for (u32 i = 0; i < cnt; i++) out[i] = unpack16(detail::load<u16>(m + off(xof(i) * 2, bw * 2)), 0); break;
      case 1: for (u32 i = 0; i < cnt; i++) out[i] = unpack16(detail::load<u16>(m + off(xof(i) * 2, bw * 2)), 1); break;
      case 2: for (u32 i = 0; i < cnt; i++) out[i] = unpack16(detail::load<u16>(m + off(xof(i) * 2, bw * 2)), 2); break;
      case 3: for (u32 i = 0; i < cnt; i++) out[i] = detail::load<u32>(m + off(xof(i) * 4, bw * 4)); break;
      case 4:
        for (u32 i = 0; i < cnt; i++) {
          const u32 x = xof(i), b = m[off(x >> 1, bw / 2)];
          out[i] = clut((x & 1) ? b >> 4 : b & 15);
        }
        break;
      case 5:
        if (palette) {
          const u8* r = m + uy * bw;
          for (u32 i = 0; i < cnt; i++) out[i] = cl[r[xof(i)] & cm];
        } else {
          for (u32 i = 0; i < cnt; i++) out[i] = clut(m[off(xof(i), bw)]);
        }
        break;
      case 6: for (u32 i = 0; i < cnt; i++) out[i] = clut(detail::load<u16>(m + off(xof(i) * 2, bw * 2))); break;
      default: for (u32 i = 0; i < cnt; i++) out[i] = clut(detail::load<u32>(m + off(xof(i) * 4, bw * 4))); break;
    }
  }
};

// One mipmap level, nearest texel; u and v are in texels of the base image, ru and rv the scale of this level against it.
PSPRT_FORCE_INLINE u32 Ge::level_nearest(const TexLevel& L, float ru, float rv, float u, float v) const {
  const Tex& T = tex_;
  u *= ru;
  v *= rv;
  const int x = floor_i(u), y = floor_i(v);
  return texel(L, T.clamp_u ? clampi(x, 0, L.w - 1) : (x & (L.w - 1)), T.clamp_v ? clampi(y, 0, L.h - 1) : (y & (L.h - 1)));
}

// Bilinear sample of one mipmap level.
u32 Ge::level_linear(const TexLevel& L, float ru, float rv, float u, float v) const {
  const Tex& T = tex_;
  u *= ru;
  v *= rv;
  auto wrap = [](int i, int n, bool clamp) { return clamp ? clampi(i, 0, n - 1) : (i & (n - 1)); };
  const float fu = u - 0.5f, fv = v - 0.5f;
  const int x0 = floor_i(fu), y0 = floor_i(fv);
  const float ax = fu - static_cast<float>(x0), ay = fv - static_cast<float>(y0);
  const int xa = wrap(x0, L.w, T.clamp_u), xb = wrap(x0 + 1, L.w, T.clamp_u), ya = wrap(y0, L.h, T.clamp_v), yb = wrap(y0 + 1, L.h, T.clamp_v);
  const u32 t[4] = {texel(L, xa, ya), texel(L, xb, ya), texel(L, xa, yb), texel(L, xb, yb)};
  u32 o = 0;
  for (int s = 0; s < 32; s += 8) {
    const float top = static_cast<float>((t[0] >> s) & 255) * (1 - ax) + static_cast<float>((t[1] >> s) & 255) * ax;
    const float bot = static_cast<float>((t[2] >> s) & 255) * (1 - ax) + static_cast<float>((t[3] >> s) & 255) * ax;
    o |= static_cast<u32>(top * (1 - ay) + bot * ay + 0.5f) << s;
  }
  return o;
}

// Two levels blended by the fraction of the level of detail.
u32 Ge::sample_blend(float u, float v) const {
  const Tex& T = tex_;
  const Plan& P = plan_;
  const u32 a = P.lin0 ? level_linear(T.levels[P.l0], P.ru0, P.rv0, u, v) : level_nearest(T.levels[P.l0], P.ru0, P.rv0, u, v);
  const u32 b = P.lin1 ? level_linear(T.levels[P.l1], P.ru1, P.rv1, u, v) : level_nearest(T.levels[P.l1], P.ru1, P.rv1, u, v);
  u32 o = 0;
  for (int s = 0; s < 32; s += 8) o |= static_cast<u32>(static_cast<float>((a >> s) & 255) * (1 - P.f) + static_cast<float>((b >> s) & 255) * P.f + 0.5f) << s;
  return o;
}

PSPRT_FORCE_INLINE u32 Ge::sample(float u, float v) const {
  const Plan& P = plan_;
  if (P.l1 >= 0) return sample_blend(u, v);
  const TexLevel& L = tex_.levels[P.l0];
  return P.lin0 ? level_linear(L, P.ru0, P.rv0, u, v) : level_nearest(L, P.ru0, P.rv0, u, v);
}

// `rho` is the number of base-image texels one pixel spans; the constant mode ignores it. Level selection: magnified textures (lod <= 0) and textures
// without mipmaps use level 0; a minified one with a mipmap filter (min filter >= 4) uses the nearest level (modes 4, 5) or blends the two levels around
// the lod (modes 6, 7). The filter of a level is bilinear when the texture asks for it (magnification) or the minification filter does (lod > 0).
void Ge::set_lod(float rho) {
  const Tex& T = tex_;
  lod_ = T.lod_mode == 1 ? T.lod_bias : detmath::log2f(std::max(rho, 1e-6f)) + T.lod_bias;
  Plan P;
  const bool linear = !t_.through && (lod_ > 0 ? (T.min_filter & 1) != 0 : T.linear);
  auto scale = [&](int level, float& ru, float& rv) {
    ru = static_cast<float>(T.levels[level].w) / static_cast<float>(T.w);
    rv = static_cast<float>(T.levels[level].h) / static_cast<float>(T.h);
  };
  if (T.levels_n <= 1 || T.min_filter < 4 || lod_ <= 0) {
    P.l0 = 0;
  } else {
    const float lod = std::min(lod_, static_cast<float>(T.levels_n - 1));
    if (T.min_filter < 6) {
      P.l0 = static_cast<int>(lod + 0.5f);
    } else {
      P.l0 = static_cast<int>(lod);
      const float f = lod - static_cast<float>(P.l0);
      if (f != 0 && P.l0 + 1 < T.levels_n) {
        P.l1 = P.l0 + 1;
        P.f = f;
      }
    }
  }
  P.lin0 = P.lin1 = linear;
  scale(P.l0, P.ru0, P.rv0);
  if (P.l1 >= 0) scale(P.l1, P.ru1, P.rv1);
  plan_ = P;
}

// ---- Pixel pipeline -------------------------------------------------------------------------------------------------------------------
namespace {
inline int c8(float f) { return clampi(static_cast<int>(f + 0.5f), 0, 255); }
}  // namespace

// Clear mode: the colour and alpha written are those of the vertex, depth is the vertex z.
void Ge::clear_fragment(const Target& T, int x, int y, float z, int r, int g, int b, int a) const {
  u8* fp = T.fb + (static_cast<size_t>(y) * static_cast<size_t>(T.fb_stride) + static_cast<size_t>(x)) * (T.fmt == 3 ? 4 : 2);
  const u32 old = T.fmt == 3 ? detail::load<u32>(fp) : unpack16(detail::load<u16>(fp), T.fmt);
  u32 n = old;
  if (T.clear_color) n = (n & 0xff000000u) | rgba(r, g, b, 0);
  if (T.clear_alpha) n = (n & 0x00ffffffu) | static_cast<u32>(a) << 24;
  if (T.clear_color || T.clear_alpha) {
    if (T.fmt == 3) detail::store<u32>(fp, (old & T.wmask) | (n & ~T.wmask));
    else detail::store<u16>(fp, static_cast<u16>((pack16(old, T.fmt) & T.pm16) | (pack16(n, T.fmt) & ~T.pm16)));
  }
  if (T.clear_depth) detail::store<u16>(T.zb + (static_cast<size_t>(y) * static_cast<size_t>(T.z_stride) + static_cast<size_t>(x)) * 2, static_cast<u16>(z));
}

// clear_fragment for the pixels x0 .. x1 - 1 of a row.
void Ge::clear_row(const Target& T, int y, int x0, int x1, float z, int r, int g, int b, int a) const {
  const size_t row = static_cast<size_t>(y) * static_cast<size_t>(T.fb_stride);
  if (T.clear_color || T.clear_alpha) {
    // new colour = (old & keep) | add, then the write mask
    const u32 keep = (T.clear_color ? 0u : 0x00ffffffu) | (T.clear_alpha ? 0u : 0xff000000u);
    const u32 add = (T.clear_color ? rgba(r, g, b, 0) : 0u) | (T.clear_alpha ? static_cast<u32>(a) << 24 : 0u);
    if (T.fmt == 3) {
      u8* fp = T.fb + (row + static_cast<size_t>(x0)) * 4;
      if (keep == 0 && T.wmask == 0) {
        u32 tmp[512];
        for (int x = x0; x < x1; x += 512) {
          const int n = std::min(512, x1 - x);
          for (int i = 0; i < n; i++) tmp[i] = add;
          std::memcpy(fp, tmp, static_cast<size_t>(n) * 4);
          fp += static_cast<size_t>(n) * 4;
        }
      } else {
        for (int x = x0; x < x1; x++, fp += 4) {
          const u32 old = detail::load<u32>(fp);
          detail::store<u32>(fp, (old & T.wmask) | (((old & keep) | add) & ~T.wmask));
        }
      }
    } else {
      // 16 bit: colour and alpha bits are separate fields of the pixel, and pack16(unpack16(v)) is v, so the old pixel needs no round trip
      u8* fp = T.fb + (row + static_cast<size_t>(x0)) * 2;
      u32 amask16 = 0, cbits = 0, abits = 0;
      if (T.fmt == 1) amask16 = 0x8000u;
      else if (T.fmt == 2) amask16 = 0xf000u;
      if (T.clear_color) cbits = pack16(rgba(r, g, b, 0), T.fmt) & ~amask16;
      if (T.clear_alpha) abits = pack16(static_cast<u32>(a) << 24, T.fmt) & amask16;
      const u32 retain = (T.clear_color ? 0u : ~amask16) | (T.clear_alpha ? 0u : amask16);  // bits of the old pixel the clear keeps
      const u32 pm = T.pm16;
      const u32 put = cbits | abits;
      for (int x = x0; x < x1; x++, fp += 2) {
        const u32 o16 = detail::load<u16>(fp);
        detail::store<u16>(fp, static_cast<u16>((o16 & pm) | (((o16 & retain) | put) & ~pm)));
      }
    }
  }
  if (T.clear_depth) {
    u8* zp = T.zb + (static_cast<size_t>(y) * static_cast<size_t>(T.z_stride) + static_cast<size_t>(x0)) * 2;
    const u16 zv = static_cast<u16>(z);
    u16 tmp[512];
    for (int x = x0; x < x1; x += 512) {
      const int n = std::min(512, x1 - x);
      for (int i = 0; i < n; i++) tmp[i] = zv;
      std::memcpy(zp, tmp, static_cast<size_t>(n) * 2);
      zp += static_cast<size_t>(n) * 2;
    }
  }
}

// The texture function: the vertex colour (r, g, b, a) combined with the texel into the colour of the fragment.
PSPRT_FORCE_INLINE void Ge::tex_func(const Target& T, int& r, int& g, int& b, int& a, u32 tx) const {
  const int tr = tx & 255, tg = (tx >> 8) & 255, tb = (tx >> 16) & 255, ta = tx >> 24;
  int nr, ng, nb, na;
  switch (T.tfunc) {
    case 0: nr = mul255(tr, r); ng = mul255(tg, g); nb = mul255(tb, b); na = T.talpha ? mul255(ta, a) : a; break;
    case 1:
      if (T.talpha) {
        nr = mul255(tr, ta) + mul255(r, 255 - ta);
        ng = mul255(tg, ta) + mul255(g, 255 - ta);
        nb = mul255(tb, ta) + mul255(b, 255 - ta);
      } else {
        nr = tr; ng = tg; nb = tb;
      }
      na = a;
      break;
    case 2: nr = mul255(r, 255 - tr) + mul255(T.env[0], tr); ng = mul255(g, 255 - tg) + mul255(T.env[1], tg); nb = mul255(b, 255 - tb) + mul255(T.env[2], tb); na = T.talpha ? mul255(ta, a) : a; break;
    case 3: nr = tr; ng = tg; nb = tb; na = T.talpha ? ta : a; break;
    default: nr = std::min(r + tr, 255); ng = std::min(g + tg, 255); nb = std::min(b + tb, 255); na = T.talpha ? mul255(ta, a) : a; break;
  }
  if (T.tdouble) {
    nr = std::min(nr * 2, 255);
    ng = std::min(ng * 2, 255);
    nb = std::min(nb * 2, 255);
  }
  r = nr; g = ng; b = nb; a = na;
}

using pix::alpha_bits;
using pix::pack_rgb;

// The blend equation: the fragment (src: r, g, b, a) against the pixel in the buffer (old, as 8888); res receives the result.
PSPRT_FORCE_INLINE void Ge::blend_px(const Target& T, const int* src, u32 old, int* res) const {
  const int dst[4] = {static_cast<int>(old & 255), static_cast<int>((old >> 8) & 255), static_cast<int>((old >> 16) & 255), static_cast<int>(old >> 24)};
  // kind: 0/1 colour of the other side (and inverse), 2..9 alphas, 10 fixed.
  auto factors = [&](u32 kind, const int* fixed, const int* other, int* out) {
    const int sa = src[3], da = dst[3];
    switch (kind) {
      case 0: for (int ch = 0; ch < 3; ch++) out[ch] = other[ch]; break;
      case 1: for (int ch = 0; ch < 3; ch++) out[ch] = 255 - other[ch]; break;
      case 2: for (int ch = 0; ch < 3; ch++) out[ch] = sa; break;
      case 3: for (int ch = 0; ch < 3; ch++) out[ch] = 255 - sa; break;
      case 4: for (int ch = 0; ch < 3; ch++) out[ch] = da; break;
      case 5: for (int ch = 0; ch < 3; ch++) out[ch] = 255 - da; break;
      case 6: for (int ch = 0; ch < 3; ch++) out[ch] = std::min(2 * sa, 255); break;
      case 7: for (int ch = 0; ch < 3; ch++) out[ch] = std::max(255 - 2 * sa, 0); break;
      case 8: for (int ch = 0; ch < 3; ch++) out[ch] = std::min(2 * da, 255); break;
      case 9: for (int ch = 0; ch < 3; ch++) out[ch] = std::max(255 - 2 * da, 0); break;
      default: for (int ch = 0; ch < 3; ch++) out[ch] = fixed[ch]; break;
    }
  };
  int sf[4], df[4];
  factors(T.bsrc, T.fixa, dst, sf);  // the source factor's colour kinds use the destination, and the reverse
  factors(T.bdst, T.fixb, src, df);
  // Only the colour channels of the result are ever used (the alpha of a pixel is its stencil, written by the stencil operation).
  switch (T.beq) {
    case 0: for (int ch = 0; ch < 3; ch++) res[ch] = clampi(mul255(src[ch], sf[ch]) + mul255(dst[ch], df[ch]), 0, 255); break;
    case 1: for (int ch = 0; ch < 3; ch++) res[ch] = clampi(mul255(src[ch], sf[ch]) - mul255(dst[ch], df[ch]), 0, 255); break;
    case 2: for (int ch = 0; ch < 3; ch++) res[ch] = clampi(mul255(dst[ch], df[ch]) - mul255(src[ch], sf[ch]), 0, 255); break;
    case 3: for (int ch = 0; ch < 3; ch++) res[ch] = clampi(std::min(src[ch], dst[ch]), 0, 255); break;
    case 4: for (int ch = 0; ch < 3; ch++) res[ch] = clampi(std::max(src[ch], dst[ch]), 0, 255); break;
    default: for (int ch = 0; ch < 3; ch++) res[ch] = clampi(std::abs(mul255(src[ch], sf[ch]) - mul255(dst[ch], df[ch])), 0, 255); break;
  }
}

// n pixels of row y from x0 for a fragment that reads nothing of the pixel it replaces but its colour (for blending) and the alpha of the buffer (its
// stencil): no depth test, no fog or logic op, no secondary colour, and a stencil test that always passes. The colour is the vertex colour (r, g, b, a), or
// its texture function with the texels; the alpha and colour tests skip the pixel; then blending, the stencil operation of a passed test and the write mask.
struct Ge::SimplePlan {
  // What happens to the alpha of the buffer: it keeps its value, takes a constant, or is the result of the stencil operation on it.
  enum { kKeep, kConst, kOp } amode = kKeep;
  u32 aconst = 0;
  bool plain = false;   // the colour is the vertex colour or the texel as it is
  bool kernel = false;  // the SIMD row kernel draws (the leading part of) the rows
  bool sgen = false;    // a stencil test that can fail
  pix::PlainOp op;
};

void Ge::plan_simple(SimplePlan& P, const Target& T, int r, int g, int b, int a) const {
  if (T.stest) {
    if (T.sop_pass == 1 || T.sop_pass == 2) {
      P.amode = SimplePlan::kConst;
      P.aconst = static_cast<u32>(T.sop_pass == 1 ? 0 : T.sref);
    } else if (T.fmt == 1 && (T.sop_pass == 4 || T.sop_pass == 5)) {
      // A 5551 buffer has one stencil bit: increment sets it and decrement clears it, whatever it was (stencil_op), so these are constants like replace.
      P.amode = SimplePlan::kConst;
      P.aconst = T.sop_pass == 4 ? 255u : 0u;
    } else if (T.sop_pass >= 3 && T.sop_pass <= 5) {
      P.amode = SimplePlan::kOp;
    }
  }
  // The texel as it is: the replace function, or modulate with a white vertex colour (mul255(t, 255) is t for every texel).
  const bool texel_only = T.tex && (T.tfunc == 3 || (T.tfunc == 0 && r == 255 && g == 255 && b == 255 && a == 255));
  P.plain = !T.tex || (!T.tdouble && texel_only);
  P.sgen = T.stest && T.sfunc != 1;
  P.kernel = (P.plain || (texel_only && T.tdouble)) && !T.blend && !P.sgen && P.amode != SimplePlan::kOp && pix::simd_enabled();
  if (!P.kernel) return;
  pix::PlainOp& o = P.op;
  o.fmt = T.fmt;
  o.tex = T.tex;
  o.alpha_from_texel = T.tex && T.talpha;
  o.dbl = T.tex && T.tdouble;
  o.flat = static_cast<u32>(r) | static_cast<u32>(g) << 8 | static_cast<u32>(b) << 16;
  o.a = a;
  o.atest = T.atest;
  o.ctest = T.ctest;
  o.afunc = T.afunc;
  o.cfunc = T.cfunc;
  o.cmask = T.cmask;
  o.cref = T.cref;
  o.amask = T.amask;
  o.aref = T.aref;
  if (T.fmt == 3) {
    o.keep_alpha = P.amode == SimplePlan::kKeep ? 0xff000000u : 0u;
    o.alpha_set = P.amode == SimplePlan::kConst ? P.aconst << 24 : 0u;
    o.wmask = T.wmask;
  } else {
    o.keep_alpha = P.amode == SimplePlan::kKeep ? (T.fmt == 1 ? 0x8000u : T.fmt == 2 ? 0xf000u : 0u) : 0u;
    o.alpha_set = P.amode == SimplePlan::kConst ? (T.fmt == 1 ? pix::alpha_bits<1>(P.aconst) : T.fmt == 2 ? pix::alpha_bits<2>(P.aconst) : 0u) : 0u;
    o.wmask = T.pm16;
  }
}

void Ge::composite_simple(const SimplePlan& P, const Target& T, int y, int x0, int n, const u32* texels, int r, int g, int b, int a, const u32* vcol) const {
  size_t pos = static_cast<size_t>(y) * static_cast<size_t>(T.fb_stride) + static_cast<size_t>(x0);
  if (P.kernel && !vcol) {
    const int done = pix::plain_row(P.op, T.fb + pos * (T.fmt == 3 ? 4u : 2u), texels, n);
    if (done == n) return;
    pos += static_cast<size_t>(done);
    texels += done;
    n -= done;
  }
  const auto amode = P.amode;
  const u32 aconst = P.aconst;
  const bool plain = P.plain;
  const auto kKeep = SimplePlan::kKeep, kConst = SimplePlan::kConst, kOp = SimplePlan::kOp;
  const bool tests = T.atest || T.ctest;
  u32 col[512];  // 0x00bbggrr of every pixel
  u8 alp[512];   // its alpha (for blending)
  u32 keep[512];  // bit 0 set: the pixel is written
  const u32* c = col;
  const u32 flat = static_cast<u32>(r) | static_cast<u32>(g) << 8 | static_cast<u32>(b) << 16;
  if (!vcol && !tests && plain && !T.blend) {
    if (T.tex) c = texels;
    else for (int i = 0; i < n; i++) col[i] = flat;
  } else {
    for (int i = 0; i < n; i++) {
      int cr = r, cg = g, cb = b, ca = a;
      if (vcol) {  // the vertex colour of every pixel
        cr = static_cast<int>(vcol[i] & 255);
        cg = static_cast<int>((vcol[i] >> 8) & 255);
        cb = static_cast<int>((vcol[i] >> 16) & 255);
        ca = static_cast<int>(vcol[i] >> 24);
      }
      if (T.tex) tex_func(T, cr, cg, cb, ca, texels[i]);
      u32 write = 1;
      if (T.atest && !cmp(T.afunc, ca & T.amask, T.aref)) write = 0;
      if (T.ctest) {
        const u32 src_rgb = static_cast<u32>(cr) | static_cast<u32>(cg) << 8 | static_cast<u32>(cb) << 16;
        const bool ceq = ((src_rgb ^ T.cref) & T.cmask) == 0;
        if (T.cfunc == 0 || (T.cfunc == 2 && !ceq) || (T.cfunc == 3 && ceq)) write = 0;
      }
      col[i] = static_cast<u32>(cr) | static_cast<u32>(cg) << 8 | static_cast<u32>(cb) << 16;
      alp[i] = static_cast<u8>(ca);
      keep[i] = write;
    }
  }
  const bool all = !tests;
  const bool sgen = P.sgen;
  if (T.fmt == 3) {
    u8* fp = T.fb + pos * 4;
    if (T.wmask == 0 && amode != kOp && !T.blend && !sgen) {
      const u32 amask = amode == kConst ? 0u : 0xff000000u;  // alpha bits taken from the old pixel
      const u32 aset = aconst << 24;
      if (all) {
        for (int i = 0; i < n; i++, fp += 4) detail::store<u32>(fp, (c[i] & 0x00ffffffu) | aset | (detail::load<u32>(fp) & amask));
      } else {
        for (int i = 0; i < n; i++, fp += 4)
          if (keep[i]) detail::store<u32>(fp, (c[i] & 0x00ffffffu) | aset | (detail::load<u32>(fp) & amask));
      }
      return;
    }
    for (int i = 0; i < n; i++, fp += 4) {
      if (!all && !keep[i]) continue;
      const u32 old = detail::load<u32>(fp);
      if (sgen && !cmp(T.sfunc, T.sref & T.smask, static_cast<int>(old >> 24) & T.smask)) {  // failed: the stencil operation of a failed test, alone
        const u32 ns = static_cast<u32>(stencil_op(T.sop_fail, static_cast<int>(old >> 24), T.sref, T.fmt));
        detail::store<u32>(fp, (old & T.wmask) | (((old & 0x00ffffffu) | ns << 24) & ~T.wmask));
        continue;
      }
      u32 rgb = c[i] & 0x00ffffffu;
      if (T.blend) {
        const int src[4] = {static_cast<int>(c[i] & 255), static_cast<int>((c[i] >> 8) & 255), static_cast<int>((c[i] >> 16) & 255), alp[i]};
        int res[4];
        blend_px(T, src, old, res);
        rgb = static_cast<u32>(res[0]) | static_cast<u32>(res[1]) << 8 | static_cast<u32>(res[2]) << 16;
      }
      const u32 st = amode == kOp ? static_cast<u32>(stencil_op(T.sop_pass, static_cast<int>(old >> 24), T.sref, T.fmt)) : amode == kConst ? aconst : old >> 24;
      detail::store<u32>(fp, (old & T.wmask) | ((rgb | st << 24) & ~T.wmask));
    }
    return;
  }
  // 16-bit buffers. pack16(unpack16(v)) is v, so the old pixel needs no round trip: the new one is the packed colour, the alpha bits as the stencil
  // operation leaves them, and the write mask puts back the bits it protects.
  u8* fp = T.fb + pos * 2;
  auto run16 = [&](auto fmt_tag) {
    constexpr int F = decltype(fmt_tag)::value;
    const u32 amask16 = F == 1 ? 0x8000u : F == 2 ? 0xf000u : 0u;
    for (int i = 0; i < n; i++, fp += 2) {
      if (!all && !keep[i]) continue;
      const u32 o16 = detail::load<u16>(fp);
      if (sgen) {
        const int old_stencil = F == 1 ? ((o16 & 0x8000u) ? 255 : 0) : F == 2 ? static_cast<int>(o16 >> 12) * 17 : 0;
        if (!cmp(T.sfunc, T.sref & T.smask, old_stencil & T.smask)) {
          const u32 failed = (o16 & ~amask16) | alpha_bits<F>(static_cast<u32>(stencil_op(T.sop_fail, old_stencil, T.sref, F)));
          detail::store<u16>(fp, static_cast<u16>((o16 & T.pm16) | (failed & ~T.pm16)));
          continue;
        }
      }
      u32 rgb = c[i];
      if (T.blend) {
        const int src[4] = {static_cast<int>(c[i] & 255), static_cast<int>((c[i] >> 8) & 255), static_cast<int>((c[i] >> 16) & 255), alp[i]};
        int res[4];
        blend_px(T, src, unpack16(o16, F), res);
        rgb = static_cast<u32>(res[0]) | static_cast<u32>(res[1]) << 8 | static_cast<u32>(res[2]) << 16;
      }
      u32 n16 = pack_rgb<F>(rgb);
      if (amode == kKeep) {
        n16 |= o16 & amask16;
      } else if (amode == kConst) {
        n16 |= alpha_bits<F>(aconst);
      } else {
        const int stencil = F == 1 ? ((o16 & 0x8000u) ? 255 : 0) : F == 2 ? static_cast<int>(o16 >> 12) * 17 : 0;
        n16 |= alpha_bits<F>(static_cast<u32>(stencil_op(T.sop_pass, stencil, T.sref, F)));
      }
      detail::store<u16>(fp, static_cast<u16>((o16 & T.pm16) | (n16 & ~T.pm16)));
    }
  };
  if (T.fmt == 0) run16(std::integral_constant<int, 0>());
  else if (T.fmt == 1) run16(std::integral_constant<int, 1>());
  else run16(std::integral_constant<int, 2>());
}

// The pixel pipeline after the texture sample: texture function, specular colour, fog, tests, blending, logic op, write. r, g, b, a are the vertex colour
// in 0..255, `tx` the texel (when texturing), `sc` the secondary colour (nullptr: none), `fogf` the 8 bit fog factor (when fogging).
PSPRT_FORCE_INLINE void Ge::shade(const Target& T, int x, int y, float z, int r, int g, int b, int a, u32 tx, const int* sc, int fogf) const {
  const size_t bpp = T.fmt == 3 ? 4 : 2;
  u8* fp = T.fb + (static_cast<size_t>(y) * static_cast<size_t>(T.fb_stride) + static_cast<size_t>(x)) * bpp;
  const u32 old = T.fmt == 3 ? detail::load<u32>(fp) : unpack16(detail::load<u16>(fp), T.fmt);
  auto store = [&](u32 c) {
    // Colour/alpha write masks (a set bit keeps the old value).
    if (T.fmt == 3) detail::store<u32>(fp, (old & T.wmask) | (c & ~T.wmask));
    else detail::store<u16>(fp, static_cast<u16>((pack16(old, T.fmt) & T.pm16) | (pack16(c, T.fmt) & ~T.pm16)));
  };

  if (T.tex) tex_func(T, r, g, b, a, tx);

  if (sc) {
    r = std::min(r + sc[0], 255);
    g = std::min(g + sc[1], 255);
    b = std::min(b + sc[2], 255);
  }

  if (T.fog) {
    // The hardware's 8 bit fog factor (floor of 256 times the 0..1 factor, at most 255) and its rounding, which always goes up.
    r = (r * fogf + T.fogc[0] * (255 - fogf) + 255) / 256;
    g = (g * fogf + T.fogc[1] * (255 - fogf) + 255) / 256;
    b = (b * fogf + T.fogc[2] * (255 - fogf) + 255) / 256;
  }

  if (T.atest && !cmp(T.afunc, a & T.amask, T.aref)) return;

  if (T.ctest) {  // colour test, on the colour after the texture function
    const u32 src_rgb = static_cast<u32>(r) | static_cast<u32>(g) << 8 | static_cast<u32>(b) << 16;
    const bool ceq = ((src_rgb ^ T.cref) & T.cmask) == 0;
    if (T.cfunc == 0 || (T.cfunc == 2 && !ceq) || (T.cfunc == 3 && ceq)) return;
  }

  // The alpha channel of the buffer is its stencil and is written by the stencil operations only: with the test off, the pixel keeps its alpha.
  // A 565 buffer has no stencil and compares as 0.
  int stencil = T.fmt == 0 ? 0 : static_cast<int>(old >> 24);
  auto write_stencil = [&](u32 op) {
    const int ns = stencil_op(op, stencil, T.sref, T.fmt);
    store((old & 0x00ffffffu) | static_cast<u32>(ns) << 24);
  };
  if (T.stest) {
    if (!cmp(T.sfunc, T.sref & T.smask, stencil & T.smask)) {
      write_stencil(T.sop_fail);
      return;
    }
  }
  u8* zp = nullptr;
  const int zi = clampi(static_cast<int>(z), 0, 65535);
  if (T.ztest) {
    zp = T.zb + (static_cast<size_t>(y) * static_cast<size_t>(T.z_stride) + static_cast<size_t>(x)) * 2;
    if (!cmp(T.zfunc, zi, detail::load<u16>(zp))) {
      if (T.stest) write_stencil(T.sop_zfail);
      return;
    }
  }
  if (T.stest) stencil = stencil_op(T.sop_pass, stencil, T.sref, T.fmt);

  int res[4] = {r, g, b, a};
  if (T.blend) {
    const int src[4] = {r, g, b, a};
    blend_px(T, src, old, res);
  }
  u32 out = rgba(res[0], res[1], res[2], stencil);
  if (T.logic) {
    const u32 s = out, d = old;
    u32 o;
    switch (T.lop) {
      case 0: o = 0; break;
      case 1: o = s & d; break;
      case 2: o = s & ~d; break;
      case 3: o = s; break;
      case 4: o = ~s & d; break;
      case 5: o = d; break;
      case 6: o = s ^ d; break;
      case 7: o = s | d; break;
      case 8: o = ~(s | d); break;
      case 9: o = ~(s ^ d); break;
      case 10: o = ~d; break;
      case 11: o = s | ~d; break;
      case 12: o = ~s; break;
      case 13: o = ~s | d; break;
      case 14: o = ~(s & d); break;
      default: o = 0xffffffffu; break;
    }
    out = o;
  }
  store(out);
  if (zp && T.zwrite) detail::store<u16>(zp, static_cast<u16>(zi));
}

// One fragment from interpolated attributes (lines and points; the triangle and rectangle loops below do the same inline).
void Ge::fragment(int x, int y, float z, float iw, float u, float v, const float* col, const float* sc, float fog) {
  const Target T = t_;
  if (x < T.sx1 || x >= T.sx2 || y < T.sy1 || y >= T.sy2) return;
  const int r = c8(col[0]), g = c8(col[1]), b = c8(col[2]), a = c8(col[3]);
  if (T.clear) {
    clear_fragment(T, x, y, z, r, g, b, a);
    return;
  }
  u32 tx = 0;
  if (T.tex) {
    const float ii = T.through ? 1.0f : 1.0f / iw;
    tx = T.through ? sample(u, v) : sample(u * ii * static_cast<float>(tex_.w), v * ii * static_cast<float>(tex_.h));
  }
  const int sci[3] = {static_cast<int>(sc[0] + 0.5f), static_cast<int>(sc[1] + 0.5f), static_cast<int>(sc[2] + 0.5f)};
  shade(T, x, y, z, r, g, b, a, tx, sci, T.fog ? clampi(static_cast<int>(fog * 256.0f), 0, 255) : 0);
}

// ---- Primitives -----------------------------------------------------------------------------------------------------------------------
void Ge::tri(const Vtx& a0, const Vtx& b0, const Vtx& c0) {
  if (hs_ == 1) ++triangles;
  prof::Scope stage(prof::kGeTriangle);
  Vtx a = a0, b = b0, c = c0;
  if (hs_ > 1) {  // on a hi-res copy: the same triangle with its screen coordinates multiplied
    const float s = static_cast<float>(hs_);
    a.x *= s; a.y *= s; b.x *= s; b.y *= s; c.x *= s; c.y *= s;
  } else if (hi_cur_) {
    note_dirty(std::min({a.x, b.x, c.x}), std::min({a.y, b.y, c.y}), std::max({a.x, b.x, c.x}), std::max({a.y, b.y, c.y}));
  }
  float area = edge(a.x, a.y, b.x, b.y, c.x, c.y);
  if (area == 0 || std::isnan(area)) return;
  if (!t_.through && !t_.clear && (reg_[0x1d] & 1)) {
    if ((reg_[0x9b] & 1) ? area < 0 : area > 0) return;
  }
  if (area < 0) {
    std::swap(b, c);
    area = -area;
  }
  if (t_.tex && hs_ == 1) {  // the level of detail of the 1x draw stays for the copy
    auto texel_uv = [&](const Vtx& p, float& tu, float& tv) {
      tu = t_.through ? p.u : p.u / p.iw * static_cast<float>(tex_.w);
      tv = t_.through ? p.v : p.v / p.iw * static_cast<float>(tex_.h);
    };
    float au, av, bu, bv, cu, cv;
    texel_uv(a, au, av);
    texel_uv(b, bu, bv);
    texel_uv(c, cu, cv);
    set_lod(std::sqrt(std::fabs((bu - au) * (cv - av) - (cu - au) * (bv - av)) / area));
  }
  if (t_.flat) {
    std::memcpy(a.c, c0.c, sizeof a.c);
    std::memcpy(b.c, c0.c, sizeof b.c);
    std::memcpy(c.c, c0.c, sizeof c.c);
    std::memcpy(a.sc, c0.sc, sizeof a.sc);
    std::memcpy(b.sc, c0.sc, sizeof b.sc);
    std::memcpy(c.sc, c0.sc, sizeof c.sc);
  }
  const int minx = std::max(t_.sx1, static_cast<int>(std::floor(std::min({a.x, b.x, c.x})))),
            maxx = std::min(t_.sx2 - 1, static_cast<int>(std::ceil(std::max({a.x, b.x, c.x})))),
            miny = std::max(t_.sy1, static_cast<int>(std::floor(std::min({a.y, b.y, c.y})))),
            maxy = std::min(t_.sy2 - 1, static_cast<int>(std::ceil(std::max({a.y, b.y, c.y}))));
  // Top-left rule: an edge belongs to the triangle when it is a top edge (horizontal, pointing right) or a left edge (pointing up).
  auto tl = [](const Vtx& p, const Vtx& q) { return (p.y == q.y && q.x > p.x) || q.y < p.y; };
  const bool t0 = tl(b, c), t1 = tl(c, a), t2 = tl(a, b);
  const float inv = 1.0f / area;
  const Target T = t_;  // a copy of its own: the stores into the frame buffer cannot change it, so the compiler keeps its fields in registers
  const bool has_sc = a.sc[0] != 0 || a.sc[1] != 0 || a.sc[2] != 0 || b.sc[0] != 0 || b.sc[1] != 0 || b.sc[2] != 0 || c.sc[0] != 0 || c.sc[1] != 0 || c.sc[2] != 0;
  // edge(ax, ay, bx, by, px, py) = (bx - ax) * (py - ay) - (px - ax) * (by - ay): the parts that do not depend on the pixel
  const float d0x = c.x - b.x, d0y = c.y - b.y, d1x = a.x - c.x, d1y = a.y - c.y, d2x = b.x - a.x, d2y = b.y - a.y;
  const float tw = static_cast<float>(tex_.w), th = static_cast<float>(tex_.h);
  // Vertex colours that are equal whole numbers give that number at every pixel (the interpolation error is far below the rounding step).
  auto whole = [](float f) { return f >= 0.0f && f <= 255.0f && f == std::floor(f); };
  bool flat_colour = true;
  for (int i = 0; i < 4; i++) flat_colour = flat_colour && a.c[i] == b.c[i] && b.c[i] == c.c[i] && whole(a.c[i]);
  const int cr = c8(a.c[0]), cg = c8(a.c[1]), cb = c8(a.c[2]), ca = c8(a.c[3]);
  const bool need_z = T.ztest || T.clear_depth;
  std::atomic<u64> inside_total{0};
  // Without a depth test, fog, logic op or secondary colour the pixels of a row go through the row compositor (as the pixels of a sprite do): the row of the
  // triangle is one run of pixels (the edge functions are monotonic in x, so the pixels inside are consecutive), the colours and texels of the run are
  // worked out with the arithmetic of the per-pixel loop below, and the compositor does the rest.
  const bool span_rows = !T.clear && !T.ztest && !T.fog && !T.logic && !has_sc;
  SimplePlan plan;
  if (span_rows) plan_simple(plan, T, cr, cg, cb, ca);
  // The pixels of row y that can be inside: from where the three edge functions (linear in x) cross zero, widened by one pixel on each side against rounding;
  // the exact test below decides. A long thin triangle has a bounding box far bigger than itself: scanning that box pixel by pixel was most of the cost of the
  // swirl into a battle (73 million tests for half a million pixels per picture).
  // (the slope of each edge's crossing, dx / dy, is worked out once for the triangle: a row then costs a multiply-add per edge)
  const double rx[3] = {b.x, c.x, a.x}, ry[3] = {b.y, c.y, a.y}, rdx[3] = {d0x, d1x, d2x}, rdy[3] = {d0y, d1y, d2y};
  const double rs[3] = {rdy[0] != 0 ? rdx[0] / rdy[0] : 0.0, rdy[1] != 0 ? rdx[1] / rdy[1] : 0.0, rdy[2] != 0 ? rdx[2] / rdy[2] : 0.0};
  const auto row_range = [&](float py, int& lo, int& hi) {
    double lower = -1e30, upper = 1e30;
    for (int i = 0; i < 3; i++) {
      const double dyp = static_cast<double>(py) - ry[i];
      if (rdy[i] > 0) upper = std::min(upper, rx[i] + rs[i] * dyp);
      else if (rdy[i] < 0) lower = std::max(lower, rx[i] + rs[i] * dyp);
      else if (rdx[i] * dyp < 0) { lo = 1; hi = 0; return; }
    }
    if (!(lower < 1e29 && upper > -1e29) || std::isnan(lower) || std::isnan(upper)) { lo = minx; hi = maxx; return; }
    lo = lower <= -1e29 ? minx : static_cast<int>(std::max(static_cast<double>(minx), std::floor(lower - 0.5) - 1.0));
    hi = upper >= 1e29 ? maxx : static_cast<int>(std::min(static_cast<double>(maxx), std::ceil(upper - 0.5) + 1.0));
  };
  static constexpr int kSpan = 256;
  const auto rows_span = [&](int ya, int yb) {
    u64 inside = 0;
    u32 trow[kSpan], crow[kSpan];
    for (int y = ya; y < yb; y++) {
      const float py = static_cast<float>(y) + 0.5f;
      const float r0 = d0x * (py - b.y), r1 = d1x * (py - c.y), r2 = d2x * (py - a.y);
      auto edges = [&](int x, float& e0, float& e1, float& e2) {
        const float px = static_cast<float>(x) + 0.5f;
        e0 = r0 - (px - b.x) * d0y;
        e1 = r1 - (px - c.x) * d1y;
        e2 = r2 - (px - a.x) * d2y;
        return (e0 > 0 || (e0 == 0 && t0)) && (e1 > 0 || (e1 == 0 && t1)) && (e2 > 0 || (e2 == 0 && t2));
      };
      float e0, e1, e2;
      int xlo, xhi;
      row_range(py, xlo, xhi);
      int x = xlo;
      while (x <= xhi && !edges(x, e0, e1, e2)) ++x;
      for (; x <= xhi && edges(x, e0, e1, e2);) {
        const int xs = x;
        int n = 0;
        for (; x <= xhi && n < kSpan && edges(x, e0, e1, e2); ++x, ++n) {
          const float l0 = e0 * inv, l1 = e1 * inv, l2 = e2 * inv;
          if (!flat_colour) {
            const int r = c8(l0 * a.c[0] + l1 * b.c[0] + l2 * c.c[0]);
            const int g = c8(l0 * a.c[1] + l1 * b.c[1] + l2 * c.c[1]);
            const int bl = c8(l0 * a.c[2] + l1 * b.c[2] + l2 * c.c[2]);
            const int al = c8(l0 * a.c[3] + l1 * b.c[3] + l2 * c.c[3]);
            crow[n] = static_cast<u32>(r) | static_cast<u32>(g) << 8 | static_cast<u32>(bl) << 16 | static_cast<u32>(al) << 24;
          }
          if (T.tex) {
            const float u = l0 * a.u + l1 * b.u + l2 * c.u, v = l0 * a.v + l1 * b.v + l2 * c.v;
            if (T.through) {
              trow[n] = sample(u, v);
            } else {
              const float ii = 1.0f / (l0 * a.iw + l1 * b.iw + l2 * c.iw);
              trow[n] = sample(u * ii * tw, v * ii * th);
            }
          }
        }
        inside += static_cast<u64>(n);
        composite_simple(plan, T, y, xs, n, trow, cr, cg, cb, ca, flat_colour ? nullptr : crow);
      }
    }
    inside_total.fetch_add(inside, std::memory_order_relaxed);
  };
  const auto rows_pixels = [&](int ya, int yb) {
  u64 inside = 0;
  for (int y = ya; y < yb; y++) {
    const float py = static_cast<float>(y) + 0.5f;
    const float r0 = d0x * (py - b.y), r1 = d1x * (py - c.y), r2 = d2x * (py - a.y);
    int xlo, xhi;
    row_range(py, xlo, xhi);
    for (int x = xlo; x <= xhi; x++) {
      const float px = static_cast<float>(x) + 0.5f;
      const float e0 = r0 - (px - b.x) * d0y, e1 = r1 - (px - c.x) * d1y, e2 = r2 - (px - a.x) * d2y;
      if (!(e0 > 0 || (e0 == 0 && t0)) || !(e1 > 0 || (e1 == 0 && t1)) || !(e2 > 0 || (e2 == 0 && t2))) continue;
      const float l0 = e0 * inv, l1 = e1 * inv, l2 = e2 * inv;
      ++inside;
      int r = cr, g = cg, bl = cb, al = ca;
      if (!flat_colour) {
        r = c8(l0 * a.c[0] + l1 * b.c[0] + l2 * c.c[0]);
        g = c8(l0 * a.c[1] + l1 * b.c[1] + l2 * c.c[1]);
        bl = c8(l0 * a.c[2] + l1 * b.c[2] + l2 * c.c[2]);
        al = c8(l0 * a.c[3] + l1 * b.c[3] + l2 * c.c[3]);
      }
      const float z = need_z ? l0 * a.z + l1 * b.z + l2 * c.z : 0.0f;
      if (T.clear) {
        clear_fragment(T, x, y, z, r, g, bl, al);
        continue;
      }
      u32 tx = 0;
      if (T.tex) {
        const float u = l0 * a.u + l1 * b.u + l2 * c.u, v = l0 * a.v + l1 * b.v + l2 * c.v;
        if (T.through) {
          tx = sample(u, v);
        } else {
          const float ii = 1.0f / (l0 * a.iw + l1 * b.iw + l2 * c.iw);
          tx = sample(u * ii * tw, v * ii * th);
        }
      }
      int sci[3] = {0, 0, 0};
      if (has_sc)
        for (int i = 0; i < 3; i++) sci[i] = static_cast<int>((l0 * a.sc[i] + l1 * b.sc[i] + l2 * c.sc[i]) + 0.5f);
      const int fogf = T.fog ? clampi(static_cast<int>((l0 * a.fog + l1 * b.fog + l2 * c.fog) * 256.0f), 0, 255) : 0;
      shade(T, x, y, z, r, g, bl, al, tx, has_sc ? sci : nullptr, fogf);
    }
  }
  inside_total.fetch_add(inside, std::memory_order_relaxed);
  };
  const u64 box = static_cast<u64>(std::max(maxx - minx + 1, 0)) * static_cast<u64>(std::max(maxy - miny + 1, 0));
  const bool independent = !T.tex || !texture_overlaps_target(T);
  if (span_rows) draw_rows(box, independent, miny, maxy + 1, rows_span);
  else draw_rows(box, independent, miny, maxy + 1, rows_pixels);
  if (hs_ > 1) return;
  const u64 inside = inside_total.load(std::memory_order_relaxed);
  triangle_pixels += inside;
  if (T.tex) textured_pixels += inside;
  if (T.blend) blended_pixels += inside;
}

// A primitive that reads the memory it draws into (a picture copied over itself, shifted) depends on the order of its pixels: it is drawn row by row.
bool Ge::texture_overlaps_target(const Target& T) const {
  const size_t pix = T.fmt == 3 ? 4 : 2;
  const u8* fb0 = T.fb;
  const u8* fb1 = T.fb + static_cast<size_t>(T.fb_stride) * static_cast<size_t>(T.sy2) * pix;
  const u8* z0 = T.zb;
  const u8* z1 = T.zb ? T.zb + static_cast<size_t>(T.z_stride) * static_cast<size_t>(T.sy2) * 2 : nullptr;
  for (int k = 0; k < tex_.levels_n; ++k) {
    const TexLevel& L = tex_.levels[k];
    const u8* a = L.mem;
    const u8* b = L.mem + L.bytes;
    if (a < fb1 && fb0 < b) return true;
    if (z0 && a < z1 && z0 < b) return true;
  }
  return false;
}

void Ge::rect(const Vtx& a_in, const Vtx& b_in) {
  if (hs_ == 1) ++sprites;
  prof::Scope stage(prof::kGeSprite);
  Vtx a = a_in, b = b_in;
  if (hs_ > 1) {
    const float s = static_cast<float>(hs_);
    a.x *= s; a.y *= s; b.x *= s; b.y *= s;
  } else if (hi_cur_) {
    note_dirty(std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x), std::max(a.y, b.y));
  }
  if (a.x == b.x || a.y == b.y) return;
  const float x0 = std::min(a.x, b.x), x1 = std::max(a.x, b.x), y0 = std::min(a.y, b.y), y1 = std::max(a.y, b.y);
  const int ix0 = std::max(t_.sx1, static_cast<int>(std::ceil(x0 - 0.5f))), ix1 = std::min(t_.sx2, static_cast<int>(std::ceil(x1 - 0.5f))),
            iy0 = std::max(t_.sy1, static_cast<int>(std::ceil(y0 - 0.5f))), iy1 = std::min(t_.sy2, static_cast<int>(std::ceil(y1 - 0.5f)));
  const bool through = t_.through;
  const float au = through ? a.u : a.u / a.iw, av = through ? a.v : a.v / a.iw, bu = through ? b.u : b.u / b.iw, bv = through ? b.v : b.v / b.iw;
  const float du = (bu - au) / (b.x - a.x), dv = (bv - av) / (b.y - a.y);
  if (t_.tex && hs_ == 1) set_lod(std::max(std::fabs(du) * (through ? 1.0f : static_cast<float>(tex_.w)), std::fabs(dv) * (through ? 1.0f : static_cast<float>(tex_.h))));
  if (ix0 >= ix1 || iy0 >= iy1) return;
  const Target T = t_;
  const u64 covered = static_cast<u64>(ix1 - ix0) * static_cast<u64>(iy1 - iy0);
  if (hs_ == 1) {
    sprite_pixels += covered;
    if (T.tex) textured_pixels += covered;
    if (T.blend) blended_pixels += covered;
  }
  // Everything but the texel is the same for every pixel of the rectangle: the vertex colour, secondary colour, fog factor and depth.
  const int r = c8(b.c[0]), g = c8(b.c[1]), bl = c8(b.c[2]), al = c8(b.c[3]);
  const int sci[3] = {static_cast<int>(b.sc[0] + 0.5f), static_cast<int>(b.sc[1] + 0.5f), static_cast<int>(b.sc[2] + 0.5f)};
  const bool has_sc = sci[0] != 0 || sci[1] != 0 || sci[2] != 0;
  const int fogf = T.fog ? clampi(static_cast<int>(b.fog * 256.0f), 0, 255) : 0;
  const float tw = static_cast<float>(tex_.w), th = static_cast<float>(tex_.h);
  if (T.clear) {
    for (int y = iy0; y < iy1; y++) clear_row(T, y, ix0, ix1, b.z, r, g, bl, al);
    return;
  }
  // Unscaled 2D sprites (one texel per pixel, a position and a texture origin on half pixels, so that every step of the coordinate arithmetic is exact) take
  // the texel of pixel x+1 from pixel x plus one: whole runs of a row are decoded at once.
  const Plan& P = plan_;
  const auto half_step = [](float f) { return std::fabs(f) < 1e6f && f * 2.0f == std::floor(f * 2.0f); };
  const bool run_ok = T.tex && through && P.l1 < 0 && !P.lin0 && P.l0 == 0 && du == 1.0f && half_step(a.x) && half_step(au) && tex_.fmt < 8;
  static constexpr int kRun = 512;
  const bool simple = !T.ztest && !T.fog && !T.logic && !has_sc;
  const TexLevel& L0 = tex_.levels[P.l0];
  int tx0 = 0;
  if (run_ok) tx0 = floor_i((au + (static_cast<float>(ix0) + 0.5f - a.x) * du) * P.ru0);
  // Any other nearest-filtered sprite (scaled, or shifted by a fraction of a texel): the column of the texel of every pixel is the same on every row, so it
  // is worked out once, with the arithmetic sample() does, instead of at every pixel.
  std::vector<int> cols;
  const bool gather = T.tex && !run_ok && P.l1 < 0 && !P.lin0 && ix1 - ix0 > 1;
  if (gather) {
    cols.resize(static_cast<size_t>(ix1 - ix0));
    for (int i = 0; i < ix1 - ix0; i++) {
      const float u = au + (static_cast<float>(ix0 + i) + 0.5f - a.x) * du;
      const int x = floor_i((through ? u : (u * 1.0f) * tw) * P.ru0);
      cols[static_cast<size_t>(i)] = tex_.clamp_u ? clampi(x, 0, L0.w - 1) : (x & (L0.w - 1));
    }
  }
  SimplePlan plan;
  if (simple) plan_simple(plan, T, r, g, bl, al);
  const RowDecoder dec(*this, L0);
  // A sprite that moves one texel per row, on half pixels (like its columns above): every quantity is exact, so row y reads texel row ty0 + (y - iy0).
  const bool v_step = T.tex && through && P.l1 < 0 && !P.lin0 && P.l0 == 0 && dv == 1.0f && half_step(a.y) && half_step(av);
  int ty0 = 0;
  if (v_step) ty0 = floor_i((av + (static_cast<float>(iy0) + 0.5f - a.y) * dv) * P.rv0);
  const auto rows = [&](int ya, int yb) {
  u32 trow[kRun];
  for (int y = ya; y < yb; y++) {
    int ty = 0;
    if (T.tex && P.l1 < 0 && !P.lin0) {
      int yy;
      if (v_step) {
        yy = ty0 + (y - iy0);
      } else {
        const float v = av + (static_cast<float>(y) + 0.5f - a.y) * dv;
        const float vv = through ? v : (v * 1.0f) * th;
        yy = floor_i(vv * P.rv0);
      }
      ty = tex_.clamp_v ? clampi(yy, 0, L0.h - 1) : (yy & (L0.h - 1));
    }
    for (int xs = ix0; xs < ix1; xs += kRun) {
      const int n = std::min(kRun, ix1 - xs);
      bool have_run = false;
      if (run_ok) {
        const int t0 = tx0 + (xs - ix0);
        if (t0 >= 0 && t0 + n <= L0.w) {
          dec.row(ty, n, trow, t0, nullptr);
          have_run = true;
        }
      }
      if (!have_run && gather) {
        dec.row(ty, n, trow, 0, cols.data() + (xs - ix0));
        have_run = true;
      }
      if (!have_run && T.tex) {
        const float v = av + (static_cast<float>(y) + 0.5f - a.y) * dv;
        const float vv = through ? v : (v * 1.0f) * th;
        for (int i = 0; i < n; i++) {
          const float u = au + (static_cast<float>(xs + i) + 0.5f - a.x) * du;
          trow[i] = sample(through ? u : (u * 1.0f) * tw, vv);
        }
        have_run = true;
      }
      if (simple) composite_simple(plan, T, y, xs, n, trow, r, g, bl, al);
      else
        for (int i = 0; i < n; i++) shade(T, xs + i, y, b.z, r, g, bl, al, T.tex ? trow[i] : 0u, has_sc ? sci : nullptr, fogf);
    }
  }
  };
  draw_rows(covered, !T.tex || !texture_overlaps_target(T), iy0, iy1, rows);
}

void Ge::line(const Vtx& a_in, const Vtx& b_in) {
  prof::Scope stage(prof::kGeOther);
  Vtx a = a_in, b = b_in;
  if (hs_ > 1) {
    const float s = static_cast<float>(hs_);
    a.x *= s; a.y *= s; b.x *= s; b.y *= s;
  } else if (hi_cur_) {
    note_dirty(std::min(a.x, b.x) - 1, std::min(a.y, b.y) - 1, std::max(a.x, b.x) + 1, std::max(a.y, b.y) + 1);
  }
  const float dx = b.x - a.x, dy = b.y - a.y;
  const int steps = static_cast<int>(std::ceil(std::max(std::fabs(dx), std::fabs(dy))));
  const int n = std::min(steps, 4096);
  for (int i = 0; i <= n; i++) {
    const float t = n ? static_cast<float>(i) / static_cast<float>(n) : 0.0f;
    float col[4];
    for (int k = 0; k < 4; k++) col[k] = t_.flat ? b.c[k] : a.c[k] + (b.c[k] - a.c[k]) * t;
    if (t_.tex) set_lod(1.0f);
    fragment(static_cast<int>(std::floor(a.x + dx * t)), static_cast<int>(std::floor(a.y + dy * t)), a.z + (b.z - a.z) * t, a.iw + (b.iw - a.iw) * t,
             a.u + (b.u - a.u) * t, a.v + (b.v - a.v) * t, col, b.sc, a.fog + (b.fog - a.fog) * t);
  }
}

void Ge::point(const Vtx& a_in) {
  prof::Scope stage(prof::kGeOther);
  Vtx a = a_in;
  if (hs_ > 1) {
    a.x *= static_cast<float>(hs_);
    a.y *= static_cast<float>(hs_);
  } else if (hi_cur_) {
    note_dirty(a.x - 1, a.y - 1, a.x + 1, a.y + 1);
  }
  if (t_.tex) set_lod(1.0f);
  fragment(static_cast<int>(std::floor(a.x)), static_cast<int>(std::floor(a.y)), a.z, a.iw, a.u, a.v, a.c, a.sc, a.fog);
}

// Clips against the near plane (when the clip is enabled) and w > 0, then converts to screen space.
void Ge::tri3d(const Vtx& a, const Vtx& b, const Vtx& c) {
  prof::Scope stage(prof::kGeVertex);
  const bool clip = reg_[0x1c] & 1;
  auto dist = [&](const Vtx& v) { return clip ? v.z + v.iw : v.iw - 1e-5f; };
  Vtx poly[8];
  int n = 0;
  const Vtx in[3] = {a, b, c};
  for (int i = 0; i < 3; i++) {
    const Vtx &p = in[i], &q = in[(i + 1) % 3];
    const float dp = dist(p), dq = dist(q);
    const bool pin = dp >= 0 && p.iw > 1e-5f, qin = dq >= 0 && q.iw > 1e-5f;
    if (pin) poly[n++] = p;
    if (pin != qin) {
      const float t = dp / (dp - dq);
      Vtx m;
      float* mf = &m.x;
      const float* pf = &p.x;
      const float* qf = &q.x;
      static_assert(sizeof(Vtx) == 14 * sizeof(float), "Vtx must be plain floats");
      for (size_t k = 0; k < sizeof(Vtx) / sizeof(float); k++) mf[k] = pf[k] + (qf[k] - pf[k]) * t;
      poly[n++] = m;
    }
  }
  if (n < 3) return;
  for (int i = 0; i < n; i++) to_screen(poly[i]);
  for (int i = 1; i + 1 < n; i++) tri(poly[0], poly[i], poly[i + 1]);
}

void Ge::draw(int type, Vtx* v, int n) {
  const bool through = t_.through;
  const bool clip = reg_[0x1c] & 1;
  auto visible = [&](const Vtx& p) { return p.iw > 1e-5f && (!clip || p.z >= -p.iw); };
  auto tri_any = [&](const Vtx& a, const Vtx& b, const Vtx& c) {
    if (through) tri(a, b, c);
    else tri3d(a, b, c);
  };
  switch (type) {
    case 0:
      for (int i = 0; i < n; i++) {
        if (!through) {
          if (!visible(v[i])) continue;
          to_screen(v[i]);
        }
        point(v[i]);
      }
      break;
    case 1: case 2: {
      const int step = type == 1 ? 2 : 1;
      for (int i = 0; i + 1 < n; i += step) {
        Vtx a = v[i], b = v[i + 1];
        if (!through) {
          if (!visible(a) || !visible(b)) continue;
          to_screen(a);
          to_screen(b);
        }
        line(a, b);
      }
      break;
    }
    case 3:
      for (int i = 0; i + 2 < n; i += 3) tri_any(v[i], v[i + 1], v[i + 2]);
      break;
    case 4:
      for (int i = 0; i + 2 < n; i++) {
        if (i & 1) tri_any(v[i + 1], v[i], v[i + 2]);
        else tri_any(v[i], v[i + 1], v[i + 2]);
      }
      break;
    case 5:
      for (int i = 1; i + 1 < n; i++) tri_any(v[0], v[i], v[i + 1]);
      break;
    default:
      for (int i = 0; i + 1 < n; i += 2) {
        Vtx a = v[i], b = v[i + 1];
        if (!through) {
          if (!visible(a) || !visible(b)) continue;
          to_screen(a);
          to_screen(b);
        }
        rect(a, b);
      }
      break;
  }
}

}  // namespace psprt
