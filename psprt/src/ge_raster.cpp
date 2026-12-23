// SPDX-License-Identifier: GPL-3.0-or-later
// Software GE, part 2: render target and texture setup, texel decoding, the per-pixel pipeline and the primitive rasterizers.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "psprt/cpu.hpp"
#include "psprt/ge.hpp"
#include "psprt/profile.hpp"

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

inline int mul255(int a, int b) { return (a * b + 127) / 255; }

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
  X.levels[0] = {X.bufw, X.w, X.h, X.vrows, X.mem};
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
    X.levels_n = k + 1;
  }
  return true;
}

u32 Ge::tex_texel(const TexLevel& L, int x, int y) const {
  const Tex& T = tex_;
  if (y >= L.vrows && L.vrows > 0) y = L.vrows - 1;
  const u8* m = L.mem;
  auto off = [&](u32 bx, u32 rowbytes) -> u32 {
    if (!T.swizzle) return static_cast<u32>(y) * rowbytes + bx;
    return ((static_cast<u32>(y) >> 3) * (rowbytes >> 4) + (bx >> 4)) * 128 + ((static_cast<u32>(y) & 7) << 4) + (bx & 15);
  };
  auto clut = [&](u32 idx) -> u32 {
    const u32 e = ((idx >> T.clut_shift) & static_cast<u32>(T.clut_mask)) + static_cast<u32>(T.clut_start) * 16;
    if (T.clut_fmt == 3) return detail::load<u32>(clut_raw_ + (e & 0xff) * 4);
    return unpack16(detail::load<u16>(clut_raw_ + (e & 0x1ff) * 2), T.clut_fmt);
  };
  const u32 bw = static_cast<u32>(L.bufw);
  switch (T.fmt) {
    case 0: case 1: case 2: return unpack16(detail::load<u16>(m + off(static_cast<u32>(x) * 2, bw * 2)), T.fmt);
    case 3: return detail::load<u32>(m + off(static_cast<u32>(x) * 4, bw * 4));
    case 4: {
      const u32 b = m[off(static_cast<u32>(x) >> 1, bw / 2)];
      return clut((x & 1) ? b >> 4 : b & 15);
    }
    case 5: return clut(m[off(static_cast<u32>(x), bw)]);
    case 6: return clut(detail::load<u16>(m + off(static_cast<u32>(x) * 2, bw * 2)));
    case 7: return clut(detail::load<u32>(m + off(static_cast<u32>(x) * 4, bw * 4)));
    default: break;
  }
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

// Bilinear or nearest sample of one mipmap level; u and v are in texels of the base image.
u32 Ge::tex_level_sample(int level, float u, float v) const {
  const Tex& T = tex_;
  const TexLevel& L = T.levels[level];
  u *= static_cast<float>(L.w) / static_cast<float>(T.w);
  v *= static_cast<float>(L.h) / static_cast<float>(T.h);
  auto wrap = [](int i, int n, bool clamp) { return clamp ? clampi(i, 0, n - 1) : (i & (n - 1)); };
  const bool linear = !t_.through && (lod_ > 0 ? (T.min_filter & 1) != 0 : T.linear);
  if (!linear) {
    return tex_texel(L, wrap(static_cast<int>(std::floor(u)), L.w, T.clamp_u), wrap(static_cast<int>(std::floor(v)), L.h, T.clamp_v));
  }
  const float fu = u - 0.5f, fv = v - 0.5f;
  const int x0 = static_cast<int>(std::floor(fu)), y0 = static_cast<int>(std::floor(fv));
  const float ax = fu - static_cast<float>(x0), ay = fv - static_cast<float>(y0);
  const u32 t[4] = {tex_texel(L, wrap(x0, L.w, T.clamp_u), wrap(y0, L.h, T.clamp_v)), tex_texel(L, wrap(x0 + 1, L.w, T.clamp_u), wrap(y0, L.h, T.clamp_v)),
                    tex_texel(L, wrap(x0, L.w, T.clamp_u), wrap(y0 + 1, L.h, T.clamp_v)), tex_texel(L, wrap(x0 + 1, L.w, T.clamp_u), wrap(y0 + 1, L.h, T.clamp_v))};
  u32 o = 0;
  for (int s = 0; s < 32; s += 8) {
    const float top = static_cast<float>((t[0] >> s) & 255) * (1 - ax) + static_cast<float>((t[1] >> s) & 255) * ax;
    const float bot = static_cast<float>((t[2] >> s) & 255) * (1 - ax) + static_cast<float>((t[3] >> s) & 255) * ax;
    o |= static_cast<u32>(top * (1 - ay) + bot * ay + 0.5f) << s;
  }
  return o;
}

// Level selection: magnified textures (lod <= 0) and textures without mipmaps use level 0; a minified one with a mipmap filter (min filter >= 4) uses
// the nearest level (modes 4, 5) or blends the two levels around the lod (modes 6, 7).
u32 Ge::tex_sample(float u, float v) const {
  const Tex& T = tex_;
  if (T.levels_n <= 1 || T.min_filter < 4 || lod_ <= 0) return tex_level_sample(0, u, v);
  const float lod = std::min(lod_, static_cast<float>(T.levels_n - 1));
  if (T.min_filter < 6) return tex_level_sample(static_cast<int>(lod + 0.5f), u, v);
  const int l0 = static_cast<int>(lod);
  const float f = lod - static_cast<float>(l0);
  if (f == 0 || l0 + 1 >= T.levels_n) return tex_level_sample(l0, u, v);
  const u32 a = tex_level_sample(l0, u, v), b = tex_level_sample(l0 + 1, u, v);
  u32 o = 0;
  for (int s = 0; s < 32; s += 8) o |= static_cast<u32>(static_cast<float>((a >> s) & 255) * (1 - f) + static_cast<float>((b >> s) & 255) * f + 0.5f) << s;
  return o;
}

// `rho` is the number of base-image texels one pixel spans; the constant mode ignores it.
void Ge::set_lod(float rho) {
  const Tex& T = tex_;
  lod_ = T.lod_mode == 1 ? T.lod_bias : std::log2(std::max(rho, 1e-6f)) + T.lod_bias;
}

// ---- Pixel pipeline -------------------------------------------------------------------------------------------------------------------
void Ge::fragment(int x, int y, float z, float iw, float u, float v, const float* col, const float* sc, float fog) {
  const Target& T = t_;
  if (x < T.sx1 || x >= T.sx2 || y < T.sy1 || y >= T.sy2) return;
  int r = clampi(static_cast<int>(col[0] + 0.5f), 0, 255), g = clampi(static_cast<int>(col[1] + 0.5f), 0, 255),
      b = clampi(static_cast<int>(col[2] + 0.5f), 0, 255), a = clampi(static_cast<int>(col[3] + 0.5f), 0, 255);

  u8* fp = T.fb + (static_cast<size_t>(y) * static_cast<size_t>(T.fb_stride) + static_cast<size_t>(x)) * (T.fmt == 3 ? 4 : 2);
  const u32 old = T.fmt == 3 ? detail::load<u32>(fp) : unpack16(detail::load<u16>(fp), T.fmt);
  auto store = [&](u32 c) {
    // Colour/alpha write masks (a set bit keeps the old value).
    const u32 mask = (reg_[0xe8] & 0x00ffffffu) | (reg_[0xe9] & 0xff) << 24;
    if (T.fmt == 3) {
      detail::store<u32>(fp, (old & mask) | (c & ~mask));
    } else {
      const u32 pm = pack16(mask, T.fmt), po = pack16(old, T.fmt), pc = pack16(c, T.fmt);
      detail::store<u16>(fp, static_cast<u16>((po & pm) | (pc & ~pm)));
    }
  };

  if (T.clear) {
    u32 n = old;
    if (T.clear_color) n = (n & 0xff000000u) | rgba(r, g, b, 0);
    if (T.clear_alpha) n = (n & 0x00ffffffu) | static_cast<u32>(a) << 24;
    if (T.clear_color || T.clear_alpha) store(n);
    if (T.clear_depth) detail::store<u16>(T.zb + (static_cast<size_t>(y) * static_cast<size_t>(T.z_stride) + static_cast<size_t>(x)) * 2, static_cast<u16>(z));
    return;
  }

  if (T.tex) {
    const float ii = T.through ? 1.0f : 1.0f / iw;
    const u32 tx = T.through ? tex_sample(u, v) : tex_sample(u * ii * static_cast<float>(tex_.w), v * ii * static_cast<float>(tex_.h));
    const int tr = tx & 255, tg = (tx >> 8) & 255, tb = (tx >> 16) & 255, ta = tx >> 24;
    const int er = reg_[0xca] & 255, eg = (reg_[0xca] >> 8) & 255, eb = (reg_[0xca] >> 16) & 255;
    int nr, ng, nb, na = T.talpha ? mul255(ta, a) : a;
    switch (T.tfunc) {
      case 0: nr = mul255(tr, r); ng = mul255(tg, g); nb = mul255(tb, b); break;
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
      case 2: nr = mul255(r, 255 - tr) + mul255(er, tr); ng = mul255(g, 255 - tg) + mul255(eg, tg); nb = mul255(b, 255 - tb) + mul255(eb, tb); break;
      case 3: nr = tr; ng = tg; nb = tb; na = T.talpha ? ta : a; break;
      default: nr = std::min(r + tr, 255); ng = std::min(g + tg, 255); nb = std::min(b + tb, 255); break;
    }
    if (T.tdouble) {
      nr = std::min(nr * 2, 255);
      ng = std::min(ng * 2, 255);
      nb = std::min(nb * 2, 255);
    }
    r = nr; g = ng; b = nb; a = na;
  }

  if (sc) {
    r = std::min(r + static_cast<int>(sc[0] + 0.5f), 255);
    g = std::min(g + static_cast<int>(sc[1] + 0.5f), 255);
    b = std::min(b + static_cast<int>(sc[2] + 0.5f), 255);
  }

  if (T.fog) {
    const int fr = reg_[0xcf] & 255, fg = (reg_[0xcf] >> 8) & 255, fb = (reg_[0xcf] >> 16) & 255;
    // The hardware's 8 bit fog factor (floor of 256 times the 0..1 factor, at most 255) and its rounding, which always goes up.
    const int f = clampi(static_cast<int>(fog * 256.0f), 0, 255);
    r = (r * f + fr * (255 - f) + 255) / 256;
    g = (g * f + fg * (255 - f) + 255) / 256;
    b = (b * f + fb * (255 - f) + 255) / 256;
  }

  if (T.atest && !cmp(reg_[0xdb] & 7, a & static_cast<int>((reg_[0xdb] >> 16) & 255), static_cast<int>((reg_[0xdb] >> 8) & 255) & static_cast<int>((reg_[0xdb] >> 16) & 255))) return;

  if (reg_[0x27] & 1) {  // colour test, on the colour after the texture function
    const u32 cmask = reg_[0xda] & 0xffffffu, cfunc = reg_[0xd8] & 3;
    const u32 src_rgb = static_cast<u32>(r) | static_cast<u32>(g) << 8 | static_cast<u32>(b) << 16;
    const bool ceq = ((src_rgb ^ reg_[0xd9]) & cmask) == 0;
    if (cfunc == 0 || (cfunc == 2 && !ceq) || (cfunc == 3 && ceq)) return;
  }

  // The alpha channel of the buffer is its stencil and is written by the stencil operations only: with the test off, the pixel keeps its alpha.
  // A 565 buffer has no stencil and compares as 0.
  int stencil = T.fmt == 0 ? 0 : static_cast<int>(old >> 24);
  const int sref = static_cast<int>((reg_[0xdc] >> 8) & 255);
  auto write_stencil = [&](u32 op) {
    const int ns = stencil_op(op, stencil, sref, T.fmt);
    store((old & 0x00ffffffu) | static_cast<u32>(ns) << 24);
  };
  if (T.stest) {
    const int smask = static_cast<int>((reg_[0xdc] >> 16) & 255);
    if (!cmp(reg_[0xdc] & 7, sref & smask, stencil & smask)) {
      write_stencil(reg_[0xdd] & 7);
      return;
    }
  }
  u8* zp = nullptr;
  const int zi = clampi(static_cast<int>(z), 0, 65535);
  if (T.ztest) {
    zp = T.zb + (static_cast<size_t>(y) * static_cast<size_t>(T.z_stride) + static_cast<size_t>(x)) * 2;
    if (!cmp(reg_[0xde] & 7, zi, detail::load<u16>(zp))) {
      if (T.stest) write_stencil((reg_[0xdd] >> 8) & 7);
      return;
    }
  }
  if (T.stest) stencil = stencil_op((reg_[0xdd] >> 16) & 7, stencil, sref, T.fmt);

  int res[4] = {r, g, b, a};
  if (T.blend) {
    const int src[4] = {r, g, b, a}, dst[4] = {static_cast<int>(old & 255), static_cast<int>((old >> 8) & 255), static_cast<int>((old >> 16) & 255), static_cast<int>(old >> 24)};
    const int fa[4] = {static_cast<int>(reg_[0xe0] & 255), static_cast<int>((reg_[0xe0] >> 8) & 255), static_cast<int>((reg_[0xe0] >> 16) & 255), 0};
    const int fb2[4] = {static_cast<int>(reg_[0xe1] & 255), static_cast<int>((reg_[0xe1] >> 8) & 255), static_cast<int>((reg_[0xe1] >> 16) & 255), 0};
    const u32 bm = reg_[0xdf];
    // kind: 0/1 colour of the other side (and inverse), 2..9 alphas, 10 fixed.
    auto factor = [&](u32 kind, bool is_src, int ch) {
      const int sa = src[3], da = dst[3];
      switch (kind) {
        case 0: return is_src ? dst[ch] : src[ch];
        case 1: return 255 - (is_src ? dst[ch] : src[ch]);
        case 2: return sa;
        case 3: return 255 - sa;
        case 4: return da;
        case 5: return 255 - da;
        case 6: return std::min(2 * sa, 255);
        case 7: return std::max(255 - 2 * sa, 0);
        case 8: return std::min(2 * da, 255);
        case 9: return std::max(255 - 2 * da, 0);
        default: return is_src ? fa[ch] : fb2[ch];
      }
    };
    const u32 eq = (bm >> 8) & 7;
    for (int ch = 0; ch < 4; ch++) {
      const int s = mul255(src[ch], factor(bm & 15, true, ch)), d = mul255(dst[ch], factor((bm >> 4) & 15, false, ch));
      int o;
      switch (eq) {
        case 0: o = s + d; break;
        case 1: o = s - d; break;
        case 2: o = d - s; break;
        case 3: o = std::min(src[ch], dst[ch]); break;
        case 4: o = std::max(src[ch], dst[ch]); break;
        default: o = std::abs(s - d); break;
      }
      res[ch] = clampi(o, 0, 255);
    }
  }
  u32 out = rgba(res[0], res[1], res[2], stencil);
  if (T.logic) {
    const u32 s = out, d = old;
    u32 o;
    switch (reg_[0xe6] & 15) {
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

// ---- Primitives -----------------------------------------------------------------------------------------------------------------------
void Ge::tri(const Vtx& a0, const Vtx& b0, const Vtx& c0) {
  ++triangles;
  prof::Scope stage(prof::kGeTriangle);
  Vtx a = a0, b = b0, c = c0;
  float area = edge(a.x, a.y, b.x, b.y, c.x, c.y);
  if (area == 0 || std::isnan(area)) return;
  if (!t_.through && !t_.clear && (reg_[0x1d] & 1)) {
    if ((reg_[0x9b] & 1) ? area < 0 : area > 0) return;
  }
  if (area < 0) {
    std::swap(b, c);
    area = -area;
  }
  if (t_.tex) {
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
  for (int y = miny; y <= maxy; y++) {
    const float py = static_cast<float>(y) + 0.5f;
    for (int x = minx; x <= maxx; x++) {
      const float px = static_cast<float>(x) + 0.5f;
      const float e0 = edge(b.x, b.y, c.x, c.y, px, py), e1 = edge(c.x, c.y, a.x, a.y, px, py), e2 = edge(a.x, a.y, b.x, b.y, px, py);
      if (!(e0 > 0 || (e0 == 0 && t0)) || !(e1 > 0 || (e1 == 0 && t1)) || !(e2 > 0 || (e2 == 0 && t2))) continue;
      const float l0 = e0 * inv, l1 = e1 * inv, l2 = e2 * inv;
      float col[4], sc[3];
      for (int i = 0; i < 4; i++) col[i] = l0 * a.c[i] + l1 * b.c[i] + l2 * c.c[i];
      for (int i = 0; i < 3; i++) sc[i] = l0 * a.sc[i] + l1 * b.sc[i] + l2 * c.sc[i];
      fragment(x, y, l0 * a.z + l1 * b.z + l2 * c.z, l0 * a.iw + l1 * b.iw + l2 * c.iw, l0 * a.u + l1 * b.u + l2 * c.u, l0 * a.v + l1 * b.v + l2 * c.v, col, sc,
               l0 * a.fog + l1 * b.fog + l2 * c.fog);
    }
  }
}

void Ge::rect(const Vtx& a, const Vtx& b) {
  ++sprites;
  prof::Scope stage(prof::kGeSprite);
  if (a.x == b.x || a.y == b.y) return;
  const float x0 = std::min(a.x, b.x), x1 = std::max(a.x, b.x), y0 = std::min(a.y, b.y), y1 = std::max(a.y, b.y);
  const int ix0 = std::max(t_.sx1, static_cast<int>(std::ceil(x0 - 0.5f))), ix1 = std::min(t_.sx2, static_cast<int>(std::ceil(x1 - 0.5f))),
            iy0 = std::max(t_.sy1, static_cast<int>(std::ceil(y0 - 0.5f))), iy1 = std::min(t_.sy2, static_cast<int>(std::ceil(y1 - 0.5f)));
  const bool through = t_.through;
  const float au = through ? a.u : a.u / a.iw, av = through ? a.v : a.v / a.iw, bu = through ? b.u : b.u / b.iw, bv = through ? b.v : b.v / b.iw;
  const float du = (bu - au) / (b.x - a.x), dv = (bv - av) / (b.y - a.y);
  if (t_.tex) set_lod(std::max(std::fabs(du) * (through ? 1.0f : static_cast<float>(tex_.w)), std::fabs(dv) * (through ? 1.0f : static_cast<float>(tex_.h))));
  for (int y = iy0; y < iy1; y++) {
    const float v = av + (static_cast<float>(y) + 0.5f - a.y) * dv;
    for (int x = ix0; x < ix1; x++) {
      const float u = au + (static_cast<float>(x) + 0.5f - a.x) * du;
      fragment(x, y, b.z, 1.0f, u, v, b.c, b.sc, b.fog);
    }
  }
}

void Ge::line(const Vtx& a, const Vtx& b) {
  prof::Scope stage(prof::kGeOther);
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

void Ge::point(const Vtx& a) {
  prof::Scope stage(prof::kGeOther);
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
