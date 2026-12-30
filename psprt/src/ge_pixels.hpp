// SPDX-License-Identifier: GPL-3.0-or-later
// Pixel arithmetic of the software GE: the exact 8-bit multiply, the packing of 8888 colours into the 16-bit buffer formats, and the SSE2 row kernel of
// the plain composite (the colour is the texel or the vertex colour, no blending): same result as the scalar code in ge_raster.cpp, eight (16-bit
// buffers) or four (8888) pixels at a time. Without SSE2 (or with PSPRT_GE_SCALAR set) the kernel does nothing and the scalar code draws everything.
#pragma once
#include <cstring>

#include <cstdlib>

#include "psprt/types.hpp"

#if defined(__SSE2__) || defined(_M_X64)
#include <emmintrin.h>
#define PSPRT_GE_SSE2 1
#endif

namespace psprt::pix {

// (a * b + 127) / 255 for a, b in 0..255 (the division rounds, halves down), without the division: with t = a * b + 128 it is (t + (t >> 8)) >> 8.
// Exhaustively checked against the division for all 65 536 pairs (psprt_test_ge_pixels).
inline int mul255(int a, int b) {
  const unsigned t = static_cast<unsigned>(a) * static_cast<unsigned>(b) + 128u;
  return static_cast<int>((t + (t >> 8)) >> 8);
}

// A colour 0x00bbggrr packed into a 16-bit pixel without its alpha bits (F: 0 = 565, 1 = 5551, 2 = 4444), and the alpha bits of a stencil value.
template <int F> inline u32 pack_rgb(u32 c) {
  const u32 r = c & 255, g = (c >> 8) & 255, b = (c >> 16) & 255;
  if (F == 0) return (r >> 3) | (g >> 2) << 5 | (b >> 3) << 11;
  if (F == 1) return (r >> 3) | (g >> 3) << 5 | (b >> 3) << 10;
  return (r >> 4) | (g >> 4) << 4 | (b >> 4) << 8;
}
template <int F> inline u32 alpha_bits(u32 st) { return F == 1 ? (st >> 7) << 15 : F == 2 ? (st >> 4) << 12 : 0u; }

// The plain composite of a row: the colour of every pixel is the texel (tex) or the flat colour 0x00bbggrr, the alpha of the fragment is the texel's
// (alpha_from_texel) or `a`; the alpha and colour tests choose the pixels that are written; the alpha field of the buffer keeps its bits (keep_alpha) and
// takes alpha_set; the write mask `wmask` is the bits of the old pixel that stay (16 bit: the packed mask).
struct PlainOp {
  int fmt = 3;  // 0 565, 1 5551, 2 4444, 3 8888
  bool tex = false, alpha_from_texel = false;
  bool dbl = false;  // the texture function doubles the colour of the texel (saturating): the texel is read as min(2 c, 255) per colour channel
  u32 flat = 0;
  int a = 0;
  bool atest = false, ctest = false;
  u32 afunc = 0, cfunc = 0, cmask = 0, cref = 0;
  int amask = 0, aref = 0;
  u32 keep_alpha = 0, alpha_set = 0, wmask = 0;
};

inline bool simd_enabled() {
#ifdef PSPRT_GE_SSE2
  static const bool on = std::getenv("PSPRT_GE_SCALAR") == nullptr;
  return on;
#else
  return false;
#endif
}

#ifdef PSPRT_GE_SSE2
// Which pixels of four pass the alpha and colour tests (all ones per passing lane), from the texels (or the flat colour) t.
inline __m128i tests4(const PlainOp& o, __m128i t) {
  __m128i keep = _mm_set1_epi32(-1);
  const __m128i zero = _mm_setzero_si128(), ones = _mm_set1_epi32(-1);
  if (o.atest) {
    const __m128i al = o.alpha_from_texel ? _mm_srli_epi32(t, 24) : _mm_set1_epi32(o.a);
    const __m128i x = _mm_and_si128(al, _mm_set1_epi32(o.amask)), r = _mm_set1_epi32(o.aref);
    __m128i m;
    switch (o.afunc) {
      case 0: m = zero; break;
      case 1: m = ones; break;
      case 2: m = _mm_cmpeq_epi32(x, r); break;
      case 3: m = _mm_xor_si128(_mm_cmpeq_epi32(x, r), ones); break;
      case 4: m = _mm_cmplt_epi32(x, r); break;
      case 5: m = _mm_xor_si128(_mm_cmpgt_epi32(x, r), ones); break;
      case 6: m = _mm_cmpgt_epi32(x, r); break;
      default: m = _mm_xor_si128(_mm_cmplt_epi32(x, r), ones); break;
    }
    keep = _mm_and_si128(keep, m);
  }
  if (o.ctest) {
    const __m128i rgb = _mm_and_si128(t, _mm_set1_epi32(0x00ffffff));
    const __m128i eq = _mm_cmpeq_epi32(_mm_and_si128(_mm_xor_si128(rgb, _mm_set1_epi32(static_cast<int>(o.cref))), _mm_set1_epi32(static_cast<int>(o.cmask))), zero);
    if (o.cfunc == 0) keep = zero;
    else if (o.cfunc == 2) keep = _mm_and_si128(keep, eq);
    else if (o.cfunc == 3) keep = _mm_andnot_si128(eq, keep);
  }
  return keep;
}

// The colour channels doubled and clamped to 255, the alpha byte as it was.
inline __m128i double_rgb(__m128i t) { return _mm_or_si128(_mm_and_si128(_mm_adds_epu8(t, t), _mm_set1_epi32(0x00ffffff)), _mm_andnot_si128(_mm_set1_epi32(0x00ffffff), t)); }

template <int F> inline __m128i pack_rgb4(__m128i c) {
  auto m = [](int v) { return _mm_set1_epi32(v); };
  if (F == 0) return _mm_or_si128(_mm_or_si128(_mm_and_si128(_mm_srli_epi32(c, 3), m(0x1f)), _mm_and_si128(_mm_srli_epi32(c, 5), m(0x7e0))), _mm_and_si128(_mm_srli_epi32(c, 8), m(0xf800)));
  if (F == 1) return _mm_or_si128(_mm_or_si128(_mm_and_si128(_mm_srli_epi32(c, 3), m(0x1f)), _mm_and_si128(_mm_srli_epi32(c, 6), m(0x3e0))), _mm_and_si128(_mm_srli_epi32(c, 9), m(0x7c00)));
  return _mm_or_si128(_mm_or_si128(_mm_and_si128(_mm_srli_epi32(c, 4), m(0xf)), _mm_and_si128(_mm_srli_epi32(c, 8), m(0xf0))), _mm_and_si128(_mm_srli_epi32(c, 12), m(0xf00)));
}

// Four 32-bit lanes holding values 0..65535 as the 16-bit lanes of the low half of a register (the high half is the second argument's).
inline __m128i pack16(__m128i lo, __m128i hi) {
  return _mm_packs_epi32(_mm_srai_epi32(_mm_slli_epi32(lo, 16), 16), _mm_srai_epi32(_mm_slli_epi32(hi, 16), 16));
}

// Draws the first `n - n % 8` (16-bit buffers) or `n - n % 4` (8888) pixels of the row at fp; returns how many it drew.
template <int F> inline int plain_row_sse2(const PlainOp& o, u8* fp, const u32* texels, int n) {
  const __m128i vflat = _mm_set1_epi32(static_cast<int>(o.flat));
  const bool tests = o.atest || o.ctest;
  int i = 0;
  if (F == 3) {
    const __m128i keepa = _mm_set1_epi32(static_cast<int>(o.keep_alpha)), seta = _mm_set1_epi32(static_cast<int>(o.alpha_set)), wm = _mm_set1_epi32(static_cast<int>(o.wmask));
    const __m128i rgbm = _mm_set1_epi32(0x00ffffff);
    for (; i + 4 <= n; i += 4, fp += 16) {
      __m128i t = o.tex ? _mm_loadu_si128(reinterpret_cast<const __m128i*>(texels + i)) : vflat;
      if (o.dbl) t = double_rgb(t);
      const __m128i old = _mm_loadu_si128(reinterpret_cast<const __m128i*>(fp));
      const __m128i nw = _mm_or_si128(_mm_or_si128(_mm_and_si128(t, rgbm), seta), _mm_and_si128(old, keepa));
      __m128i res = _mm_or_si128(_mm_and_si128(old, wm), _mm_andnot_si128(wm, nw));
      if (tests) {
        const __m128i k = tests4(o, t);
        res = _mm_or_si128(_mm_and_si128(res, k), _mm_andnot_si128(k, old));
      }
      _mm_storeu_si128(reinterpret_cast<__m128i*>(fp), res);
    }
    return i;
  }
  const __m128i keepa = _mm_set1_epi16(static_cast<short>(o.keep_alpha)), seta = _mm_set1_epi16(static_cast<short>(o.alpha_set)), wm = _mm_set1_epi16(static_cast<short>(o.wmask));
  const __m128i pflat = pack16(pack_rgb4<F>(vflat), pack_rgb4<F>(vflat));
  for (; i + 8 <= n; i += 8, fp += 16) {
    __m128i t0 = vflat, t1 = vflat, p = pflat;
    if (o.tex) {
      t0 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(texels + i));
      t1 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(texels + i + 4));
      if (o.dbl) {
        t0 = double_rgb(t0);
        t1 = double_rgb(t1);
      }
      p = pack16(pack_rgb4<F>(t0), pack_rgb4<F>(t1));
    }
    const __m128i old = _mm_loadu_si128(reinterpret_cast<const __m128i*>(fp));
    const __m128i nw = _mm_or_si128(_mm_or_si128(p, seta), _mm_and_si128(old, keepa));
    __m128i res = _mm_or_si128(_mm_and_si128(old, wm), _mm_andnot_si128(wm, nw));
    if (tests) {
      const __m128i k = _mm_packs_epi32(tests4(o, t0), tests4(o, t1));
      res = _mm_or_si128(_mm_and_si128(res, k), _mm_andnot_si128(k, old));
    }
    _mm_storeu_si128(reinterpret_cast<__m128i*>(fp), res);
  }
  return i;
}
#endif

// Draws a row with the SIMD kernel, the last few pixels (less than a vector) through a small buffer of its own: a short row costs no scalar loop.
// Returns how many pixels it drew (all of them, or 0 when SIMD is off).
inline int plain_row(const PlainOp& o, u8* fp, const u32* texels, int n) {
#ifdef PSPRT_GE_SSE2
  if (!simd_enabled()) return 0;
  auto kernel = [&](u8* p, const u32* t, int cnt) {
    switch (o.fmt) {
      case 0: return plain_row_sse2<0>(o, p, t, cnt);
      case 1: return plain_row_sse2<1>(o, p, t, cnt);
      case 2: return plain_row_sse2<2>(o, p, t, cnt);
      default: return plain_row_sse2<3>(o, p, t, cnt);
    }
  };
  const int bpp = o.fmt == 3 ? 4 : 2, vec = o.fmt == 3 ? 4 : 8;
  const int done = kernel(fp, texels, n);
  const int rem = n - done;
  if (rem <= 0) return done;
  alignas(16) u8 buf[8 * 4] = {};
  u32 tex[8] = {};
  std::memcpy(buf, fp + done * bpp, static_cast<size_t>(rem) * static_cast<size_t>(bpp));
  if (o.tex) std::memcpy(tex, texels + done, static_cast<size_t>(rem) * 4);
  kernel(buf, tex, vec);
  std::memcpy(fp + done * bpp, buf, static_cast<size_t>(rem) * static_cast<size_t>(bpp));
  return n;
#else
  (void)o; (void)fp; (void)texels; (void)n;
  return 0;
#endif
}

}  // namespace psprt::pix
