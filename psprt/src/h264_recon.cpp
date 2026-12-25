// SPDX-License-Identifier: GPL-3.0-or-later
// H.264 pixel kernels: inverse transforms, intra prediction, motion compensation interpolation and the edge filters of the loop filter.
#include <cstdlib>
#include <algorithm>

#include "h264_internal.hpp"

namespace psprt::h264 {

namespace {

inline u8 clip8(int v) { return static_cast<u8>(v < 0 ? 0 : v > 255 ? 255 : v); }

}  // namespace

// ---------------------------------------------------------------------------------------------------------------------------------
// Transforms
// ---------------------------------------------------------------------------------------------------------------------------------
void idct4x4_add(u8* dst, int stride, s16* c) {
  int t[16];
  for (int i = 0; i < 4; ++i) {
    const s16* r = c + 4 * i;
    int e0 = r[0] + r[2], e1 = r[0] - r[2], e2 = (r[1] >> 1) - r[3], e3 = r[1] + (r[3] >> 1);
    t[4 * i + 0] = e0 + e3;
    t[4 * i + 1] = e1 + e2;
    t[4 * i + 2] = e1 - e2;
    t[4 * i + 3] = e0 - e3;
  }
  for (int j = 0; j < 4; ++j) {
    int e0 = t[j] + t[8 + j], e1 = t[j] - t[8 + j], e2 = (t[4 + j] >> 1) - t[12 + j], e3 = t[4 + j] + (t[12 + j] >> 1);
    u8* d = dst + j;
    d[0] = clip8(d[0] + ((e0 + e3 + 32) >> 6));
    d[stride] = clip8(d[stride] + ((e1 + e2 + 32) >> 6));
    d[2 * stride] = clip8(d[2 * stride] + ((e1 - e2 + 32) >> 6));
    d[3 * stride] = clip8(d[3 * stride] + ((e0 - e3 + 32) >> 6));
  }
  std::memset(c, 0, 16 * sizeof(s16));
}

void idct4x4_dc_add(u8* dst, int stride, s16* c) {
  int dc = (c[0] + 32) >> 6;
  c[0] = 0;
  for (int y = 0; y < 4; ++y)
    for (int x = 0; x < 4; ++x) dst[y * stride + x] = clip8(dst[y * stride + x] + dc);
}

void inv_luma_dc(const s32* c, int qp, int ls00, s16* out) {
  s32 t[16], f[16];
  for (int i = 0; i < 4; ++i) {
    const s32* r = c + 4 * i;
    s32 a = r[0] + r[1], b = r[0] - r[1], d = r[2] + r[3], e = r[2] - r[3];
    // rows of A = [1 1 1 1; 1 1 -1 -1; 1 -1 -1 1; 1 -1 1 -1] applied from the right (A is symmetric)
    t[4 * i + 0] = a + d;
    t[4 * i + 1] = a - d;
    t[4 * i + 2] = b - e;
    t[4 * i + 3] = b + e;
  }
  for (int j = 0; j < 4; ++j) {
    s32 a = t[j] + t[4 + j], b = t[j] - t[4 + j], d = t[8 + j] + t[12 + j], e = t[8 + j] - t[12 + j];
    f[j] = a + d;
    f[4 + j] = a - d;
    f[8 + j] = b - e;
    f[12 + j] = b + e;
  }
  int q6 = qp / 6;
  for (int i = 0; i < 16; ++i) {
    if (qp >= 36) {
      out[i] = static_cast<s16>(static_cast<s64>(f[i]) * ls00 * (1 << (q6 - 6)));
    } else {
      out[i] = static_cast<s16>((static_cast<s64>(f[i]) * ls00 + (1 << (5 - q6))) >> (6 - q6));
    }
  }
}

void inv_chroma_dc(const s32* c, int qpc, int ls00, s16* out) {
  s32 f[4] = {c[0] + c[1] + c[2] + c[3], c[0] - c[1] + c[2] - c[3], c[0] + c[1] - c[2] - c[3], c[0] - c[1] - c[2] + c[3]};
  int q6 = qpc / 6;
  for (int i = 0; i < 4; ++i) out[i] = static_cast<s16>((static_cast<s64>(f[i]) * ls00 * (1 << q6)) >> 5);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Intra prediction
// ---------------------------------------------------------------------------------------------------------------------------------
void intra4x4_pred(u8* dst, int stride, int mode, bool left, bool top, bool topright, bool topleft) {
  int t[8], l[4], tl;
  for (int i = 0; i < 4; ++i) t[i] = top ? dst[-stride + i] : 128;
  for (int i = 4; i < 8; ++i) t[i] = topright ? dst[-stride + i] : t[3];
  for (int i = 0; i < 4; ++i) l[i] = left ? dst[i * stride - 1] : 128;
  tl = topleft ? dst[-stride - 1] : 128;
  // p(x, y) for x == -1 or y == -1
  auto P = [&](int x, int y) -> int {
    if (y < 0) return x < 0 ? tl : t[x];
    return l[y];
  };
  u8 pr[4][4];
  switch (mode) {
    case 0:
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) pr[y][x] = static_cast<u8>(t[x]);
      break;
    case 1:
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) pr[y][x] = static_cast<u8>(l[y]);
      break;
    case 2: {
      int v;
      if (left && top) v = (t[0] + t[1] + t[2] + t[3] + l[0] + l[1] + l[2] + l[3] + 4) >> 3;
      else if (left) v = (l[0] + l[1] + l[2] + l[3] + 2) >> 2;
      else if (top) v = (t[0] + t[1] + t[2] + t[3] + 2) >> 2;
      else v = 128;
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) pr[y][x] = static_cast<u8>(v);
      break;
    }
    case 3:
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) {
          if (x == 3 && y == 3) pr[y][x] = static_cast<u8>((t[6] + 3 * t[7] + 2) >> 2);
          else pr[y][x] = static_cast<u8>((t[x + y] + 2 * t[x + y + 1] + t[x + y + 2] + 2) >> 2);
        }
      break;
    case 4: {
      int e[9] = {l[3], l[2], l[1], l[0], tl, t[0], t[1], t[2], t[3]};
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) {
          int d = x - y;
          pr[y][x] = static_cast<u8>((e[3 + d] + 2 * e[4 + d] + e[5 + d] + 2) >> 2);
        }
      break;
    }
    case 5:
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) {
          int z = 2 * x - y;
          int v;
          if (z >= 0 && (z & 1) == 0) v = (P(x - (y >> 1) - 1, -1) + P(x - (y >> 1), -1) + 1) >> 1;
          else if (z >= 0) v = (P(x - (y >> 1) - 2, -1) + 2 * P(x - (y >> 1) - 1, -1) + P(x - (y >> 1), -1) + 2) >> 2;
          else if (z == -1) v = (P(-1, 0) + 2 * P(-1, -1) + P(0, -1) + 2) >> 2;
          else v = (P(-1, y - 1) + 2 * P(-1, y - 2) + P(-1, y - 3) + 2) >> 2;
          pr[y][x] = static_cast<u8>(v);
        }
      break;
    case 6:
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) {
          int z = 2 * y - x;
          int v;
          if (z >= 0 && (z & 1) == 0) v = (P(-1, y - (x >> 1) - 1) + P(-1, y - (x >> 1)) + 1) >> 1;
          else if (z >= 0) v = (P(-1, y - (x >> 1) - 2) + 2 * P(-1, y - (x >> 1) - 1) + P(-1, y - (x >> 1)) + 2) >> 2;
          else if (z == -1) v = (P(-1, 0) + 2 * P(-1, -1) + P(0, -1) + 2) >> 2;
          else v = (P(x - 1, -1) + 2 * P(x - 2, -1) + P(x - 3, -1) + 2) >> 2;
          pr[y][x] = static_cast<u8>(v);
        }
      break;
    case 7:
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) {
          int i = x + (y >> 1);
          if ((y & 1) == 0) pr[y][x] = static_cast<u8>((t[i] + t[i + 1] + 1) >> 1);
          else pr[y][x] = static_cast<u8>((t[i] + 2 * t[i + 1] + t[i + 2] + 2) >> 2);
        }
      break;
    default:  // 8: horizontal-up
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) {
          int z = x + 2 * y;
          int i = y + (x >> 1);
          int v;
          if (z > 5) v = l[3];
          else if (z == 5) v = (l[2] + 3 * l[3] + 2) >> 2;
          else if ((z & 1) == 0) v = (l[i] + l[i + 1] + 1) >> 1;
          else v = (l[i] + 2 * l[i + 1] + l[i + 2] + 2) >> 2;
          pr[y][x] = static_cast<u8>(v);
        }
      break;
  }
  for (int y = 0; y < 4; ++y) std::memcpy(dst + y * stride, pr[y], 4);
}

void intra16x16_pred(u8* dst, int stride, int mode, bool left, bool top, bool topleft) {
  u8 t[16], l[16];
  u8 tl = topleft ? dst[-stride - 1] : 128;
  for (int i = 0; i < 16; ++i) {
    t[i] = top ? dst[-stride + i] : 128;
    l[i] = left ? dst[i * stride - 1] : 128;
  }
  switch (mode) {
    case 0:
      for (int y = 0; y < 16; ++y) std::memcpy(dst + y * stride, t, 16);
      break;
    case 1:
      for (int y = 0; y < 16; ++y) std::memset(dst + y * stride, l[y], 16);
      break;
    case 2: {
      int s = 0, v;
      if (left && top) {
        for (int i = 0; i < 16; ++i) s += t[i] + l[i];
        v = (s + 16) >> 5;
      } else if (left) {
        for (int i = 0; i < 16; ++i) s += l[i];
        v = (s + 8) >> 4;
      } else if (top) {
        for (int i = 0; i < 16; ++i) s += t[i];
        v = (s + 8) >> 4;
      } else {
        v = 128;
      }
      for (int y = 0; y < 16; ++y) std::memset(dst + y * stride, v, 16);
      break;
    }
    default: {
      int H = 0, V = 0;
      for (int i = 0; i < 8; ++i) {
        int a = t[8 + i], b = (6 - i) >= 0 ? t[6 - i] : tl;
        H += (i + 1) * (a - b);
        int c = l[8 + i], d = (6 - i) >= 0 ? l[6 - i] : tl;
        V += (i + 1) * (c - d);
      }
      int b = (5 * H + 32) >> 6, c = (5 * V + 32) >> 6, a = 16 * (l[15] + t[15]);
      for (int y = 0; y < 16; ++y)
        for (int x = 0; x < 16; ++x) dst[y * stride + x] = clip8((a + b * (x - 7) + c * (y - 7) + 16) >> 5);
      break;
    }
  }
}

void intra_chroma_pred(u8* dst, int stride, int mode, bool left, bool top, bool topleft) {
  u8 t[8], l[8];
  u8 tl = topleft ? dst[-stride - 1] : 128;
  for (int i = 0; i < 8; ++i) {
    t[i] = top ? dst[-stride + i] : 128;
    l[i] = left ? dst[i * stride - 1] : 128;
  }
  switch (mode) {
    case 0:  // DC, per 4x4 block
      for (int by = 0; by < 2; ++by)
        for (int bx = 0; bx < 2; ++bx) {
          int st = 0, sl = 0;
          for (int i = 0; i < 4; ++i) {
            st += t[bx * 4 + i];
            sl += l[by * 4 + i];
          }
          int v;
          bool diag = (bx == by);
          if (diag) {
            if (left && top) v = (st + sl + 4) >> 3;
            else if (left) v = (sl + 2) >> 2;
            else if (top) v = (st + 2) >> 2;
            else v = 128;
          } else if (bx > by) {  // top right block: prefers the top neighbours
            if (top) v = (st + 2) >> 2;
            else if (left) v = (sl + 2) >> 2;
            else v = 128;
          } else {  // bottom left: prefers the left neighbours
            if (left) v = (sl + 2) >> 2;
            else if (top) v = (st + 2) >> 2;
            else v = 128;
          }
          for (int y = 0; y < 4; ++y) std::memset(dst + (by * 4 + y) * stride + bx * 4, v, 4);
        }
      break;
    case 1:
      for (int y = 0; y < 8; ++y) std::memset(dst + y * stride, l[y], 8);
      break;
    case 2:
      for (int y = 0; y < 8; ++y) std::memcpy(dst + y * stride, t, 8);
      break;
    default: {
      int H = 0, V = 0;
      for (int i = 0; i < 4; ++i) {
        int a = t[4 + i], b = (2 - i) >= 0 ? t[2 - i] : tl;
        H += (i + 1) * (a - b);
        int c = l[4 + i], d = (2 - i) >= 0 ? l[2 - i] : tl;
        V += (i + 1) * (c - d);
      }
      int b = (34 * H + 32) >> 6, c = (34 * V + 32) >> 6, a = 16 * (l[7] + t[7]);
      for (int y = 0; y < 8; ++y)
        for (int x = 0; x < 8; ++x) dst[y * stride + x] = clip8((a + b * (x - 3) + c * (y - 3) + 16) >> 5);
      break;
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Motion compensation
// ---------------------------------------------------------------------------------------------------------------------------------
namespace {

constexpr int kWin = 24;  // stride of the edge-emulation window

inline int tap6(int a, int b, int c, int d, int e, int f) { return a - 5 * b + 20 * c + 20 * d - 5 * e + f; }

// horizontal half sample b at (x + 1/2, y) for a w x h block whose integer sample (0,0) is src[0]
void half_h(u8* out, int os, const u8* src, int ss, int w, int h) {
  for (int y = 0; y < h; ++y) {
    const u8* s = src + y * ss;
    for (int x = 0; x < w; ++x) out[y * os + x] = clip8((tap6(s[x - 2], s[x - 1], s[x], s[x + 1], s[x + 2], s[x + 3]) + 16) >> 5);
  }
}

void half_v(u8* out, int os, const u8* src, int ss, int w, int h) {
  for (int y = 0; y < h; ++y) {
    const u8* s = src + y * ss;
    for (int x = 0; x < w; ++x)
      out[y * os + x] = clip8((tap6(s[x - 2 * ss], s[x - ss], s[x], s[x + ss], s[x + 2 * ss], s[x + 3 * ss]) + 16) >> 5);
  }
}

void half_c(u8* out, int os, const u8* src, int ss, int w, int h) {
  int tmp[21 * 16];
  for (int y = 0; y < h + 5; ++y) {
    const u8* s = src + (y - 2) * ss;
    for (int x = 0; x < w; ++x) tmp[y * 16 + x] = tap6(s[x - 2], s[x - 1], s[x], s[x + 1], s[x + 2], s[x + 3]);
  }
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const int* t = tmp + (y + 2) * 16 + x;
      out[y * os + x] = clip8((tap6(t[-32], t[-16], t[0], t[16], t[32], t[48]) + 512) >> 10);
    }
}

inline void avg_into(u8* dst, int ds, const u8* a, int as, const u8* b, int bs, int w, int h) {
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) dst[y * ds + x] = static_cast<u8>((a[y * as + x] + b[y * bs + x] + 1) >> 1);
}

}  // namespace

namespace {

// Interpolation proper: src points at the integer sample of the block's top-left corner, with two samples of margin to the left and
// above and three to the right and below readable.
void mc_luma_core(u8* dst, int dstride, const u8* src, int ss, int fx, int fy, int w, int h) {
  if (fx == 0 && fy == 0) {
    for (int j = 0; j < h; ++j) std::memcpy(dst + j * dstride, src + j * ss, w);
    return;
  }
  u8 a[16 * 16], b[16 * 16];
  switch (fy * 4 + fx) {
    case 1:  // a
      half_h(a, 16, src, ss, w, h);
      avg_into(dst, dstride, src, ss, a, 16, w, h);
      break;
    case 2:
      half_h(dst, dstride, src, ss, w, h);
      break;
    case 3:  // c
      half_h(a, 16, src, ss, w, h);
      avg_into(dst, dstride, src + 1, ss, a, 16, w, h);
      break;
    case 4:  // d
      half_v(a, 16, src, ss, w, h);
      avg_into(dst, dstride, src, ss, a, 16, w, h);
      break;
    case 8:
      half_v(dst, dstride, src, ss, w, h);
      break;
    case 12:  // n
      half_v(a, 16, src, ss, w, h);
      avg_into(dst, dstride, src + ss, ss, a, 16, w, h);
      break;
    case 5:  // e = (b + h)
      half_h(a, 16, src, ss, w, h);
      half_v(b, 16, src, ss, w, h);
      avg_into(dst, dstride, a, 16, b, 16, w, h);
      break;
    case 7:  // g = (b + m)
      half_h(a, 16, src, ss, w, h);
      half_v(b, 16, src + 1, ss, w, h);
      avg_into(dst, dstride, a, 16, b, 16, w, h);
      break;
    case 13:  // p = (h + s)
      half_h(a, 16, src + ss, ss, w, h);
      half_v(b, 16, src, ss, w, h);
      avg_into(dst, dstride, a, 16, b, 16, w, h);
      break;
    case 15:  // r = (m + s)
      half_h(a, 16, src + ss, ss, w, h);
      half_v(b, 16, src + 1, ss, w, h);
      avg_into(dst, dstride, a, 16, b, 16, w, h);
      break;
    case 10:
      half_c(dst, dstride, src, ss, w, h);
      break;
    case 6:  // f = (b + j)
      half_c(a, 16, src, ss, w, h);
      half_h(b, 16, src, ss, w, h);
      avg_into(dst, dstride, a, 16, b, 16, w, h);
      break;
    case 14:  // q = (j + s)
      half_c(a, 16, src, ss, w, h);
      half_h(b, 16, src + ss, ss, w, h);
      avg_into(dst, dstride, a, 16, b, 16, w, h);
      break;
    case 9:  // i = (h + j)
      half_c(a, 16, src, ss, w, h);
      half_v(b, 16, src, ss, w, h);
      avg_into(dst, dstride, a, 16, b, 16, w, h);
      break;
    default:  // 11: k = (j + m)
      half_c(a, 16, src, ss, w, h);
      half_v(b, 16, src + 1, ss, w, h);
      avg_into(dst, dstride, a, 16, b, 16, w, h);
      break;
  }
}

}  // namespace

void mc_luma(u8* dst, int dstride, const u8* ref, int rstride, int rw, int rh, int x, int y, int fx, int fy, int w, int h) {
  if (x - 2 >= 0 && y - 2 >= 0 && x + w + 3 <= rw && y + h + 3 <= rh) {
    mc_luma_core(dst, dstride, ref + y * rstride + x, rstride, fx, fy, w, h);
    return;
  }
  u8 win[kWin * kWin] = {};
  for (int j = 0; j < h + 5; ++j) {
    int sy = std::clamp(y - 2 + j, 0, rh - 1);
    const u8* row = ref + sy * rstride;
    for (int i = 0; i < w + 5; ++i) win[j * kWin + i] = row[std::clamp(x - 2 + i, 0, rw - 1)];
  }
  mc_luma_core(dst, dstride, win + 2 * kWin + 2, kWin, fx, fy, w, h);
}

namespace {

void mc_chroma_core(u8* dst, int dstride, const u8* src, int ss, int fx, int fy, int w, int h) {
  int wa = (8 - fx) * (8 - fy), wb = fx * (8 - fy), wc = (8 - fx) * fy, wd = fx * fy;
  for (int j = 0; j < h; ++j) {
    const u8* s = src + j * ss;
    for (int i = 0; i < w; ++i) dst[j * dstride + i] = static_cast<u8>((wa * s[i] + wb * s[i + 1] + wc * s[i + ss] + wd * s[i + ss + 1] + 32) >> 6);
  }
}

}  // namespace

void mc_chroma(u8* dst, int dstride, const u8* ref, int rstride, int rw, int rh, int x, int y, int fx, int fy, int w, int h) {
  if (x >= 0 && y >= 0 && x + w + 1 <= rw && y + h + 1 <= rh) {
    mc_chroma_core(dst, dstride, ref + y * rstride + x, rstride, fx, fy, w, h);
    return;
  }
  u8 win[kWin * kWin] = {};
  for (int j = 0; j < h + 1; ++j) {
    int sy = std::clamp(y + j, 0, rh - 1);
    const u8* row = ref + sy * rstride;
    for (int i = 0; i < w + 1; ++i) win[j * kWin + i] = row[std::clamp(x + i, 0, rw - 1)];
  }
  mc_chroma_core(dst, dstride, win, kWin, fx, fy, w, h);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Deblocking
// ---------------------------------------------------------------------------------------------------------------------------------
void deblock_luma_line(u8* q, int step, int alpha, int beta, int bs, int tc0) {
  int p0 = q[-step], p1 = q[-2 * step], q0 = q[0], q1 = q[step];
  if (std::abs(p0 - q0) >= alpha || std::abs(p1 - p0) >= beta || std::abs(q1 - q0) >= beta) return;
  int p2 = q[-3 * step], q2 = q[2 * step];
  int ap = std::abs(p2 - p0), aq = std::abs(q2 - q0);
  if (bs < 4) {
    int tc = tc0 + (ap < beta) + (aq < beta);
    int delta = std::clamp(((q0 - p0) * 4 + (p1 - q1) + 4) >> 3, -tc, tc);
    q[-step] = clip8(p0 + delta);
    q[0] = clip8(q0 - delta);
    if (ap < beta) q[-2 * step] = static_cast<u8>(p1 + std::clamp((p2 + ((p0 + q0 + 1) >> 1) - (p1 << 1)) >> 1, -tc0, tc0));
    if (aq < beta) q[step] = static_cast<u8>(q1 + std::clamp((q2 + ((p0 + q0 + 1) >> 1) - (q1 << 1)) >> 1, -tc0, tc0));
    return;
  }
  bool small = std::abs(p0 - q0) < ((alpha >> 2) + 2);
  if (ap < beta && small) {
    int p3 = q[-4 * step];
    q[-step] = static_cast<u8>((p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3);
    q[-2 * step] = static_cast<u8>((p2 + p1 + p0 + q0 + 2) >> 2);
    q[-3 * step] = static_cast<u8>((2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3);
  } else {
    q[-step] = static_cast<u8>((2 * p1 + p0 + q1 + 2) >> 2);
  }
  if (aq < beta && small) {
    int q3 = q[3 * step];
    q[0] = static_cast<u8>((p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3);
    q[step] = static_cast<u8>((p0 + q0 + q1 + q2 + 2) >> 2);
    q[2 * step] = static_cast<u8>((2 * q3 + 3 * q2 + q1 + q0 + p0 + 4) >> 3);
  } else {
    q[0] = static_cast<u8>((2 * q1 + q0 + p1 + 2) >> 2);
  }
}

void deblock_chroma_line(u8* q, int step, int alpha, int beta, int bs, int tc0) {
  int p0 = q[-step], p1 = q[-2 * step], q0 = q[0], q1 = q[step];
  if (std::abs(p0 - q0) >= alpha || std::abs(p1 - p0) >= beta || std::abs(q1 - q0) >= beta) return;
  if (bs < 4) {
    int tc = tc0 + 1;
    int delta = std::clamp(((q0 - p0) * 4 + (p1 - q1) + 4) >> 3, -tc, tc);
    q[-step] = clip8(p0 + delta);
    q[0] = clip8(q0 - delta);
  } else {
    q[-step] = static_cast<u8>((2 * p1 + p0 + q1 + 2) >> 2);
    q[0] = static_cast<u8>((2 * q1 + q0 + p1 + 2) >> 2);
  }
}

}  // namespace psprt::h264
