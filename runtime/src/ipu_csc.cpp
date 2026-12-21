// SPDX-License-Identifier: GPL-3.0-or-later
// The IPU's colour-space converter (CSC command and the tail of IDEC) and the RGB32 packer (PACK command).
#include <cstring>

#include "ipu_impl.hpp"
#include "ps2rt/ipu.hpp"

namespace ps2rt {
namespace ipu_detail {

namespace {

// 4x4 ordered-dither offsets added to each 8-bit component before it is cut to 5 bits (the GS's default DIMX matrix).
constexpr int kDither[4][4] = {{-4, 0, -3, 1}, {2, -2, 3, -1}, {-3, 1, -4, 0}, {3, -1, 2, -2}};

int clamp8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }
// A negative value clamps to zero, so the shift never sees one.
int scale7(int v) {
  const int s = v < 0 ? 0 : (v >> 7);
  return s > 255 ? 255 : s;
}

u16 pack555(int r, int g, int b, bool a) {
  return static_cast<u16>((r >> 3) | ((g >> 3) << 5) | ((b >> 3) << 10) | (a ? 0x8000 : 0));
}

}  // namespace

// BT.601 limited-range YCbCr to RGB with 7-bit fixed-point factors (1.164 = 149/128, 1.596 = 204/128, 0.813 = 104/128,
// 0.391 = 50/128, 2.018 = 258/128), rounded by adding 64 before the shift:
//   R = (149*(Y-16) + 204*(Cr-128) + 64) >> 7
//   G = (149*(Y-16) - 104*(Cr-128) - 50*(Cb-128) + 64) >> 7
//   B = (149*(Y-16) + 258*(Cb-128) + 64) >> 7        each saturated to 0..255.
// Each chroma sample serves a 2x2 pixel block. Alpha of RGB32 is 0 when R, G and B are all below TH0, 0x40 when all are below TH1 and
// 0x80 otherwise (SETTH); the single alpha bit of RGB16 is the top bit of that value.
void csc_macroblock(const u8* y, const u8* cb, const u8* cr, const CscParams& p, u8* out) {
  for (int py = 0; py < 16; ++py) {
    for (int px = 0; px < 16; ++px) {
      const int yy = 149 * (y[py * 16 + px] - 16);
      const int u = cb[(py >> 1) * 8 + (px >> 1)] - 128, v = cr[(py >> 1) * 8 + (px >> 1)] - 128;
      int r = scale7(yy + 204 * v + 64), g = scale7(yy - 104 * v - 50 * u + 64), b = scale7(yy + 258 * u + 64);
      const unsigned thr0 = p.th0, thr1 = p.th1;
      const unsigned a = (static_cast<unsigned>(r) < thr0 && static_cast<unsigned>(g) < thr0 && static_cast<unsigned>(b) < thr0)   ? 0
                         : (static_cast<unsigned>(r) < thr1 && static_cast<unsigned>(g) < thr1 && static_cast<unsigned>(b) < thr1) ? 0x40
                                                                                                                                  : 0x80;
      if (p.rgb16) {
        if (p.dither) {
          const int d = kDither[py & 3][px & 3];
          r = clamp8(r + d);
          g = clamp8(g + d);
          b = clamp8(b + d);
        }
        const u16 w = pack555(r, g, b, (a & 0x80) != 0);
        std::memcpy(out + (py * 16 + px) * 2, &w, 2);
      } else {
        u8* o = out + (py * 16 + px) * 4;
        const u8 flip = p.sgn ? 0x80 : 0;
        o[0] = static_cast<u8>(r ^ flip);
        o[1] = static_cast<u8>(g ^ flip);
        o[2] = static_cast<u8>(b ^ flip);
        o[3] = static_cast<u8>(a);
      }
    }
  }
}

// PACK: 16x16 RGBA8888 pixels to RGBA5551 (components truncated to 5 bits, alpha bit = A bit 7) or, with `indx4`, to 4-bit indices of
// the closest entry of the 16-colour VQ table (squared distance over the 5-bit components, lowest index wins ties); two pixels per
// byte, the first in the low nibble. With `dither` the 4x4 offsets are added to the 8-bit components first.
void pack_macroblock(const u8* rgb32, bool indx4, bool dither, const u16* clut, u8* out) {
  if (indx4) std::memset(out, 0, 128);
  for (int py = 0; py < 16; ++py) {
    for (int px = 0; px < 16; ++px) {
      const u8* s = rgb32 + (py * 16 + px) * 4;
      int r = s[0], g = s[1], b = s[2];
      if (dither) {
        const int d = kDither[py & 3][px & 3];
        r = clamp8(r + d);
        g = clamp8(g + d);
        b = clamp8(b + d);
      }
      if (!indx4) {
        const u16 w = pack555(r, g, b, (s[3] & 0x80) != 0);
        std::memcpy(out + (py * 16 + px) * 2, &w, 2);
        continue;
      }
      const int r5 = r >> 3, g5 = g >> 3, b5 = b >> 3;
      int best = 0, best_d = 1 << 30;
      for (int i = 0; i < 16; ++i) {
        const int dr = r5 - (clut[i] & 31), dg = g5 - ((clut[i] >> 5) & 31), db = b5 - ((clut[i] >> 10) & 31);
        const int dist = dr * dr + dg * dg + db * db;
        if (dist < best_d) {
          best_d = dist;
          best = i;
        }
      }
      const int n = py * 16 + px;
      out[n >> 1] = static_cast<u8>(out[n >> 1] | (best << ((n & 1) * 4)));
    }
  }
}

}  // namespace ipu_detail

// CSC: MBC macroblocks of raw YCbCr (Y 256 bytes, Cb 64, Cr 64) from the stream become RGB32 or RGB16 in the output queue. A macroblock
// is converted as soon as its 384 bytes are present, so the command resumes between macroblocks.
bool Ipu::cmd_csc(u32 cmd) {
  ipu_detail::CscParams p;
  p.rgb16 = (cmd >> 27) & 1;
  p.dither = (cmd >> 26) & 1;
  p.th0 = th0_;
  p.th1 = th1_;
  const std::size_t out_bytes = p.rgb16 ? 512 : 1024;
  while (pend_mb_left_ > 0) {
    if (!ensure(384 * 8)) {
      return false;
    }
    u8 data[384];
    const s64 start = bitpos_;
    read_bytes(data, 384);
    const std::size_t at = out_.size();
    out_.resize(at + out_bytes);
    ipu_detail::csc_macroblock(data, data + 256, data + 320, p, out_.data() + at);
    stats_.out_qwords += out_bytes / 16;
    commit(static_cast<u64>(bitpos_ - start));
    --pend_mb_left_;
  }
  return true;
}

// PACK: MBC macroblocks of RGBA8888 (1024 bytes) become RGB16 (512 bytes) or 4-bit VQ indices (128 bytes).
bool Ipu::cmd_pack(u32 cmd) {
  const bool indx4 = (cmd >> 27) & 1, dither = (cmd >> 26) & 1;
  const std::size_t out_bytes = indx4 ? 128 : 512;
  while (pend_mb_left_ > 0) {
    if (!ensure(1024 * 8)) {
      return false;
    }
    u8 data[1024];
    const s64 start = bitpos_;
    read_bytes(data, 1024);
    const std::size_t at = out_.size();
    out_.resize(at + out_bytes);
    ipu_detail::pack_macroblock(data, indx4, dither, vq_clut_, out_.data() + at);
    stats_.out_qwords += out_bytes / 16;
    commit(static_cast<u64>(bitpos_ - start));
    --pend_mb_left_;
  }
  return true;
}

}  // namespace ps2rt
