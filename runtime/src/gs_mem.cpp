// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/gs_mem.hpp"

#include <cstring>
#include <vector>

namespace ps2rt {
namespace gsmem {
namespace {

const std::uint8_t kBlk32[32] = {0, 1, 4, 5, 16, 17, 20, 21, 2, 3, 6, 7, 18, 19, 22, 23,
                                 8, 9, 12, 13, 24, 25, 28, 29, 10, 11, 14, 15, 26, 27, 30, 31};
const std::uint8_t kBlk16[32] = {0, 2, 8, 10, 1, 3, 9, 11, 4, 6, 12, 14, 5, 7, 13, 15,
                                 16, 18, 24, 26, 17, 19, 25, 27, 20, 22, 28, 30, 21, 23, 29, 31};
const std::uint8_t kBlk16S[32] = {0, 2, 16, 18, 1, 3, 17, 19, 8, 10, 24, 26, 9, 11, 25, 27,
                                  4, 6, 20, 22, 5, 7, 21, 23, 12, 14, 28, 30, 13, 15, 29, 31};
const std::uint8_t kBlk32Z[32] = {24, 25, 28, 29, 8, 9, 12, 13, 26, 27, 30, 31, 10, 11, 14, 15,
                                  16, 17, 20, 21, 0, 1, 4, 5, 18, 19, 22, 23, 2, 3, 6, 7};
const std::uint8_t kBlk16Z[32] = {24, 26, 16, 18, 25, 27, 17, 19, 28, 30, 20, 22, 29, 31, 21, 23,
                                  8, 10, 0, 2, 9, 11, 1, 3, 12, 14, 4, 6, 13, 15, 5, 7};
const std::uint8_t kBlk16SZ[32] = {24, 26, 8, 10, 25, 27, 9, 11, 16, 18, 0, 2, 17, 19, 1, 3,
                                   28, 30, 12, 14, 29, 31, 13, 15, 20, 22, 4, 6, 21, 23, 5, 7};

// Unit offset inside one block. 32-bit: 8x8 px, a column is 8x2 px of 16 words. 16-bit: 16x8 px, a column is 16x2 px of 32 halfwords.
// 8-bit: 16x16 px, a column is 16x4 px of 64 bytes. 4-bit: 32x16 px, a column is 32x4 px of 128 nibbles. In the 8/4-bit columns the
// second row pair is shifted by four pixels and odd columns are shifted by four pixels again.
unsigned col32(unsigned x, unsigned y) { return (y >> 1) * 16 + (y & 1) * 2 + (x & 1) + (x >> 1) * 4; }
unsigned col16(unsigned x, unsigned y) {
  unsigned word = (y & 1) * 2 + (x & 1) + ((x >> 1) & 3) * 4;
  return (y >> 1) * 32 + word * 2 + (x >> 3);
}
unsigned col8(unsigned x, unsigned y) {
  unsigned c = y >> 2, yy = y & 3;
  unsigned xx = x ^ ((c & 1) ? 4u : 0u) ^ ((yy & 2) ? 4u : 0u);
  unsigned n = (xx & 1) * 4 + ((xx >> 1) & 1) * 16 + ((xx >> 2) & 1) * 32 + ((xx >> 3) & 1) * 2 + (yy & 1) * 8 + ((yy >> 1) & 1);
  return c * 64 + n;
}
unsigned col4(unsigned x, unsigned y) {
  unsigned c = y >> 2, yy = y & 3;
  unsigned xx = x ^ ((c & 1) ? 4u : 0u) ^ ((yy & 2) ? 4u : 0u);
  unsigned n = (xx & 1) * 8 + ((xx >> 1) & 1) * 32 + ((xx >> 2) & 1) * 64 + ((xx >> 3) & 1) * 2 + ((xx >> 4) & 1) * 4 + (yy & 1) * 16 +
               ((yy >> 1) & 1);
  return c * 128 + n;
}

struct Tables {
  Fmt f32, f32z, f16, f16s, f16z, f16sz, f8, f4;
  std::vector<std::uint16_t> pages[8];  // the page tables Fmt::pix points to
  Tables() {
    init(f32, 32, 6, 5, 3, 3, false, kBlk32);
    init(f32z, 32, 6, 5, 3, 3, false, kBlk32Z);
    init(f16, 16, 6, 6, 4, 3, false, kBlk16);
    init(f16s, 16, 6, 6, 4, 3, false, kBlk16S);
    init(f16z, 16, 6, 6, 4, 3, false, kBlk16Z);
    init(f16sz, 16, 6, 6, 4, 3, false, kBlk16SZ);
    init(f8, 8, 7, 6, 4, 4, true, kBlk32);
    init(f4, 4, 7, 7, 5, 4, true, kBlk16);
    Fmt* all[8] = {&f32, &f32z, &f16, &f16s, &f16z, &f16sz, &f8, &f4};
    for (int i = 0; i < 8; ++i) {
      Fmt& f = *all[i];
      std::vector<std::uint16_t>& t = pages[i];
      t.resize(static_cast<std::size_t>(1) << (f.pw_sh + f.ph_sh));
      for (unsigned y = 0; y < (1u << f.ph_sh); ++y)
        for (unsigned x = 0; x < (1u << f.pw_sh); ++x) {
          const unsigned bx = x >> f.bw_sh, by = y >> f.bh_sh;
          const unsigned block = f.blk[(by << f.grid_sh) + bx];
          const unsigned c = f.col[((y & ((1u << f.bh_sh) - 1)) << f.bw_sh) + (x & ((1u << f.bw_sh) - 1))];
          t[(static_cast<std::size_t>(y) << f.pw_sh) + x] = static_cast<std::uint16_t>(block * static_cast<unsigned>(f.upb) + c);
        }
      f.pix = t.data();
    }
  }
  static void init(Fmt& f, int bits, int pw, int ph, int bw, int bh, bool wide, const std::uint8_t* blk) {
    f.unit_bits = bits;
    f.pw_sh = pw;
    f.ph_sh = ph;
    f.bw_sh = bw;
    f.bh_sh = bh;
    f.grid_sh = pw - bw;
    f.upb = 2048 / bits;
    f.wide = wide;
    f.cap_mask = static_cast<std::uint32_t>(((4u << 20) * 8u / static_cast<unsigned>(bits)) - 1u);
    std::memcpy(f.blk, blk, 32);
    std::memset(f.col, 0, sizeof f.col);
    for (unsigned y = 0; y < (1u << bh); ++y)
      for (unsigned x = 0; x < (1u << bw); ++x) {
        unsigned v = bits == 32 ? col32(x, y) : bits == 16 ? col16(x, y) : bits == 8 ? col8(x, y) : col4(x, y);
        f.col[(y << bw) + x] = static_cast<std::uint16_t>(v);
      }
  }
};

const Tables& tables() {
  static const Tables t;
  return t;
}

inline std::uint32_t rd32(const std::uint8_t* p) { std::uint32_t v; std::memcpy(&v, p, 4); return v; }
inline std::uint32_t rd16(const std::uint8_t* p) { std::uint16_t v; std::memcpy(&v, p, 2); return v; }
inline void wr32(std::uint8_t* p, std::uint32_t v) { std::memcpy(p, &v, 4); }
inline void wr16(std::uint8_t* p, std::uint32_t v) { std::uint16_t w = static_cast<std::uint16_t>(v); std::memcpy(p, &w, 2); }

}  // namespace

bool psm_valid(int psm) {
  switch (psm) {
    case kCT32: case kCT24: case kCT16: case kCT16S: case kT8: case kT4: case kT8H: case kT4HL: case kT4HH:
    case kZ32: case kZ24: case kZ16: case kZ16S:
      return true;
    default:
      return false;
  }
}

int psm_bits(int psm) {
  switch (psm) {
    case kCT32: case kZ32: return 32;
    case kCT24: case kZ24: return 24;
    case kCT16: case kCT16S: case kZ16: case kZ16S: return 16;
    case kT8: case kT8H: return 8;
    default: return 4;
  }
}

const Fmt& fmt_of(int psm) {
  const Tables& t = tables();
  switch (psm) {
    case kCT16: return t.f16;
    case kCT16S: return t.f16s;
    case kZ16: return t.f16z;
    case kZ16S: return t.f16sz;
    case kZ32: case kZ24: return t.f32z;
    case kT8: return t.f8;
    case kT4: return t.f4;
    default: return t.f32;  // CT32, CT24, T8H, T4HL, T4HH and anything invalid
  }
}

std::uint32_t read_pixel(const std::uint8_t* vram, int psm, std::uint32_t bp, std::uint32_t bw, std::uint32_t x, std::uint32_t y) {
  const Fmt& f = fmt_of(psm);
  std::uint32_t i = index_of(f, bp, bw, x, y);
  switch (psm) {
    case kCT24: case kZ24: return rd32(vram + i * 4) & 0xFFFFFFu;
    case kCT16: case kCT16S: case kZ16: case kZ16S: return rd16(vram + i * 2);
    case kT8: return vram[i];
    case kT4: return (vram[i >> 1] >> ((i & 1) * 4)) & 0xF;
    case kT8H: return rd32(vram + i * 4) >> 24;
    case kT4HL: return (rd32(vram + i * 4) >> 24) & 0xF;
    case kT4HH: return rd32(vram + i * 4) >> 28;
    default: return rd32(vram + i * 4);
  }
}

void write_pixel(std::uint8_t* vram, int psm, std::uint32_t bp, std::uint32_t bw, std::uint32_t x, std::uint32_t y, std::uint32_t v) {
  const Fmt& f = fmt_of(psm);
  std::uint32_t i = index_of(f, bp, bw, x, y);
  std::uint8_t* p;
  switch (psm) {
    case kCT24: case kZ24:
      p = vram + i * 4;
      wr32(p, (rd32(p) & 0xFF000000u) | (v & 0xFFFFFFu));
      break;
    case kCT16: case kCT16S: case kZ16: case kZ16S: wr16(vram + i * 2, v); break;
    case kT8: vram[i] = static_cast<std::uint8_t>(v); break;
    case kT4: {
      std::uint8_t& b = vram[i >> 1];
      int sh = static_cast<int>(i & 1) * 4;
      b = static_cast<std::uint8_t>((b & ~(0xF << sh)) | ((v & 0xF) << sh));
      break;
    }
    case kT8H:
      p = vram + i * 4;
      wr32(p, (rd32(p) & 0x00FFFFFFu) | ((v & 0xFFu) << 24));
      break;
    case kT4HL:
      p = vram + i * 4;
      wr32(p, (rd32(p) & 0xF0FFFFFFu) | ((v & 0xFu) << 24));
      break;
    case kT4HH:
      p = vram + i * 4;
      wr32(p, (rd32(p) & 0x0FFFFFFFu) | ((v & 0xFu) << 28));
      break;
    default: wr32(vram + i * 4, v); break;
  }
}

}  // namespace gsmem
}  // namespace ps2rt
