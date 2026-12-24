// SPDX-License-Identifier: GPL-3.0-or-later
// GS local memory addressing: the exact page / block / column swizzle of every pixel storage format, table driven. Shared by the
// rasterizer, texture fetch, image transfers, the display read circuits and the tests.
//
// Geometry (all formats): a page is 8 KiB = 32 blocks of 256 bytes; a block is 4 columns of 64 bytes.
//   PSMCT32/24, PSMZ32/24, T8H, T4HL, T4HH : page 64x32 px, block  8x 8 px (8 wide x 4 tall blocks per page)
//   PSMCT16/16S, PSMZ16/16S                : page 64x64 px, block 16x 8 px (4 wide x 8 tall)
//   PSMT8                                  : page 128x64 px, block 16x16 px (8 wide x 4 tall)
//   PSMT4                                  : page 128x128 px, block 32x16 px (4 wide x 8 tall)
// The block number inside a page comes from the per-format block tables, the position inside the block from the column layout.
// Buffer base pointers (`bp`) are counted in blocks (256 bytes); FBP/ZBP are therefore passed as FBP*32. `bw` is the buffer width in
// units of 64 pixels (for the 128-pixel-wide T8/T4 pages a page row holds (bw+1)/2 pages).
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace ps2rt {
namespace gsmem {

enum : int {
  kCT32 = 0x00, kCT24 = 0x01, kCT16 = 0x02, kCT16S = 0x0A,
  kT8 = 0x13, kT4 = 0x14, kT8H = 0x1B, kT4HL = 0x24, kT4HH = 0x2C,
  kZ32 = 0x30, kZ24 = 0x31, kZ16 = 0x32, kZ16S = 0x3A,
};

bool psm_valid(int psm);
// Bits one pixel occupies in an image-transfer stream (32, 24, 16, 8 or 4).
int psm_bits(int psm);

struct Fmt {
  int unit_bits;          // storage unit: 32, 16, 8 or 4 bits
  int pw_sh, ph_sh;       // log2 of the page size in pixels
  int bw_sh, bh_sh;       // log2 of the block size in pixels
  int grid_sh;            // log2 of blocks per page row
  int upb;                // storage units per block
  bool wide;              // 128-pixel pages (T8, T4)
  std::uint32_t cap_mask; // storage units in local memory minus one
  std::uint8_t blk[32];   // block number by (block_y << grid_sh) + block_x
  std::uint16_t col[512]; // unit offset inside a block by (y << bw_sh) + x
  const std::uint16_t* pix = nullptr;  // unit offset inside a page by (y << pw_sh) + x (y, x inside the page): block and column in one lookup
};
const Fmt& fmt_of(int psm);

// Index of the storage unit holding pixel (x, y), in units of the format (words for the 32-bit family, halfwords, bytes, nibbles).
inline std::uint32_t index_of(const Fmt& f, std::uint32_t bp, std::uint32_t bw, std::uint32_t x, std::uint32_t y) {
  std::uint32_t ppr = f.wide ? ((bw + 1) >> 1) : bw;
  if (ppr == 0) ppr = 1;
  std::uint32_t page = (y >> f.ph_sh) * ppr + (x >> f.pw_sh);
  std::uint32_t bx = (x & ((1u << f.pw_sh) - 1)) >> f.bw_sh;
  std::uint32_t by = (y & ((1u << f.ph_sh) - 1)) >> f.bh_sh;
  std::uint32_t block = f.blk[(by << f.grid_sh) + bx];
  std::uint32_t c = f.col[((y & ((1u << f.bh_sh) - 1)) << f.bw_sh) + (x & ((1u << f.bw_sh) - 1))];
  return static_cast<std::uint32_t>((static_cast<std::uint64_t>(bp) + page * 32u + block) * static_cast<std::uint64_t>(f.upb) + c) & f.cap_mask;
}

inline std::uint32_t pixel_index(int psm, std::uint32_t bp, std::uint32_t bw, std::uint32_t x, std::uint32_t y) {
  return index_of(fmt_of(psm), bp, bw, x, y);
}

// Calls fn(x, y, index) once for every pixel of the rectangle [x0, x1) x [y0, y1) of a buffer, page by page (rows of one page, then the
// next page of the row of pages), with the same `index` as index_of() but computed with one table lookup and an add per pixel: the way
// to walk a whole texture, surface or transfer area.
template <class Fn>
inline void for_each_index(const Fmt& f, std::uint32_t bp, std::uint32_t bw, std::uint32_t x0, std::uint32_t y0, std::uint32_t x1, std::uint32_t y1, Fn&& fn) {
  if (x1 <= x0 || y1 <= y0) return;
  std::uint32_t ppr = f.wide ? ((bw + 1) >> 1) : bw;
  if (ppr == 0) ppr = 1;
  const std::uint32_t pw = 1u << f.pw_sh, ph = 1u << f.ph_sh;
  for (std::uint32_t py = y0 >> f.ph_sh; py <= ((y1 - 1) >> f.ph_sh); ++py) {
    const std::uint32_t ya = py << f.ph_sh, ys = y0 > ya ? y0 : ya, ye = y1 < ya + ph ? y1 : ya + ph;
    for (std::uint32_t px = x0 >> f.pw_sh; px <= ((x1 - 1) >> f.pw_sh); ++px) {
      const std::uint32_t xa = px << f.pw_sh, xs = x0 > xa ? x0 : xa, xe = x1 < xa + pw ? x1 : xa + pw;
      const std::uint64_t base = (static_cast<std::uint64_t>(bp) + static_cast<std::uint64_t>(py * ppr + px) * 32u) * static_cast<std::uint64_t>(f.upb);
      for (std::uint32_t y = ys; y < ye; ++y) {
        const std::uint16_t* row = f.pix + ((y - ya) << f.pw_sh);
        for (std::uint32_t x = xs; x < xe; ++x) fn(x, y, static_cast<std::uint32_t>(base + row[x - xa]) & f.cap_mask);
      }
    }
  }
}

// Stores the raw value in the unit `i` of the format (see index_of): what write_pixel does once the unit is known.
inline void write_unit(std::uint8_t* vram, int psm, std::uint32_t i, std::uint32_t v) {
  auto rd32 = [](const std::uint8_t* p) { std::uint32_t r; std::memcpy(&r, p, 4); return r; };
  auto wr32 = [](std::uint8_t* p, std::uint32_t x) { std::memcpy(p, &x, 4); };
  std::uint8_t* p;
  switch (psm) {
    case kCT24: case kZ24:
      p = vram + static_cast<std::size_t>(i) * 4;
      wr32(p, (rd32(p) & 0xFF000000u) | (v & 0xFFFFFFu));
      break;
    case kCT16: case kCT16S: case kZ16: case kZ16S: {
      const std::uint16_t w = static_cast<std::uint16_t>(v);
      std::memcpy(vram + static_cast<std::size_t>(i) * 2, &w, 2);
      break;
    }
    case kT8: vram[i] = static_cast<std::uint8_t>(v); break;
    case kT4: {
      std::uint8_t& b = vram[i >> 1];
      const int sh = static_cast<int>(i & 1) * 4;
      b = static_cast<std::uint8_t>((b & ~(0xF << sh)) | ((v & 0xF) << sh));
      break;
    }
    case kT8H:
      p = vram + static_cast<std::size_t>(i) * 4;
      wr32(p, (rd32(p) & 0x00FFFFFFu) | ((v & 0xFFu) << 24));
      break;
    case kT4HL:
      p = vram + static_cast<std::size_t>(i) * 4;
      wr32(p, (rd32(p) & 0xF0FFFFFFu) | ((v & 0xFu) << 24));
      break;
    case kT4HH:
      p = vram + static_cast<std::size_t>(i) * 4;
      wr32(p, (rd32(p) & 0x0FFFFFFFu) | ((v & 0xFu) << 28));
      break;
    default: wr32(vram + static_cast<std::size_t>(i) * 4, v); break;
  }
}

// Raw pixel value of the format: 32 bits for CT32/Z32, 24 for CT24/Z24, 16, 8, 4; T8H is the top byte of the word, T4HL/T4HH its
// bits 24-27 / 28-31.
std::uint32_t read_pixel(const std::uint8_t* vram, int psm, std::uint32_t bp, std::uint32_t bw, std::uint32_t x, std::uint32_t y);
// Writes the raw value (truncated to the format); the 24-bit formats keep the top byte of the word, T8H/T4HL/T4HH keep the other bits.
void write_pixel(std::uint8_t* vram, int psm, std::uint32_t bp, std::uint32_t bw, std::uint32_t x, std::uint32_t y, std::uint32_t value);

}  // namespace gsmem
}  // namespace ps2rt
