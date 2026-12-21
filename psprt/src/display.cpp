// SPDX-License-Identifier: GPL-3.0-or-later
#include "psprt/display.hpp"

#include <cstring>

namespace psprt {

std::vector<u32> read_display(Machine& m, int& w, int& h) {
  w = 480;
  h = 272;
  std::vector<u32> out(static_cast<size_t>(w) * h, 0xff000000u);
  const u32 p = m.fb_addr & 0x3fffffffu;
  const u8* base = nullptr;
  if (p - kVramBase < 0x00800000u) base = m.vram.data() + ((p - kVramBase) & (kVramSize - 1));
  else if (p - kRamBase < kRamSize) base = m.ram.data() + (p - kRamBase);
  if (!base) return out;
  const unsigned bpp = m.fb_format == 3 ? 4 : 2;
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const size_t off = (static_cast<size_t>(y) * m.fb_stride + x) * bpp;
      if (base + off + bpp > m.vram.data() + m.vram.size() && p - kVramBase < 0x00800000u) continue;
      u32 r, g, bl;
      if (bpp == 4) {
        u32 v;
        std::memcpy(&v, base + off, 4);
        r = v & 255; g = (v >> 8) & 255; bl = (v >> 16) & 255;
      } else {
        u16 v;
        std::memcpy(&v, base + off, 2);
        switch (m.fb_format) {
          case 0: r = (v & 31) * 255 / 31; g = ((v >> 5) & 63) * 255 / 63; bl = ((v >> 11) & 31) * 255 / 31; break;
          case 1: r = (v & 31) * 255 / 31; g = ((v >> 5) & 31) * 255 / 31; bl = ((v >> 10) & 31) * 255 / 31; break;
          default: r = (v & 15) * 17; g = ((v >> 4) & 15) * 17; bl = ((v >> 8) & 15) * 17; break;
        }
      }
      out[static_cast<size_t>(y) * w + x] = 0xff000000u | (bl << 16) | (g << 8) | r;
    }
  return out;
}


}  // namespace psprt
