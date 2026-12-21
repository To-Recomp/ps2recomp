// SPDX-License-Identifier: GPL-3.0-or-later
#include "gepng.hpp"

#include <vector>

namespace psprt {

namespace {
u32 crc_table[256];
bool crc_ready = false;
u32 crc32(const u8* p, size_t n, u32 crc = 0xffffffffu) {
  if (!crc_ready) {
    for (u32 i = 0; i < 256; ++i) {
      u32 c = i;
      for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xedb88320u ^ (c >> 1) : c >> 1;
      crc_table[i] = c;
    }
    crc_ready = true;
  }
  for (size_t i = 0; i < n; ++i) crc = crc_table[(crc ^ p[i]) & 255] ^ (crc >> 8);
  return crc;
}
void be32(std::vector<u8>& v, u32 x) { for (int s = 24; s >= 0; s -= 8) v.push_back(static_cast<u8>(x >> s)); }
void chunk(std::vector<u8>& out, const char* type, const std::vector<u8>& data) {
  be32(out, static_cast<u32>(data.size()));
  std::vector<u8> body(type, type + 4);
  body.insert(body.end(), data.begin(), data.end());
  out.insert(out.end(), body.begin(), body.end());
  be32(out, ~crc32(body.data(), body.size()));
}
}  // namespace

bool write_png_rgba(const std::string& path, u32 width, u32 height, const u8* rgba) {
  std::vector<u8> raw;
  raw.reserve((width * 4 + 1) * height);
  for (u32 y = 0; y < height; ++y) {
    raw.push_back(0);
    raw.insert(raw.end(), rgba + y * width * 4, rgba + (y + 1) * width * 4);
  }
  std::vector<u8> z = {0x78, 0x01};
  u32 a = 1, b = 0;
  for (u8 ch : raw) { a = (a + ch) % 65521; b = (b + a) % 65521; }
  for (size_t off = 0; off < raw.size();) {
    const size_t n = std::min<size_t>(65535, raw.size() - off);
    z.push_back(off + n >= raw.size() ? 1 : 0);
    z.push_back(static_cast<u8>(n & 255)); z.push_back(static_cast<u8>(n >> 8));
    z.push_back(static_cast<u8>(~n & 255)); z.push_back(static_cast<u8>((~n >> 8) & 255));
    z.insert(z.end(), raw.begin() + static_cast<std::ptrdiff_t>(off), raw.begin() + static_cast<std::ptrdiff_t>(off + n));
    off += n;
  }
  be32(z, (b << 16) | a);
  std::vector<u8> out = {0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a};
  std::vector<u8> ihdr;
  be32(ihdr, width); be32(ihdr, height);
  ihdr.push_back(8); ihdr.push_back(6); ihdr.push_back(0); ihdr.push_back(0); ihdr.push_back(0);
  chunk(out, "IHDR", ihdr);
  chunk(out, "IDAT", z);
  chunk(out, "IEND", {});
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  std::fwrite(out.data(), 1, out.size(), f);
  std::fclose(f);
  return true;
}

}  // namespace psprt
