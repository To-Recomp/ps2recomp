// SPDX-License-Identifier: GPL-3.0-or-later
// Unit tests of the GS and GIF with synthetic data only. Expected values are worked out by hand from the GS manual.
#include <atomic>
#include <chrono>
#include <thread>
#include <cstdint>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <set>
#include <vector>

#include "gs_pool.hpp"
#include "ps2rt/gif.hpp"
#include "ps2rt/gs.hpp"
#include "ps2rt/gs_mem.hpp"

using namespace ps2rt;
using u8 = std::uint8_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;

static int g_failures = 0;
#define CHECK(cond)                                                                       \
  do {                                                                                    \
    if (!(cond)) {                                                                        \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);       \
      ++g_failures;                                                                       \
    }                                                                                     \
  } while (0)
#define CHECK_EQ(a, b)                                                                                                       \
  do {                                                                                                                       \
    unsigned long long a_ = static_cast<unsigned long long>(a), b_ = static_cast<unsigned long long>(b);                     \
    if (a_ != b_) {                                                                                                          \
      std::fprintf(stderr, "%s:%d: %s == %s failed: 0x%llx vs 0x%llx\n", __FILE__, __LINE__, #a, #b, a_, b_);               \
      ++g_failures;                                                                                                          \
    }                                                                                                                        \
  } while (0)

namespace {

using namespace gsmem;

u32 C(u32 r, u32 g, u32 b, u32 a) { return r | (g << 8) | (b << 16) | (a << 24); }
u32 fbits(float f) { u32 u; std::memcpy(&u, &f, 4); return u; }
u64 V(double x, double y, u32 z = 0) {
  return (static_cast<u64>(static_cast<int>(x * 16)) & 0xFFFF) | ((static_cast<u64>(static_cast<int>(y * 16)) & 0xFFFF) << 16) | (static_cast<u64>(z) << 32);
}
u64 RGBAQ(u32 r, u32 g, u32 b, u32 a, float q = 1.0f) { return C(r, g, b, a) | (static_cast<u64>(fbits(q)) << 32); }
u64 UV(double u, double v) { return static_cast<u64>(u * 16) | (static_cast<u64>(v * 16) << 16); }
u64 SCISSOR(u32 x0, u32 x1, u32 y0, u32 y1) { return x0 | (static_cast<u64>(x1) << 16) | (static_cast<u64>(y0) << 32) | (static_cast<u64>(y1) << 48); }
u64 ALPHA(u32 a, u32 b, u32 c, u32 d, u32 fix) { return a | (b << 2) | (c << 4) | (d << 6) | (static_cast<u64>(fix) << 32); }
u64 TEST(u32 ate, u32 atst, u32 aref, u32 afail, u32 date, u32 datm, u32 zte, u32 ztst) {
  return ate | (atst << 1) | (aref << 4) | (afail << 12) | (date << 14) | (datm << 15) | (zte << 16) | (ztst << 17);
}
u64 TEX0(u32 tbp, u32 tbw, u32 psm, u32 tw, u32 th, u32 tcc, u32 tfx) {
  return tbp | (static_cast<u64>(tbw) << 14) | (static_cast<u64>(psm) << 20) | (static_cast<u64>(tw) << 26) | (static_cast<u64>(th) << 30) |
         (static_cast<u64>(tcc) << 34) | (static_cast<u64>(tfx) << 35);
}
u64 CLUTBITS(u32 cbp, u32 cpsm, u32 csm, u32 csa, u32 cld) {
  return (static_cast<u64>(cbp) << 37) | (static_cast<u64>(cpsm) << 51) | (static_cast<u64>(csm) << 55) | (static_cast<u64>(csa) << 56) | (static_cast<u64>(cld) << 61);
}
constexpr u64 P_POINT = 0, P_LINE = 1, P_LSTRIP = 2, P_TRI = 3, P_STRIP = 4, P_FAN = 5, P_SPRITE = 6;
constexpr u64 F_IIP = 1 << 3, F_TME = 1 << 4, F_FGE = 1 << 5, F_ABE = 1 << 6, F_FST = 1 << 8;

struct Rig {
  Gs gs;
  Gif gif;
  explicit Rig(bool pipelined = false) : gif(gs, pipelined) {}
  std::vector<u64> pend;

  void ad(u8 reg, u64 v) { pend.push_back(v); pend.push_back(reg); }
  void flush() {
    if (pend.empty()) return;
    std::vector<u64> p;
    p.push_back((pend.size() / 2) | (1ull << 15) | (1ull << 60));  // NLOOP, EOP, PACKED, NREG=1
    p.push_back(0xE);                                              // REGS = A+D
    p.insert(p.end(), pend.begin(), pend.end());
    gif.submit(3, reinterpret_cast<const u8*>(p.data()), p.size() / 2);
    pend.clear();
  }
  void image(const std::vector<u8>& bytes) {
    flush();
    std::size_t nq = (bytes.size() + 15) / 16;
    std::vector<u8> buf(16 + nq * 16, 0);
    u64 tag = nq | (1ull << 15) | (2ull << 58);
    std::memcpy(buf.data(), &tag, 8);
    std::memcpy(buf.data() + 16, bytes.data(), bytes.size());
    gif.submit(3, buf.data(), 1 + nq);
  }
  // 64x32 CT32 frame at FBP 0, Z32 buffer at ZBP 1, scissor 0..63 x 0..31, everything off.
  void setup(u32 psm = 0, u32 fbmsk = 0) {
    ad(0x4C, 0 | (1ull << 16) | (static_cast<u64>(psm) << 24) | (static_cast<u64>(fbmsk) << 32));
    ad(0x4E, 1);
    ad(0x18, 8 | (8ull << 32));  // half a pixel: the tests give coordinates of pixel corners, a vertex at an integer sits on a pixel centre
    ad(0x40, SCISSOR(0, 63, 0, 31));
    ad(0x47, TEST(0, 1, 0, 0, 0, 0, 1, 1));
    ad(0x46, 1);
    ad(0x1A, 1);
    flush();
  }
  void upload(int psm, u32 bp, u32 bw, u32 x, u32 y, u32 w, u32 h, const std::vector<u8>& bytes, u32 dir = 0) {
    ad(0x50, (static_cast<u64>(bp) << 32) | (static_cast<u64>(bw) << 48) | (static_cast<u64>(psm) << 56));
    ad(0x51, (static_cast<u64>(x) << 32) | (static_cast<u64>(y) << 48) | (static_cast<u64>(dir) << 59));
    ad(0x52, w | (static_cast<u64>(h) << 32));
    ad(0x53, 0);
    flush();
    image(bytes);
  }
  void upload32(u32 bp, u32 bw, u32 x, u32 y, u32 w, u32 h, const std::vector<u32>& px) {
    std::vector<u8> b(px.size() * 4);
    std::memcpy(b.data(), px.data(), b.size());
    upload(kCT32, bp, bw, x, y, w, h, b);
  }
  std::vector<u8> download(int psm, u32 bp, u32 bw, u32 x, u32 y, u32 w, u32 h, std::size_t nbytes) {
    ad(0x50, bp | (static_cast<u64>(bw) << 16) | (static_cast<u64>(psm) << 24));
    ad(0x51, x | (static_cast<u64>(y) << 16));
    ad(0x52, w | (static_cast<u64>(h) << 32));
    ad(0x53, 1);
    flush();
    std::vector<u8> out(nbytes);
    gs.read_image(out.data(), nbytes);
    return out;
  }
  u32 px(u32 x, u32 y) { return read_pixel(gs.vram(), kCT32, 0, 1, x, y); }
  void sprite(double x0, double y0, double x1, double y1, u32 rgba, u32 z = 0, u64 flags = 0) {
    ad(0x00, P_SPRITE | flags);
    ad(0x01, RGBAQ(rgba & 0xFF, (rgba >> 8) & 0xFF, (rgba >> 16) & 0xFF, rgba >> 24));
    ad(0x05, V(x0, y0, z));
    ad(0x05, V(x1, y1, z));
    flush();
  }
};

// ---------------------------------------------------------------------------------------------------------------------------------
// Local memory addressing

const int kAllPsm[] = {kCT32, kCT24, kCT16, kCT16S, kT8, kT4, kT8H, kT4HL, kT4HH, kZ32, kZ24, kZ16, kZ16S};

u32 unit_mask(int psm) {
  switch (psm_bits(psm)) {
    case 32: return 0xFFFFFFFFu;
    case 24: return 0xFFFFFFu;
    case 16: return 0xFFFFu;
    case 8: return 0xFFu;
    default: return 0xFu;
  }
}

void test_addressing() {
  // Hand-computed values from the documented block and column tables.
  CHECK_EQ(pixel_index(kCT32, 0, 1, 0, 0), 0);
  CHECK_EQ(pixel_index(kCT32, 0, 1, 1, 0), 1);
  CHECK_EQ(pixel_index(kCT32, 0, 1, 2, 0), 4);
  CHECK_EQ(pixel_index(kCT32, 0, 1, 0, 1), 2);
  CHECK_EQ(pixel_index(kCT32, 0, 1, 0, 2), 16);
  CHECK_EQ(pixel_index(kCT32, 0, 1, 8, 0), 64);        // block 1
  CHECK_EQ(pixel_index(kCT32, 0, 1, 16, 0), 4 * 64);   // block 4
  CHECK_EQ(pixel_index(kCT32, 0, 1, 0, 8), 2 * 64);    // block 2
  CHECK_EQ(pixel_index(kCT32, 0, 1, 63, 31), 2047);    // last word of the page
  CHECK_EQ(pixel_index(kCT32, 0, 1, 0, 32), 2048);     // next page row
  CHECK_EQ(pixel_index(kCT32, 0, 2, 64, 0), 2048);     // next page in the row
  CHECK_EQ(pixel_index(kCT32, 3, 1, 0, 0), 3 * 64);    // base pointer counts blocks
  CHECK_EQ(pixel_index(kCT24, 0, 1, 8, 0), 64);
  CHECK_EQ(pixel_index(kT8H, 0, 1, 0, 8), 128);
  CHECK_EQ(pixel_index(kZ32, 0, 1, 0, 0), 24 * 64);
  CHECK_EQ(pixel_index(kZ32, 0, 1, 8, 0), 25 * 64);
  CHECK_EQ(pixel_index(kZ32, 0, 1, 0, 24), 18 * 64);  // row 3 of the Z block table starts with 18
  CHECK_EQ(pixel_index(kCT16, 0, 1, 1, 0), 2);
  CHECK_EQ(pixel_index(kCT16, 0, 1, 8, 0), 1);         // right half of the first word
  CHECK_EQ(pixel_index(kCT16, 0, 1, 0, 1), 4);
  CHECK_EQ(pixel_index(kCT16, 0, 1, 16, 0), 2 * 128);
  CHECK_EQ(pixel_index(kCT16, 0, 1, 0, 8), 1 * 128);
  CHECK_EQ(pixel_index(kCT16, 0, 1, 32, 0), 8 * 128);
  CHECK_EQ(pixel_index(kCT16S, 0, 1, 16, 0), 2 * 128);
  CHECK_EQ(pixel_index(kCT16S, 0, 1, 0, 8), 1 * 128);
  CHECK_EQ(pixel_index(kCT16S, 0, 1, 32, 0), 16 * 128);
  CHECK_EQ(pixel_index(kZ16, 0, 1, 0, 0), 24 * 128);
  CHECK_EQ(pixel_index(kZ16S, 0, 1, 0, 0), 24 * 128);
  CHECK_EQ(pixel_index(kZ16S, 0, 1, 32, 0), 8 * 128);
  CHECK_EQ(pixel_index(kT8, 0, 1, 4, 0), 32);
  CHECK_EQ(pixel_index(kT8, 0, 1, 0, 1), 8);
  CHECK_EQ(pixel_index(kT8, 0, 1, 0, 2), 33);
  CHECK_EQ(pixel_index(kT8, 0, 1, 16, 0), 256);
  CHECK_EQ(pixel_index(kT8, 0, 1, 0, 16), 2 * 256);
  CHECK_EQ(pixel_index(kT8, 0, 2, 0, 64), 8192);       // 128-pixel pages: bw 2 is one page per row
  CHECK_EQ(pixel_index(kT4, 0, 1, 1, 0), 8);
  CHECK_EQ(pixel_index(kT4, 0, 1, 4, 0), 64);
  CHECK_EQ(pixel_index(kT4, 0, 1, 0, 2), 65);
  CHECK_EQ(pixel_index(kT4, 0, 1, 32, 0), 2 * 512);
  CHECK_EQ(pixel_index(kT4, 0, 1, 0, 16), 1 * 512);

  // Every format: all pixels of two page rows map to distinct units, each page stays inside its 8 KiB, read/write round trips and the
  // unit range of a page is exactly the page.
  for (int psm : kAllPsm) {
    std::vector<u8> vram(4u << 20, 0);
    const Fmt& f = fmt_of(psm);
    const u32 w = 128, h = 128, bw = 2;
    std::set<u32> seen;
    bool pages_ok = true;
    const u32 units_per_page = static_cast<u32>(f.upb) * 32;
    for (u32 y = 0; y < h; ++y)
      for (u32 x = 0; x < w; ++x) {
        u32 i = pixel_index(psm, 0, bw, x, y);
        seen.insert(i);
        u32 ppr = f.wide ? 1 : 2;  // pages per row at bw=2
        u32 page = (y >> f.ph_sh) * ppr + (x >> f.pw_sh);
        if (i / units_per_page != page) pages_ok = false;
      }
    CHECK_EQ(seen.size(), w * h);
    CHECK(pages_ok);
    u32 m = unit_mask(psm);
    for (u32 y = 0; y < h; ++y)
      for (u32 x = 0; x < w; ++x) write_pixel(vram.data(), psm, 0, bw, x, y, (x * 7 + y * 13 + 1) * 2654435761u);
    bool ok = true;
    for (u32 y = 0; y < h; ++y)
      for (u32 x = 0; x < w; ++x)
        if (read_pixel(vram.data(), psm, 0, bw, x, y) != (((x * 7 + y * 13 + 1) * 2654435761u) & m)) ok = false;
    CHECK(ok);
  }
  // T4 nibble placement: pixel (1,0) is the high nibble of byte 4 (unit 8 = nibble 8 -> byte 4 low? unit 8 is even -> low nibble).
  {
    std::vector<u8> vram(4u << 20, 0);
    write_pixel(vram.data(), kT4, 0, 1, 1, 0, 0xA);
    CHECK_EQ(vram[4], 0x0A);
    write_pixel(vram.data(), kT4, 0, 1, 0, 2, 0x5);  // unit 65: byte 32, high nibble
    CHECK_EQ(vram[32], 0x50);
    // 24-bit write keeps the top byte; T8H touches only the top byte
    write_pixel(vram.data(), kCT32, 0, 1, 0, 0, 0xAABBCCDDu);
    write_pixel(vram.data(), kCT24, 0, 1, 0, 0, 0x112233u);
    CHECK_EQ(read_pixel(vram.data(), kCT32, 0, 1, 0, 0), 0xAA112233u);
    write_pixel(vram.data(), kT8H, 0, 1, 0, 0, 0x77);
    CHECK_EQ(read_pixel(vram.data(), kCT32, 0, 1, 0, 0), 0x77112233u);
    write_pixel(vram.data(), kT4HL, 0, 1, 0, 0, 0x5);
    CHECK_EQ(read_pixel(vram.data(), kCT32, 0, 1, 0, 0), 0x75112233u);
    write_pixel(vram.data(), kT4HH, 0, 1, 0, 0, 0xC);
    CHECK_EQ(read_pixel(vram.data(), kCT32, 0, 1, 0, 0), 0xC5112233u);
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Image transfers

void test_transfers() {
  for (int psm : kAllPsm) {
    Rig r;
    const u32 x0 = 3, y0 = 2, w = 5, h = 3;
    const int bits = psm_bits(psm);
    const std::size_t nbytes = (w * h * bits + 7) / 8;
    std::vector<u8> data(nbytes);
    u32 s = 12345u + static_cast<u32>(psm);
    for (auto& b : data) { s = s * 1664525u + 1013904223u; b = static_cast<u8>(s >> 24); }
    r.upload(psm, 0, 2, x0, y0, w, h, data);
    std::vector<u8> back = r.download(psm, 0, 2, x0, y0, w, h, nbytes);
    bool same = true;
    for (std::size_t i = 0; i < nbytes; ++i) {
      u8 mask = (bits == 4 && (w * h) % 2 == 1 && i == nbytes - 1) ? 0x0F : 0xFF;
      if ((back[i] & mask) != (data[i] & mask)) same = false;
    }
    CHECK(same);
    // nothing outside the rectangle is touched
    CHECK_EQ(read_pixel(r.gs.vram(), psm, 0, 2, x0 - 1, y0), 0);
    CHECK_EQ(read_pixel(r.gs.vram(), psm, 0, 2, x0 + w, y0), 0);
    CHECK_EQ(read_pixel(r.gs.vram(), psm, 0, 2, x0, y0 + h), 0);
    // reading in two pieces equals reading at once
    Rig r2;
    r2.upload(psm, 0, 2, x0, y0, w, h, data);
    r2.ad(0x50, 0 | (2ull << 16) | (static_cast<u64>(psm) << 24));
    r2.ad(0x51, x0 | (static_cast<u64>(y0) << 16));
    r2.ad(0x52, w | (static_cast<u64>(h) << 32));
    r2.ad(0x53, 1);
    r2.flush();
    std::vector<u8> a(nbytes);
    std::size_t first = nbytes / 3;
    r2.gs.read_image(a.data(), first);
    r2.gs.read_image(a.data() + first, nbytes - first);
    CHECK(a == back);
  }
  {  // direction RLTB: the first pixel goes to the right of the rectangle
    Rig r;
    r.upload32(0, 1, 0, 0, 2, 2, {0x11, 0x22, 0x33, 0x44});
    Rig q;
    q.upload(kCT32, 0, 1, 0, 0, 2, 2, std::vector<u8>{0x11, 0, 0, 0, 0x22, 0, 0, 0, 0x33, 0, 0, 0, 0x44, 0, 0, 0}, 2);
    CHECK_EQ(q.px(1, 0), 0x11);
    CHECK_EQ(q.px(0, 0), 0x22);
    CHECK_EQ(q.px(1, 1), 0x33);
    CHECK_EQ(q.px(0, 1), 0x44);
    CHECK_EQ(r.px(0, 0), 0x11);
    CHECK_EQ(r.px(1, 0), 0x22);
    CHECK_EQ(r.px(0, 1), 0x33);
    Rig b;  // LRBT
    b.upload(kCT32, 0, 1, 0, 0, 2, 2, std::vector<u8>{0x11, 0, 0, 0, 0x22, 0, 0, 0, 0x33, 0, 0, 0, 0x44, 0, 0, 0}, 1);
    CHECK_EQ(b.px(0, 1), 0x11);
    CHECK_EQ(b.px(1, 1), 0x22);
    CHECK_EQ(b.px(0, 0), 0x33);
  }
  {  // local to local, same format, with source and destination offsets and different bases
    Rig r;
    std::vector<u32> src;
    for (u32 i = 0; i < 15; ++i) src.push_back(0xA0000000u + i);
    r.upload32(0x100, 1, 1, 1, 5, 3, src);
    r.ad(0x50, 0x100ull | (1ull << 16) | (static_cast<u64>(kCT32) << 24) | (0x200ull << 32) | (1ull << 48) | (static_cast<u64>(kCT32) << 56));
    r.ad(0x51, 1ull | (1ull << 16) | (8ull << 32) | (4ull << 48));
    r.ad(0x52, 5ull | (3ull << 32));
    r.ad(0x53, 2);
    r.flush();
    bool ok = true;
    for (u32 y = 0; y < 3; ++y)
      for (u32 x = 0; x < 5; ++x)
        if (read_pixel(r.gs.vram(), kCT32, 0x200, 1, 8 + x, 4 + y) != 0xA0000000u + y * 5 + x) ok = false;
    CHECK(ok);
    CHECK_EQ(read_pixel(r.gs.vram(), kCT32, 0x200, 1, 7, 4), 0);
    CHECK_EQ(read_pixel(r.gs.vram(), kCT32, 0x200, 1, 13, 4), 0);
    // CT32 -> CT16 keeps the low 16 bits of each pixel
    Rig c;
    c.upload32(0, 1, 0, 0, 2, 1, {0x1234ABCDu, 0x99998765u});
    c.ad(0x50, 0ull | (1ull << 16) | (static_cast<u64>(kCT32) << 24) | (0x40ull << 32) | (1ull << 48) | (static_cast<u64>(kCT16) << 56));
    c.ad(0x51, 0);
    c.ad(0x52, 2ull | (1ull << 32));
    c.ad(0x53, 2);
    c.flush();
    CHECK_EQ(read_pixel(c.gs.vram(), kCT16, 0x40, 1, 0, 0), 0xABCD);
    CHECK_EQ(read_pixel(c.gs.vram(), kCT16, 0x40, 1, 1, 0), 0x8765);
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Rasterization


// Host to local transfers in every format and direction, delivered in pieces that split pixels (24 bit pixels, nibbles): local memory
// must come out as a plain pixel-by-pixel write_pixel at the position of each pixel of the rectangle gives it.
void test_transfer_stream() {
  for (int psm : kAllPsm)
    for (u32 dir = 0; dir < 4; ++dir) {
      const u32 bp = 64, bw = 3, x0 = 5, y0 = 3, w = 70, h = 37;
      const int bits = psm_bits(psm);
      const std::size_t nbytes = (static_cast<std::size_t>(w) * h * bits + 7) / 8;
      std::vector<u8> data(nbytes);
      u32 s = 777u + static_cast<u32>(psm) * 31u + dir;
      for (auto& b : data) { s = s * 1664525u + 1013904223u; b = static_cast<u8>(s >> 24); }
      Rig r;
      r.ad(0x50, (static_cast<u64>(bp) << 32) | (static_cast<u64>(bw) << 48) | (static_cast<u64>(psm) << 56));
      r.ad(0x51, (static_cast<u64>(x0) << 32) | (static_cast<u64>(y0) << 48) | (static_cast<u64>(dir) << 59));
      r.ad(0x52, w | (static_cast<u64>(h) << 32));
      r.ad(0x53, 0);
      r.flush();
      const std::size_t first = ((nbytes / 16) / 3) * 16;
      r.image(std::vector<u8>(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(first)));
      r.image(std::vector<u8>(data.begin() + static_cast<std::ptrdiff_t>(first), data.end()));
      std::vector<u8> ref(4u << 20, 0);
      std::size_t pos = 0;
      for (u32 i = 0; i < w * h; ++i) {
        u32 raw = 0;
        if (bits == 4) raw = (data[i / 2] >> ((i & 1) * 4)) & 0xF;
        else {
          for (int k = 0; k < bits / 8; ++k) raw |= static_cast<u32>(data[pos + static_cast<std::size_t>(k)]) << (8 * k);
          pos += static_cast<std::size_t>(bits / 8);
        }
        const u32 ix = i % w, iy = i / w;
        write_pixel(ref.data(), psm, bp, bw, x0 + ((dir & 2) ? w - 1 - ix : ix), y0 + ((dir & 1) ? h - 1 - iy : iy), raw);
      }
      const u8* mem = r.gs.vram();
      u64 bad = 0;
      for (std::size_t i = 0; i < ref.size(); ++i) bad += mem[i] != ref[i];
      CHECK_EQ(bad, 0);
    }
}

void test_flat_triangle() {
  for (int order = 0; order < 2; ++order) {
    Rig r;
    r.setup();
    r.ad(0x40, SCISSOR(0, 7, 0, 7));
    r.ad(0x00, P_TRI);
    r.ad(0x01, RGBAQ(200, 100, 50, 0x80));
    r.ad(0x05, V(1, 1));
    r.ad(0x05, order ? V(1, 7) : V(7, 1));
    r.ad(0x05, order ? V(7, 1) : V(1, 7));
    r.flush();
    int count = 0;
    bool ok = true;
    for (int y = 0; y < 10; ++y)
      for (int x = 0; x < 10; ++x) {
        bool in = x >= 1 && y >= 1 && x + y <= 6;  // centres strictly inside; the hypotenuse x+y=7 centres lie on the edge (bottom/right: excluded)
        u32 v = r.px(x, y);
        if (in) ++count;
        if (v != (in ? C(200, 100, 50, 0x80) : 0u)) ok = false;
      }
    CHECK(ok);
    CHECK_EQ(count, 15);
  }
  {  // vertices on pixel centres: left and top edges are inside, right and bottom edges are outside
    Rig r;
    r.setup();
    r.ad(0x00, P_TRI);
    r.ad(0x01, RGBAQ(1, 2, 3, 0x80));
    r.ad(0x05, V(1.5, 1.5));
    r.ad(0x05, V(4.5, 1.5));
    r.ad(0x05, V(1.5, 4.5));
    r.flush();
    int count = 0;
    bool ok = true;
    for (int y = 0; y < 8; ++y)
      for (int x = 0; x < 8; ++x) {
        bool in = x >= 1 && y >= 1 && x + y <= 4;
        count += in;
        if (r.px(x, y) != (in ? C(1, 2, 3, 0x80) : 0u)) ok = false;
      }
    CHECK(ok);
    CHECK_EQ(count, 6);
  }
  {  // scissor clips to inclusive bounds
    Rig r;
    r.setup();
    r.ad(0x40, SCISSOR(2, 3, 0, 3));
    r.ad(0x00, P_TRI);
    r.ad(0x01, RGBAQ(9, 9, 9, 9));
    r.ad(0x05, V(1, 1));
    r.ad(0x05, V(7, 1));
    r.ad(0x05, V(1, 7));
    r.flush();
    bool ok = true;
    for (int y = 0; y < 10; ++y)
      for (int x = 0; x < 10; ++x) {
        bool in = x >= 2 && x <= 3 && y >= 1 && y <= 3 && x + y <= 6;
        if (r.px(x, y) != (in ? C(9, 9, 9, 9) : 0u)) ok = false;
      }
    CHECK(ok);
  }
  {  // a vertex at an integer coordinate is the centre of a pixel: a sprite from 0 to 63.5 covers 64 columns (tiles laid out
     // side by side leave no seam) and one from 2 to 4.5 covers pixels 2, 3 and 4
    Rig r;
    r.setup();
    r.ad(0x18, 0);
    r.ad(0x00, P_SPRITE);
    r.ad(0x01, RGBAQ(5, 6, 7, 8));
    r.ad(0x05, V(2, 1));
    r.ad(0x05, V(4.5, 2.5));
    r.flush();
    CHECK_EQ(r.px(1, 1), 0);
    CHECK_EQ(r.px(2, 1), C(5, 6, 7, 8));
    CHECK_EQ(r.px(4, 2), C(5, 6, 7, 8));
    CHECK_EQ(r.px(5, 2), 0);
    CHECK_EQ(r.px(4, 3), 0);
  }
  {  // XYOFFSET is subtracted
    Rig r;
    r.setup();
    r.ad(0x18, static_cast<u64>(100 * 16 + 8) | (static_cast<u64>(50 * 16 + 8) << 32));
    r.ad(0x00, P_SPRITE);
    r.ad(0x01, RGBAQ(5, 6, 7, 8));
    r.ad(0x05, V(103, 52));
    r.ad(0x05, V(105, 54));
    r.flush();
    CHECK_EQ(r.px(3, 2), C(5, 6, 7, 8));
    CHECK_EQ(r.px(4, 3), C(5, 6, 7, 8));
    CHECK_EQ(r.px(5, 3), 0);
    CHECK_EQ(r.px(4, 4), 0);
  }
}

void test_gouraud() {
  Rig r;
  r.setup();
  r.ad(0x40, SCISSOR(0, 15, 0, 15));
  r.ad(0x00, P_TRI | F_IIP);
  r.ad(0x01, RGBAQ(0, 0, 0, 0x80));
  r.ad(0x05, V(0, 0));
  r.ad(0x01, RGBAQ(240, 0, 0, 0x80));
  r.ad(0x05, V(8, 0));
  r.ad(0x01, RGBAQ(0, 160, 0, 0x80));
  r.ad(0x05, V(0, 8));
  r.flush();
  // R = 30 * cx, G = 20 * cy at the pixel centre
  CHECK_EQ(r.px(0, 0), C(15, 10, 0, 0x80));
  CHECK_EQ(r.px(3, 2), C(105, 50, 0, 0x80));
  CHECK_EQ(r.px(6, 0), C(195, 10, 0, 0x80));
  CHECK_EQ(r.px(0, 6), C(15, 130, 0, 0x80));
  CHECK_EQ(r.px(7, 7), 0);  // outside
  Rig f;                    // flat: colour of the last vertex
  f.setup();
  f.ad(0x00, P_TRI);
  f.ad(0x01, RGBAQ(0, 0, 0, 0x80));
  f.ad(0x05, V(0, 0));
  f.ad(0x01, RGBAQ(240, 0, 0, 0x80));
  f.ad(0x05, V(8, 0));
  f.ad(0x01, RGBAQ(0, 160, 0, 0x80));
  f.ad(0x05, V(0, 8));
  f.flush();
  CHECK_EQ(f.px(3, 2), C(0, 160, 0, 0x80));
  CHECK_EQ(f.px(0, 0), C(0, 160, 0, 0x80));
}

void test_strips() {
  // additive blend of 10 per draw: a pixel covered twice would read 20, a hole 0.
  for (int kind = 0; kind < 3; ++kind) {
    Rig r;
    r.setup();
    r.ad(0x42, ALPHA(0, 2, 0, 1, 0));
    r.ad(0x00, (kind == 0 ? P_STRIP : (kind == 1 ? P_FAN : P_TRI)) | F_ABE);
    r.ad(0x01, RGBAQ(10, 10, 10, 0x80));
    if (kind == 0) {
      r.ad(0x05, V(0, 0)); r.ad(0x05, V(4, 0)); r.ad(0x05, V(0, 4)); r.ad(0x05, V(4, 4));
    } else if (kind == 1) {
      r.ad(0x05, V(0, 0)); r.ad(0x05, V(4, 0)); r.ad(0x05, V(4, 4)); r.ad(0x05, V(0, 4));
    } else {
      r.ad(0x05, V(0, 0)); r.ad(0x05, V(4, 0)); r.ad(0x05, V(4, 4));
      r.ad(0x05, V(0, 0)); r.ad(0x05, V(4, 4)); r.ad(0x05, V(0, 4));
    }
    r.flush();
    bool ok = true;
    for (int y = 0; y < 6; ++y)
      for (int x = 0; x < 6; ++x)
        if (r.px(x, y) != ((x < 4 && y < 4) ? C(10, 10, 10, 0x80) : 0u)) ok = false;
    CHECK(ok);
  }
}

void test_sprite_line_point() {
  Rig r;
  r.setup();
  r.sprite(2, 2, 6, 5, C(10, 20, 30, 0x80));
  bool ok = true;
  for (int y = 0; y < 8; ++y)
    for (int x = 0; x < 8; ++x) {
      bool in = x >= 2 && x <= 5 && y >= 2 && y <= 4;
      if (r.px(x, y) != (in ? C(10, 20, 30, 0x80) : 0u)) ok = false;
    }
  CHECK(ok);
  Rig h;  // half-pixel coordinates: centres in [1.5, 3.5): 1.5 and 2.5
  h.setup();
  h.sprite(1.5, 1.5, 3.5, 3.5, C(1, 1, 1, 1));
  CHECK_EQ(h.px(1, 1), C(1, 1, 1, 1));
  CHECK_EQ(h.px(2, 2), C(1, 1, 1, 1));
  CHECK_EQ(h.px(3, 2), 0);
  CHECK_EQ(h.px(2, 3), 0);
  CHECK_EQ(h.px(0, 1), 0);
  Rig f;  // second corner first
  f.setup();
  f.sprite(6, 5, 2, 2, C(7, 7, 7, 7));
  CHECK_EQ(f.px(2, 2), C(7, 7, 7, 7));
  CHECK_EQ(f.px(5, 4), C(7, 7, 7, 7));
  CHECK_EQ(f.px(6, 4), 0);

  Rig l;
  l.setup();
  l.ad(0x00, P_LINE);
  l.ad(0x01, RGBAQ(9, 8, 7, 6));
  l.ad(0x05, V(1, 2));
  l.ad(0x05, V(5, 2));
  l.flush();
  for (int x = 0; x < 8; ++x) CHECK_EQ(l.px(x, 2), (x >= 1 && x <= 4) ? C(9, 8, 7, 6) : 0u);
  CHECK_EQ(l.px(2, 1), 0);
  CHECK_EQ(l.px(2, 3), 0);
  Rig v;  // vertical, running upwards
  v.setup();
  v.ad(0x00, P_LINE);
  v.ad(0x01, RGBAQ(9, 8, 7, 6));
  v.ad(0x05, V(3, 6));
  v.ad(0x05, V(3, 2));
  v.flush();
  for (int y = 0; y < 8; ++y) CHECK_EQ(v.px(3, y), (y >= 3 && y <= 6) ? C(9, 8, 7, 6) : 0u);
  Rig d;  // diagonal: one pixel per major step
  d.setup();
  d.ad(0x00, P_LSTRIP);
  d.ad(0x01, RGBAQ(1, 1, 1, 1));
  d.ad(0x05, V(0, 0));
  d.ad(0x05, V(4, 4));
  d.ad(0x05, V(8, 4));
  d.flush();
  for (int i = 0; i < 4; ++i) CHECK_EQ(d.px(i, i), C(1, 1, 1, 1));
  for (int x = 4; x < 8; ++x) CHECK_EQ(d.px(x, 4), C(1, 1, 1, 1));
  CHECK_EQ(d.px(8, 4), 0);
  Rig p;
  p.setup();
  p.ad(0x00, P_POINT);
  p.ad(0x01, RGBAQ(4, 3, 2, 1));
  p.ad(0x05, V(5.75, 6.25));
  p.flush();
  CHECK_EQ(p.px(5, 6), C(4, 3, 2, 1));
  CHECK_EQ(p.px(6, 6), 0);
}

u32 blend_case(u64 alpha, u32 src_a, bool wrap = false, u32 src_r = 200, u32 dst_a = 0x40, bool pabe = false) {
  Rig r;
  r.setup();
  r.sprite(0, 0, 2, 2, C(100, 100, 100, dst_a));
  r.ad(0x42, alpha);
  r.ad(0x46, wrap ? 0 : 1);
  r.ad(0x49, pabe ? 1 : 0);
  r.sprite(0, 0, 2, 2, C(src_r, 50, 0, src_a), 0, F_ABE);
  return r.px(1, 1);
}

void test_blend() {
  // dest (100,100,100,0x40), source (200,50,0), source alpha As
  // (Cs - Cd) * As >> 7 + Cd, As = 0x40: R 100*64>>7 = 50 -> 150; G -50*64>>7 = -25 -> 75; B -100*64>>7 = -50 -> 50
  CHECK_EQ(blend_case(ALPHA(0, 1, 0, 1, 0), 0x40), C(150, 75, 50, 0x40));
  // Cs*As>>7 + Cd (A=Cs, B=0, C=As, D=Cd): 100+100, 25+100, 0+100
  CHECK_EQ(blend_case(ALPHA(0, 2, 0, 1, 0), 0x40), C(200, 125, 100, 0x40));
  // C = Ad (0x40) rather than As (0x80): same as the first case, not Cs
  CHECK_EQ(blend_case(ALPHA(0, 1, 1, 1, 0), 0x80), C(150, 75, 50, 0x80));
  // C = FIX 0x20: R 100*32>>7 = 25 -> 125; G -50*32>>7 = floor(-12.5) = -13 -> 87; B -100*32>>7 = -25 -> 75
  CHECK_EQ(blend_case(ALPHA(0, 1, 2, 1, 0x20), 0x40), C(125, 87, 75, 0x40));
  // (Cd - Cs)*As>>7 + 0: R -50 -> clamped 0, G 25, B 50
  CHECK_EQ(blend_case(ALPHA(1, 0, 0, 2, 0), 0x40), C(0, 25, 50, 0x40));
  // without clamping the value wraps: -50 & 0xFF = 206
  CHECK_EQ(blend_case(ALPHA(1, 0, 0, 2, 0), 0x40, true), C(206, 25, 50, 0x40));
  // overflow: Cs + Cd with As = 0x80: R 300 -> 255 clamped / 44 wrapped
  CHECK_EQ(blend_case(ALPHA(0, 2, 0, 1, 0), 0x80), C(255, 150, 100, 0x80));
  CHECK_EQ(blend_case(ALPHA(0, 2, 0, 1, 0), 0x80, true), C(44, 150, 100, 0x80));
  // PABE: a source alpha without its MSB is not blended, written as is
  CHECK_EQ(blend_case(ALPHA(0, 1, 0, 1, 0), 0x40, false, 200, 0x40, true), C(200, 50, 0, 0x40));
  CHECK_EQ(blend_case(ALPHA(0, 1, 0, 1, 0), 0x80, false, 200, 0x40, true), C(200, 50, 0, 0x80));  // As = 0x80 blends fully: (Cs-Cd)*1+Cd = Cs
  // D = 0 and A = B: black
  CHECK_EQ(blend_case(ALPHA(0, 0, 0, 2, 0), 0x40), C(0, 0, 0, 0x40));
  // alpha blending off writes the source
  Rig r;
  r.setup();
  r.sprite(0, 0, 2, 2, C(100, 100, 100, 0x40));
  r.ad(0x42, ALPHA(0, 1, 0, 1, 0));
  r.sprite(0, 0, 2, 2, C(200, 50, 0, 0x40));
  CHECK_EQ(r.px(0, 0), C(200, 50, 0, 0x40));
}

void test_ztest() {
  Rig r;
  r.setup();
  r.ad(0x47, TEST(0, 1, 0, 0, 0, 0, 1, 2));  // ZTST GEQUAL
  r.sprite(0, 0, 2, 2, C(1, 0, 0, 0x80), 100);
  CHECK_EQ(r.px(0, 0), C(1, 0, 0, 0x80));
  r.sprite(0, 0, 2, 2, C(2, 0, 0, 0x80), 50);  // behind: rejected
  CHECK_EQ(r.px(1, 1), C(1, 0, 0, 0x80));
  CHECK_EQ(read_pixel(r.gs.vram(), kZ32, 32, 1, 1, 1), 100);
  r.sprite(0, 0, 2, 2, C(3, 0, 0, 0x80), 100);  // equal passes GEQUAL
  CHECK_EQ(r.px(1, 1), C(3, 0, 0, 0x80));
  r.sprite(0, 0, 2, 2, C(4, 0, 0, 0x80), 150);
  CHECK_EQ(r.px(1, 1), C(4, 0, 0, 0x80));
  CHECK_EQ(read_pixel(r.gs.vram(), kZ32, 32, 1, 1, 1), 150);
  r.ad(0x47, TEST(0, 1, 0, 0, 0, 0, 1, 3));  // GREATER
  r.sprite(0, 0, 2, 2, C(5, 0, 0, 0x80), 150);
  CHECK_EQ(r.px(1, 1), C(4, 0, 0, 0x80));
  r.sprite(0, 0, 2, 2, C(6, 0, 0, 0x80), 151);
  CHECK_EQ(r.px(1, 1), C(6, 0, 0, 0x80));
  r.ad(0x47, TEST(0, 1, 0, 0, 0, 0, 1, 0));  // NEVER
  r.sprite(0, 0, 2, 2, C(7, 0, 0, 0x80), 5000);
  CHECK_EQ(r.px(1, 1), C(6, 0, 0, 0x80));
  r.ad(0x47, TEST(0, 1, 0, 0, 0, 0, 1, 2));
  r.ad(0x4E, 1 | (1ull << 32));  // ZMSK: colour is drawn, Z stays
  r.sprite(0, 0, 2, 2, C(8, 0, 0, 0x80), 9000);
  CHECK_EQ(r.px(1, 1), C(8, 0, 0, 0x80));
  CHECK_EQ(read_pixel(r.gs.vram(), kZ32, 32, 1, 1, 1), 151);

  Rig z16;  // Z16
  z16.setup();
  z16.ad(0x4E, 1 | (2ull << 24));
  z16.ad(0x47, TEST(0, 1, 0, 0, 0, 0, 1, 2));
  z16.sprite(0, 0, 2, 2, C(1, 0, 0, 0x80), 0x1234);
  z16.sprite(0, 0, 2, 2, C(2, 0, 0, 0x80), 0x1233);
  CHECK_EQ(z16.px(0, 0), C(1, 0, 0, 0x80));
  CHECK_EQ(read_pixel(z16.gs.vram(), kZ16, 32, 1, 0, 0), 0x1234);
  z16.sprite(0, 0, 2, 2, C(3, 0, 0, 0x80), 0x1235);
  CHECK_EQ(z16.px(0, 0), C(3, 0, 0, 0x80));

  Rig z24;  // Z24 never touches the top byte
  z24.setup();
  write_pixel(z24.gs.vram(), kZ32, 32, 1, 0, 0, 0xAB000010u);
  z24.ad(0x4E, 1 | (1ull << 24));
  z24.ad(0x47, TEST(0, 1, 0, 0, 0, 0, 1, 2));
  z24.sprite(0, 0, 1, 1, C(1, 0, 0, 0x80), 0x20);
  CHECK_EQ(z24.px(0, 0), C(1, 0, 0, 0x80));
  CHECK_EQ(read_pixel(z24.gs.vram(), kZ32, 32, 1, 0, 0), 0xAB000020u);
  z24.sprite(0, 0, 1, 1, C(2, 0, 0, 0x80), 0x1F);  // compared on 24 bits: rejected
  CHECK_EQ(z24.px(0, 0), C(1, 0, 0, 0x80));
}

void test_atest() {
  // ATST modes against AREF = 5 with source alphas 4, 5 and 6 (pass flags in the order 4, 5, 6)
  const bool expect[8][3] = {{0, 0, 0}, {1, 1, 1}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 1, 1}, {0, 0, 1}, {1, 0, 1}};
  for (u32 mode = 0; mode < 8; ++mode) {
    Rig r;
    r.setup();
    r.ad(0x47, TEST(1, mode, 5, 0, 0, 0, 1, 1));
    for (u32 i = 0; i < 3; ++i) r.sprite(i, 0, i + 1, 1, C(10, 20, 30, 4 + i));
    for (u32 i = 0; i < 3; ++i) CHECK_EQ(r.px(i, 0) != 0, expect[mode][i]);
  }
  // failure modes: ATST NEVER, destination (1,2,3,0x44) with Z = 10, source (200,100,50,0x20) at Z = 100
  for (u32 afail = 0; afail < 4; ++afail) {
    Rig r;
    r.setup();
    r.ad(0x47, TEST(0, 1, 0, 0, 0, 0, 1, 2));
    r.sprite(0, 0, 1, 1, C(1, 2, 3, 0x44), 10);
    r.ad(0x47, TEST(1, 0, 0, afail, 0, 0, 1, 2));
    r.sprite(0, 0, 1, 1, C(200, 100, 50, 0x20), 100);
    u32 fb = r.px(0, 0), z = read_pixel(r.gs.vram(), kZ32, 32, 1, 0, 0);
    switch (afail) {
      case 0: CHECK_EQ(fb, C(1, 2, 3, 0x44)); CHECK_EQ(z, 10); break;                // KEEP
      case 1: CHECK_EQ(fb, C(200, 100, 50, 0x20)); CHECK_EQ(z, 10); break;          // FB_ONLY
      case 2: CHECK_EQ(fb, C(1, 2, 3, 0x44)); CHECK_EQ(z, 100); break;              // ZB_ONLY
      default: CHECK_EQ(fb, C(200, 100, 50, 0x44)); CHECK_EQ(z, 10); break;         // RGB_ONLY
    }
  }
  // DATE / DATM: only pixels whose destination alpha MSB equals DATM are drawn
  Rig d;
  d.setup();
  d.sprite(0, 0, 1, 1, C(1, 1, 1, 0x80));
  d.sprite(1, 0, 2, 1, C(1, 1, 1, 0x10));
  d.ad(0x47, TEST(0, 1, 0, 0, 1, 1, 1, 1));
  d.sprite(0, 0, 2, 1, C(9, 9, 9, 0x20));
  CHECK_EQ(d.px(0, 0), C(9, 9, 9, 0x20));
  CHECK_EQ(d.px(1, 0), C(1, 1, 1, 0x10));
  Rig e;  // DATM = 0 on a fresh buffer: the pixel with alpha MSB 0 is drawn, the other is kept
  e.setup();
  e.sprite(0, 0, 1, 1, C(1, 1, 1, 0x80));
  e.sprite(1, 0, 2, 1, C(1, 1, 1, 0x10));
  e.ad(0x47, TEST(0, 1, 0, 0, 1, 0, 1, 1));
  e.sprite(0, 0, 2, 1, C(5, 5, 5, 0x60));
  CHECK_EQ(e.px(0, 0), C(1, 1, 1, 0x80));
  CHECK_EQ(e.px(1, 0), C(5, 5, 5, 0x60));
}

void test_frame_formats() {
  {  // FBMSK keeps the masked bits of the old value
    Rig r;
    r.setup(0, 0x00FF00FFu);
    r.upload32(0, 1, 0, 0, 1, 1, {0x11223344u});
    r.sprite(0, 0, 1, 1, C(0xDD, 0xCC, 0xBB, 0xAA));
    CHECK_EQ(r.px(0, 0), 0xAA22CC44u);
  }
  {  // FBA forces the alpha MSB
    Rig r;
    r.setup();
    r.ad(0x4A, 1);
    r.sprite(0, 0, 1, 1, C(1, 2, 3, 0x10));
    CHECK_EQ(r.px(0, 0), C(1, 2, 3, 0x90));
  }
  {  // CT16: 5-5-5-1, colour truncated to 5 bits, alpha MSB -> A1
    Rig r;
    r.setup(kCT16);
    r.sprite(0, 0, 1, 1, C(255, 128, 64, 0x80));
    CHECK_EQ(read_pixel(r.gs.vram(), kCT16, 0, 1, 0, 0), 31u | (16u << 5) | (8u << 10) | (1u << 15));
    r.sprite(1, 0, 2, 1, C(255, 128, 64, 0x7F));
    CHECK_EQ(read_pixel(r.gs.vram(), kCT16, 0, 1, 1, 0), 31u | (16u << 5) | (8u << 10));
    // 16-bit FBMSK is interpreted on the RGBA8888 value: mask the red 5 bits
    Rig m;
    m.setup(kCT16, 0x000000F8u);
    write_pixel(m.gs.vram(), kCT16, 0, 1, 0, 0, 0x0003);
    m.sprite(0, 0, 1, 1, C(255, 255, 255, 0x80));
    CHECK_EQ(read_pixel(m.gs.vram(), kCT16, 0, 1, 0, 0), 0x8000u | 0x7FE0u | 0x0003u);
  }
  {  // CT16S uses its own swizzle but the same pixel format
    Rig r;
    r.setup(kCT16S);
    r.sprite(0, 0, 1, 1, C(8, 16, 24, 0x80));
    CHECK_EQ(read_pixel(r.gs.vram(), kCT16S, 0, 1, 0, 0), 1u | (2u << 5) | (3u << 10) | (1u << 15));
  }
  {  // CT24 keeps the top byte of the destination word
    Rig r;
    r.setup(kCT24);
    write_pixel(r.gs.vram(), kCT32, 0, 1, 0, 0, 0x5A000000u);
    r.sprite(0, 0, 1, 1, C(1, 2, 3, 0xFF));
    CHECK_EQ(r.px(0, 0), 0x5A000000u | C(1, 2, 3, 0));
  }
  {  // dithering (DIMX entries all +3): 0x7D + 3 = 0x80 -> 16 instead of 15
    Rig r;
    r.setup(kCT16);
    r.ad(0x44, 0x3333333333333333ull);
    r.ad(0x45, 1);
    r.sprite(0, 0, 1, 1, C(0x7D, 0x7D, 0x7D, 0x80));
    CHECK_EQ(read_pixel(r.gs.vram(), kCT16, 0, 1, 0, 0), 16u | (16u << 5) | (16u << 10) | (1u << 15));
    Rig n;
    n.setup(kCT16);
    n.ad(0x44, 0x3333333333333333ull);
    n.sprite(0, 0, 1, 1, C(0x7D, 0x7D, 0x7D, 0x80));
    CHECK_EQ(read_pixel(n.gs.vram(), kCT16, 0, 1, 0, 0), 15u | (15u << 5) | (15u << 10) | (1u << 15));
  }
  {  // fog: (C*F + FOGCOL*(256-F)) >> 8 with F = 0x80
    Rig r;
    r.setup();
    r.ad(0x3D, 40 | (20 << 8) | (10 << 16));
    r.ad(0x00, P_SPRITE | F_FGE);
    r.ad(0x01, RGBAQ(200, 100, 50, 0x80));
    r.ad(0x04, 0ull | (0x80ull << 56));
    r.ad(0x04, 16ull | (16ull << 16) | (0x80ull << 56));
    r.flush();
    CHECK_EQ(r.px(0, 0), C(120, 60, 30, 0x80));
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Texturing

constexpr u32 kTbp = 0x40;

std::vector<u32> tex4x4() {
  std::vector<u32> t;
  for (u32 y = 0; y < 4; ++y)
    for (u32 x = 0; x < 4; ++x) t.push_back(C(x * 50 + 10, y * 50 + 20, 100 + x + y * 4, 0x80 + x * 8 + y));
  return t;
}

void tex_sprite(Rig& r, u64 flags = F_TME | F_FST) {
  r.ad(0x00, P_SPRITE | flags);
  r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80));
  r.ad(0x03, UV(0, 0));
  r.ad(0x05, V(0, 0));
  r.ad(0x03, UV(4, 4));
  r.ad(0x05, V(4, 4));
  r.flush();
}

void test_texture_ct32() {
  const std::vector<u32> t = tex4x4();
  Rig r;
  r.setup();
  r.upload32(kTbp, 1, 0, 0, 4, 4, t);
  r.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 2, 1, 1));  // decal, TCC
  tex_sprite(r);
  bool ok = true;
  for (u32 y = 0; y < 4; ++y)
    for (u32 x = 0; x < 4; ++x)
      if (r.px(x, y) != t[y * 4 + x]) ok = false;
  CHECK(ok);

  Rig m;  // modulate with 0x40: Ct * 0x40 >> 7 = Ct / 2
  m.setup();
  m.upload32(kTbp, 1, 0, 0, 4, 4, t);
  m.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 2, 1, 0));
  m.ad(0x00, P_SPRITE | F_TME | F_FST);
  m.ad(0x01, RGBAQ(0x40, 0x40, 0x40, 0x40));
  m.ad(0x03, UV(0, 0));
  m.ad(0x05, V(0, 0));
  m.ad(0x03, UV(4, 4));
  m.ad(0x05, V(4, 4));
  m.flush();
  u32 p = m.px(3, 2);
  u32 tt = t[2 * 4 + 3];
  CHECK_EQ(p, C((tt & 0xFF) / 2, ((tt >> 8) & 0xFF) / 2, ((tt >> 16) & 0xFF) / 2, (tt >> 24) / 2));
  CHECK_EQ(m.px(0, 0), C(5, 10, 50, 0x40));  // texel (10,20,100,0x80) halved

  Rig h;  // highlight, TCC=0: C = Ct*Cf>>7 + Af, A = Af
  h.setup();
  h.upload32(kTbp, 1, 0, 0, 4, 4, t);
  h.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 2, 0, 2));
  h.ad(0x00, P_SPRITE | F_TME | F_FST);
  h.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x20));
  h.ad(0x03, UV(0, 0));
  h.ad(0x05, V(0, 0));
  h.ad(0x03, UV(4, 4));
  h.ad(0x05, V(4, 4));
  h.flush();
  CHECK_EQ(h.px(0, 0), C(10 + 0x20, 20 + 0x20, 100 + 0x20, 0x20));
  CHECK_EQ(h.px(3, 3), C(160 + 0x20, 170 + 0x20, 115 + 0x20, 0x20));

  // Texturing off: plain colour
  Rig n;
  n.setup();
  n.upload32(kTbp, 1, 0, 0, 4, 4, t);
  n.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 2, 1, 1));
  n.sprite(0, 0, 2, 2, C(1, 2, 3, 4));
  CHECK_EQ(n.px(1, 1), C(1, 2, 3, 4));

  // Texture in a PSMZ32 buffer reads like CT32 (Z32 block order)
  Rig z;
  z.setup();
  std::vector<u8> bytes(16 * 4);
  for (u32 i = 0; i < 16; ++i) { u32 v = C(i * 10, 0, 0, 0xFF); std::memcpy(&bytes[i * 4], &v, 4); }
  z.upload(kZ32, kTbp, 1, 0, 0, 4, 4, bytes);
  z.ad(0x06, TEX0(kTbp, 1, kZ32, 2, 2, 1, 1));
  tex_sprite(z);
  CHECK_EQ(z.px(3, 1), C(70, 0, 0, 0xFF));
}

void test_texture_ct16() {
  std::vector<u8> bytes;
  std::vector<u32> raw;
  for (u32 i = 0; i < 16; ++i) {
    u32 v = (i & 31) | ((31 - i) << 5) | ((i * 2) << 10) | ((i & 1) ? 0x8000u : 0u);
    raw.push_back(v);
  }
  raw[5] = 0x0000;  // black, A=0
  raw[6] = 0x8000;  // black, A=1
  for (u32 v : raw) { bytes.push_back(static_cast<u8>(v)); bytes.push_back(static_cast<u8>(v >> 8)); }
  for (int aem = 0; aem < 2; ++aem) {
    Rig r;
    r.setup();
    r.upload(kCT16, kTbp, 1, 0, 0, 4, 4, bytes);
    r.ad(0x3B, 0x10ull | (static_cast<u64>(aem) << 15) | (0x90ull << 32));
    r.ad(0x06, TEX0(kTbp, 1, kCT16, 2, 2, 1, 1));
    tex_sprite(r);
    bool ok = true;
    for (u32 y = 0; y < 4; ++y)
      for (u32 x = 0; x < 4; ++x) {
        u32 v = raw[y * 4 + x];
        u32 a = (v & 0x8000) ? 0x90 : 0x10;
        if (aem && (v & 0x7FFF) == 0) a = 0;
        u32 e = C((v & 31) << 3, ((v >> 5) & 31) << 3, ((v >> 10) & 31) << 3, a);
        if (r.px(x, y) != e) ok = false;
      }
    CHECK(ok);
  }
  // CT24: alpha = TA0
  Rig r24;
  r24.setup();
  std::vector<u8> b24;
  for (u32 i = 0; i < 16; ++i) { b24.push_back(static_cast<u8>(i)); b24.push_back(static_cast<u8>(i + 1)); b24.push_back(static_cast<u8>(i + 2)); }
  r24.upload(kCT24, kTbp, 1, 0, 0, 4, 4, b24);
  r24.ad(0x3B, 0x33);
  r24.ad(0x06, TEX0(kTbp, 1, kCT24, 2, 2, 1, 1));
  tex_sprite(r24);
  CHECK_EQ(r24.px(2, 1), C(6, 7, 8, 0x33));
}

// 16x16 CLUT image in CT32 where raster position r holds colour(r)
u32 clut_color(u32 r) { return C(r, 255 - r, 0x10 + (r & 15), 0x80); }

void test_texture_clut() {
  {  // T8: entry i of the palette is stored at raster position with bits 3 and 4 swapped
    Rig r;
    r.setup();
    std::vector<u32> img(256);
    for (u32 i = 0; i < 256; ++i) img[i] = clut_color(i);
    r.upload32(0x80, 1, 0, 0, 16, 16, img);
    // texture indices: 1 -> raster 1, 8 -> raster 16, 16 -> raster 8, 24 -> raster 24
    const u8 idx[16] = {1, 8, 16, 24, 8, 1, 24, 16, 0, 255, 9, 17, 25, 2, 40, 48};
    std::vector<u8> t(idx, idx + 16);
    r.upload(kT8, kTbp, 1, 0, 0, 4, 4, t);
    r.ad(0x06, TEX0(kTbp, 1, kT8, 2, 2, 1, 1) | CLUTBITS(0x80, kCT32, 0, 0, 1));
    tex_sprite(r);
    // 40 = 0b101000 -> swapped bits 3,4: bit3 set, bit4 clear -> 0b110000 = 48; 48 -> 40
    const u32 want_ras[16] = {1, 16, 8, 24, 16, 1, 24, 8, 0, 255, 17, 9, 25, 2, 48, 40};
    bool ok = true;
    for (u32 i = 0; i < 16; ++i)
      if (r.px(i & 3, i >> 2) != clut_color(want_ras[i])) ok = false;
    CHECK(ok);
  }
  {  // T4 with CSA: two palettes, selected by CSA; CLD=0 keeps the loaded palette
    Rig r;
    r.setup();
    std::vector<u32> p0(16), p1(16);
    for (u32 k = 0; k < 16; ++k) { p0[k] = C(k, 1, 2, 0x80); p1[k] = C(k, 100, 200, 0x80); }
    // 16 entries are an 8x2 patch: entry k at pixel (k & 7, k >> 3)
    r.upload32(0x90, 1, 0, 0, 8, 2, p0);
    r.upload32(0xA0, 1, 0, 0, 8, 2, p1);
    const u8 nib[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    std::vector<u8> t(8);
    for (u32 i = 0; i < 8; ++i) t[i] = static_cast<u8>(nib[2 * i] | (nib[2 * i + 1] << 4));
    r.upload(kT4, kTbp, 1, 0, 0, 4, 4, t);
    r.ad(0x06, TEX0(kTbp, 1, kT4, 2, 2, 1, 1) | CLUTBITS(0x90, kCT32, 0, 0, 1));  // palette 0 at CSA 0
    r.ad(0x06, TEX0(kTbp, 1, kT4, 2, 2, 1, 1) | CLUTBITS(0xA0, kCT32, 0, 1, 1));  // palette 1 at CSA 1
    r.ad(0x06, TEX0(kTbp, 1, kT4, 2, 2, 1, 1) | CLUTBITS(0, kCT32, 0, 1, 0));     // use CSA 1, no load
    tex_sprite(r);
    bool ok = true;
    for (u32 i = 0; i < 16; ++i)
      if (r.px(i & 3, i >> 2) != p1[i]) ok = false;
    CHECK(ok);
    r.ad(0x06, TEX0(kTbp, 1, kT4, 2, 2, 1, 1) | CLUTBITS(0, kCT32, 0, 0, 0));
    tex_sprite(r);
    ok = true;
    for (u32 i = 0; i < 16; ++i)
      if (r.px(i & 3, i >> 2) != p0[i]) ok = false;
    CHECK(ok);
  }
  {  // CSM2: the palette row is read linearly at (COU*16 + i, COV) with width CBW, from CT16
    Rig r;
    r.setup();
    std::vector<u8> pal;
    for (u32 k = 0; k < 16; ++k) { u32 v = (k + 1) | ((k * 2) << 5) | 0x8000; pal.push_back(static_cast<u8>(v)); pal.push_back(static_cast<u8>(v >> 8)); }
    r.upload(kCT16, 0xB0, 1, 0, 3, 16, 1, pal);
    std::vector<u8> t(8, 0x21);  // all pixels alternate index 1 and 2
    r.upload(kT4, kTbp, 1, 0, 0, 4, 4, t);
    r.ad(0x3B, 0x40ull | (0x80ull << 32));
    r.ad(0x1C, 1 | (0ull << 6) | (3ull << 12));  // CBW = 1, COU = 0, COV = 3
    r.ad(0x06, TEX0(kTbp, 1, kT4, 2, 2, 1, 1) | CLUTBITS(0xB0, kCT16, 1, 0, 1));
    tex_sprite(r);
    CHECK_EQ(r.px(0, 0), C(2 << 3, 2 << 3, 0, 0x80));
    CHECK_EQ(r.px(1, 0), C(3 << 3, 4 << 3, 0, 0x80));
  }
  {  // T8H and T4HL/T4HH read the upper bits of 32-bit words
    Rig r;
    r.setup();
    std::vector<u32> img(256);
    for (u32 i = 0; i < 256; ++i) img[i] = clut_color(i);
    r.upload32(0x80, 1, 0, 0, 16, 16, img);
    std::vector<u32> words;
    for (u32 i = 0; i < 16; ++i) words.push_back(0x00123456u | ((i + 1) << 24));
    r.upload32(kTbp, 1, 0, 0, 4, 4, words);
    r.ad(0x06, TEX0(kTbp, 1, kT8H, 2, 2, 1, 1) | CLUTBITS(0x80, kCT32, 0, 0, 1));
    tex_sprite(r);
    CHECK_EQ(r.px(0, 0), clut_color(1));
    CHECK_EQ(r.px(3, 0), clut_color(4));
  }
}

void test_texture_filter() {
  const u32 t0 = C(0, 0, 0, 255), t1 = C(160, 80, 240, 255);
  for (int mode = 0; mode < 2; ++mode) {
    Rig r;
    r.setup();
    r.upload32(kTbp, 1, 0, 0, 2, 1, {t0, t1});
    r.ad(0x06, TEX0(kTbp, 1, kCT32, 1, 0, 1, 1));
    r.ad(0x08, 1 | (1 << 2));  // CLAMP
    r.ad(0x14, mode ? ((1ull << 5) | (1ull << 6)) : 0);
    r.ad(0x00, P_SPRITE | F_TME | F_FST);
    r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80));
    r.ad(0x03, UV(0, 0));
    r.ad(0x05, V(0, 0));
    r.ad(0x03, UV(2, 1));
    r.ad(0x05, V(4, 4));
    r.flush();
    if (mode == 0) {
      CHECK_EQ(r.px(0, 1), t0);
      CHECK_EQ(r.px(1, 1), t0);
      CHECK_EQ(r.px(2, 1), t1);
      CHECK_EQ(r.px(3, 1), t1);
    } else {
      // u = 0.25, 0.75, 1.25, 1.75; weights in 1/16: texel 1 gets 0, 4, 12, 16
      CHECK_EQ(r.px(0, 1), t0);
      CHECK_EQ(r.px(1, 1), C(40, 20, 60, 255));
      CHECK_EQ(r.px(2, 1), C(120, 60, 180, 255));
      CHECK_EQ(r.px(3, 1), t1);
    }
  }
  {  // vertical bilinear in a 1x2 texture: v = 0.25.. weights 1/16 steps
    Rig r;
    r.setup();
    r.upload32(kTbp, 1, 0, 0, 1, 2, {C(0, 0, 0, 255), C(160, 0, 0, 255)});
    r.ad(0x06, TEX0(kTbp, 1, kCT32, 0, 1, 1, 1));
    r.ad(0x08, 5);
    r.ad(0x14, (1ull << 5) | (1ull << 6));
    r.ad(0x00, P_SPRITE | F_TME | F_FST);
    r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80));
    r.ad(0x03, UV(0, 0));
    r.ad(0x05, V(0, 0));
    r.ad(0x03, UV(1, 2));
    r.ad(0x05, V(1, 4));
    r.flush();
    // v at the row centres = 0.25, 0.75, 1.25, 1.75 -> weights of texel 1: 0, 4/16, 12/16, 1
    CHECK_EQ(r.px(0, 0), C(0, 0, 0, 255));
    CHECK_EQ(r.px(0, 1), C(40, 0, 0, 255));
    CHECK_EQ(r.px(0, 2), C(120, 0, 0, 255));
    CHECK_EQ(r.px(0, 3), C(160, 0, 0, 255));
  }
  {  // a 2x bilinear upscale of a 2x2 texture: the texel columns and weights are computed once per column, each texel row once for the
     // pixel rows that share it. Pixel centres sample u, v = 0.25, 0.75, 1.25, 1.75, i.e. texel positions -0.25 .. 1.25 after the
     // half-texel shift: weights 12/16 of the texel before the edge (clamped), 4/16, 12/16, 4/16 of the next one.
     // pixel (1,1): wu = wv = 4: top = 0*12+64*4 = 256, bottom = 128*12+192*4 = 2304, (256*12 + 2304*4) >> 8 = 48
     // pixel (2,2): wu = wv = 12: top = 64*12 = 768, bottom = 128*4+192*12 = 2816, (768*4 + 2816*12) >> 8 = 144
    Rig r;
    r.setup();
    auto R = [](u32 v) { return C(v, 0, 0, 255); };
    r.upload32(kTbp, 1, 0, 0, 2, 2, {R(0), R(64), R(128), R(192)});
    r.ad(0x06, TEX0(kTbp, 1, kCT32, 1, 1, 1, 1));
    r.ad(0x08, 5);
    r.ad(0x14, (1ull << 5) | (1ull << 6));
    r.ad(0x00, P_SPRITE | F_TME | F_FST);
    r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80));
    r.ad(0x03, UV(0, 0));
    r.ad(0x05, V(0, 0));
    r.ad(0x03, UV(2, 2));
    r.ad(0x05, V(4, 4));
    r.flush();
    CHECK_EQ(r.px(0, 0), R(0));
    CHECK_EQ(r.px(1, 1), R(48));
    CHECK_EQ(r.px(2, 2), R(144));
    CHECK_EQ(r.px(3, 0), R(64));
    CHECK_EQ(r.px(3, 3), R(192));
  }
  {  // a bilinear blit at one texel per pixel (the case games use for copies) reads each texel row once; the weights are those of
     // the half-texel offset: u = i + 1 and v = 1 sample the middle of the 2x2 texels around (i + 1, 1), weights 8/16 each
    Rig r;
    r.setup();
    auto R = [](u32 v) { return C(v, 0, 0, 255); };
    r.ad(0x18, 0);  // vertices on pixel centres: pixel i has u = u0 + i
    r.upload32(kTbp, 1, 0, 0, 4, 2, {R(0), R(32), R(64), R(96), R(16), R(48), R(80), R(112)});
    r.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 1, 1, 1));
    r.ad(0x08, 5);
    r.ad(0x14, (1ull << 5) | (1ull << 6));
    r.ad(0x00, P_SPRITE | F_TME | F_FST);
    r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80));
    r.ad(0x03, UV(1, 1));
    r.ad(0x05, V(0, 0));
    r.ad(0x03, UV(4, 2));
    r.ad(0x05, V(3, 1));
    r.flush();
    CHECK_EQ(r.px(0, 0), R(24));
    CHECK_EQ(r.px(1, 0), R(56));
    CHECK_EQ(r.px(2, 0), R(88));
    CHECK_EQ(r.px(3, 0), 0);
    CHECK_EQ(r.px(0, 1), 0);
  }
  {  // Textured blits are queued and drawn on several threads. Sixteen tiles, each a copy followed by a blend over it, must give the
     // order-dependent result: copy (200,100,50), then the half-strength source (100,50,25) blended with weight 0x40/0x80:
     // (100-200)*64 >> 7 = -50 -> 150, (50-100)*64 >> 7 = -25 -> 75, (25-50)*64 >> 7 = -13 -> 37
    Rig r;
    r.setup();
    r.ad(0x4E, 1 | (1ull << 32));  // Z writes masked: the fast path
    r.ad(0x42, ALPHA(0, 1, 2, 1, 0x40));
    r.upload32(kTbp, 1, 0, 0, 4, 4, std::vector<u32>(16, C(200, 100, 50, 255)));
    r.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 2, 1, 0));  // modulate
    for (int i = 0; i < 16; ++i) {
      r.ad(0x00, P_SPRITE | F_TME | F_FST);
      r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80));
      r.ad(0x03, UV(0, 0));
      r.ad(0x05, V(4 * i, 0));
      r.ad(0x03, UV(4, 4));
      r.ad(0x05, V(4 * i + 4, 4));
      r.ad(0x00, P_SPRITE | F_TME | F_FST | F_ABE);
      r.ad(0x01, RGBAQ(0x40, 0x40, 0x40, 0x80));
      r.ad(0x03, UV(0, 0));
      r.ad(0x05, V(4 * i, 0));
      r.ad(0x03, UV(4, 4));
      r.ad(0x05, V(4 * i + 4, 4));
    }
    r.flush();
    bool ok = true;
    for (int i = 0; i < 16; ++i) {
      if (r.px(4 * i, 0) != C(150, 75, 37, 255) || r.px(4 * i + 3, 3) != C(150, 75, 37, 255)) ok = false;
    }
    CHECK(ok);
    CHECK_EQ(r.px(0, 4), 0);
  }
}

void test_texture_wrap() {
  const u32 t[4] = {C(10, 0, 0, 255), C(20, 0, 0, 255), C(30, 0, 0, 255), C(40, 0, 0, 255)};
  struct Case { u64 clamp; u32 expect[8]; } cases[] = {
      {0, {0, 1, 2, 3, 0, 1, 2, 3}},          // REPEAT
      {1, {0, 1, 2, 3, 3, 3, 3, 3}},          // CLAMP
      {2 | (1ull << 4) | (2ull << 14), {1, 1, 2, 2, 2, 2, 2, 2}},  // REGION_CLAMP u in [1,2]
      {3 | (1ull << 4) | (2ull << 14), {2, 3, 2, 3, 2, 3, 2, 3}},  // REGION_REPEAT: (u & 1) | 2
  };
  for (const Case& c : cases) {
    Rig r;
    r.setup();
    r.upload32(kTbp, 1, 0, 0, 4, 1, std::vector<u32>(t, t + 4));
    r.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 0, 1, 1));
    r.ad(0x08, c.clamp | (1ull << 2));
    r.ad(0x00, P_SPRITE | F_TME | F_FST);
    r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80));
    r.ad(0x03, UV(0, 0));
    r.ad(0x05, V(0, 0));
    r.ad(0x03, UV(8, 1));
    r.ad(0x05, V(8, 1));
    r.flush();
    bool ok = true;
    for (u32 i = 0; i < 8; ++i)
      if (r.px(i, 0) != t[c.expect[i]]) ok = false;
    CHECK(ok);
  }
}

void test_texture_triangle_perspective() {
  // Triangle with STQ: s/q interpolation. Texture 4x1 gradient; the middle of the left edge gets q-weighted coordinates.
  const u32 t[4] = {C(10, 0, 0, 255), C(20, 0, 0, 255), C(30, 0, 0, 255), C(40, 0, 0, 255)};
  Rig r;
  r.setup();
  r.upload32(kTbp, 1, 0, 0, 4, 1, std::vector<u32>(t, t + 4));
  r.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 0, 1, 1));
  r.ad(0x08, 1 | (1 << 2));
  r.ad(0x00, P_TRI | F_TME);
  // A(0,0) s=0,q=1; B(16,0) s=1,q=1; C(0,16) s=0,q=1: s runs linearly 0..1 across x in [0,16]
  r.ad(0x02, static_cast<u64>(fbits(0.0f)) | (static_cast<u64>(fbits(0.0f)) << 32));
  r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80, 1.0f));
  r.ad(0x05, V(0, 0));
  r.ad(0x02, static_cast<u64>(fbits(1.0f)) | (static_cast<u64>(fbits(0.0f)) << 32));
  r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80, 1.0f));
  r.ad(0x05, V(16, 0));
  r.ad(0x02, static_cast<u64>(fbits(0.0f)) | (static_cast<u64>(fbits(0.0f)) << 32));
  r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80, 1.0f));
  r.ad(0x05, V(0, 16));
  r.flush();
  // u = s*4: pixel x has u = 4*(x+0.5)/16: texel floor(u) = x/4
  CHECK_EQ(r.px(0, 0), t[0]);
  CHECK_EQ(r.px(3, 0), t[0]);
  CHECK_EQ(r.px(4, 0), t[1]);
  CHECK_EQ(r.px(8, 0), t[2]);
  CHECK_EQ(r.px(12, 0), t[3]);
  CHECK_EQ(r.px(2, 5), t[0]);
  CHECK_EQ(r.px(7, 5), t[1]);

  // perspective: left vertex q=1 (s=0), right vertex q=0.5 with s=0.5 (s/q = 1). Midpoint of the edge: s=0.25, q=0.75 -> s/q = 1/3
  Rig p;
  p.setup();
  p.upload32(kTbp, 1, 0, 0, 4, 1, std::vector<u32>(t, t + 4));
  p.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 0, 1, 1));
  p.ad(0x08, 1 | (1 << 2));
  p.ad(0x00, P_TRI | F_TME);
  p.ad(0x02, static_cast<u64>(fbits(0.0f)));
  p.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80, 1.0f));
  p.ad(0x05, V(0, 0));
  p.ad(0x02, static_cast<u64>(fbits(0.5f)));
  p.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80, 0.5f));
  p.ad(0x05, V(16, 0));
  p.ad(0x02, static_cast<u64>(fbits(0.0f)));
  p.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80, 1.0f));
  p.ad(0x05, V(0, 16));
  p.flush();
  // pixel x = 7 (cx = 7.5, row y = 0, cy=0.5): weights l1 = 7.5/16 for B (row 0.5 shifts C weight, A weight the rest):
  // l_B = 7.5/16 = 0.46875, l_C = 0.5/16 = 0.03125, l_A = 0.5; s = 0.5*0.46875 = 0.234375, q = 0.5 + 0.5*0.46875 + 0.03125*1 = 0.765625
  // s/q = 0.30612.. -> u = 1.2245 -> texel 1. Without perspective correction s*4 would be 0.9375 -> texel 0.
  CHECK_EQ(p.px(7, 0), t[1]);
  // x = 15 (cx = 15.5): l_B = 0.96875, l_C = 0.03125, l_A = 0 -> s = 0.484375, q = 0.5*0.96875 + 0.03125 = 0.515625, s/q = 0.93939 -> u = 3.757 -> texel 3
  CHECK_EQ(p.px(14, 0), t[3]);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// GIF

void test_gif_formats() {
  {  // PACKED with PRE: PRIM from the tag, RGBAQ and XYZ2 in packed format
    Rig r;
    r.setup();
    // tag: NLOOP=1, EOP, PRE, PRIM = sprite, FLG packed, NREG=3, REGS = RGBAQ, XYZ2, XYZ2
    u64 prim = P_SPRITE;
    u64 tag = 1ull | (1ull << 15) | (1ull << 46) | (prim << 47) | (3ull << 60);
    u64 regs = 1ull | (5ull << 4) | (5ull << 8);
    u64 q[8] = {tag, regs,
                10ull | (20ull << 32), 30ull | (0x80ull << 32),   // R=10, G=20, B=30, A=0x80
                (2ull * 16) | ((3ull * 16) << 32), 0,             // x=2,y=3
                (5ull * 16) | ((4ull * 16) << 32), 0};            // x=5,y=4
    r.gif.submit(2, reinterpret_cast<const u8*>(q), 4);
    CHECK_EQ(r.px(2, 3), C(10, 20, 30, 0x80));
    CHECK_EQ(r.px(4, 3), C(10, 20, 30, 0x80));
    CHECK_EQ(r.px(5, 3), 0);
    CHECK_EQ(r.px(2, 4), 0);
  }
  {  // ADC: a vertex with ADC does not kick; the next kick draws the sprite from the last two vertices
    Rig r;
    r.setup();
    r.ad(0x00, P_SPRITE);
    r.ad(0x01, RGBAQ(7, 7, 7, 7));
    r.flush();
    u64 tag = 3ull | (1ull << 15) | (1ull << 60);
    u64 q[8] = {tag, 5ull,
                (0ull * 16) | ((0ull * 16) << 32), 0,
                (10ull * 16) | ((10ull * 16) << 32), 1ull << 47,
                (12ull * 16) | ((12ull * 16) << 32), 0};
    r.gif.submit(1, reinterpret_cast<const u8*>(q), 4);
    CHECK_EQ(r.px(10, 10), C(7, 7, 7, 7));
    CHECK_EQ(r.px(11, 11), C(7, 7, 7, 7));
    CHECK_EQ(r.px(0, 0), 0);
    CHECK_EQ(r.px(5, 5), 0);
    CHECK_EQ(r.px(12, 12), 0);
  }
  {  // REGLIST: 3 registers per loop, two loops (6 slots = 3 qwords), then a single loop with a padded slot
    Rig r;
    r.setup();
    r.ad(0x00, P_SPRITE);
    r.flush();
    u64 tag = 2ull | (1ull << 15) | (1ull << 58) | (3ull << 60);
    u64 regs = 1ull | (5ull << 4) | (5ull << 8);
    u64 q[8] = {tag, regs,
                RGBAQ(1, 2, 3, 4), V(0, 0),
                V(2, 2), RGBAQ(5, 6, 7, 8),
                V(4, 4), V(6, 6)};
    r.gif.submit(3, reinterpret_cast<const u8*>(q), 4);
    CHECK_EQ(r.px(1, 1), C(1, 2, 3, 4));
    CHECK_EQ(r.px(2, 2), 0);
    CHECK_EQ(r.px(4, 4), C(5, 6, 7, 8));
    CHECK_EQ(r.px(5, 5), C(5, 6, 7, 8));
    u64 tag2 = 1ull | (1ull << 15) | (1ull << 58) | (3ull << 60);
    u64 q2[6] = {tag2, regs, RGBAQ(9, 9, 9, 9), V(10, 10), V(12, 12), 0xFFFFFFFFFFFFFFFFull};
    r.gif.submit(3, reinterpret_cast<const u8*>(q2), 3);
    CHECK_EQ(r.px(11, 11), C(9, 9, 9, 9));
    CHECK_EQ(r.px(12, 12), 0);
    // the stray pad slot did not become a register write: the next tag starts clean
    r.ad(0x01, RGBAQ(3, 3, 3, 3));
    r.flush();
  }
  {  // packed ST carries Q; packed RGBAQ takes the latched Q: texture mapped sprite with s/q = 1 at the far corner
    Rig r;
    r.setup();
    const std::vector<u32> t = tex4x4();
    r.upload32(kTbp, 1, 0, 0, 4, 4, t);
    r.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 2, 1, 1));
    r.ad(0x00, P_SPRITE | F_TME);
    r.flush();
    u64 tag = 1ull | (1ull << 15) | (6ull << 60);
    u64 regs = 2ull | (1ull << 4) | (5ull << 8) | (2ull << 12) | (1ull << 16) | (5ull << 20);
    auto st = [](float s, float t_, float q_, u64* lo, u64* hi) {
      *lo = static_cast<u64>(fbits(s)) | (static_cast<u64>(fbits(t_)) << 32);
      *hi = fbits(q_);
    };
    u64 q[14];
    q[0] = tag;
    q[1] = regs;
    st(0, 0, 1, &q[2], &q[3]);
    q[4] = 0x80ull | (0x80ull << 32); q[5] = 0x80ull | (0x80ull << 32);
    q[6] = 0; q[7] = 0;
    st(2, 2, 2, &q[8], &q[9]);
    q[10] = 0x80ull | (0x80ull << 32); q[11] = 0x80ull | (0x80ull << 32);
    q[12] = (4ull * 16) | ((4ull * 16) << 32); q[13] = 0;
    r.gif.submit(3, reinterpret_cast<const u8*>(q), 7);
    bool ok = true;
    for (u32 y = 0; y < 4; ++y)
      for (u32 x = 0; x < 4; ++x)
        if (r.px(x, y) != t[y * 4 + x]) ok = false;
    CHECK(ok);
  }
  {  // packed XYZF2: Z lands in bits 68-91, F in 100-107; the kick draws the sprite and the second vertex's Z is stored
    Rig r;
    r.setup();
    r.ad(0x00, P_SPRITE);
    r.ad(0x01, RGBAQ(7, 7, 7, 7));
    r.flush();
    u64 tag = 1ull | (1ull << 15) | (2ull << 60);
    u64 regs = 4ull | (4ull << 4);
    u64 q[6] = {tag, regs,
                (1ull * 16) | ((1ull * 16) << 32), (0x1234ull << 4) | (0x77ull << 36),
                (3ull * 16) | ((2ull * 16) << 32), (0x4321ull << 4) | (0x55ull << 36)};
    r.gif.submit(3, reinterpret_cast<const u8*>(q), 3);
    CHECK_EQ(r.px(1, 1), C(7, 7, 7, 7));
    CHECK_EQ(r.px(2, 1), C(7, 7, 7, 7));
    CHECK_EQ(r.px(3, 1), 0);
    CHECK_EQ(r.px(1, 2), 0);
    CHECK_EQ(read_pixel(r.gs.vram(), kZ32, 32, 1, 1, 1), 0x4321);
  }
  {  // packed UV (U in bits 0-13, V in 32-45), FOG and XYZ2 with a 32-bit Z
    Rig r;
    r.setup();
    const std::vector<u32> t = tex4x4();
    r.upload32(kTbp, 1, 0, 0, 4, 4, t);
    r.ad(0x06, TEX0(kTbp, 1, kCT32, 2, 2, 1, 1));
    r.ad(0x00, P_SPRITE | F_TME | F_FST);
    r.ad(0x01, RGBAQ(0x80, 0x80, 0x80, 0x80));
    r.flush();
    u64 tag = 1ull | (1ull << 15) | (5ull << 60);
    u64 regs = 3ull | (5ull << 4) | (0xAull << 8) | (3ull << 12) | (5ull << 16);
    u64 w[12] = {tag, regs,
                 0ull, 0,                                          // UV (0,0)
                 0ull, 0,                                          // XYZ2 (0,0) z 0
                 0ull, 0x11ull << 36,                              // FOG
                 (4ull * 16) | ((4ull * 16) << 32), 0,             // UV (4,4)
                 (4ull * 16) | ((4ull * 16) << 32), 0x00CAFEBAull};  // XYZ2 (4,4) z 0xCAFEBA
    r.gif.submit(3, reinterpret_cast<const u8*>(w), 6);
    bool ok = true;
    for (u32 y = 0; y < 4; ++y)
      for (u32 x = 0; x < 4; ++x)
        if (r.px(x, y) != t[y * 4 + x]) ok = false;
    CHECK(ok);
    CHECK_EQ(read_pixel(r.gs.vram(), kZ32, 32, 1, 1, 1), 0x00CAFEBAu);
  }
}

void test_stream_split() {
  // One stream: texture upload, setup, a textured gouraud triangle and a sprite. Cut at every quadword boundary the result is the same.
  const std::vector<u32> t = tex4x4();
  std::vector<u64> s;
  auto tagad = [&](std::vector<std::pair<u8, u64>> regs) {
    s.push_back(regs.size() | (1ull << 15) | (1ull << 60));
    s.push_back(0xE);
    for (auto& p : regs) { s.push_back(p.second); s.push_back(p.first); }
  };
  tagad({{0x4C, 1ull << 16}, {0x4E, 1}, {0x18, 8 | (8ull << 32)}, {0x40, SCISSOR(0, 63, 0, 31)}, {0x47, TEST(0, 1, 0, 0, 0, 0, 1, 2)}, {0x1A, 1},
         {0x50, (static_cast<u64>(kTbp) << 32) | (1ull << 48)}, {0x51, 0}, {0x52, 4ull | (4ull << 32)}, {0x53, 0}});
  s.push_back(4ull | (1ull << 15) | (2ull << 58));  // IMAGE, 4 qwords
  s.push_back(0);
  for (u32 i = 0; i < 16; i += 2) s.push_back(static_cast<u64>(t[i]) | (static_cast<u64>(t[i + 1]) << 32));
  tagad({{0x06, TEX0(kTbp, 1, kCT32, 2, 2, 1, 0)}, {0x00, P_TRI | F_TME | F_IIP}, {0x01, RGBAQ(0x80, 0x40, 0x20, 0x80)}, {0x02, 0},
        {0x05, V(0, 0, 5)}, {0x01, RGBAQ(0x20, 0x80, 0x40, 0x80)}, {0x02, static_cast<u64>(fbits(1.0f))}, {0x05, V(20, 0, 10)},
        {0x01, RGBAQ(0x40, 0x20, 0x80, 0x80)}, {0x02, static_cast<u64>(fbits(1.0f)) << 32}, {0x05, V(0, 20, 15)},
        {0x00, P_SPRITE | F_ABE}, {0x42, ALPHA(0, 1, 0, 1, 0)}, {0x01, RGBAQ(100, 100, 100, 0x40)}, {0x05, V(30, 2, 3)}, {0x05, V(40, 12, 3)}});
  const std::size_t nq = s.size() / 2;
  Rig whole;
  whole.gif.submit(3, reinterpret_cast<const u8*>(s.data()), nq);
  CHECK(whole.px(3, 3) != 0);
  CHECK(whole.px(35, 5) != 0);
  bool all = true;
  for (std::size_t cut = 1; cut < nq; ++cut) {
    Rig part;
    part.gif.submit(3, reinterpret_cast<const u8*>(s.data()), cut);
    part.gif.submit(3, reinterpret_cast<const u8*>(s.data()) + cut * 16, nq - cut);
    if (std::memcmp(part.gs.vram(), whole.gs.vram(), Gs::kVramSize) != 0) { all = false; std::fprintf(stderr, "split at %zu differs\n", cut); }
  }
  CHECK(all);
  // Paths keep independent tag state: interleave two paths' halves
  Rig a, b;
  b.gif.submit(3, reinterpret_cast<const u8*>(s.data()), nq);
  const std::size_t h = nq / 2;
  a.gif.submit(3, reinterpret_cast<const u8*>(s.data()), h);
  u64 tag = 1ull | (1ull << 15) | (1ull << 60), regs = 0xE;
  u64 other[4] = {tag, regs, 0x1234ull, 0x62ull};  // path 1: a LABEL write in the middle of path 3's packet
  a.gif.submit(1, reinterpret_cast<const u8*>(other), 2);
  a.gif.submit(3, reinterpret_cast<const u8*>(s.data()) + h * 16, nq - h);
  CHECK(std::memcmp(a.gs.vram(), b.gs.vram(), Gs::kVramSize) == 0);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Privileged registers

void test_frame_output() {
  {  // 32-bit circuit 1 with a DBX/DBY offset
    Rig r;
    std::vector<u32> px;
    for (u32 y = 0; y < 8; ++y)
      for (u32 x = 0; x < 16; ++x) px.push_back(C(x * 10, y * 20, 7, 0x80));
    r.upload32(32, 1, 0, 0, 16, 8, px);
    r.gs.priv_write(0x0000, 1);
    r.gs.priv_write(0x0070, 1ull | (1ull << 9) | (0ull << 15) | (2ull << 32) | (1ull << 43));
    r.gs.priv_write(0x0080, (7ull << 32) | (3ull << 44));
    Gs::Frame f;
    CHECK(r.gs.read_frame(f));
    CHECK_EQ(f.width, 8);
    CHECK_EQ(f.height, 4);
    bool ok = f.rgba.size() == 32;
    for (int y = 0; y < 4 && ok; ++y)
      for (int x = 0; x < 8; ++x)
        if (f.rgba[y * 8 + x] != (0xFF000000u | C((x + 2) * 10, (y + 1) * 20, 7, 0))) ok = false;
    CHECK(ok);
  }
  {  // 16-bit circuit: 5-bit channels expand by <<3, alpha ignored on output
    Rig r;
    std::vector<u8> b = {0x1F, 0x84, 0xFF, 0x7F, 0x00, 0x00, 0x20, 0x00};  // 0x841F, 0x7FFF, 0, 0x0020
    r.upload(kCT16, 64, 1, 0, 0, 4, 1, b);
    r.gs.priv_write(0x0000, 2);  // circuit 2 only
    r.gs.priv_write(0x0090, 2ull | (1ull << 9) | (2ull << 15));
    r.gs.priv_write(0x00A0, (3ull << 32) | (0ull << 44));
    Gs::Frame f;
    CHECK(r.gs.read_frame(f));
    CHECK_EQ(f.width, 4);
    CHECK_EQ(f.height, 1);
    CHECK_EQ(f.rgba[0], 0xFF0800F8u);
    CHECK_EQ(f.rgba[1], 0xFFF8F8F8u);
    CHECK_EQ(f.rgba[2], 0xFF000000u);
    CHECK_EQ(f.rgba[3], 0xFF000800u);  // G = 1 << 3
  }
  {  // magnification divides the output size
    Rig r;
    r.gs.priv_write(0x0000, 1);
    r.gs.priv_write(0x0070, 0);
    r.gs.priv_write(0x0080, (2559ull << 32) | (447ull << 44) | (3ull << 23));
    Gs::Frame f;
    CHECK(r.gs.read_frame(f));
    CHECK_EQ(f.width, 640);
    CHECK_EQ(f.height, 448);
  }
  {  // interlaced frame read (SMODE2 INT=1, FFMD=1): each frame-buffer line serves two output lines; field read (FFMD=0) does not
    Rig r;
    r.upload32(32, 1, 0, 0, 2, 4, {C(10, 0, 0, 0x80), C(11, 0, 0, 0x80), C(20, 0, 0, 0x80), C(21, 0, 0, 0x80),
                                   C(30, 0, 0, 0x80), C(31, 0, 0, 0x80), C(40, 0, 0, 0x80), C(41, 0, 0, 0x80)});
    r.gs.priv_write(0x0000, 1);
    r.gs.priv_write(0x0070, 1ull | (1ull << 9));
    r.gs.priv_write(0x0080, (1ull << 32) | (3ull << 44));  // 2 x 4 output lines
    r.gs.priv_write(0x0020, 3);
    Gs::Frame f;
    CHECK(r.gs.read_frame(f));
    CHECK_EQ(f.height, 4);
    const int want_frame[4] = {10, 10, 20, 20};  // lines 0 0 1 1 of the buffer, red of the left pixel
    for (int y = 0; y < 4; ++y) CHECK_EQ(f.rgba[y * 2] & 0xFF, want_frame[y]);
    r.gs.priv_write(0x0020, 1);
    CHECK(r.gs.read_frame(f));
    const int want_field[4] = {10, 20, 30, 40};
    for (int y = 0; y < 4; ++y) CHECK_EQ(f.rgba[y * 2] & 0xFF, want_field[y]);
  }
  {  // nothing enabled: no picture
    Rig r;
    Gs::Frame f;
    CHECK(!r.gs.read_frame(f));
  }
  {  // both circuits, alpha from ALP (MMOD=1): out = (c2*a + c1*(128-a)) >> 7
    Rig r;
    r.upload32(32, 1, 0, 0, 2, 1, {C(100, 0, 0, 0x80), C(0, 0, 0, 0x10)});
    r.upload32(64, 1, 0, 0, 2, 1, {C(0, 200, 0, 0x80), C(200, 200, 200, 0x80)});
    r.gs.priv_write(0x0000, 3 | (1ull << 5) | (0x40ull << 8));
    r.gs.priv_write(0x0070, 1ull | (1ull << 9));
    r.gs.priv_write(0x0080, (1ull << 32));
    r.gs.priv_write(0x0090, 2ull | (1ull << 9));
    r.gs.priv_write(0x00A0, (1ull << 32));
    Gs::Frame f;
    CHECK(r.gs.read_frame(f));
    CHECK_EQ(f.rgba[0], 0xFF000000u | C(50, 100, 0, 0));
    CHECK_EQ(f.rgba[1], 0xFF000000u | C(100, 100, 100, 0));
    // SLBG: blend circuit 2 over the background colour instead
    r.gs.priv_write(0x0000, 3 | (1ull << 5) | (1ull << 7) | (0x40ull << 8));
    r.gs.priv_write(0x00E0, 10 | (20 << 8) | (30 << 16));
    CHECK(r.gs.read_frame(f));
    CHECK_EQ(f.rgba[0], 0xFF000000u | C(5, 110, 15, 0));
    // MMOD=0, AMOD=1: the alpha of circuit 2's pixel (0x80 -> opaque)
    r.gs.priv_write(0x0000, 3 | (1ull << 6));
    CHECK(r.gs.read_frame(f));
    CHECK_EQ(f.rgba[0], 0xFF000000u | C(0, 200, 0, 0));
    // MMOD=0, AMOD=0: circuit 1's alpha: pixel 1 has 0x10 -> 1/8 of circuit 2 over circuit 1 (0): 200*16>>7 = 25
    r.gs.priv_write(0x0000, 3);
    CHECK(r.gs.read_frame(f));
    CHECK_EQ(f.rgba[1], 0xFF000000u | C(25, 25, 25, 0));
  }
}

void test_csr_and_signals() {
  Rig r;
  CHECK_EQ(r.gs.csr_bits() & 3, 0);
  r.gs.write_reg(0x61, 0);  // FINISH
  CHECK_EQ(r.gs.csr_bits() & 3, 2);
  CHECK((r.gs.priv_read(0x1000) & 2) != 0);
  CHECK(!r.gs.take_interrupt());  // IMR masks everything after reset
  r.gs.priv_write(0x1000, 1);     // clearing SIGNAL leaves FINISH
  CHECK_EQ(r.gs.csr_bits() & 3, 2);
  r.gs.priv_write(0x1000, 2);
  CHECK_EQ(r.gs.csr_bits() & 3, 0);

  r.gs.priv_write(0x1010, 0);  // unmask
  r.gs.write_reg(0x61, 0);
  CHECK(r.gs.take_interrupt());
  CHECK(!r.gs.take_interrupt());
  r.gs.priv_write(0x1000, 2);
  r.gs.write_reg(0x60, 0x1234ull | (0xFFFFull << 32));  // SIGNAL id 0x1234, mask 0xFFFF
  CHECK_EQ(r.gs.priv_read(0x1080) & 0xFFFFFFFFu, 0x1234);
  CHECK_EQ(r.gs.csr_bits() & 3, 1);
  CHECK(r.gs.take_interrupt());
  r.gs.write_reg(0x60, 0xAB0000ull | (0xFF0000ull << 32));  // only the masked bits change
  CHECK_EQ(r.gs.priv_read(0x1080) & 0xFFFFFFFFu, 0xAB1234);
  r.gs.write_reg(0x62, 0xABCDull | (0xFFFFFFFFull << 32));  // LABEL
  CHECK_EQ(r.gs.priv_read(0x1080) >> 32, 0xABCD);
  CHECK_EQ(r.gs.priv_read(0x1080) & 0xFFFFFFFFu, 0xAB1234);

  Rig m;  // masked FINISH raises the flag but no interrupt; unmasking afterwards raises it
  m.gs.priv_write(0x1010, 0x100);  // SIGMSK only
  m.gs.write_reg(0x61, 0);
  CHECK_EQ(m.gs.csr_bits() & 2, 2);
  CHECK(m.gs.take_interrupt());
  m.gs.write_reg(0x60, 1);
  CHECK(!m.gs.take_interrupt());
}

}  // namespace

// With a worker thread the GS gets the same stream later, but SIGNAL, FINISH and LABEL are seen at once, and the drawing is the
// synchronous one, bit for bit.
static u64 pack_v(int x, int y, u32 z) { return static_cast<u64>(x * 16) | (static_cast<u64>(y * 16) << 16) | (static_cast<u64>(z) << 32); }

static void test_pipelined_gif() {
  {
    Gs gs;
    Gif gif(gs, true);
    gs.priv_write(0x1010, 0);  // unmask
    // A+D packet: SIGNAL then FINISH, the second submit holds a LABEL. Nothing is flushed: the program sees the events when it
    // submitted them, not when the worker got to them.
    u64 q[6] = {2ull | (1ull << 15) | (1ull << 60), 0xEull, 0x0000000100000001ull, 0x60ull, 0, 0x61ull};
    gif.submit(3, reinterpret_cast<const u8*>(q), 3);
    CHECK_EQ(gs.csr_bits() & 3u, 3u);
    CHECK_EQ(gs.priv_read(0x1080) & 0xFFFFFFFFu, 1);
    CHECK(gs.take_interrupt());
    CHECK(!gs.take_interrupt());
    u64 l[4] = {1ull | (1ull << 15) | (1ull << 60), 0xEull, 0xBEEFull | (0xFFFFull << 32), 0x62ull};
    gif.submit(3, reinterpret_cast<const u8*>(l), 2);
    CHECK_EQ(gs.priv_read(0x1080) >> 32, 0xBEEF);
    gif.flush();
    CHECK_EQ(gs.csr_bits() & 3u, 3u);
  }
  // The same scene through both: random sprites and triangles (flat, Gouraud, textured with STQ), blending, a Z test, an upload in
  // the middle and a read-back at the end. Memory and the bytes read back are equal.
  for (int round = 0; round < 3; ++round) {
    std::vector<u8> read[2];
    std::vector<u8> mem[2];
    for (int mode = 0; mode < 2; ++mode) {
      Rig r(mode == 1);
      r.setup(round == 2 ? kCT16 : kCT32);
      std::vector<u32> tex(16 * 16);
      for (std::size_t i = 0; i < tex.size(); ++i) tex[i] = 0xFF000000u | static_cast<u32>(i * 0x010305u);
      r.upload32(8, 1, 0, 0, 16, 16, tex);
      u32 seed = 12345u + static_cast<u32>(round);
      const auto rnd = [&seed](u32 n) { seed = seed * 1664525u + 1013904223u; return (seed >> 8) % n; };
      for (int i = 0; i < 120; ++i) {
        const bool textured = rnd(3) == 0;
        if (textured) {
          r.ad(0x06, 8 | (1ull << 14) | (0ull << 20) | (4ull << 26) | (4ull << 30) | (1ull << 34));  // TBP 8, TBW 1, CT32 16x16, RGBA
        }
        r.ad(0x42, rnd(2) ? 0x44ull : 0x48ull);  // blend (Cs-Cd)*As+Cd or the like
        const u64 flags = (textured ? F_TME : 0) | (rnd(2) ? F_ABE : 0) | (rnd(2) ? F_IIP : 0);
        if (rnd(4) == 0) {
          r.ad(0x00, P_SPRITE | flags | F_FST);
          r.ad(0x01, RGBAQ(rnd(256), rnd(256), rnd(256), rnd(256)));
          r.ad(0x03, 0);
          r.ad(0x05, pack_v(static_cast<int>(rnd(40)), static_cast<int>(rnd(20)), rnd(1000)));
          r.ad(0x03, 16 | (16u << 16));
          r.ad(0x05, pack_v(static_cast<int>(40 + rnd(24)), static_cast<int>(20 + rnd(12)), rnd(1000)));
        } else {
          r.ad(0x00, P_TRI | flags);
          for (int k = 0; k < 3; ++k) {
            r.ad(0x01, RGBAQ(rnd(256), rnd(256), rnd(256), rnd(256)));
            r.ad(0x02, (static_cast<u64>(0x3F000000u + rnd(1u << 22))) | (static_cast<u64>(0x3F000000u + rnd(1u << 22)) << 32));
            r.ad(0x05, pack_v(static_cast<int>(rnd(64)), static_cast<int>(rnd(32)), rnd(1000)));
          }
        }
        if (i % 40 == 39) {
          r.ad(0x61, 0);  // FINISH in the middle of the stream
          r.flush();
          read[mode] = r.download(kCT32, 0, 1, 0, 0, 8, 8, 8 * 8 * 4);  // a read-back needs everything drawn so far
        }
      }
      // A textured triangle in the packed formats: ST carries Q, and the RGBAQ that follows takes it.
      r.ad(0x06, 8 | (1ull << 14) | (4ull << 26) | (4ull << 30) | (1ull << 34));
      r.ad(0x00, P_TRI | F_TME);
      r.flush();
      u64 pk[2 + 3 * 6];
      pk[0] = 3ull | (1ull << 15) | (3ull << 60);  // NLOOP 3, EOP, PACKED, NREG 3
      pk[1] = 2ull | (1ull << 4) | (5ull << 8);                              // ST, RGBAQ, XYZ2
      const float qs[3] = {0.5f, 2.0f, 1.0f};
      const int xs[3] = {2, 30, 5}, ys[3] = {2, 6, 28};
      for (int k = 0; k < 3; ++k) {
        u64* d = pk + 2 + k * 6;
        d[0] = static_cast<u64>(fbits(0.25f * static_cast<float>(k))) | (static_cast<u64>(fbits(0.75f)) << 32);
        d[1] = fbits(qs[k]);
        d[2] = 200ull | (50ull << 32);
        d[3] = 100ull | (128ull << 32);
        d[4] = static_cast<u64>(xs[k] * 16) | (static_cast<u64>(ys[k] * 16) << 32);
        d[5] = static_cast<u64>(500 + k) << 4;
      }
      r.gif.submit(3, reinterpret_cast<const u8*>(pk), 1 + 3 * 3);
      r.flush();
      const u8* v = r.gs.vram();
      mem[mode].assign(v, v + Gs::kVramSize);
    }
    CHECK(read[0] == read[1]);
    CHECK(mem[0] == mem[1]);
    bool drew = false;
    for (std::size_t i = 0; i < 64 * 32 * 4; ++i) drew = drew || mem[0][i] != 0;
    CHECK(drew);
  }
}

// A program whose GS work never stops (the scene is GS bound) keeps the worker's queue non-empty. flush() (the screenshot and
// read-back path) waits for what was handed over before the call, not for a moment of silence: it returns while the program is
// still drawing. A watchdog stops the producer after 30 s so that a flush which waits for silence fails instead of hanging.
static void test_flush_under_load() {
  Rig r(true);
  r.setup();
  std::atomic<bool> stop{false};
  std::atomic<u64> sent{0};
  std::thread producer([&] {
    u32 c = 0;
    while (!stop.load()) {
      r.sprite(0, 0, 64, 32, 0xFF000000u | (c++ & 0xFFFFFF));
      sent.fetch_add(1);
    }
  });
  while (sent.load() < 2000) std::this_thread::yield();
  std::thread watchdog([&] {
    for (int i = 0; i < 300 && !stop.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    stop = true;
  });
  const auto t0 = std::chrono::steady_clock::now();
  r.gif.flush();
  const bool producer_still_running = !stop.load();
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  stop = true;
  producer.join();
  watchdog.join();
  CHECK(producer_still_running);
  CHECK(secs < 20.0);
}

// Triangles are collected and drawn in bands of rows on several threads; the memory afterwards is the one of drawing them one by one.
static void test_triangle_batches() {
  for (int round = 0; round < 4; ++round) {
    std::vector<u8> mem[2];
    for (int mode = 0; mode < 2; ++mode) {
      Rig r;
      r.gs.set_raster_threads(mode == 0 ? 0 : -1);
      const bool z16 = round == 3;
      // 640x448 frame at page 0 (CT32 or CT16), depth buffer at page 160, texture at block 0x5000 (inside the 4 MiB) or in the frame
      r.ad(0x4C, 0 | (10ull << 16) | (static_cast<u64>(round == 2 ? kCT16 : kCT32) << 24));
      r.ad(0x4E, 160 | (static_cast<u64>(z16 ? 2 : 0) << 24));
      r.ad(0x18, 8 | (8ull << 32));
      r.ad(0x40, SCISSOR(0, 639, 0, 447));
      r.ad(0x47, TEST(0, 1, 0, 0, 0, 0, 1, 3));  // depth test GEQUAL
      r.ad(0x46, 1);
      r.ad(0x1A, 1);
      r.flush();
      std::vector<u32> tex(64 * 64);
      for (std::size_t i = 0; i < tex.size(); ++i) tex[i] = (static_cast<u32>(i * 2654435761u) & 0x00FFFFFFu) | 0x80000000u;
      const u32 tex_bp = round == 1 ? 0x1000 : 0x5000;  // round 1: the texture lies inside the frame being drawn
      r.upload32(tex_bp, 1, 0, 0, 64, 64, tex);
      u32 seed = 777u + static_cast<u32>(round);
      const auto rnd = [&seed](u32 n) { seed = seed * 1664525u + 1013904223u; return (seed >> 8) % n; };
      for (int i = 0; i < 160; ++i) {
        const bool textured = rnd(2) == 0;
        if (i % 12 == 0) {  // state changes end a batch: keep it for a dozen primitives, so that they queue up
          r.ad(0x06, static_cast<u64>(tex_bp) | (1ull << 14) | (6ull << 26) | (6ull << 30) | (1ull << 34));
          r.ad(0x42, rnd(2) ? 0x44ull : 0x48ull);
        }
        const u64 flags = (textured ? F_TME : 0) | (rnd(2) ? F_ABE : 0) | (rnd(2) ? F_IIP : 0) | (rnd(3) == 0 ? F_FST : 0);
        const int kind = static_cast<int>(rnd(8));
        if (kind == 0) {  // a sprite between the triangles
          r.ad(0x00, P_SPRITE | flags);
          r.ad(0x01, RGBAQ(rnd(256), rnd(256), rnd(256), 0x80));
          r.ad(0x05, pack_v(static_cast<int>(rnd(500)), static_cast<int>(rnd(300)), rnd(5000)));
          r.ad(0x05, pack_v(static_cast<int>(100 + rnd(500)), static_cast<int>(100 + rnd(340)), rnd(5000)));
        } else {
          r.ad(0x00, (kind == 1 ? P_STRIP : P_TRI) | flags);
          const int nv = kind == 1 ? 5 : 3;
          const int cx = static_cast<int>(rnd(640)), cy = static_cast<int>(rnd(448)), span = 20 + static_cast<int>(rnd(i % 5 == 0 ? 500 : 80));
          for (int k = 0; k < nv; ++k) {
            r.ad(0x01, RGBAQ(rnd(256), rnd(256), rnd(256), rnd(256), 0.5f + static_cast<float>(rnd(100)) / 50.f));
            r.ad(0x02, static_cast<u64>(fbits(static_cast<float>(rnd(100)) / 100.f)) | (static_cast<u64>(fbits(static_cast<float>(rnd(100)) / 100.f)) << 32));
            r.ad(0x03, (rnd(64) * 16) | ((rnd(64) * 16) << 16));
            r.ad(0x05, pack_v(std::max(0, std::min(639, cx + static_cast<int>(rnd(2 * span)) - span)),
                              std::max(0, std::min(447, cy + static_cast<int>(rnd(2 * span)) - span)), rnd(20000)));
          }
        }
        r.flush();
      }
      const u8* v = r.gs.vram();
      mem[mode].assign(v, v + Gs::kVramSize);
    }
    CHECK(mem[0] == mem[1]);
    std::size_t nonzero = 0;
    for (std::size_t i = 0; i < 640 * 448 * 2; ++i) nonzero += mem[0][i] != 0;
    CHECK(nonzero > 100000);  // the scene drew something big
  }
}

// for_each_index (a page at a time, table driven) must give the index index_of() gives for every pixel of every format, for rectangles
// that start and end inside pages, buffer widths that are odd for the 128-pixel pages and bases that wrap around the end of local
// memory; every pixel of the rectangle once, none outside.
void test_page_walk() {
  const int psms[] = {gsmem::kCT32, gsmem::kCT24, gsmem::kCT16, gsmem::kCT16S, gsmem::kT8, gsmem::kT4, gsmem::kZ32, gsmem::kZ16, gsmem::kZ16S, gsmem::kZ24};
  u64 seed = 12345;
  const auto rnd = [&](u32 n) { seed = seed * 6364136223846793005ull + 1442695040888963407ull; return static_cast<u32>((seed >> 33) % n); };
  for (const int psm : psms) {
    const gsmem::Fmt& f = gsmem::fmt_of(psm);
    for (int round = 0; round < 40; ++round) {
      const u32 bw = 1 + rnd(10);
      const u32 bp = round % 5 == 0 ? 0x3FFF - rnd(300) * 32 : rnd(0x3FFF);  // some bases make the pages wrap past 4 MiB
      const u32 x0 = rnd(300), y0 = rnd(300), x1 = x0 + rnd(200) + 1, y1 = y0 + rnd(150) + 1;
      std::vector<u32> got, want;
      std::set<u64> visited;
      bool inside = true;
      gsmem::for_each_index(f, bp, bw, x0, y0, x1, y1, [&](u32 x, u32 y, u32 idx) {
        got.push_back(idx);
        want.push_back(gsmem::index_of(f, bp, bw, x, y));
        visited.insert((static_cast<u64>(y) << 32) | x);
        if (x < x0 || x >= x1 || y < y0 || y >= y1) inside = false;
      });
      CHECK_EQ(got.size(), static_cast<u64>(x1 - x0) * (y1 - y0));
      CHECK_EQ(visited.size(), got.size());
      CHECK(got == want);
      CHECK(inside);
    }
  }
  // each pixel exactly once: a 256x128 CT32 area is visited 32768 times, every index distinct
  std::set<u32> seen;
  gsmem::for_each_index(gsmem::fmt_of(gsmem::kCT32), 0, 4, 0, 0, 256, 128, [&](u32, u32, u32 idx) { seen.insert(idx); });
  CHECK_EQ(seen.size(), 256u * 128u);
}

// The row pool runs every chunk of every run exactly once, however late its workers wake. Many tiny runs one after another is what
// exposed a worker taking a chunk of the next run with the counters of the last (a chunk ran twice, the count overshot and the caller
// waited for ever: a hang once in a few runs of the old pool).
void test_row_pool_stress() {
  RowPool& pool = RowPool::instance();
  if (pool.threads() < 2) return;
  static std::atomic<int> hits[32];
  long runs_with_error = 0;
  for (int iter = 0; iter < 30000; ++iter) {
    const int n = 2 + iter % 23;
    for (int i = 0; i < 32; ++i) hits[i] = 0;
    pool.run(0, n, [&](std::int64_t b, std::int64_t e) {
      for (std::int64_t r = b; r < e; ++r) ++hits[r];
    }, 1);
    for (int i = 0; i < n; ++i) runs_with_error += hits[i] != 1;
    for (int i = n; i < 32; ++i) runs_with_error += hits[i] != 0;
  }
  CHECK_EQ(runs_with_error, 0);
}

int main() {
  test_row_pool_stress();
  test_page_walk();
  test_triangle_batches();
  test_pipelined_gif();
  test_flush_under_load();
  test_addressing();
  test_transfers();
  test_transfer_stream();
  test_flat_triangle();
  test_gouraud();
  test_strips();
  test_sprite_line_point();
  test_blend();
  test_ztest();
  test_atest();
  test_frame_formats();
  test_texture_ct32();
  test_texture_ct16();
  test_texture_clut();
  test_texture_filter();
  test_texture_wrap();
  test_texture_triangle_perspective();
  test_gif_formats();
  test_stream_split();
  test_frame_output();
  test_csr_and_signals();
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("gs tests passed");
  return 0;
}
