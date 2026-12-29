// SPDX-License-Identifier: GPL-3.0-or-later
// GPU tests: synthetic GP0/GP1 command streams checked against independently computed expectations. No game data.
#include <cstdlib>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "ps1rt/machine.hpp"

using namespace ps1rt;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)
#define CHECK_EQ(a, b)                                                                                                         \
  do {                                                                                                                         \
    const long long va_ = static_cast<long long>(a), vb_ = static_cast<long long>(b);                                          \
    if (va_ != vb_) {                                                                                                          \
      std::fprintf(stderr, "%s:%d: CHECK_EQ failed: %s = 0x%llx, %s = 0x%llx\n", __FILE__, __LINE__, #a, va_, #b, vb_);       \
      ++g_failures;                                                                                                            \
    }                                                                                                                          \
  } while (0)

namespace {

struct Fixture {
  Machine m;
  Gpu& g = m.gpu;
  void gp0(u32 w) { g.write(0, 4, w); }
  void gp1(u32 w) { g.write(4, 4, w); }
  static u32 xy(int x, int y) { return static_cast<u32>(x & 0x7ff) | static_cast<u32>(y & 0x7ff) << 16; }
  u16 px(int x, int y) const { return g.vram()[y * 1024 + x]; }
  void setup() {
    gp1(0x00000000);
    gp0(0xe3000000);
    gp0(0xe4000000 | 1023 | 511 << 10);
    gp0(0xe5000000);
    gp0(0xe1000000);
    gp0(0xe6000000);
  }
  void upload(int x, int y, int w, int h, const std::vector<u16>& data) {
    gp0(0xa0000000);
    gp0(xy(x, y));
    gp0(xy(w, h));
    for (size_t i = 0; i < data.size(); i += 2) gp0(data[i] | (i + 1 < data.size() ? static_cast<u32>(data[i + 1]) << 16 : 0));
  }
  std::vector<u16> download(int x, int y, int w, int h) {
    gp0(0xc0000000);
    gp0(xy(x, y));
    gp0(xy(w, h));
    std::vector<u16> out;
    for (int i = 0; i < (w * h + 1) / 2; ++i) {
      const u32 v = g.read(0, 4);
      out.push_back(static_cast<u16>(v));
      out.push_back(static_cast<u16>(v >> 16));
    }
    out.resize(static_cast<size_t>(w) * h);
    return out;
  }
  void clear(int x, int y, int w, int h, u32 rgb = 0) {  // fill rectangle (x multiple of 16, w multiple of 16)
    gp0(0x02000000 | rgb);
    gp0(xy(x, y));
    gp0(xy(w, h));
  }
};

u16 c555(int r, int g, int b) { return static_cast<u16>(r | g << 5 | b << 10); }

void test_reset_and_status(Fixture& f) {
  f.gp1(0x00000000);
  CHECK_EQ(f.g.read(4, 4), 0x14802000);
  f.gp1(0x03000000);  // display on
  CHECK_EQ(f.g.read(4, 4) & (1u << 23), 0);
  f.gp1(0x04000002);  // DMA direction CPU->GPU
  CHECK_EQ((f.g.read(4, 4) >> 29) & 3, 2);
  CHECK_EQ((f.g.read(4, 4) >> 25) & 1, 1);
  f.gp1(0x04000003);  // GPU->CPU: no data pending
  CHECK_EQ((f.g.read(4, 4) >> 25) & 1, 0);
  f.gp1(0x04000000);
  CHECK_EQ((f.g.read(4, 4) >> 25) & 1, 0);
  f.gp1(0x08000001 | 0x08 | 0x20 | 0x04);  // 320, PAL, interlace, 480 lines
  const u32 s = f.g.read(4, 4);
  CHECK_EQ((s >> 17) & 3, 1);
  CHECK_EQ((s >> 20) & 1, 1);
  CHECK_EQ((s >> 22) & 1, 1);
  CHECK_EQ((s >> 19) & 1, 1);
  f.gp1(0x08000040);  // 368 wide
  CHECK_EQ((f.g.read(4, 4) >> 16) & 1, 1);
  // draw mode bits
  f.gp0(0xe1000000 | 3 | 1 << 4 | 2 << 5 | 1 << 7 | 1 << 9 | 1 << 10);
  const u32 t = f.g.read(4, 4);
  CHECK_EQ(t & 0x7ff, 3 | 1 << 4 | 2 << 5 | 1 << 7 | 1 << 9 | 1 << 10);
  f.gp0(0xe6000003);
  CHECK_EQ((f.g.read(4, 4) >> 11) & 3, 3);
  // GP0(1Fh) sets the IRQ flag and raises Irq::Gpu; GP1(02h) clears the flag.
  f.m.i_stat = 0;
  f.gp0(0x1f000000);
  CHECK_EQ((f.g.read(4, 4) >> 24) & 1, 1);
  CHECK((f.m.i_stat & (1u << 1)) != 0);
  f.gp1(0x02000000);
  CHECK_EQ((f.g.read(4, 4) >> 24) & 1, 0);
  // GPU info
  f.gp0(0xe2000000 | 0x12345);
  f.gp1(0x10000002);
  CHECK_EQ(f.g.read(0, 4), 0x12345);
  f.gp0(0xe3000000 | 7 | 9 << 10);
  f.gp1(0x10000003);
  CHECK_EQ(f.g.read(0, 4), 7 | 9 << 10);
  f.gp0(0xe5000000 | 0x7ff | 3 << 11);
  f.gp1(0x10000005);
  CHECK_EQ(f.g.read(0, 4), 0x7ff | 3 << 11);
  f.gp1(0x10000007);
  CHECK_EQ(f.g.read(0, 4), 2);
}

void test_transfers(Fixture& f) {
  f.setup();
  std::vector<u16> data;
  for (int i = 0; i < 15; ++i) data.push_back(static_cast<u16>(0x1234 + i * 0x111));
  f.upload(10, 20, 5, 3, data);  // odd pixel count: the last word has one pixel
  CHECK_EQ(f.px(10, 20), 0x1234);
  CHECK_EQ(f.px(14, 20), 0x1234 + 4 * 0x111);
  CHECK_EQ(f.px(10, 21), 0x1234 + 5 * 0x111);
  CHECK_EQ(f.px(14, 22), 0x1234 + 14 * 0x111);
  CHECK_EQ(f.px(15, 22), 0);
  CHECK(f.download(10, 20, 5, 3) == data);
  // The transfer ended: the next GP0 word is a command again.
  f.gp0(0xe1000000 | 5);
  CHECK_EQ(f.g.read(4, 4) & 15, 5);
  CHECK_EQ((f.g.read(4, 4) >> 27) & 1, 0);

  // DMA paths: block upload and download.
  const u32 words[] = {0xa0000000, Fixture::xy(100, 100), Fixture::xy(4, 2), 0x00020001, 0x00040003, 0x00060005, 0x00080007};
  f.g.dma_write(words, 7);
  CHECK_EQ(f.px(100, 100), 1);
  CHECK_EQ(f.px(103, 101), 8);
  const u32 rd[] = {0xc0000000, Fixture::xy(100, 100), Fixture::xy(4, 2)};
  f.g.dma_write(rd, 3);
  f.gp1(0x04000003);
  CHECK_EQ((f.g.read(4, 4) >> 25) & 1, 1);
  CHECK_EQ((f.g.read(4, 4) >> 27) & 1, 1);
  u32 out[4];
  f.g.dma_read(out, 4);
  CHECK_EQ(out[0], 0x00020001);
  CHECK_EQ(out[3], 0x00080007);
  CHECK_EQ((f.g.read(4, 4) >> 27) & 1, 0);

  // Wrap-around at the VRAM edge (x 1022..1025 -> 1022,1023,0,1).
  f.upload(1022, 5, 4, 1, {0xa, 0xb, 0xc, 0xd});
  CHECK_EQ(f.px(1023, 5), 0xb);
  CHECK_EQ(f.px(0, 5), 0xc);
  CHECK_EQ(f.px(1, 5), 0xd);

  // VRAM to VRAM
  f.gp0(0x80000000);
  f.gp0(Fixture::xy(10, 20));
  f.gp0(Fixture::xy(300, 400));
  f.gp0(Fixture::xy(5, 3));
  CHECK(f.download(300, 400, 5, 3) == data);

  // Fill: x aligned down to 16, width rounded up to 16, ignores mask/clip; colour cut to 5 bits.
  f.clear(0, 0, 1, 1, 0);  // zero-ish
  f.gp0(0x02000000 | 0xf8 | 0x80 << 8 | 0x08 << 16);
  f.gp0(Fixture::xy(0x25, 50));
  f.gp0(Fixture::xy(17, 4));
  const u16 fc = c555(31, 16, 1);
  CHECK_EQ(f.px(0x20, 50), fc);
  CHECK_EQ(f.px(0x20 + 31, 53), fc);
  CHECK_EQ(f.px(0x20 + 32, 50), 0);
  CHECK_EQ(f.px(0x1f, 50), 0);
  CHECK_EQ(f.px(0x20, 54), 0);
}

// Reference rasterization of the top-left rule, computed per pixel with exact rational arithmetic on the pixel's integer position.
bool ref_inside(int ax, int ay, int bx, int by, int cx, int cy, int x, int y) {
  long area = static_cast<long>(bx - ax) * (cy - ay) - static_cast<long>(by - ay) * (cx - ax);
  if (area < 0) {
    std::swap(bx, cx);
    std::swap(by, cy);
  }
  const int V[3][2] = {{ax, ay}, {bx, by}, {cx, cy}};
  for (int e = 0; e < 3; ++e) {
    const int px0 = V[e][0], py0 = V[e][1], px1 = V[(e + 1) % 3][0], py1 = V[(e + 1) % 3][1];
    const long cross = static_cast<long>(px1 - px0) * (y - py0) - static_cast<long>(py1 - py0) * (x - px0);
    const bool top = py0 == py1 && px1 > px0, left = py1 < py0;
    if (cross < 0 || (cross == 0 && !(top || left))) return false;
  }
  return true;
}

void test_flat_triangles(Fixture& f) {
  f.setup();
  // Right triangle: pixels with x+y < 8 (hypotenuse is a right edge and excluded; top and left edges included).
  f.gp0(0x20ff8040);
  f.gp0(Fixture::xy(300, 100));
  f.gp0(Fixture::xy(308, 100));
  f.gp0(Fixture::xy(300, 108));
  int n = 0;
  const u16 c = c555(0x40 >> 3, 0x80 >> 3, 0xff >> 3);
  for (int j = 0; j < 12; ++j)
    for (int i = 0; i < 12; ++i) {
      const bool want = i < 8 && j < 8 && i + j < 8;
      CHECK_EQ(f.px(300 + i, 100 + j), want ? c : 0);
      n += f.px(300 + i, 100 + j) != 0;
    }
  CHECK_EQ(n, 36);

  // Same triangle, opposite winding.
  f.gp0(0x20ff8040);
  f.gp0(Fixture::xy(300, 120));
  f.gp0(Fixture::xy(300, 128));
  f.gp0(Fixture::xy(308, 120));
  n = 0;
  for (int j = 0; j < 12; ++j)
    for (int i = 0; i < 12; ++i) n += f.px(300 + i, 120 + j) != 0;
  CHECK_EQ(n, 36);

  // Arbitrary triangle against the reference rule, both windings.
  const int T[3][2] = {{405, 203}, {431, 211}, {412, 240}};
  for (int w = 0; w < 2; ++w) {
    f.clear(400, 200, 48, 48);
    f.gp0(0x20ffffff);
    f.gp0(Fixture::xy(T[0][0], T[0][1]));
    f.gp0(Fixture::xy(T[w ? 2 : 1][0], T[w ? 2 : 1][1]));
    f.gp0(Fixture::xy(T[w ? 1 : 2][0], T[w ? 1 : 2][1]));
    int bad = 0;
    for (int y = 200; y < 248; ++y)
      for (int x = 400; x < 448; ++x)
        bad += (f.px(x, y) == c555(31, 31, 31)) != ref_inside(T[0][0], T[0][1], T[1][0], T[1][1], T[2][0], T[2][1], x, y);
    CHECK_EQ(bad, 0);
  }

  // A quad built of two triangles covers each pixel exactly once: additive blending of 1/31 would show a 2 on overlaps.
  f.gp0(0xe1000020);  // semi-transparency mode 1 (B+F)
  f.gp0(0x2a080808);
  f.gp0(Fixture::xy(20, 200));
  f.gp0(Fixture::xy(36, 200));
  f.gp0(Fixture::xy(20, 216));
  f.gp0(Fixture::xy(36, 216));
  int bad = 0;
  for (int y = 198; y < 218; ++y)
    for (int x = 18; x < 38; ++x) {
      const bool in = x >= 20 && x < 36 && y >= 200 && y < 216;
      bad += f.px(x, y) != (in ? c555(1, 1, 1) : 0);
    }
  CHECK_EQ(bad, 0);

  // A skewed quad (non-rectangular shared diagonal) also has no overlap or gap relative to the reference.
  f.clear(500, 300, 64, 64);
  const int Q[4][2] = {{510, 305}, {545, 312}, {506, 340}, {540, 352}};
  f.gp0(0x2a080808);
  for (int i = 0; i < 4; ++i) f.gp0(Fixture::xy(Q[i][0], Q[i][1]));
  bad = 0;
  for (int y = 300; y < 364; ++y)
    for (int x = 500; x < 564; ++x) {
      const int cov = ref_inside(Q[0][0], Q[0][1], Q[1][0], Q[1][1], Q[2][0], Q[2][1], x, y) +
                      ref_inside(Q[1][0], Q[1][1], Q[2][0], Q[2][1], Q[3][0], Q[3][1], x, y);
      bad += f.px(x, y) != c555(cov, cov, cov);
    }
  CHECK_EQ(bad, 0);
}

void test_gouraud(Fixture& f) {
  f.setup();
  f.clear(0, 256, 64, 64);
  const int X[3] = {4, 52, 8}, Y[3] = {260, 266, 308};
  const int C[3][3] = {{255, 0, 0}, {0, 255, 64}, {0, 40, 255}};
  f.gp0(0x30000000 | C[0][0] | C[0][1] << 8 | C[0][2] << 16);
  f.gp0(Fixture::xy(X[0], Y[0]));
  f.gp0(C[1][0] | C[1][1] << 8 | C[1][2] << 16);
  f.gp0(Fixture::xy(X[1], Y[1]));
  f.gp0(C[2][0] | C[2][1] << 8 | C[2][2] << 16);
  f.gp0(Fixture::xy(X[2], Y[2]));
  const double area = static_cast<double>(X[1] - X[0]) * (Y[2] - Y[0]) - static_cast<double>(Y[1] - Y[0]) * (X[2] - X[0]);
  int checked = 0, bad = 0;
  for (int y = 256; y < 320; ++y)
    for (int x = 0; x < 64; ++x) {
      const double l1 = ((x - X[0]) * (Y[2] - Y[0]) - (y - Y[0]) * (X[2] - X[0])) / area;
      const double l2 = ((X[1] - X[0]) * (y - Y[0]) - (Y[1] - Y[0]) * (x - X[0])) / area;
      const double l0 = 1 - l1 - l2;
      const u16 p = f.px(x, y);
      if (l0 > 1e-9 && l1 > 1e-9 && l2 > 1e-9) {
        ++checked;
        for (int k = 0; k < 3; ++k) {
          const double e = l0 * C[0][k] + l1 * C[1][k] + l2 * C[2][k];
          const int got = (p >> (5 * k)) & 31, want = static_cast<int>(e) >> 3;
          bad += std::abs(got - want) > 1;
        }
      } else if (l0 < -1e-9 || l1 < -1e-9 || l2 < -1e-9) {
        bad += p != 0;
      }
    }
  CHECK(checked > 1000);
  CHECK_EQ(bad, 0);

  // Ordered dithering: a flat 128-grey Gouraud triangle becomes 15/16 depending on the pixel position.
  static const int D[4][4] = {{-4, 0, -3, 1}, {2, -2, 3, -1}, {-3, 1, -4, 0}, {3, -1, 2, -2}};
  f.clear(64, 256, 64, 64);
  f.gp0(0xe1000200);
  f.gp0(0x30808080);
  f.gp0(Fixture::xy(64, 256));
  f.gp0(0x808080);
  f.gp0(Fixture::xy(100, 256));
  f.gp0(0x808080);
  f.gp0(Fixture::xy(64, 292));
  bad = 0;
  for (int y = 258; y < 270; ++y)
    for (int x = 66; x < 80; ++x) {
      const int v = (128 + D[y & 3][x & 3]) >> 3;
      bad += f.px(x, y) != c555(v, v, v);
    }
  CHECK_EQ(bad, 0);
  // Without the dither bit the same triangle is flat.
  f.gp0(0xe1000000);
  f.clear(64, 256, 64, 64);
  f.gp0(0x30808080);
  f.gp0(Fixture::xy(64, 256));
  f.gp0(0x808080);
  f.gp0(Fixture::xy(100, 256));
  f.gp0(0x808080);
  f.gp0(Fixture::xy(64, 292));
  CHECK_EQ(f.px(70, 258), c555(16, 16, 16));
  CHECK_EQ(f.px(71, 259), c555(16, 16, 16));
}

void test_rect_semi_mask_clip(Fixture& f) {
  f.setup();
  const u32 bg = 80 | 160 << 8 | 240 << 16;  // 10,20,30 in 5 bits
  const int exp[4][3] = {{9, 14, 19}, {18, 28, 31}, {2, 12, 22}, {12, 22, 31}};
  for (int mode = 0; mode < 4; ++mode) {
    f.clear(16 * mode, 100, 16, 16, bg);
    f.gp0(0xe1000000 | mode << 5);
    f.gp0(0x72404040);  // 8x8 semi-transparent grey (8,8,8)
    f.gp0(Fixture::xy(16 * mode + 2, 102));
    CHECK_EQ(f.px(16 * mode + 2, 102), c555(exp[mode][0], exp[mode][1], exp[mode][2]));
    CHECK_EQ(f.px(16 * mode + 9, 109), c555(exp[mode][0], exp[mode][1], exp[mode][2]));
    CHECK_EQ(f.px(16 * mode + 10, 109), c555(10, 20, 30));
    CHECK_EQ(f.px(16 * mode + 1, 102), c555(10, 20, 30));
  }
  f.gp0(0xe1000000);

  // 1x1 and 16x16 sizes, variable size.
  f.clear(64, 100, 32, 32);
  f.gp0(0x68ff0000);
  f.gp0(Fixture::xy(65, 101));
  CHECK_EQ(f.px(65, 101), c555(0, 0, 31));
  CHECK_EQ(f.px(66, 101), 0);
  f.gp0(0x78ff0000);
  f.gp0(Fixture::xy(70, 104));
  CHECK_EQ(f.px(70, 104), c555(0, 0, 31));
  CHECK_EQ(f.px(85, 119), c555(0, 0, 31));
  CHECK_EQ(f.px(86, 119), 0);
  CHECK_EQ(f.px(85, 120), 0);
  f.gp0(0x6000ff00);
  f.gp0(Fixture::xy(64, 124));
  f.gp0(Fixture::xy(3, 2));
  CHECK_EQ(f.px(66, 125), c555(0, 31, 0));
  CHECK_EQ(f.px(67, 125), 0);
  CHECK_EQ(f.px(66, 126), 0);

  // Mask bit: set while drawing, then respected by the check.
  f.clear(128, 100, 32, 32);
  f.gp0(0xe6000001);
  f.gp0(0x68000080);
  f.gp0(Fixture::xy(130, 102));
  CHECK_EQ(f.px(130, 102), 0x8000 | c555(16, 0, 0));
  f.gp0(0xe6000002);  // check only
  f.gp0(0x680000ff);
  f.gp0(Fixture::xy(130, 102));
  f.gp0(Fixture::xy(0, 0));  // dummy word starts a new (nop) command; harmless
  CHECK_EQ(f.px(130, 102), 0x8000 | c555(16, 0, 0));
  f.gp0(0x680000ff);
  f.gp0(Fixture::xy(131, 102));
  CHECK_EQ(f.px(131, 102), c555(31, 0, 0));
  f.gp0(0xe6000000);

  // Drawing area and offset: a 16x16 rect at (0,0) with offset (5,5) clipped to 10..19.
  f.clear(256, 128, 64, 64);
  f.gp0(0xe5000000 | (256 + 5) | (128 + 5) << 11);
  f.gp0(0xe3000000 | 266 | 138 << 10);
  f.gp0(0xe4000000 | 275 | 147 << 10);
  f.gp0(0x78ffffff);
  f.gp0(Fixture::xy(0, 0));
  CHECK_EQ(f.px(265, 138), 0);
  CHECK_EQ(f.px(266, 137), 0);
  CHECK_EQ(f.px(266, 138), 0x7fff);
  CHECK_EQ(f.px(275, 147), 0x7fff);
  CHECK_EQ(f.px(276, 147), 0);
  CHECK_EQ(f.px(275, 148), 0);
  // Negative offsets are signed 11-bit.
  f.gp0(0xe3000000);
  f.gp0(0xe4000000 | 1023 | 511 << 10);
  f.gp0(0xe5000000 | (0x800 - 4) | (0x800 - 2) << 11);
  f.gp0(0x68ff00ff);
  f.gp0(Fixture::xy(300 + 4, 130 + 2));
  CHECK_EQ(f.px(300, 130), c555(31, 0, 31));
}

void test_textures(Fixture& f) {
  f.setup();
  // 4-bit texture: 16x16 texels at VRAM x=64.. (texture page x=1), index (u+v)&15; CLUT at (0,500).
  std::vector<u16> tex4(4 * 16), clut(16), tex8(8 * 16), tex15(16 * 16);
  for (int v = 0; v < 16; ++v) {
    for (int h = 0; h < 4; ++h) {
      u16 w = 0;
      for (int k = 0; k < 4; ++k) w |= static_cast<u16>(((h * 4 + k + v) & 15) << (4 * k));
      tex4[v * 4 + h] = w;
    }
    for (int h = 0; h < 8; ++h) {
      u16 w = 0;
      for (int k = 0; k < 2; ++k) w |= static_cast<u16>(((h * 2 + k + v) & 15) * 16 + 3) << (8 * k);
      tex8[v * 8 + h] = w;
    }
    for (int u = 0; u < 16; ++u) tex15[v * 16 + u] = static_cast<u16>(c555(u * 2, v * 2, (u ^ v) & 31) | ((u + v) & 1 ? 0x8000 : 0));
  }
  for (int i = 0; i < 16; ++i) clut[i] = i == 0 ? 0 : c555(i, 31 - i, (i * 2) & 31);
  f.upload(64, 0, 4, 16, tex4);
  f.upload(128, 0, 8, 16, tex8);
  f.upload(256, 0, 16, 16, tex15);
  f.upload(0, 500, 16, 1, clut);
  std::vector<u16> clut8(256, 0);
  for (int i = 0; i < 256; ++i) clut8[i] = i == 0 ? 0 : c555(i & 31, (i >> 3) & 31, 7);
  f.upload(0, 501, 256, 1, clut8);

  const u32 clut4 = 0 | 500 << 6, clut8id = 0 | 501 << 6;
  // --- 4-bit raw sprite
  f.clear(96, 100, 32, 32);
  f.gp0(0xe1000001);  // tpx=1, 4-bit
  f.gp0(0x65000000);
  f.gp0(Fixture::xy(100, 100));
  f.gp0(clut4 << 16);
  f.gp0(Fixture::xy(16, 16));
  int bad = 0;
  for (int v = 0; v < 16; ++v)
    for (int u = 0; u < 16; ++u) bad += f.px(100 + u, 100 + v) != clut[(u + v) & 15];
  CHECK_EQ(bad, 0);
  CHECK_EQ(f.px(100, 100), 0);  // index 0 -> transparent texel, background kept

  // --- modulated by 0x40: half brightness
  f.clear(96, 100, 32, 32);
  f.gp0(0x64404040);
  f.gp0(Fixture::xy(100, 100));
  f.gp0(clut4 << 16);
  f.gp0(Fixture::xy(16, 16));
  bad = 0;
  for (int v = 0; v < 16; ++v)
    for (int u = 0; u < 16; ++u) {
      const u16 t = clut[(u + v) & 15];
      if (t == 0) { bad += f.px(100 + u, 100 + v) != 0; continue; }
      const int r = (((t & 31) << 3) * 0x40 >> 7) >> 3, g = ((((t >> 5) & 31) << 3) * 0x40 >> 7) >> 3, b = ((((t >> 10) & 31) << 3) * 0x40 >> 7) >> 3;
      bad += f.px(100 + u, 100 + v) != c555(r, g, b);
    }
  CHECK_EQ(bad, 0);
  // brightness > 0x80 saturates
  f.clear(96, 100, 32, 32);
  f.gp0(0x64ffffff);
  f.gp0(Fixture::xy(100, 100));
  f.gp0(clut4 << 16);
  f.gp0(Fixture::xy(16, 16));
  // texel idx 1 = (r1, g30, b2): r 8*255>>7=15>>3=1, g saturates to 31, b 16*255>>7=31>>3=3
  CHECK_EQ(f.px(101, 100), c555(1, 31, 3));

  // --- 8-bit raw sprite
  f.clear(96, 100, 32, 32);
  f.gp0(0xe1000000 | 2 | 1 << 7);  // tpx=2 -> x=128, 8-bit
  f.gp0(0x65000000);
  f.gp0(Fixture::xy(100, 100));
  f.gp0(clut8id << 16);
  f.gp0(Fixture::xy(16, 16));
  bad = 0;
  for (int v = 0; v < 16; ++v)
    for (int u = 0; u < 16; ++u) bad += f.px(100 + u, 100 + v) != clut8[((u + v) & 15) * 16 + 3];
  CHECK_EQ(bad, 0);

  // --- 15-bit raw sprite with a texture window forcing u to 8..15 (mask 1 unit, offset 1 unit)
  f.clear(96, 100, 32, 32);
  f.gp0(0xe1000000 | 4 | 2 << 7);  // tpx=4 -> x=256, 15-bit
  f.gp0(0xe2000000 | 1 | 1 << 10);
  f.gp0(0x65000000);
  f.gp0(Fixture::xy(100, 100));
  f.gp0(0);
  f.gp0(Fixture::xy(16, 16));
  bad = 0;
  for (int v = 0; v < 16; ++v)
    for (int u = 0; u < 16; ++u) bad += f.px(100 + u, 100 + v) != (tex15[v * 16 + ((u & ~8) | 8)] & 0x7fff);
  CHECK_EQ(bad, 0);
  f.gp0(0xe2000000);
  // x flip + y flip: u runs downwards
  f.clear(96, 100, 32, 32);
  f.gp0(0xe1000000 | 4 | 2 << 7 | 1 << 12 | 1 << 13);
  f.gp0(0x65000000);
  f.gp0(Fixture::xy(100, 100));
  f.gp0(15 | 15 << 8);
  f.gp0(Fixture::xy(16, 16));
  bad = 0;
  for (int v = 0; v < 16; ++v)
    for (int u = 0; u < 16; ++u) bad += f.px(100 + u, 100 + v) != (tex15[(15 - v) * 16 + (15 - u)] & 0x7fff);
  CHECK_EQ(bad, 0);

  // Semi-transparent textured: only texels with bit 15 are blended (mode 1 additive over a grey background).
  f.clear(96, 100, 32, 32, 0x404040);  // 8,8,8
  f.gp0(0xe1000000 | 4 | 2 << 7 | 1 << 5);
  f.clear(96, 100, 32, 32, 0x404040);
  f.gp0(0x67000000);
  f.gp0(Fixture::xy(100, 100));
  f.gp0(0);
  f.gp0(Fixture::xy(16, 2));
  bad = 0;
  for (int v = 0; v < 2; ++v)
    for (int u = 0; u < 16; ++u) {
      const u16 t = tex15[v * 16 + u];
      u16 want;
      if (t == 0) want = c555(8, 8, 8);  // transparent texel: pixel untouched
      else if (t & 0x8000) want = c555(std::min(31, 8 + (t & 31)), std::min(31, 8 + ((t >> 5) & 31)), std::min(31, 8 + ((t >> 10) & 31)));
      else want = t & 0x7fff;
      bad += f.px(100 + u, 100 + v) != want;
    }
  CHECK_EQ(bad, 0);

  // --- textured quad mapped 1:1 (flat, modulated by 0x80 = identity) using the 4-bit texture/CLUT
  f.gp0(0xe1000000);
  f.clear(192, 40, 48, 48);
  f.gp0(0x2c808080);
  f.gp0(Fixture::xy(200, 50));
  f.gp0(0 | 0 << 8 | clut4 << 16);
  f.gp0(Fixture::xy(216, 50));
  f.gp0(16 | 0 << 8 | 1u << 16);  // texture page: x=64, 4-bit
  f.gp0(Fixture::xy(200, 66));
  f.gp0(0 | 16 << 8);
  f.gp0(Fixture::xy(216, 66));
  f.gp0(16 | 16 << 8);
  bad = 0;
  for (int v = 0; v < 16; ++v)
    for (int u = 0; u < 16; ++u) bad += f.px(200 + u, 50 + v) != clut[(u + v) & 15];
  CHECK_EQ(bad, 0);
  CHECK_EQ(f.px(216, 50), 0);
  CHECK_EQ(f.px(200, 66), 0);
  // The texture page word updated the draw-mode state (visible in GPUSTAT).
  CHECK_EQ(f.g.read(4, 4) & 0x1ff, 1);

  // --- textured triangle with 2x magnification: u = x/2.
  f.gp0(0xe1000000 | 4 | 2 << 7);
  f.clear(192, 40, 48, 48);
  f.gp0(0x24808080);
  f.gp0(Fixture::xy(200, 50));
  f.gp0(0 | 0 << 8);
  f.gp0(Fixture::xy(232, 50));
  f.gp0(16 | 0 << 8 | (4u | 2 << 7) << 16);
  f.gp0(Fixture::xy(200, 82));
  f.gp0(0 | 16 << 8);
  bad = 0;
  int checked = 0;
  for (int y = 51; y < 80; ++y)
    for (int x = 201; x < 230; ++x) {
      if (!ref_inside(200, 50, 232, 50, 200, 82, x, y)) continue;
      // interior pixels away from the hypotenuse
      if ((x - 200) + (y - 50) > 28) continue;
      ++checked;
      const int u = (x - 200) / 2, v = (y - 50) / 2;
      const u16 want = tex15[v * 16 + u] & 0x7fff;
      const u16 got = f.px(x, y);
      if (want == 0) continue;
      bad += got != want;
    }
  CHECK(checked > 100);
  CHECK_EQ(bad, 0);
}

void test_lines(Fixture& f) {
  f.setup();
  f.clear(0, 320, 64, 32);
  f.gp0(0x40ffffff);
  f.gp0(Fixture::xy(10, 330));
  f.gp0(Fixture::xy(20, 330));
  for (int x = 9; x < 23; ++x) CHECK_EQ(f.px(x, 330), (x >= 10 && x <= 20) ? 0x7fff : 0);
  f.gp0(0x40ffffff);
  f.gp0(Fixture::xy(30, 321));
  f.gp0(Fixture::xy(35, 326));
  for (int i = 0; i <= 5; ++i) CHECK_EQ(f.px(30 + i, 321 + i), 0x7fff);
  CHECK_EQ(f.px(31, 321), 0);
  // Gouraud line red -> blue over 10 pixels
  f.gp0(0x50ff0000);
  f.gp0(Fixture::xy(0, 340));
  f.gp0(0x0000ff);
  f.gp0(Fixture::xy(10, 340));
  CHECK_EQ(f.px(0, 340), c555(0, 0, 31));
  CHECK_EQ(f.px(10, 340), c555(31, 0, 0));
  const int mid = (f.px(5, 340) >> 10) & 31;
  CHECK(mid >= 15 && mid <= 16);
  // Poly-line with terminator: (40,350) -> (50,350) -> (50,360), then 0x55555555
  f.gp0(0x48ffffff);
  f.gp0(Fixture::xy(40, 350));
  f.gp0(Fixture::xy(50, 350));
  f.gp0(Fixture::xy(50, 359));
  f.gp0(0x55555555);
  CHECK_EQ(f.px(45, 350), 0x7fff);
  CHECK_EQ(f.px(50, 355), 0x7fff);
  CHECK_EQ(f.px(50, 359), 0x7fff);
  // After the terminator commands decode normally again.
  f.gp0(0x68ffffff);
  f.gp0(Fixture::xy(5, 345));
  CHECK_EQ(f.px(5, 345), 0x7fff);
  // Shaded poly-line
  f.gp0(0x58ff0000);
  f.gp0(Fixture::xy(0, 352));
  f.gp0(0x00ff00);
  f.gp0(Fixture::xy(8, 352));
  f.gp0(0x0000ff);
  f.gp0(Fixture::xy(8, 359));
  f.gp0(0x55555555);
  CHECK_EQ(f.px(0, 352), c555(0, 0, 31));
  CHECK_EQ(f.px(8, 352), c555(0, 31, 0));
  CHECK_EQ(f.px(8, 359), c555(31, 0, 0));
}

void test_timing(Fixture& f) {
  f.gp1(0x00000000);
  const u64 cps = f.g.cycles_per_scanline();
  const u64 frame = cps * 263;
  // NTSC: one vblank IRQ per 263 scanlines, first at scanline 240.
  u64 irqs = 0;
  u64 t = 0;
  for (; t <= frame * 10; t += 2048) {
    f.m.cpu.cycles = t;
    f.m.i_stat = 0;
    f.g.tick(t);
    irqs += f.m.i_stat & 1;
  }
  CHECK_EQ(irqs, 10);
  CHECK_EQ(f.g.frames(), 10);
  // Big catch-up: several frames in one call still count each.
  f.m.cpu.cycles = frame * 15 + 1;
  f.g.tick(f.m.cpu.cycles);
  CHECK_EQ(f.g.frames(), 15);
  CHECK(!f.g.in_vblank());
  f.m.cpu.cycles = frame * 15 + 250 * cps;
  CHECK(f.g.in_vblank());
  f.m.cpu.cycles = frame * 15 + 100 * cps;
  CHECK(!f.g.in_vblank());
  CHECK(!f.g.in_hblank());
  f.m.cpu.cycles = frame * 15 + 100 * cps + cps - 5;
  CHECK(f.g.in_hblank());
  // Cadence just before / after the boundary.
  Fixture h;
  h.m.cpu.cycles = 240 * cps - 1;
  h.m.i_stat = 0;
  h.g.tick(h.m.cpu.cycles);
  CHECK_EQ(h.m.i_stat & 1, 0);
  h.m.cpu.cycles = 240 * cps;
  h.g.tick(h.m.cpu.cycles);
  CHECK_EQ(h.m.i_stat & 1, 1);
  CHECK_EQ(h.g.frames(), 1);

  // PAL: 314 lines per frame at 50 Hz.
  Fixture p;
  p.gp1(0x08000008);
  const u64 pc = p.g.cycles_per_scanline();
  CHECK(pc > cps);
  const u64 pframe = pc * 314;
  CHECK(std::abs(static_cast<double>(kCpuHz) / pframe - 50.0) < 0.5);
  CHECK(std::abs(static_cast<double>(kCpuHz) / frame - 59.94) < 0.5);
  irqs = 0;
  for (t = 0; t <= pframe * 7; t += 2048) {
    p.m.cpu.cycles = t;
    p.m.i_stat = 0;
    p.g.tick(t);
    irqs += p.m.i_stat & 1;
  }
  CHECK_EQ(irqs, 7);

  // GPUSTAT bit 31 toggles per frame in interlaced mode.
  Fixture q;
  q.gp1(0x08000020);
  int toggles = 0;
  u32 last = 2;
  for (int fr = 0; fr < 6; ++fr) {
    q.m.cpu.cycles = frame * fr + 10 * cps;
    q.g.tick(q.m.cpu.cycles);
    const u32 b = q.g.read(4, 4) >> 31;
    if (last != 2 && b != last) ++toggles;
    last = b;
  }
  CHECK_EQ(toggles, 5);
  // Non-interlaced: 0 in vblank.
  Fixture r;
  r.m.cpu.cycles = 250 * cps;
  CHECK_EQ(r.g.read(4, 4) >> 31, 0);
  r.m.cpu.cycles = 11 * cps;
  CHECK_EQ(r.g.read(4, 4) >> 31, 1);
  r.m.cpu.cycles = 12 * cps;
  CHECK_EQ(r.g.read(4, 4) >> 31, 0);
}

void test_display(Fixture& f) {
  f.setup();
  std::vector<u32> img;
  int w = 0, h = 0;
  f.gp1(0x00000000);
  CHECK(!f.g.display(img, w, h));  // disabled after reset
  f.gp1(0x03000000);
  f.gp1(0x08000001);  // 320 wide
  f.upload(0, 0, 4, 1, {0x7fff, 0x001f, 0x03e0, 0x7c00});
  f.upload(10, 20, 2, 1, {c555(1, 2, 3), 0});
  CHECK(f.g.display(img, w, h));
  CHECK_EQ(w, 320);
  CHECK_EQ(h, 240);
  CHECK_EQ(img.size(), 320 * 240);
  CHECK_EQ(img[0], 0xffffffffu);
  CHECK_EQ(img[1], 0xff0000ffu);
  CHECK_EQ(img[2], 0xff00ff00u);
  CHECK_EQ(img[3], 0xffff0000u);
  CHECK_EQ(img[20 * 320 + 10], 0xff000000u | (3 << 3 | 3 >> 2) << 16 | (2 << 3 | 2 >> 2) << 8 | (1 << 3 | 1 >> 2));
  // Display start moves the window.
  f.gp1(0x05000000 | 10 | 20 << 10);
  CHECK(f.g.display(img, w, h));
  CHECK_EQ(img[0] & 0xff, 1 << 3 | 1 >> 2);
  f.gp1(0x05000000);
  // 24-bit mode: bytes R,G,B packed across halfwords.
  f.upload(0, 1, 3, 1, {0x2211, 0x4433, 0x6655});
  f.gp1(0x05000000 | 0 | 1 << 10);
  f.gp1(0x08000010);  // 256 wide, 24-bit
  CHECK(f.g.display(img, w, h));
  CHECK_EQ(w, 256);
  CHECK_EQ(img[0], 0xff332211u);
  CHECK_EQ(img[1], 0xff665544u);
  // Vertical range gives the height; interlaced 480 mode doubles it.
  f.gp1(0x07000000 | 0x10 | 0x100 << 10);
  f.gp1(0x08000000 | 1 | 4 | 0x20);
  CHECK(f.g.display(img, w, h));
  CHECK_EQ(h, 480);
  std::fputs("png step 12\n", stderr);
  f.gp1(0x03000001);
  CHECK(!f.g.display(img, w, h));
}

u32 be32(const std::vector<unsigned char>& b, size_t o) {
  return static_cast<u32>(b[o]) << 24 | static_cast<u32>(b[o + 1]) << 16 | static_cast<u32>(b[o + 2]) << 8 | b[o + 3];
}
u32 crc32(const unsigned char* p, size_t n) {
  u32 crc = ~0u;
  for (size_t i = 0; i < n; ++i) {
    crc ^= p[i];
    for (int k = 0; k < 8; ++k) crc = (crc & 1) ? 0xedb88320u ^ (crc >> 1) : crc >> 1;
  }
  return ~crc;
}

// The system's temporary directory (there is no /tmp on Windows).
std::string tmp_path(const char* name) { return (std::filesystem::temp_directory_path() / name).string(); }

// Internal resolution: the 1x VRAM (all the program can see) is the same at any scale, and the picture is sc times larger with the same content.
void test_scale() {
  Fixture a, b;
  b.g.set_scale(2);
  for (Fixture* f : {&a, &b}) {
    f->setup();
    f->gp1(0x03000000);
    f->gp1(0x08000001);  // 320 wide
    f->upload(0, 0, 4, 1, {c555(31, 0, 0), c555(0, 31, 0), c555(0, 0, 31), c555(31, 31, 31)});
    f->gp0(0x20ff8040);  // a flat triangle, a right edge on the hypotenuse
    f->gp0(Fixture::xy(100, 100));
    f->gp0(Fixture::xy(108, 100));
    f->gp0(Fixture::xy(100, 108));
    f->gp0(0x60204060);  // a 16x8 rectangle
    f->gp0(Fixture::xy(200, 50));
    f->gp0(16 | 8 << 16);
    f->clear(0, 200, 32, 16, 0x0000ff);
  }
  CHECK(std::equal(a.g.vram(), a.g.vram() + 1024 * 512, b.g.vram()));  // nothing the program can read depends on the scale
  CHECK_EQ(a.g.scale(), 1);
  CHECK_EQ(b.g.scale(), 2);
  std::vector<u32> p1, p2;
  int w1 = 0, h1 = 0, w2 = 0, h2 = 0;
  CHECK(a.g.display(p1, w1, h1) && b.g.display(p2, w2, h2));
  CHECK_EQ(w2, 2 * w1);
  CHECK_EQ(h2, 2 * h1);
  // Upload, rectangle and fill are the 1x picture with every pixel repeated 2x2.
  for (int y = 0; y < 2; ++y)
    for (int x = 0; x < 8; ++x) CHECK_EQ(p2[y * w2 + x], p1[(y / 2) * w1 + x / 2]);
  for (int y = 50; y < 58; ++y)
    for (int x = 200; x < 216; ++x)
      for (int k = 0; k < 4; ++k) CHECK_EQ(p2[(2 * y + k / 2) * w2 + 2 * x + k % 2], p1[y * w1 + x]);
  for (int y = 200; y < 216; ++y)
    for (int x = 0; x < 32; ++x) CHECK_EQ(p2[(2 * y) * w2 + 2 * x], p1[y * w1 + x]);
  // The triangle's hypotenuse is a finer staircase.
  int n1 = 0, n2 = 0;
  for (int y = 100; y < 108; ++y)
    for (int x = 100; x < 108; ++x) n1 += p1[y * w1 + x] != 0xff000000u;
  for (int y = 200; y < 216; ++y)
    for (int x = 200; x < 216; ++x) n2 += p2[y * w2 + x] != 0xff000000u;
  CHECK_EQ(n1, 36);   // the 1x staircase of the half square
  CHECK_EQ(n2, 136);  // the same rule on the finer grid: the staircase of a 16x16 half square
  // Back to 1x: the same picture as the program's own.
  b.g.set_scale(1);
  std::vector<u32> p3;
  int w3 = 0, h3 = 0;
  CHECK(b.g.display(p3, w3, h3));
  CHECK(p3 == p1 && w3 == w1);
  // A scale set after drawing starts from the 1x picture.
  Fixture c;
  c.setup();
  c.gp1(0x03000000);
  c.gp1(0x08000001);
  c.upload(0, 0, 2, 1, {c555(31, 0, 0), c555(0, 31, 0)});
  c.g.set_scale(3);
  std::vector<u32> p4;
  int w4 = 0, h4 = 0;
  CHECK(c.g.display(p4, w4, h4));
  CHECK_EQ(w4, 960);
  CHECK_EQ(p4[0], 0xff0000ffu);
  CHECK_EQ(p4[3], 0xff00ff00u);
  CHECK_EQ(p4[2 * w4 + 2], 0xff0000ffu);
}

void test_png(Fixture& f) {
  f.setup();
  f.gp1(0x03000000);
  f.gp1(0x08000001);
  f.clear(0, 0, 320, 240, 0x3070e0);
  const std::string path = tmp_path("ps1rt_gpu_test.png");
  CHECK(f.g.save_png(path));
  std::ifstream in(path, std::ios::binary);
  std::vector<unsigned char> b((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  const unsigned char sig[8] = {0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a};
  std::fprintf(stderr, "png %s: %zu bytes\n", path.c_str(), b.size());
  CHECK(b.size() > 8);
  if (b.size() <= 8) return;
  bool sig_ok = b.size() > 8;
  for (int i = 0; i < 8 && sig_ok; ++i) sig_ok = b[i] == sig[i];
  CHECK(sig_ok);
  // Walk the chunks and verify every CRC; the first must be IHDR with the right size, the last IEND.
  size_t o = 8;
  std::string order;
  std::vector<unsigned char> idat;
  bool crc_ok = true;
  while (o + 12 <= b.size()) {
    const u32 len = be32(b, o);
    if (o + 12 + len > b.size()) { crc_ok = false; break; }
    order.append(reinterpret_cast<const char*>(&b[o + 4]), 4);
    crc_ok &= crc32(&b[o + 4], len + 4) == be32(b, o + 8 + len);
    if (order.size() >= 4 && order.compare(order.size() - 4, 4, "IHDR") == 0) {
      CHECK_EQ(be32(b, o + 8), 320);
      CHECK_EQ(be32(b, o + 12), 240);
      CHECK_EQ(b[o + 16], 8);
      CHECK_EQ(b[o + 17], 2);
    }
    if (order.compare(order.size() - 4, 4, "IDAT") == 0) idat.insert(idat.end(), b.begin() + o + 8, b.begin() + o + 8 + len);
    o += 12 + len;
  }
  std::fputs("png step 0\n", stderr);
  CHECK(crc_ok);
  CHECK(order == "IHDRIDATIEND");
  CHECK_EQ(o, b.size());
  std::fputs("png step 1\n", stderr);
  // Inflate the stored blocks and check the first pixel and the Adler-32.
  std::vector<unsigned char> raw;
  size_t z = 2;
  for (;;) {
    const bool last = idat[z] & 1;
    const u32 n = idat[z + 1] | idat[z + 2] << 8;
    CHECK_EQ((idat[z] >> 1) & 3, 0);
    CHECK_EQ(n ^ 0xffff, idat[z + 3] | idat[z + 4] << 8);
    raw.insert(raw.end(), idat.begin() + z + 5, idat.begin() + z + 5 + n);
    z += 5 + n;
    if (last) break;
  }
  std::fputs("png step 2\n", stderr);
  CHECK_EQ(raw.size(), 240u * (1 + 3 * 320));
  CHECK_EQ(raw[0], 0);
  CHECK_EQ(raw[1], (0xe0 >> 3) << 3 | (0xe0 >> 3) >> 2);  // R byte of the 0x3070e0 fill colour (R is the low byte)
  u32 a = 1, bb = 0;
  for (unsigned char c : raw) { a = (a + c) % 65521; bb = (bb + a) % 65521; }
  CHECK_EQ(be32(idat, z), (bb << 16) | a);
  std::fputs("png step 3\n", stderr);
  in.close();
  std::remove(path.c_str());

  // Whole VRAM
  CHECK(f.g.save_png(tmp_path("ps1rt_gpu_test_vram.png"), true));
  std::ifstream in2(tmp_path("ps1rt_gpu_test_vram.png"), std::ios::binary);
  std::vector<unsigned char> b2((std::istreambuf_iterator<char>(in2)), std::istreambuf_iterator<char>());
  std::fputs("png step 4\n", stderr);
  std::fprintf(stderr, "vram png %zu bytes\n", b2.size());
  CHECK_EQ(be32(b2, 16), 1024);
  std::fputs("png step 10\n", stderr);
  CHECK_EQ(be32(b2, 20), 512);
  std::fputs("png step 11\n", stderr);
  in2.close();  // Windows cannot delete a file that is still open; the throwing overload would terminate the test
  std::error_code ec;
  std::filesystem::remove(tmp_path("ps1rt_gpu_test_vram.png"), ec);
  // Disabled display: nothing to save
  f.gp1(0x03000001);
  std::fputs("png step 13\n", stderr);
  CHECK(!f.g.save_png(tmp_path("ps1rt_gpu_test_none.png")));
}

}  // namespace

int main() {
  std::setvbuf(stderr, nullptr, _IONBF, 0);
  { std::fputs("test_reset_and_status\n", stderr); Fixture f; test_reset_and_status(f); }
  { std::fputs("test_transfers\n", stderr); Fixture f; test_transfers(f); }
  { std::fputs("test_flat_triangles\n", stderr); Fixture f; test_flat_triangles(f); }
  { std::fputs("test_gouraud\n", stderr); Fixture f; test_gouraud(f); }
  { std::fputs("test_rect_semi_mask_clip\n", stderr); Fixture f; test_rect_semi_mask_clip(f); }
  { std::fputs("test_textures\n", stderr); Fixture f; test_textures(f); }
  { std::fputs("test_lines\n", stderr); Fixture f; test_lines(f); }
  { std::fputs("test_timing\n", stderr); Fixture f; test_timing(f); }
  { std::fputs("test_display\n", stderr); Fixture f; test_display(f); }
  { std::fputs("test_scale\n", stderr); test_scale(); }
  { std::fputs("test_png\n", stderr); Fixture f; test_png(f); }
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("ps1rt_test_gpu: all passed");
  return 0;
}
