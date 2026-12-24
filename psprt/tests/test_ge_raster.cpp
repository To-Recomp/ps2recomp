// SPDX-License-Identifier: GPL-3.0-or-later
// Software GE rasteriser: synthetic display lists drawn into guest memory, exact pixels checked (texture formats, CLUT, swizzle, DXT, stencil,
// blending, depth, scissor, through-mode coordinates, VRAM overrun, lighting, fog, list flow, signals, block transfer).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <vector>

#include "psprt/ge.hpp"
#include "test_util.hpp"

using namespace psprt;

#define CHECK_EQ(a, b)                                                                                       \
  do {                                                                                                       \
    const unsigned long long va = (a), vb = (b);                                                             \
    if (va != vb) {                                                                                          \
      std::printf("FAIL %s:%d: %s = %llx, expected %llx\n", __FILE__, __LINE__, #a, va, vb);                 \
      ++g_failures;                                                                                              \
    }                                                                                                        \
  } while (0)

namespace {

constexpr u32 kList = 0x48900000, kVerts = 0x08a00000, kTex = 0x08b00000, kClut = 0x08c00000, kFb = 0x04000000, kZb = 0x04088000;
constexpr u32 kBlack = 0xff000000;

struct GeEnv {
  ::Env env;
  Ge& ge;
  std::vector<u8>& vram;
  GeEnv() : ge(*env.m.ge), vram(env.m.vram) {}
  u8* p(u32 a) { return env.m.host_ptr(a, 1); }
  u32 px(int x, int y) {  // 8888 framebuffer pixel
    u32 v;
    std::memcpy(&v, vram.data() + (y * 512 + x) * 4, 4);
    return v;
  }
  void put32(u32 a, u32 v) { std::memcpy(p(a), &v, 4); }
  void put16(u32 a, u32 v) { std::memcpy(p(a), &v, 2); }
};

// Display list builder: words are written to guest memory at `at`.
struct List {
  GeEnv& e;
  u32 at, n = 0;
  explicit List(GeEnv& env, u32 addr = kList) : e(env), at(addr) {}
  u32 here() const { return at + n * 4; }
  List& cmd(u32 op, u32 data = 0) {
    e.put32(at + n * 4, op << 24 | (data & 0xffffff));
    n++;
    return *this;
  }
  List& f(u32 op, float v) {
    u32 b;
    std::memcpy(&b, &v, 4);
    return cmd(op, b >> 8);
  }
  // Frame buffer 8888 at VRAM 0, 480x272, scissor to it. The alpha of the buffer is its stencil, which only the stencil operations write: the pixels get
  // alpha 0xff through the stencil test (ALWAYS, all operations REPLACE with reference 0xff), as games that read the alpha back set it up.
  List& target() {
    cmd(0x9c, 0).cmd(0x9d, 0x040000 | 512).cmd(0xd2, 3).cmd(0xd4, 0).cmd(0xd5, (271 << 10) | 479);
    cmd(0x24, 1).cmd(0xdc, 1 | 0xff << 8 | 0xff << 16).cmd(0xdd, 2 | 2 << 8 | 2 << 16);
    return cmd(0x10, 0x080000);  // BASE
  }
  List& prim(u32 type, u32 count, u32 vaddr) { return cmd(0x01, vaddr & 0xffffff).cmd(0x04, type << 16 | count); }
  List& end() { return cmd(0x0f).cmd(0x0c); }
};

// Through-mode vertex: color 8888 + position s16 (12 bytes) or with s16 texcoords first (16 bytes).
constexpr u32 kVtCol = 7 << 2 | 2 << 7 | 1u << 23;
constexpr u32 kVtTex = 2 | 7 << 2 | 2 << 7 | 1u << 23;

void vcol(GeEnv& e, u32 at, u32 color, int x, int y, int z = 0) {
  e.put32(at, color);
  e.put16(at + 4, static_cast<u32>(x));
  e.put16(at + 6, static_cast<u32>(y));
  e.put16(at + 8, static_cast<u32>(z));
}
void vtex(GeEnv& e, u32 at, int u, int v, u32 color, int x, int y, int z = 0) {
  e.put16(at, static_cast<u32>(u));
  e.put16(at + 2, static_cast<u32>(v));
  vcol(e, at + 4, color, x, y, z);
}

void rect_col(GeEnv& e, u32 at, u32 color, int x0, int y0, int x1, int y1, int z = 0) {
  vcol(e, at, color, x0, y0, z);
  vcol(e, at + 12, color, x1, y1, z);
}

void test_fill_and_scissor() {
  GeEnv e;
  rect_col(e, kVerts, 0xff3040ff, 10, 20, 14, 23);
  List l(e);
  l.target().cmd(0x12, kVtCol).prim(6, 2, kVerts).end();
  const int id = e.ge.enqueue(kList, 0, 0, 0, false);
  CHECK(id >= 1);
  CHECK_EQ(e.ge.list_status(id), Ge::kDone);
  int n = 0;
  for (int y = 0; y < 272; y++)
    for (int x = 0; x < 480; x++) {
      const bool in = x >= 10 && x < 14 && y >= 20 && y < 23;
      CHECK_EQ(e.px(x, y), in ? 0xff3040ffu : 0u);
      n += in;
    }
  CHECK_EQ(n, 12);

  // Scissor (inclusive x2/y2).
  GeEnv s;
  rect_col(s, kVerts, 0xff00ff00, 0, 0, 100, 100);
  List ls(s);
  ls.target().cmd(0xd4, (5 << 10) | 7).cmd(0xd5, (9 << 10) | 11).cmd(0x12, kVtCol).prim(6, 2, kVerts).end();
  s.ge.enqueue(kList, 0, 0, 0, false);
  for (int y = 0; y < 15; y++)
    for (int x = 0; x < 20; x++) CHECK_EQ(s.px(x, y), (x >= 7 && x <= 11 && y >= 5 && y <= 9) ? 0xff00ff00u : 0u);
}

// Texture setup: address, width, size, format.
void tex_state(List& l, u32 addr, int bufw, int w_log, int h_log, int fmt, u32 func = 3) {
  l.cmd(0xa0, addr & 0xffffff).cmd(0xa8, ((addr >> 8) & 0xff0000) | bufw).cmd(0xb8, w_log | h_log << 8).cmd(0xc3, fmt).cmd(0xc9, func).cmd(0x1e, 1);
  l.cmd(0xcb);
}

void test_textures() {
  // 565, replace.
  {
    GeEnv e;
    const u16 t[8] = {0xf800, 0x07e0, 0x001f, 0xffff, 0x0000, 0x8410, 0xf81f, 0x07ff};  // 4x2
    for (int i = 0; i < 8; i++) e.put16(kTex + i * 2, t[i]);
    vtex(e, kVerts, 0, 0, 0xffffffff, 20, 30);
    vtex(e, kVerts + 16, 4, 2, 0xffffffff, 24, 32);
    List l(e);
    l.target();
    tex_state(l, kTex, 4, 2, 1, 0);
    l.cmd(0x12, kVtTex).prim(6, 2, kVerts).end();
    e.ge.enqueue(kList, 0, 0, 0, false);
    // PSP 565: red in the low bits, blue in the high bits.
    const u32 want[8] = {0xffff0000, 0xff00ff00, 0xff0000ff, 0xffffffff, 0xff000000, 0xff848284, 0xffff00ff, 0xff00ffff};
    for (int i = 0; i < 8; i++) CHECK_EQ(e.px(20 + i % 4, 30 + i / 4), want[i]);
    CHECK_EQ(e.px(24, 30), 0u);
    CHECK_EQ(e.px(20, 32), 0u);
  }
  // Flipped horizontally, 8888, modulate with the vertex color (white keeps the texel, grey halves it).
  {
    GeEnv e;
    const u32 t[4] = {0xff0000ff, 0xff00ff00, 0xffff0000, 0x80ffffff};  // 2x2
    for (int i = 0; i < 4; i++) e.put32(kTex + i * 4, t[i]);
    vtex(e, kVerts, 2, 0, 0xffffffff, 0, 0);
    vtex(e, kVerts + 16, 0, 2, 0xffffffff, 2, 2);
    List l(e);
    l.target();
    tex_state(l, kTex, 2, 1, 1, 3, 0);
    l.cmd(0x12, kVtTex).prim(6, 2, kVerts).end();
    e.ge.enqueue(kList, 0, 0, 0, false);
    CHECK_EQ(e.px(0, 0), 0xff00ff00u);
    CHECK_EQ(e.px(1, 0), 0xff0000ffu);
    CHECK_EQ(e.px(0, 1), 0xffffffffu);  // alpha of the texture unused: vertex alpha 255
    CHECK_EQ(e.px(1, 1), 0xffff0000u);
  }
  // CLUT4 (low nibble first) with start offset, CLUT8 with shift and mask.
  {
    GeEnv e;
    for (int i = 0; i < 32; i++) e.put32(kClut + i * 4, 0xff000000 | (i * 8));  // entry i: blue-less red ramp
    // 4x2 CLUT4: bytes 0x10,0x32, 0x54,0x76 per row of 2 bytes; texel x: nibble.
    const u8 t4[4] = {0x10, 0x32, 0x54, 0x76};
    std::memcpy(e.p(kTex), t4, 4);
    vtex(e, kVerts, 0, 0, 0xffffffff, 0, 0);
    vtex(e, kVerts + 16, 4, 2, 0xffffffff, 4, 2);
    List l(e);
    l.target();
    tex_state(l, kTex, 4, 2, 1, 4);
    l.cmd(0xb0, kClut & 0xffffff).cmd(0xb1, 0x080000).cmd(0xc5, 3 | 0x0f << 8 | 1 << 16).cmd(0xc4, 4);  // start 1 => entries 16+
    l.cmd(0x12, kVtTex).prim(6, 2, kVerts).end();
    e.ge.enqueue(kList, 0, 0, 0, false);
    const int want[8] = {0, 1, 2, 3, 4, 5, 6, 7};
    for (int i = 0; i < 8; i++) CHECK_EQ(e.px(i % 4, i / 4), 0xff000000u | ((16 + want[i]) * 8));

    GeEnv f;
    for (int i = 0; i < 256; i++) f.put32(kClut + i * 4, 0xff000000 | i);
    for (int i = 0; i < 4; i++) f.p(kTex)[i] = static_cast<u8>(0x10 * (i + 1) + 1);  // 0x11 0x21 0x31 0x41
    vtex(f, kVerts, 0, 0, 0xffffffff, 0, 0);
    vtex(f, kVerts + 16, 4, 1, 0xffffffff, 4, 1);
    List l2(f);
    l2.target();
    tex_state(l2, kTex, 8, 2, 0, 5);
    l2.cmd(0xb0, kClut & 0xffffff).cmd(0xb1, 0x080000).cmd(0xc5, 3 | 4 << 2 | 0x0f << 8).cmd(0xc4, 32);  // index >> 4 & 0xf
    l2.cmd(0x12, kVtTex).prim(6, 2, kVerts).end();
    f.ge.enqueue(kList, 0, 0, 0, false);
    for (int i = 0; i < 4; i++) CHECK_EQ(f.px(i, 0), 0xff000000u | (i + 1));
  }
  // Swizzled CLUT8 texture 32x16 (2x2 blocks of 16x8 bytes) matches the linear read.
  {
    GeEnv e;
    for (int i = 0; i < 256; i++) e.put32(kClut + i * 4, 0xff000000 | static_cast<u32>(i) << 8);
    u8* t = e.p(kTex);
    for (int y = 0; y < 16; y++)
      for (int x = 0; x < 32; x++) {
        const int blk = (y / 8) * 2 + x / 16;
        t[blk * 128 + (y % 8) * 16 + x % 16] = static_cast<u8>(y * 32 + x) ^ 0x5a;
      }
    vtex(e, kVerts, 0, 0, 0xffffffff, 0, 0);
    vtex(e, kVerts + 16, 32, 16, 0xffffffff, 32, 16);
    List l(e);
    l.target();
    tex_state(l, kTex, 32, 5, 4, 5);
    l.cmd(0xc2, 1).cmd(0xb0, kClut & 0xffffff).cmd(0xb1, 0x080000).cmd(0xc5, 3 | 0xff << 8).cmd(0xc4, 32);
    l.cmd(0x12, kVtTex).prim(6, 2, kVerts).end();
    e.ge.enqueue(kList, 0, 0, 0, false);
    bool ok = true;
    for (int y = 0; y < 16; y++)
      for (int x = 0; x < 32; x++) ok &= e.px(x, y) == (0xff000000u | static_cast<u32>(static_cast<u8>(y * 32 + x) ^ 0x5a) << 8);
    CHECK(ok);
  }
  // DXT1 hand-computed (DXT colours are plain RGB565, red in the high bits): c0 = red, c1 = blue (4 colours: red, blue, 2/3 red, 1/3 red), second block 3 colours with transparent black.
  {
    GeEnv e;
    u8 blk[16] = {0x00, 0xf8, 0x1f, 0x00, 0xe4, 0x1b, 0x00, 0x55,  // block 0
                  0x1f, 0x00, 0x00, 0xf8, 0xe4, 0xe4, 0xe4, 0xe4};  // block 1: c0 = blue < c1 = red
    std::memcpy(e.p(kTex), blk, 16);
    vtex(e, kVerts, 0, 0, 0xffffffff, 0, 0);
    vtex(e, kVerts + 16, 8, 4, 0xffffffff, 8, 4);
    List l(e);
    l.target();
    tex_state(l, kTex, 8, 3, 2, 8);
    l.cmd(0x12, kVtTex).prim(6, 2, kVerts).end();
    e.ge.enqueue(kList, 0, 0, 0, false);
    const u32 red = 0xff0000ff, blue = 0xffff0000, c2 = 0xff5500aa, c3 = 0xffaa0055;
    const u32 row0[4] = {red, blue, c2, c3}, row1[4] = {c3, c2, blue, red};
    for (int x = 0; x < 4; x++) {
      CHECK_EQ(e.px(x, 0), row0[x]);
      CHECK_EQ(e.px(x, 1), row1[x]);
      CHECK_EQ(e.px(x, 2), red);
      CHECK_EQ(e.px(x, 3), blue);
    }
    // block 1: colours blue, red, (blue+red)/2 = (127,0,127), transparent black; row 0 indices 0,1,2,3.
    CHECK_EQ(e.px(4, 0), blue);
    CHECK_EQ(e.px(5, 0), red);
    CHECK_EQ(e.px(6, 0), 0xff7f007fu);
    CHECK_EQ(e.px(7, 0), 0xff000000u);
  }
  // DXT5 alpha: a0 = 200, a1 = 40 (a0 > a1: 8 steps), texel 1 uses index 7 = (a0 + 6 a1) / 7 = 62, with replace + texture alpha + alpha blend onto black.
  {
    GeEnv e;
    u8 blk[16] = {200, 40, 0x38, 0x00, 0x00, 0, 0, 0,  // alpha indices: texel0 = 0, texel1 = 7 (bits 3..5 = 111)
                  0xe0, 0xff, 0xe0, 0xff, 0, 0, 0, 0};  // c0 = c1 = white-ish (0xffe0 = 565 r31 g63 b0 = yellow)
    blk[2] = 7 << 3;
    std::memcpy(e.p(kTex), blk, 16);
    vtex(e, kVerts, 0, 0, 0xffffffff, 0, 0);
    vtex(e, kVerts + 16, 4, 4, 0xffffffff, 4, 4);
    List l(e);
    l.target();
    tex_state(l, kTex, 4, 2, 2, 10, 3 | 0x100);
    l.cmd(0x21, 1).cmd(0xdf, 2 | 3 << 4);
    l.cmd(0x12, kVtTex).prim(6, 2, kVerts).end();
    e.ge.enqueue(kList, 0, 0, 0, false);
    // alpha 200 over 0: yellow * 200/255 -> r = (255*200+127)/255 = 200
    CHECK_EQ(e.px(0, 0) & 0xffffff, 0x00c8c8u);
    // index 7 with a0 > a1 is (a0 + 6*a1)/7 = 62
    CHECK_EQ(e.px(1, 0) & 255, static_cast<u32>((255 * 62 + 127) / 255));
  }
}

void test_blend() {
  GeEnv e;
  // Destination: pixel (0,0) = rgb(200, 100, 0), alpha 255. Source white-ish (100, 100, 100) alpha 128.
  e.put32(kFb, 0xff0064c8);
  rect_col(e, kVerts, 0x80646464, 0, 0, 1, 1);
  List l(e);
  l.target().cmd(0x21, 1).cmd(0xdf, 2 | 3 << 4).cmd(0x12, kVtCol).prim(6, 2, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  // r: (100*128 + 127)/255 = 50, 200*127: (25400+127)/255 = 100 -> 150; g: 50 + (12700+127)/255 = 50 + 50 = 100; b: 50 + 0
  CHECK_EQ(e.px(0, 0) & 0xffffff, 0x326496u);
  // Fix colour blend: src * 1 + dst * fix(B = 0x808080): dst halved
  GeEnv f;
  f.put32(kFb, 0xff000000 | 200);
  rect_col(f, kVerts, 0xff000010, 0, 0, 1, 1);
  List lf(f);
  lf.target().cmd(0x21, 1).cmd(0xdf, 2 | 10 << 4).cmd(0xe1, 0x808080).cmd(0x12, kVtCol).prim(6, 2, kVerts).end();
  f.ge.enqueue(kList, 0, 0, 0, false);
  // alpha 255 src factor => src full; dst * 128/255: (200*128+127)/255 = 100; plus src 0x10 -> r = 116 (src r = 0x00: the colour is 0xff000010 -> r = 0x10)
  CHECK_EQ(f.px(0, 0) & 255, 116u);
}

// Colour test (after the alpha test): a transparent black texel-like fragment with alpha test EQUAL 0 and colour test NOTEQUAL 0 paints nothing,
// a fragment whose colour differs from the reference does.
void test_colour_test() {
  GeEnv e;
  rect_col(e, kVerts, 0x00000000, 0, 0, 2, 2);
  rect_col(e, kVerts + 0x100, 0x00000001, 4, 0, 6, 2);
  List l(e);
  l.target().cmd(0x12, kVtCol).cmd(0x22, 1).cmd(0xdb, 2 | (0xff << 16)).cmd(0x27, 1).cmd(0xd8, 3).cmd(0xd9, 0).cmd(0xda, 0xffffff);
  l.prim(6, 2, kVerts).prim(6, 2, kVerts + 0x100).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(e.px(1, 1), 0u);
  CHECK_EQ(e.px(5, 1) & 0xffffff, 1u);
  // EQUAL keeps only the matching colour; NEVER keeps nothing.
  GeEnv f;
  rect_col(f, kVerts, 0xff000002, 0, 0, 2, 2);
  rect_col(f, kVerts + 0x100, 0xff000003, 4, 0, 6, 2);
  List lf(f);
  lf.target().cmd(0x12, kVtCol).cmd(0x27, 1).cmd(0xd8, 2).cmd(0xd9, 2).cmd(0xda, 0xffffff);
  lf.prim(6, 2, kVerts).prim(6, 2, kVerts + 0x100).cmd(0xd8, 0).prim(6, 2, kVerts).end();
  f.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(f.px(1, 1) & 0xffffff, 2u);
  CHECK_EQ(f.px(5, 1), 0u);
}

// Buffer pointers without the VRAM upper byte (as the game sets them) still address VRAM; oversized scissors must not touch foreign memory.
void test_vram_offsets() {
  GeEnv e;
  rect_col(e, kVerts, 0xff112233, 0, 0, 4, 4, 7);
  List l(e);
  l.cmd(0x9c, 0x1000).cmd(0x9d, 512).cmd(0x9e, 0x90000).cmd(0x9f, 512).cmd(0xd2, 3).cmd(0xd4, 0).cmd(0xd5, (1023 << 10) | 1023);
  l.cmd(0x10, 0x080000).cmd(0x23, 1).cmd(0xde, 1).cmd(0x12, kVtCol).prim(6, 2, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  u32 v;
  std::memcpy(&v, e.vram.data() + 0x1000, 4);
  CHECK_EQ(v, 0x00112233u);  // the alpha of the buffer is its stencil: with the test off the draw keeps the old alpha (0)
  u16 z;
  std::memcpy(&z, e.vram.data() + 0x90000, 2);
  CHECK_EQ(z, 7u);
  // A huge frame buffer that does not fit anywhere draws nothing (and does not crash).
  GeEnv f;
  List lf(f);
  lf.cmd(0x9c, 0x1f0000).cmd(0x9d, 2000).cmd(0xd4, 0).cmd(0xd5, 0).cmd(0x12, kVtCol).cmd(0x10, 0x080000);
  rect_col(f, kVerts, 0xffffffff, 0, 0, 1, 1);
  lf.prim(6, 2, kVerts).end();
  f.ge.enqueue(kList, 0, 0, 0, false);
}

// A draw buffer whose width command names main RAM (upper address byte 0x08) is rendered there, not in VRAM.
void test_ram_target() {
  GeEnv e;
  List l(e);
  l.cmd(0x9c, 0x400000).cmd(0x9d, 0x080000 | 64).cmd(0xd2, 3).cmd(0xd4, 0).cmd(0xd5, (15 << 10) | 15).cmd(0x10, 0x080000).cmd(0x12, kVtCol);
  rect_col(e, kVerts, 0xff102030, 2, 3, 6, 5);
  l.prim(6, 2, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  u32 v;
  std::memcpy(&v, e.p(0x08400000 + (3 * 64 + 2) * 4), 4);
  CHECK_EQ(v, 0x00102030u);
  CHECK_EQ(e.px(2, 3), 0u);
}

// Through-mode x/y are signed 16 bit: a sprite from y = -4 (0xfffc) to 4 covers four rows, not the whole screen.
void test_through_negative() {
  GeEnv e;
  vcol(e, kVerts, 0xff0000ff, -3, 65532);
  vcol(e, kVerts + 12, 0xff0000ff, 5, 4);
  List l(e);
  l.target().cmd(0x12, kVtCol).prim(6, 2, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(e.px(0, 0), 0xff0000ffu);
  CHECK_EQ(e.px(4, 3), 0xff0000ffu);
  CHECK_EQ(e.px(5, 0), 0u);
  CHECK_EQ(e.px(0, 4), 0u);
  CHECK_EQ(e.px(0, 100), 0u);
}

void test_gouraud_triangle() {
  GeEnv e;
  vcol(e, kVerts, 0xff0000ff, 0, 0);
  vcol(e, kVerts + 12, 0xff00ff00, 8, 0);
  vcol(e, kVerts + 24, 0xffff0000, 0, 8);
  List l(e);
  l.target().cmd(0x50, 1).cmd(0x12, kVtCol).prim(3, 3, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  int n = 0;
  for (int y = 0; y < 10; y++)
    for (int x = 0; x < 10; x++) {
      const bool in = x + y <= 6;
      CHECK_EQ(e.px(x, y) != 0, in);
      n += in;
    }
  CHECK_EQ(n, 28);
  // Pixel (0,0) is at barycentric (0.9375, 0.0313 ...): dominated by red, and the sum of the weights is exact.
  const u32 p = e.px(0, 0);
  CHECK((p & 255) > 200 && ((p >> 8) & 255) < 20 && ((p >> 16) & 255) < 20);
  // Flat shading takes the last vertex.
  GeEnv f;
  vcol(f, kVerts, 0xff0000ff, 0, 0);
  vcol(f, kVerts + 12, 0xff00ff00, 8, 0);
  vcol(f, kVerts + 24, 0xffff0000, 0, 8);
  List lf(f);
  lf.target().cmd(0x50, 0).cmd(0x12, kVtCol).prim(3, 3, kVerts).end();
  f.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(f.px(0, 0), 0xffff0000u);
  CHECK_EQ(f.px(3, 3), 0xffff0000u);
}

void identity(List& l) {
  const float id43[12] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0}, id44[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  l.cmd(0x3a, 0);
  for (float f : id43) l.f(0x3b, f);
  l.cmd(0x3c, 0);
  for (float f : id43) l.f(0x3d, f);
  l.cmd(0x3e, 0);
  for (float f : id44) l.f(0x3f, f);
}

// A clockwise-on-screen triangle through identity matrices and a 480x272 viewport; returns the pixel at its centre.
u32 draw_3d_triangle(int cull_enable, int cull_data) {
  GeEnv e;
  // Vertices: colour 8888 + float xyz (16 bytes).
  const float pos[3][3] = {{0, 0.5f, 0}, {0.5f, -0.5f, 0}, {-0.5f, -0.5f, 0}};
  for (int i = 0; i < 3; i++) {
    e.put32(kVerts + i * 16, 0xff0000ff);
    std::memcpy(e.p(kVerts + i * 16 + 4), pos[i], 12);
  }
  List l(e);
  l.target();
  identity(l);
  l.f(0x42, 240).f(0x43, -136).f(0x44, 32767).f(0x45, 2048).f(0x46, 2048).f(0x47, 32767);
  l.cmd(0x4c, (2048 - 240) * 16).cmd(0x4d, (2048 - 136) * 16);
  l.cmd(0x1d, cull_enable).cmd(0x9b, cull_data);
  l.cmd(0x12, 7 << 2 | 3 << 7).prim(3, 3, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  if (!cull_enable) {
    // NDC (0,0.5) -> screen (240, 68); (0.5,-0.5) -> (360, 204); (-0.5,-0.5) -> (120, 204).
    CHECK_EQ(e.px(240, 200), 0xff0000ffu);
    CHECK_EQ(e.px(130, 200), 0xff0000ffu);
    CHECK_EQ(e.px(240, 60), 0u);
    CHECK_EQ(e.px(240, 210), 0u);
    CHECK_EQ(e.px(100, 200), 0u);
    CHECK_EQ(e.px(10, 10), 0u);
  }
  return e.px(240, 150);
}

void test_3d_triangle() {
  CHECK_EQ(draw_3d_triangle(0, 0), 0xff0000ffu);
  // The winding is clockwise on screen: front face = CW (GE data 1) keeps it, CCW (data 0) culls it.
  CHECK_EQ(draw_3d_triangle(1, 1), 0xff0000ffu);
  CHECK_EQ(draw_3d_triangle(1, 0), 0u);
}

// Vertices without colours take the material ambient colour (0x55) and alpha (0x58), not the scene ambient light (0x5c, 0x5d).
void test_no_vertex_colour() {
  GeEnv e;
  e.put16(kVerts, 0);
  e.put16(kVerts + 2, 0);
  e.put16(kVerts + 4, 0);
  e.put16(kVerts + 6, 2);
  e.put16(kVerts + 8, 2);
  e.put16(kVerts + 10, 0);
  rect_col(e, kVerts + 0x100, 0xffff0000, 0, 0, 2, 2);  // blue background to see the alpha through the blend
  List l(e);
  l.target().cmd(0x12, kVtCol).prim(6, 2, kVerts + 0x100);
  l.cmd(0x55, 0x112233).cmd(0x58, 0x80).cmd(0x5c, 0xffffff).cmd(0x5d, 0xff).cmd(0x21, 1).cmd(0xdf, 2 | 3 << 4);
  l.cmd(0x12, 2 << 7 | 1u << 23).prim(6, 2, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  // The colour is the material ambient 0xBBGGRR = 0x112233 (not the scene ambient) at alpha 0x80 over blue: r = 0x33 * 128 / 255 = 26, g = 0x22 * 128 / 255 = 17,
  // b = 0x11 * 128 / 255 + 255 * 127 / 255 = 9 + 127.
  CHECK_EQ(e.px(0, 0), 0xff88111au);  // 0xAABBGGRR
}

// Stencil (the alpha byte of an 8888 buffer): every operation on a pixel holding 0x81, then a failing test.
void test_stencil() {
  GeEnv e;
  rect_col(e, kVerts, 0x81000000, 0, 0, 8, 1);  // the clear colour: alpha 0x81
  for (int i = 0; i < 6; i++) rect_col(e, kVerts + 0x100 + i * 24, 0xff0000ff, i, 0, i + 1, 1);
  rect_col(e, kVerts + 0x300, 0xff00ff00, 6, 0, 7, 1);
  List l(e);
  l.target().cmd(0x12, kVtCol).cmd(0xd3, 1 | 0x200).prim(6, 2, kVerts).cmd(0xd3, 0);
  l.cmd(0x24, 1).cmd(0xdc, 1 | 0x33 << 8 | 0xff << 16);  // stencil test on: ALWAYS, ref 0x33
  for (u32 op = 0; op < 6; op++) l.cmd(0xdd, op << 16).prim(6, 2, kVerts + 0x100 + op * 24);  // zpass: keep, zero, replace, invert, incr, decr
  // EQUAL against 0x81 with ref 0x33 fails: the colour stays, the fail operation (incr) runs.
  l.cmd(0xdc, 2 | 0x33 << 8 | 0xff << 16).cmd(0xdd, 4).prim(6, 2, kVerts + 0x300).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(e.px(0, 0), 0x810000ffu);
  CHECK_EQ(e.px(1, 0), 0x000000ffu);
  CHECK_EQ(e.px(2, 0), 0x330000ffu);
  CHECK_EQ(e.px(3, 0), 0x7e0000ffu);
  CHECK_EQ(e.px(4, 0), 0x820000ffu);
  CHECK_EQ(e.px(5, 0), 0x800000ffu);
  CHECK_EQ(e.px(6, 0), 0x82000000u);
  CHECK_EQ(e.px(7, 0), 0x81000000u);
}

// DXT3: explicit 4 bit alpha, colours from the two RGB565 end points.
void test_dxt3() {
  GeEnv e;
  const u8 blk[16] = {0x21, 0x43, 0, 0, 0, 0, 0xf0, 0xff,  // alpha rows: 1 2 3 4 / 0 0 0 0 / 0 0 0 0 / 0 0 15 15
                      0x00, 0xf8, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00};  // c0 = red, c1 = blue, every index 0
  std::memcpy(e.p(kTex), blk, 16);
  vtex(e, kVerts, 0, 0, 0xffffffff, 10, 10);
  vtex(e, kVerts + 16, 4, 4, 0xffffffff, 14, 14);
  rect_col(e, kVerts + 0x100, 0xff00ff00, 10, 10, 14, 14);  // green background: the texture alpha shows as the blend of red over it
  List l(e);
  l.target();
  l.cmd(0x12, kVtCol).prim(6, 2, kVerts + 0x100);
  tex_state(l, kTex, 4, 2, 2, 9, 3 | 1 << 8);  // DXT3, replace with the texture alpha
  l.cmd(0x21, 1).cmd(0xdf, 2 | 3 << 4);          // SRC_ALPHA, ONE_MINUS_SRC_ALPHA
  l.cmd(0x12, kVtTex).prim(6, 2, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(e.px(10, 10), 0xff00ee11u);  // alpha 0x11: red 0x11, green 255 - 0x11
  CHECK_EQ(e.px(13, 10), 0xff00bb44u);  // alpha 0x44
  CHECK_EQ(e.px(10, 11), 0xff00ff00u);  // alpha 0
  CHECK_EQ(e.px(13, 13), 0xff0000ffu);  // alpha 0xff
}

// Float vertices for the 3D tests: [u v] colour normal position, identity world/view/projection and a viewport that maps clip space to a 480x272 screen.
void vert3d(GeEnv& e, u32 at, bool tex, u32 color, const float n[3], const float p[3]) {
  u32 o = at;
  if (tex) {
    const float uv[2] = {0, 0};
    std::memcpy(e.p(o), uv, 8);
    o += 8;
  }
  e.put32(o, color);
  std::memcpy(e.p(o + 4), n, 12);
  std::memcpy(e.p(o + 16), p, 12);
}
void setup_3d(List& l) {
  l.target();
  identity(l);
  l.f(0x42, 240).f(0x43, -136).f(0x44, 32767).f(0x45, 2048).f(0x46, 2048).f(0x47, 32767);
  l.cmd(0x4c, (2048 - 240) * 16).cmd(0x4d, (2048 - 136) * 16);
}
// A big triangle covering pixel (240, 136), drawn with `setup` run on the list first; returns that pixel.
u32 draw_lit(bool tex, u32 tex_texel, const std::function<void(List&)>& setup) {
  GeEnv e;
  const float n[3] = {0, 0, 1};
  const float pos[3][3] = {{0, 0.9f, 0}, {0.9f, -0.9f, 0}, {-0.9f, -0.9f, 0}};
  const u32 stride = tex ? 36 : 28;
  for (int i = 0; i < 3; i++) vert3d(e, kVerts + i * stride, tex, 0xff0000ff, n, pos[i]);
  e.put32(kTex, tex_texel);
  List l(e);
  setup_3d(l);
  if (tex) l.f(0x48, 1).f(0x49, 1).cmd(0xa0, kTex & 0xffffff).cmd(0xa8, 0x080000 | 1).cmd(0xb8, 0).cmd(0xc3, 3).cmd(0xc9, 0).cmd(0x1e, 1).cmd(0xcb);
  setup(l);
  l.cmd(0x12, (tex ? 3 : 0) | 7 << 2 | 3 << 5 | 3 << 7).prim(3, 3, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  return e.px(240, 130);
}

// Fog is linear in the view space depth: factor (z + end) * slope with z negative in front of the eye. The world matrix moves the (z = 0) triangle to z = -depth.
// The blend is the hardware's: factor f = floor(256 * factor) (at most 255), colour = (c * f + fog * (255 - f) + 255) / 256.
void test_fog() {
  auto fogged = [](float end, float start, float depth) {
    return draw_lit(false, 0, [&](List& l) {
      const float world[12] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, -depth};
      l.cmd(0x3a, 0);
      for (float f : world) l.f(0x3b, f);
      l.cmd(0x1f, 1).f(0xcd, end).f(0xce, 1.0f / (end - start)).cmd(0xcf, 0x00ff00);
    });
  };
  // Red (255, 0, 0) towards green (0, 255, 0). Factor 0.5: f = 128: r = (255 * 128 + 255) / 256 = 128, g = (255 * 127 + 255) / 256 = 127.
  const u32 half = fogged(2, 0, 1);
  CHECK_EQ(half & 0xffffff, 0x007f80u);
  // z = -3, end 4, slope 1/4: factor 0.25, f = 64: r = (255 * 64 + 255) / 256 = 64, g = (255 * 191 + 255) / 256 = 191. The clip w is 1 here (identity projection): the view z decides.
  CHECK_EQ(fogged(4, 0, 3) & 0xffffff, 0x00bf40u);
  CHECK_EQ(fogged(2, 1, 1) & 0xffffff, 0x0000ffu);   // factor 1: f = 255 (not 256): (255 * 255 + 255) / 256 = 255, no fog
  CHECK_EQ(fogged(1, 0, 1) & 0xffffff, 0x00ff00u);   // z = -end: all fog ((255 * 0 + 255) / 256 = 0, g = (255 * 255 + 255) / 256 = 255)
  CHECK_EQ(fogged(0.5f, 0, 1) & 0xffffff, 0x00ff00u);  // beyond the end the factor clamps to 0
  CHECK_EQ(fogged(4, 0, -1) & 0xffffff, 0x0000ffu);  // behind the eye (z > 0): factor above 1 clamps to 1
}

// Lighting: a directional light with the normal facing it, at a right angle, and the specular component.
void test_lighting() {
  auto lit = [&](float lx, float ly, float lz) {
    return draw_lit(false, 0, [&](List& l) {
      l.cmd(0x17, 1).cmd(0x18, 1).cmd(0x5f, 0 << 8 | 0).f(0x63, lx).f(0x64, ly).f(0x65, lz);
      l.cmd(0x8f, 0).cmd(0x90, 0x0000ff).cmd(0x55, 0xffffff).cmd(0x56, 0xffffff).cmd(0x53, 0).cmd(0x5c, 0).cmd(0x58, 0xff);
    });
  };
  CHECK_EQ(lit(0, 0, 1) & 0xffffff, 0x0000ffu);  // N.L = 1: the full diffuse colour (red)
  CHECK_EQ(lit(0, 1, 0) & 0xffffff, 0u);         // N.L = 0
  CHECK_EQ(lit(0, 0, -1) & 0xffffff, 0u);        // facing away
  const u32 half = lit(0, 0.7071068f, 0.7071068f);
  CHECK(std::abs(static_cast<int>(half & 255) - 180) <= 1);  // 0.7071 * 255
  // Ambient light times the material ambient, plus the scene ambient times it.
  const u32 amb = draw_lit(false, 0, [&](List& l) {
    l.cmd(0x17, 1).cmd(0x18, 1).cmd(0x5f, 0).f(0x63, 0).f(0x64, 0).f(0x65, 1);
    l.cmd(0x8f, 0x400000).cmd(0x90, 0).cmd(0x55, 0xffffff).cmd(0x56, 0xffffff).cmd(0x53, 0).cmd(0x5c, 0x000020).cmd(0x58, 0xff);
  });
  CHECK_EQ(amb & 0xffffff, 0x400020u);
}

void test_specular() {
  auto spec = [&](bool separate) {
    return draw_lit(true, 0xff000000, [&](List& l) {  // a black texture, modulated
      l.cmd(0x17, 1).cmd(0x18, 1).cmd(0x5f, 0 << 8 | 1).f(0x63, 0).f(0x64, 0).f(0x65, 1).cmd(0x5e, separate ? 1 : 0);
      l.cmd(0x8f, 0).cmd(0x90, 0).cmd(0x91, 0x0000ff).cmd(0x55, 0).cmd(0x56, 0).cmd(0x57, 0xffffff).f(0x5b, 4).cmd(0x53, 0).cmd(0x5c, 0).cmd(0x58, 0xff);
    });
  };
  CHECK_EQ(spec(false) & 0xffffff, 0u);         // in the primary colour the specular term is multiplied by the black texture
  CHECK_EQ(spec(true) & 0xffffff, 0x0000ffu);  // the separate specular colour is added after the texture function
  // No specular component (kind 0): nothing.
  const u32 none = draw_lit(false, 0, [&](List& l) {
    l.cmd(0x17, 1).cmd(0x18, 1).cmd(0x5f, 0).f(0x63, 0).f(0x64, 0).f(0x65, 1);
    l.cmd(0x8f, 0).cmd(0x90, 0).cmd(0x91, 0x0000ff).cmd(0x55, 0).cmd(0x56, 0).cmd(0x57, 0xffffff).f(0x5b, 4).cmd(0x53, 0).cmd(0x5c, 0).cmd(0x58, 0xff);
  });
  CHECK_EQ(none & 0xffffff, 0u);
  // Light at 45 degrees: H = normalize(L + (0,0,1)) makes N.H = cos(22.5 deg) = 0.9239, ^4 = 0.7286 of the red specular colour.
  const u32 off = draw_lit(false, 0, [&](List& l) {
    l.cmd(0x17, 1).cmd(0x18, 1).cmd(0x5f, 1).f(0x63, 0).f(0x64, 0.7071068f).f(0x65, 0.7071068f);
    l.cmd(0x8f, 0).cmd(0x90, 0).cmd(0x91, 0x0000ff).cmd(0x55, 0).cmd(0x56, 0).cmd(0x57, 0xffffff).f(0x5b, 4).cmd(0x53, 0).cmd(0x5c, 0).cmd(0x58, 0xff);
  });
  CHECK(std::abs(static_cast<int>(off & 255) - 186) <= 2);
}

// Light, specular and spot equations on random but reproducible parameters (point, spot and directional lights, the three light kinds, powers and cone
// exponents), the pixel of every draw folded into one hash. It holds the arithmetic of the lighting code to the same bits on every build: a build that
// contracts a*b+c into an FMA, or whose C library's pow rounds differently, lights a vertex one level apart and fails here. `FP_GOLDEN_PRINT=1` prints the value.
void test_lighting_golden() {
  u64 h = 0xcbf29ce484222325ull, s = 0x2545f4914f6cdd1dull;
  auto rnd = [&]() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<float>((s >> 40) & 0xffff) / 65536.0f;
  };
  for (int i = 0; i < 160; ++i) {
    const u32 kind = i % 3, type = (i / 3) % 3;
    const float lx = rnd() * 2 - 1, ly = rnd() * 2 - 1, lz = rnd() * 2 - 0.5f, power = 0.3f + rnd() * 40, exponent = rnd() * 12, cut = rnd() * 0.9f;
    const float ax = rnd() * 2 - 1, ay = rnd() * 2 - 1, az = rnd() * 2 - 0.3f, a0 = 0.2f + rnd(), a1 = rnd() * 0.5f, a2 = rnd() * 0.3f;
    const u32 px = draw_lit(false, 0, [&](List& l) {
      l.cmd(0x17, 1).cmd(0x18, 1).cmd(0x5f, type << 8 | kind).f(0x63, lx).f(0x64, ly).f(0x65, lz);
      l.cmd(0x8f, 0x202020).cmd(0x90, 0x40a0ff).cmd(0x91, 0xff8040).cmd(0x55, 0x808080).cmd(0x56, 0xc0e0ff).cmd(0x57, 0xffffff).f(0x5b, power).cmd(0x53, 0).cmd(0x5c, 0x101010).cmd(0x58, 0xff);
      l.f(0x7b, a0).f(0x7c, a1).f(0x7d, a2).f(0x6f, ax).f(0x70, ay).f(0x71, az).f(0x8b, cut).f(0x87, exponent);
    });
    h = (h ^ px) * 0x100000001b3ull;
  }
  if (std::getenv("FP_GOLDEN_PRINT")) std::printf("lighting golden: 0x%016llx\n", static_cast<unsigned long long>(h));
  else CHECK_EQ(h, 0x68debd2c1d82a65cull);
}

// The alpha channel of the buffer is its stencil: with the stencil test off a draw keeps the pixel's alpha; with it on, the operations decide.
void test_alpha_is_stencil() {
  GeEnv e;
  for (int x = 0; x < 3; x++) e.put32(kFb + x * 4, 0x40000000);  // the buffer is VRAM at 0: alpha 0x40 under every pixel
  std::memcpy(e.vram.data(), std::vector<u32>(3, 0x40000000).data(), 12);
  rect_col(e, kVerts, 0xff0000ff, 0, 0, 1, 1);        // red, alpha 0xff
  rect_col(e, kVerts + 0x100, 0x800000ff, 1, 0, 2, 1);
  rect_col(e, kVerts + 0x200, 0xff0000ff, 2, 0, 3, 1);
  List l(e);
  l.target();
  l.cmd(0x24, 0).cmd(0x12, kVtCol).prim(6, 2, kVerts).prim(6, 2, kVerts + 0x100);  // stencil test off: both keep 0x40
  l.cmd(0x24, 1).cmd(0xdc, 1 | 0x7f << 8 | 0xff << 16).cmd(0xdd, 2 | 2 << 8 | 2 << 16).prim(6, 2, kVerts + 0x200);  // on: REPLACE with 0x7f
  l.end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(e.px(0, 0), 0x400000ffu);
  CHECK_EQ(e.px(1, 0), 0x400000ffu);
  CHECK_EQ(e.px(2, 0), 0x7f0000ffu);
}

// Stencil in the 16 bit formats. 5551 has one stencil bit: increment sets it, decrement clears it, replace keeps bit 7 of the reference. 4444 steps by 0x10
// (the nibble in 8 bit precision: 0x55 -> 0x65). 565 has none and compares as 0.
void stencil_16(int fmt, u16 row0, u16 row1, const std::function<void(List&)>& setup, u32 op, u16 want0, u16 want1, int line) {
  GeEnv e;
  for (int x = 0; x < 2; x++) {
    std::memcpy(e.vram.data() + (0 * 512 + x) * 2, &row0, 2);
    std::memcpy(e.vram.data() + (1 * 512 + x) * 2, &row1, 2);
  }
  rect_col(e, kVerts, 0xff0000ff, 0, 0, 1, 2);
  List l(e);
  l.target();
  l.cmd(0xd2, static_cast<u32>(fmt)).cmd(0xdd, op << 16);
  setup(l);
  l.cmd(0x12, kVtCol).prim(6, 2, kVerts).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  u16 got0, got1;
  std::memcpy(&got0, e.vram.data() + 0, 2);
  std::memcpy(&got1, e.vram.data() + 512 * 2, 2);
  if (got0 != want0 || got1 != want1) {
    std::printf("FAIL %s:%d: fmt %d op %u: rows %04x %04x, expected %04x %04x\n", __FILE__, line, fmt, op, got0, got1, want0, want1);
    ++g_failures;
  }
}

void test_stencil_formats() {
  auto always = [](List& l) { l.cmd(0xdc, 1 | 0xff << 8 | 0xff << 16); };  // stencil test is on (target()): ALWAYS, reference 0xff
  // 5551: red is 0x001f; rows start with the stencil bit clear (0x0000) and set (0x8000). Operations: keep, zero, replace (0xff), invert, increment, decrement.
  stencil_16(1, 0x0000, 0x8000, always, 0, 0x001f, 0x801f, __LINE__);
  stencil_16(1, 0x0000, 0x8000, always, 1, 0x001f, 0x001f, __LINE__);
  stencil_16(1, 0x0000, 0x8000, always, 2, 0x801f, 0x801f, __LINE__);
  stencil_16(1, 0x0000, 0x8000, always, 3, 0x801f, 0x001f, __LINE__);
  stencil_16(1, 0x0000, 0x8000, always, 4, 0x801f, 0x801f, __LINE__);
  stencil_16(1, 0x0000, 0x8000, always, 5, 0x001f, 0x001f, __LINE__);
  // REPLACE with reference 0x01: bit 7 is clear, so the bit clears.
  stencil_16(1, 0x8000, 0x8000, [](List& l) { l.cmd(0xdc, 1 | 0x01 << 8 | 0xff << 16); }, 2, 0x001f, 0x001f, __LINE__);
  // 4444: red is 0x000f; the alpha nibbles 0 and 5 (0x55 in 8 bits). Increment +0x10 (0 -> 1, 5 -> 6), decrement -0x10 (0 stays, 5 -> 4).
  stencil_16(2, 0x0000, 0x5000, always, 4, 0x100f, 0x600f, __LINE__);
  stencil_16(2, 0x0000, 0x5000, always, 5, 0x000f, 0x400f, __LINE__);
  stencil_16(2, 0xf000, 0x0000, always, 4, 0xf00f, 0x100f, __LINE__);  // saturates at 0xf0 (nibble 15)
  // 565: no stencil bits, the buffer compares as 0: EQUAL 0 passes (the red pixel is drawn), NOTEQUAL 0 fails (the old pixel stays).
  stencil_16(0, 0x07e0, 0x07e0, [](List& l) { l.cmd(0xdc, 2 | 0x00 << 8 | 0xff << 16); }, 0, 0x001f, 0x001f, __LINE__);
  stencil_16(0, 0x07e0, 0x07e0, [](List& l) { l.cmd(0xdc, 3 | 0x00 << 8 | 0xff << 16); }, 0, 0x07e0, 0x07e0, __LINE__);
}

// Lights, against the hardware's equations. A point light 1000 units away along +z is a directional light for every vertex of the triangle (normal +z).
void test_light_equations() {
  auto lit = [&](const std::function<void(List&)>& light) {
    return draw_lit(false, 0, [&](List& l) {
      l.cmd(0x17, 1).cmd(0x18, 1);
      l.cmd(0x8f, 0).cmd(0x90, 0x0000ff).cmd(0x91, 0).cmd(0x55, 0xffffff).cmd(0x56, 0xffffff).cmd(0x57, 0xffffff).cmd(0x53, 0).cmd(0x5c, 0).cmd(0x58, 0xff).cmd(0x5d, 0xff);
      light(l);
    });
  };
  auto point = [](List& l, float a0, float a1, float a2) { l.cmd(0x5f, 1 << 8).f(0x63, 0).f(0x64, 0).f(0x65, 1000).f(0x7b, a0).f(0x7c, a1).f(0x7d, a2); };
  // Attenuation 1 / (a0 + a1 d + a2 d^2) at d = 1000.
  CHECK(std::abs(static_cast<int>(lit([&](List& l) { point(l, 2, 0, 0); }) & 255) - 128) <= 1);                    // 1/2
  CHECK(std::abs(static_cast<int>(lit([&](List& l) { point(l, 0, 0, 4e-6f); }) & 255) - 64) <= 1);               // d^2 = 1e6: 1 / 4 = 0.25
  CHECK_EQ(lit([&](List& l) { point(l, 1, 0, 0); }) & 0xffffff, 0x0000ffu);                                      // 1
  CHECK_EQ(lit([&](List& l) { point(l, 0, 0, 0); }) & 0xffffff, 0u);                                             // a zero denominator lights nothing
  CHECK_EQ(lit([&](List& l) { point(l, -1, 0, 0); }) & 0xffffff, 0u);                                            // nor does a negative one
  // Spot light (type 2): the cone axis register is compared by its dot product with the unit vector from the vertex to the light, against the cut-off,
  // and the result raised to the exponent. Axis +z: cos = 1 (lit); axis -z: cos = -1 (below the cut-off 0.5, dark).
  auto spot = [](List& l, float dz, float cut, float exp) {
    l.cmd(0x5f, 2 << 8).f(0x63, 0).f(0x64, 0).f(0x65, 1000).f(0x7b, 1).f(0x7c, 0).f(0x7d, 0).f(0x6f, 0).f(0x70, 0).f(0x71, dz).f(0x8b, cut).f(0x87, exp);
  };
  CHECK_EQ(lit([&](List& l) { spot(l, 1, 0.5f, 3); }) & 0xffffff, 0x0000ffu);
  CHECK_EQ(lit([&](List& l) { spot(l, -1, 0.5f, 3); }) & 0xffffff, 0u);
  // Axis at 60 degrees to the direction to the light (cos 0.5, below cut-off 0.4? no: above): factor 0.5^2 = 0.25 of the light.
  CHECK(std::abs(static_cast<int>(lit([&](List& l) { spot(l, 0.5f, 0.4f, 2); l.f(0x70, 0.8660254f); }) & 255) - 64) <= 1);
  // Specular term for a surface edge-on to the light (N.L = 0): still present when N.L is not negative. L = +y, N = +z: H = normalize(0, 1, 1), N.H = 0.7071, power 1.
  const u32 edge = lit([&](List& l) {
    l.cmd(0x5f, 1).f(0x63, 0).f(0x64, 1).f(0x65, 0).cmd(0x90, 0).cmd(0x91, 0x0000ff).f(0x5b, 1);
  });
  CHECK(std::abs(static_cast<int>(edge & 255) - 180) <= 1);
  // The same light on the back of the surface (N.L < 0): no specular.
  CHECK_EQ(lit([&](List& l) { l.cmd(0x5f, 1).f(0x63, 0).f(0x64, 0).f(0x65, -1).cmd(0x90, 0).cmd(0x91, 0x0000ff).f(0x5b, 1); }) & 0xffffff, 0u);
  // Component 2: the diffuse term raised to the material's specular power (N.L = 0.7071, power 2: 0.5).
  const u32 powered = lit([&](List& l) { l.cmd(0x5f, 2).f(0x63, 0).f(0x64, 0.7071068f).f(0x65, 0.7071068f).f(0x5b, 2); });
  CHECK(std::abs(static_cast<int>(powered & 255) - 128) <= 1);
}

// The alpha of a lit vertex without vertex colours is the material ambient alpha times the scene ambient alpha: seen through SRC_ALPHA blending over blue.
void test_lit_alpha() {
  GeEnv e;
  const float n[3] = {0, 0, 1};
  const float pos[3][3] = {{0, 0.9f, 0}, {0.9f, -0.9f, 0}, {-0.9f, -0.9f, 0}};
  for (int i = 0; i < 3; i++) vert3d(e, kVerts + 0x400 + i * 28, false, 0xffffffff, n, pos[i]);
  rect_col(e, kVerts, 0xffff0000, 0, 0, 480, 272);
  List l(e);
  l.target();
  l.cmd(0x12, kVtCol).prim(6, 2, kVerts);
  identity(l);
  l.f(0x42, 240).f(0x43, -136).f(0x44, 32767).f(0x45, 2048).f(0x46, 2048).f(0x47, 32767);
  l.cmd(0x4c, (2048 - 240) * 16).cmd(0x4d, (2048 - 136) * 16);
  l.cmd(0x17, 1).cmd(0x55, 0xffffff).cmd(0x5c, 0xffffff).cmd(0x58, 0x80).cmd(0x5d, 0x80).cmd(0x54, 0).cmd(0x53, 0);
  l.cmd(0x21, 1).cmd(0xdf, 2 | 3 << 4);
  l.cmd(0x12, 7 << 2 | 3 << 5 | 3 << 7).prim(3, 3, kVerts + 0x400).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  // alpha = 0x80 * 0x80 / 255 = 64.25 -> 64; white over blue: r = g = 255 * 64 / 255 = 64.
  const u32 p = e.px(240, 130);
  CHECK(std::abs(static_cast<int>(p & 255) - 64) <= 1 && std::abs(static_cast<int>((p >> 8) & 255) - 64) <= 1 && ((p >> 16) & 255) == 255);
}

// Mipmaps: a 4x4 red base image, a 2x2 green level 1 and a 1x1 blue level 2; sprites that shrink the texture pick the level by texels per pixel.
void test_mipmaps() {
  GeEnv e;
  for (int i = 0; i < 16; i++) e.put32(kTex + i * 4, 0xff0000ff);
  for (int i = 0; i < 4; i++) e.put32(kTex + 0x100 + i * 4, 0xff00ff00);
  e.put32(kTex + 0x200, 0xffff0000);
  auto draw = [&](int dest, u32 filter, u32 level_cmd) {
    GeEnv g;
    std::memcpy(g.p(kTex), e.p(kTex), 0x204);
    vtex(g, kVerts, 0, 0, 0xffffffff, 0, 0);
    vtex(g, kVerts + 16, 4, 4, 0xffffffff, dest, dest);
    List l(g);
    l.target();
    tex_state(l, kTex, 4, 2, 2, 3);
    l.cmd(0xa1, (kTex + 0x100) & 0xffffff).cmd(0xa9, ((kTex + 0x100) >> 8 & 0xff0000) | 2).cmd(0xb9, 1 | 1 << 8);
    l.cmd(0xa2, (kTex + 0x200) & 0xffffff).cmd(0xaa, ((kTex + 0x200) >> 8 & 0xff0000) | 1).cmd(0xba, 0);
    l.cmd(0xc2, 2 << 16).cmd(0xc6, filter).cmd(0xc8, level_cmd);
    l.cmd(0x12, kVtTex).prim(6, 2, kVerts).end();
    g.ge.enqueue(kList, 0, 0, 0, false);
    return g.px(0, 0);
  };
  CHECK_EQ(draw(4, 4, 0), 0xff0000ffu);   // 1:1: the base image
  CHECK_EQ(draw(8, 4, 0), 0xff0000ffu);   // magnified: the base image
  CHECK_EQ(draw(2, 4, 0), 0xff00ff00u);   // 2 texels per pixel: level 1
  CHECK_EQ(draw(1, 4, 0), 0xffff0000u);   // 4 texels per pixel: level 2
  CHECK_EQ(draw(1, 0, 0), 0xff0000ffu);   // no mipmap filter: the base image
  CHECK_EQ(draw(4, 4, 1 | 16 << 16), 0xff00ff00u);  // constant level mode, bias 1.0
  CHECK_EQ(draw(2, 4, 0xf0 << 16), 0xff0000ffu);   // auto mode with bias -1 moves the level down to the base image
  const u32 mix = draw(3, 6, 0);  // 4/3 texels per pixel: lod 0.415 blends levels 0 and 1
  CHECK(std::abs(static_cast<int>(mix & 255) - 149) <= 2 && std::abs(static_cast<int>((mix >> 8) & 255) - 106) <= 2 && ((mix >> 16) & 255) == 0);
}

void test_flow() {
  // JUMP skips a draw, CALL/RET draw blue then green; uncached list address, BASE-relative targets.
  GeEnv e;
  rect_col(e, kVerts, 0xff0000ff, 0, 0, 4, 4);          // red: must stay hidden
  rect_col(e, kVerts + 0x100, 0xffff0000, 8, 0, 12, 4);  // blue
  rect_col(e, kVerts + 0x200, 0xff00ff00, 16, 0, 20, 4);  // green
  List l(e);
  l.target().cmd(0x12, kVtCol);
  l.cmd(0x08, 0);                         // JUMP: patched below
  const u32 jump_at = l.n - 1;
  l.prim(6, 2, kVerts);                   // skipped
  const u32 l2 = l.here();
  l.cmd(0x0a, 0);                         // CALL: patched
  const u32 call_at = l.n - 1;
  l.prim(6, 2, kVerts + 0x200).end();
  const u32 l3 = l.here();
  l.prim(6, 2, kVerts + 0x100).cmd(0x0b);
  e.put32(kList + jump_at * 4, 0x08000000 | (l2 & 0xffffff));
  e.put32(kList + call_at * 4, 0x0a000000 | (l3 & 0xffffff));
  e.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(e.px(1, 1), 0u);
  CHECK_EQ(e.px(9, 1), 0xffff0000u);
  CHECK_EQ(e.px(17, 1), 0xff00ff00u);

  // Stall / resume: only the first rect is drawn until the stall address moves.
  GeEnv s;
  rect_col(s, kVerts, 0xff0000ff, 0, 0, 4, 4);
  rect_col(s, kVerts + 0x100, 0xff00ff00, 8, 0, 12, 4);
  List ls(s);
  ls.target().cmd(0x12, kVtCol).prim(6, 2, kVerts);
  const u32 stall1 = ls.here();
  ls.prim(6, 2, kVerts + 0x100).end();
  const u32 stall2 = ls.here();
  const int id = s.ge.enqueue(kList, stall1, 0, 0, false);
  CHECK_EQ(s.px(1, 1), 0xff0000ffu);
  CHECK_EQ(s.px(9, 1), 0u);
  CHECK_EQ(s.ge.list_status(id), Ge::kStalled);
  CHECK_EQ(s.ge.draw_status(), Ge::kStalled);
  CHECK_EQ(s.ge.update_stall(id, stall2), 0u);
  CHECK_EQ(s.px(9, 1), 0xff00ff00u);
  CHECK_EQ(s.ge.list_status(id), Ge::kDone);
  CHECK_EQ(s.ge.draw_status(), Ge::kDone);
}

void test_events() {
  GeEnv e;
  List l(e);
  l.cmd(0x0e, 2 << 16 | 0x1234).cmd(0x0c, 0);  // SIGNAL (continue) + END: signal, the list goes on
  l.cmd(0x0f, 0x55).cmd(0x0c);
  // Guest callback at kCb: appends (a0, a1, a2) to a log at kCb + 0x1010 (count at kCb + 0x1000).
  constexpr u32 kCb = 0x08910000;
  const u32 code[] = {0x3c080891, 0x8d091000, 0x00095100, 0x01485021, 0xad441010, 0xad451014, 0xad461018, 0x25290001, 0xad091000, 0x03e00008, 0};
  std::memcpy(e.p(kCb), code, sizeof code);
  const u32 cb = e.ge.set_callback(kCb, 0xaaaa, kCb, 0xbbbb);
  const u32 id = e.ge.enqueue(kList, 0, cb, 0, false);
  u32 log[7];
  std::memcpy(log, e.p(kCb + 0x1000), sizeof log);
  CHECK_EQ(log[0], 2u);
  CHECK_EQ(log[4], 0x1234u);  // signal: value, argument, list id
  CHECK_EQ(log[5], 0xaaaau);
  CHECK_EQ(log[6], id);
  std::memcpy(log, e.p(kCb + 0x1020), 12);
  CHECK_EQ(log[0], 0x55u);    // finish
  CHECK_EQ(log[1], 0xbbbbu);
  CHECK_EQ(log[2], id);
  CHECK_EQ(e.ge.list_status(id), Ge::kDone);

  // SIGNAL with behaviour JUMP: the target is split over SIGNAL (high 16 bits) and END (low 16 bits).
  GeEnv j;
  rect_col(j, kVerts, 0xff0000ff, 0, 0, 2, 2);
  List lj(j);
  lj.target().cmd(0x12, kVtCol);
  const u32 jn = lj.n;
  lj.cmd(0x0e, 0).cmd(0x0c, 0);  // patched
  rect_col(j, kVerts + 0x100, 0xff00ff00, 4, 0, 6, 2);
  lj.prim(6, 2, kVerts + 0x100);  // skipped
  const u32 target = lj.here();
  lj.prim(6, 2, kVerts).end();
  j.put32(kList + jn * 4, 0x0e000000 | 0x10 << 16 | (target >> 16));
  j.put32(kList + jn * 4 + 4, 0x0c000000 | (target & 0xffff));
  j.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(j.px(1, 1), 0xff0000ffu);
  CHECK_EQ(j.px(5, 1), 0u);
}

void test_transfer() {
  GeEnv e;
  for (int i = 0; i < 32; i++) e.put32(kTex + i * 4, 0x11000000u + static_cast<u32>(i));  // 8x4 source, stride 8
  List l(e);
  l.cmd(0xb2, kTex & 0xffffff).cmd(0xb3, 0x080000 | 8).cmd(0xb4, 0x10000).cmd(0xb5, 0x040000 | 512);
  l.cmd(0xeb, 0).cmd(0xec, 3 | 2 << 10).cmd(0xee, 7 | 3 << 10).cmd(0xea, 1).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  for (int y = 0; y < 4; y++)
    for (int x = 0; x < 8; x++) {
      u32 v;
      std::memcpy(&v, e.vram.data() + 0x10000 + ((y + 2) * 512 + x + 3) * 4, 4);
      CHECK_EQ(v, 0x11000000u + static_cast<u32>(y * 8 + x));
    }
  CHECK_EQ(e.px(0, 0), 0u);
  // 16-bit mode copies two bytes per pixel.
  GeEnv f;
  for (int i = 0; i < 16; i++) f.put16(kTex + i * 2, 0x100u + i);
  List lf(f);
  lf.cmd(0xb2, kTex & 0xffffff).cmd(0xb3, 0x080000 | 4).cmd(0xb4, 0).cmd(0xb5, 0x040000 | 256);
  lf.cmd(0xeb, 0).cmd(0xec, 0).cmd(0xee, 3 | 3 << 10).cmd(0xea, 0).end();
  f.ge.enqueue(kList, 0, 0, 0, false);
  for (int y = 0; y < 4; y++)
    for (int x = 0; x < 4; x++) {
      u16 v;
      std::memcpy(&v, f.vram.data() + (y * 256 + x) * 2, 2);
      CHECK_EQ(v, 0x100u + static_cast<u32>(y * 4 + x));
    }
}

void test_depth() {
  GeEnv e;
  rect_col(e, kVerts, 0, 0, 0, 16, 16, 65535);              // clears the z buffer (colour clear too: black alpha 0 stays 0)
  rect_col(e, kVerts + 0x100, 0xff0000ff, 0, 0, 4, 4, 100);   // red at z 100
  rect_col(e, kVerts + 0x200, 0xff00ff00, 0, 0, 4, 4, 200);   // green at 200: rejected
  rect_col(e, kVerts + 0x300, 0xffff0000, 2, 0, 6, 4, 50);    // blue at 50: passes
  List l(e);
  l.target().cmd(0x9e, 0x088000).cmd(0x9f, 0x040000 | 512).cmd(0x12, kVtCol);
  l.cmd(0xd3, 1 | 0x400).prim(6, 2, kVerts).cmd(0xd3, 0);
  l.cmd(0x23, 1).cmd(0xde, 4);
  l.prim(6, 2, kVerts + 0x100).prim(6, 2, kVerts + 0x200).prim(6, 2, kVerts + 0x300).end();
  e.ge.enqueue(kList, 0, 0, 0, false);
  CHECK_EQ(e.px(0, 0), 0xff0000ffu);
  CHECK_EQ(e.px(3, 3), 0xffff0000u);  // overlap x 2..3: blue wins
  CHECK_EQ(e.px(5, 1), 0xffff0000u);
  CHECK_EQ(e.px(1, 1), 0xff0000ffu);
  u16 z;
  std::memcpy(&z, e.vram.data() + 0x88000 + (1 * 512 + 1) * 2, 2);
  CHECK_EQ(z, 100u);
  std::memcpy(&z, e.vram.data() + 0x88000 + (3 * 512 + 3) * 2, 2);
  CHECK_EQ(z, 50u);
  std::memcpy(&z, e.vram.data() + 0x88000 + (10 * 512 + 10) * 2, 2);
  CHECK_EQ(z, 65535u);
}

void test_speed() {
  GeEnv e;
  const int n = 5000;
  for (int i = 0; i < n; i++) {
    const int x = (i % 14) * 32, y = (i / 14 % 8) * 32;
    vtex(e, kVerts + i * 32, 0, 0, 0xffffffff, x, y);
    vtex(e, kVerts + i * 32 + 16, 32, 32, 0xffffffff, x + 32, y + 32);
  }
  for (int i = 0; i < 32 * 32; i++) e.put32(kTex + i * 4, 0x80ff8040u);
  List l(e);
  l.target();
  tex_state(l, kTex, 32, 5, 5, 3, 0);
  l.cmd(0x21, 1).cmd(0xdf, 2 | 3 << 4).cmd(0x12, kVtTex).prim(6, 2 * n, kVerts).end();
  const auto t0 = std::chrono::steady_clock::now();
  e.ge.enqueue(kList, 0, 0, 0, false);
  const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::printf("5000 blended textured 32x32 sprites: %.1f ms\n", s * 1000);
  CHECK(s < 1.0);
  CHECK(e.px(5, 5) != 0);
}

}  // namespace

int main() {
  test_fill_and_scissor();
  test_textures();
  test_blend();
  test_vram_offsets();
  test_ram_target();
  test_colour_test();
  test_through_negative();
  test_gouraud_triangle();
  test_3d_triangle();
  test_no_vertex_colour();
  test_stencil();
  test_dxt3();
  test_fog();
  test_lighting();
  test_specular();
  test_alpha_is_stencil();
  test_stencil_formats();
  test_light_equations();
  test_lighting_golden();
  test_lit_alpha();
  test_mipmaps();
  test_flow();
  test_events();
  test_transfer();
  test_depth();
  test_speed();
  return finish();
}
