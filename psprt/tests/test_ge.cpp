// SPDX-License-Identifier: GPL-3.0-or-later
// The GE: display lists written into guest RAM, run by Ge::enqueue, and the pixels they leave in VRAM, checked against values worked out by hand.
#include <algorithm>
#include <vector>

#include "psprt/ge.hpp"
#include "test_util.hpp"

using namespace psprt;

namespace {

struct ListBuilder {
  std::vector<u32> w;
  void cmd(u32 op, u32 arg = 0) { w.push_back((op << 24) | (arg & 0xffffff)); }
  void prim(u32 type, u32 count) { cmd(0x04, (type << 16) | count); }
};

constexpr u32 kList = 0x08900000, kVerts = 0x08901000, kTex = 0x08902000, kClut = 0x08903000;

void upload(Env& e, u32 addr, const void* data, size_t size) { std::memcpy(e.m.host_ptr(addr, static_cast<u32>(size)), data, size); }

u32 pixel(Env& e, unsigned x, unsigned y, unsigned stride = 512) {
  u32 v;
  std::memcpy(&v, e.m.vram.data() + (y * stride + x) * 4, 4);
  return v;
}

// The state every list of these tests starts with: an 8888 draw buffer at the start of VRAM, 512 pixels wide, full scissor, through mode.
void setup(ListBuilder& l) {
  l.cmd(0x9c, 0);
  l.cmd(0x9d, 0x040200);
  l.cmd(0xd2, 3);
  l.cmd(0xd4, 0);
  l.cmd(0xd5, (271u << 10) | 479u);
  l.cmd(0x24, 1);  // the alpha of the buffer is its stencil: only the stencil operations write it (ALWAYS, REPLACE 0xff on every outcome)
  l.cmd(0xdc, 1 | 0xff << 8 | 0xff << 16);
  l.cmd(0xdd, 2 | 2 << 8 | 2 << 16);
  l.cmd(0x10, 0x080000);  // BASE: address bits 24..27 = 8 (main RAM)
}

void run_list(Env& e, ListBuilder& l) {
  l.cmd(0x0f);  // FINISH
  l.cmd(0x0c);  // END
  upload(e, kList, l.w.data(), l.w.size() * 4);
  e.m.ge->enqueue(kList, 0, 0, 0, false);
}

struct SpriteVertex { u32 color; s16 x, y; u16 z; s16 pad; };
struct TexVertex { s16 u, v; u32 color; s16 x, y; u16 z; s16 pad; };

}  // namespace

static void test_clear_and_sprite() {
  Env e;
  const SpriteVertex v[2] = {{0xff0000ffu, 0, 0, 0, 0}, {0xff0000ffu, 480, 272, 0, 0}};
  upload(e, kVerts, v, sizeof v);
  ListBuilder l;
  setup(l);
  l.cmd(0x12, 0x80011c);   // through, 8888 colour, s16 position
  l.cmd(0x01, kVerts & 0xffffff);
  l.cmd(0xd3, 1 | (1 << 8));  // clear mode, colour buffer
  l.prim(6, 2);
  l.cmd(0xd3, 0);
  run_list(e, l);
  // a colour-only clear leaves the alpha (stencil) bits alone
  CHECK((pixel(e, 0, 0) & 0xffffffu) == 0x0000ffu && (pixel(e, 479, 271) & 0xffffffu) == 0x0000ffu && (pixel(e, 240, 136) & 0xffffffu) == 0x0000ffu);
  CHECK(pixel(e, 480, 0) == 0);  // outside the 480 x 272 area the scissor leaves memory alone
}

static void test_textured_sprite() {
  Env e;
  u32 tex[16];
  for (u32 i = 0; i < 16; ++i) tex[i] = 0xff000000u | i;  // red channel = texel index (y * 4 + x)
  upload(e, kTex, tex, sizeof tex);
  const TexVertex v[2] = {{0, 0, 0xffffffffu, 20, 20, 0, 0}, {4, 4, 0xffffffffu, 24, 24, 0, 0}};
  upload(e, kVerts, v, sizeof v);
  ListBuilder l;
  setup(l);
  l.cmd(0x1e, 1);              // texture mapping on
  l.cmd(0xa0, kTex & 0xffffff);
  l.cmd(0xa8, 0x080004);        // buffer width 4, address bits 24..27 = 8
  l.cmd(0xb8, 2 | (2 << 8));    // 4 x 4
  l.cmd(0xc3, 3);               // 8888
  l.cmd(0xc6, 0);               // nearest
  l.cmd(0xc9, 3 | (1 << 8));    // replace, with the texture's alpha
  l.cmd(0x12, 0x80011e);        // through, 16 bit texcoords, 8888 colour, s16 position
  l.cmd(0x01, kVerts & 0xffffff);
  l.prim(6, 2);
  run_list(e, l);
  CHECK((pixel(e, 21, 22) & 0xff) == 9);   // u = 1.5, v = 2.5: texel (1, 2)
  CHECK((pixel(e, 20, 20) & 0xff) == 0 && (pixel(e, 23, 23) & 0xff) == 15);
  CHECK(pixel(e, 24, 24) == 0 && pixel(e, 19, 20) == 0);  // the sprite covers [20, 24) in both directions
}

static void test_clut_texture() {
  Env e;
  const u8 indices[16] = {0, 1, 2, 3, 3, 2, 1, 0, 0, 1, 2, 3, 3, 2, 1, 0};
  upload(e, kTex, indices, 16);
  const u32 clut[4] = {0xff0000ffu, 0xff00ff00u, 0xffff0000u, 0xffffffffu};  // red, green, blue, white (0xAABBGGRR)
  upload(e, kClut, clut, sizeof clut);
  const TexVertex v[2] = {{0, 0, 0xffffffffu, 40, 40, 0, 0}, {4, 4, 0xffffffffu, 44, 44, 0, 0}};
  upload(e, kVerts, v, sizeof v);
  ListBuilder l;
  setup(l);
  l.cmd(0x1e, 1);
  l.cmd(0xa0, kTex & 0xffffff);
  l.cmd(0xa8, 0x080004);
  l.cmd(0xb8, 2 | (2 << 8));
  l.cmd(0xc3, 5);                        // CLUT8
  l.cmd(0xb0, kClut & 0xffffff);
  l.cmd(0xb1, 0x080000);
  l.cmd(0xc4, 1);                        // load one 32-byte block (8 entries) ...
  l.cmd(0xc5, 3 | (0xff << 8));          // ... and only then say they are 8888, shift 0, mask 0xff, start 0: the palette is read raw and interpreted at sampling
  l.cmd(0xc6, 0);
  l.cmd(0xc9, 3 | (1 << 8));
  l.cmd(0x12, 0x80011e);
  l.cmd(0x01, kVerts & 0xffffff);
  l.prim(6, 2);
  run_list(e, l);
  CHECK(pixel(e, 40, 40) == 0xff0000ffu && pixel(e, 41, 40) == 0xff00ff00u && pixel(e, 42, 40) == 0xffff0000u && pixel(e, 43, 40) == 0xffffffffu);
  CHECK(pixel(e, 40, 41) == 0xffffffffu && pixel(e, 43, 41) == 0xff0000ffu);
}

static void test_clut_16_bit_formats() {
  Env e;
  const u8 indices[4] = {0, 1, 1, 0};
  upload(e, kTex, indices, 4);
  // 5551 entries: red with alpha set, and green with alpha clear (rejected by an alpha test)
  const u16 clut[2] = {static_cast<u16>(0x8000 | 31), static_cast<u16>(31 << 5)};
  upload(e, kClut, clut, sizeof clut);
  const TexVertex v[2] = {{0, 0, 0xffffffffu, 60, 60, 0, 0}, {4, 1, 0xffffffffu, 64, 61, 0, 0}};
  upload(e, kVerts, v, sizeof v);
  ListBuilder l;
  setup(l);
  l.cmd(0x1e, 1);
  l.cmd(0xa0, kTex & 0xffffff);
  l.cmd(0xa8, 0x080004);
  l.cmd(0xb8, 2 | (0 << 8));  // 4 x 1
  l.cmd(0xc3, 5);
  l.cmd(0xb0, kClut & 0xffffff);
  l.cmd(0xb1, 0x080000);
  l.cmd(0xc5, 1 | (0xff << 8));  // 5551
  l.cmd(0xc4, 1);
  l.cmd(0xc6, 0);
  l.cmd(0xc9, 3 | (1 << 8));
  l.cmd(0x22, 1);               // alpha test on
  l.cmd(0xdb, 6 | (0 << 8) | (0xff << 16));  // pass when alpha > 0
  l.cmd(0x12, 0x80011e);
  l.cmd(0x01, kVerts & 0xffffff);
  l.prim(6, 2);
  run_list(e, l);
  CHECK(pixel(e, 60, 60) == 0xff0000ffu && pixel(e, 63, 60) == 0xff0000ffu);  // index 0: opaque red
  CHECK(pixel(e, 61, 60) == 0 && pixel(e, 62, 60) == 0);                      // index 1: transparent, rejected
}

static void test_triangle_and_blend() {
  Env e;
  const SpriteVertex tri[3] = {{0xff0000ffu, 0, 0, 0, 0}, {0xff0000ffu, 20, 0, 0, 0}, {0xff0000ffu, 0, 20, 0, 0}};
  upload(e, kVerts, tri, sizeof tri);
  ListBuilder l;
  setup(l);
  l.cmd(0x50, 1);  // smooth shading
  l.cmd(0x12, 0x80011c);
  l.cmd(0x01, kVerts & 0xffffff);
  l.prim(3, 3);
  run_list(e, l);
  CHECK(pixel(e, 2, 2) == 0xff0000ffu && pixel(e, 5, 5) == 0xff0000ffu);
  CHECK(pixel(e, 15, 15) == 0 && pixel(e, 19, 19) == 0);  // beyond the hypotenuse
  // alpha blending: half transparent white over the red triangle: 0.5 * 255 + 0.5 * (255 for red, 0 otherwise)
  const SpriteVertex s[2] = {{0x80ffffffu, 0, 0, 0, 0}, {0x80ffffffu, 8, 8, 0, 0}};
  upload(e, kVerts + 0x100, s, sizeof s);
  ListBuilder l2;
  setup(l2);
  l2.cmd(0x21, 1);
  l2.cmd(0xdf, (3 << 4) | 2);  // source alpha, one minus source alpha, add
  l2.cmd(0x12, 0x80011c);
  l2.cmd(0x01, (kVerts + 0x100) & 0xffffff);
  l2.prim(6, 2);
  run_list(e, l2);
  const u32 p = pixel(e, 3, 3);
  CHECK((p & 0xff) >= 254 && ((p >> 8) & 0xff) >= 127 && ((p >> 8) & 0xff) <= 129 && ((p >> 16) & 0xff) >= 127 && ((p >> 16) & 0xff) <= 129);
}

static void test_depth() {
  Env e;
  // a clear of the depth buffer to the far plane, then two overlapping sprites: the nearer one first, so the farther one must lose
  const SpriteVertex a[2] = {{0xff0000ffu, 10, 10, 100, 0}, {0xff0000ffu, 20, 20, 100, 0}};
  const SpriteVertex b[2] = {{0xff00ff00u, 10, 10, 200, 0}, {0xff00ff00u, 20, 20, 200, 0}};
  const SpriteVertex far_[2] = {{0, 0, 0, 65535, 0}, {0, 480, 272, 65535, 0}};
  upload(e, kVerts, a, sizeof a);
  upload(e, kVerts + 0x40, b, sizeof b);
  upload(e, kVerts + 0x80, far_, sizeof far_);
  ListBuilder l;
  setup(l);
  l.cmd(0x9e, 0x100000);  // depth buffer at VRAM offset 1 MiB
  l.cmd(0x9f, 0x040200);
  l.cmd(0x23, 1);         // depth test on
  l.cmd(0xde, 5);         // pass when less or equal
  l.cmd(0x12, 0x80011c);
  l.cmd(0xd3, 1 | (4 << 8));
  l.cmd(0x01, (kVerts + 0x80) & 0xffffff);
  l.prim(6, 2);
  l.cmd(0xd3, 0);
  l.cmd(0x01, kVerts & 0xffffff);
  l.prim(6, 2);
  l.cmd(0x01, (kVerts + 0x40) & 0xffffff);
  l.prim(6, 2);
  run_list(e, l);
  CHECK(pixel(e, 15, 15) == 0xff0000ffu);
  // a sprite outside the nearer one's area is drawn: the depth buffer there still holds the far plane
  const SpriteVertex c[2] = {{0xff00ff00u, 30, 30, 500, 0}, {0xff00ff00u, 40, 40, 500, 0}};
  upload(e, kVerts + 0xc0, c, sizeof c);
  ListBuilder l2;
  setup(l2);
  l2.cmd(0x9e, 0x100000);
  l2.cmd(0x9f, 0x040200);
  l2.cmd(0x23, 1);
  l2.cmd(0xde, 5);
  l2.cmd(0x12, 0x80011c);
  l2.cmd(0x01, (kVerts + 0xc0) & 0xffffff);
  l2.prim(6, 2);
  run_list(e, l2);
  CHECK(pixel(e, 35, 35) == 0xff00ff00u);
}

static void test_block_transfer() {
  Env e;
  const u32 src[4] = {1, 2, 3, 4};
  upload(e, kTex, src, sizeof src);
  ListBuilder l;
  l.cmd(0xb2, kTex & 0xffffff);
  l.cmd(0xb3, 0x080002);          // source width 2, address bits 24..27 = 8
  l.cmd(0xb4, 0);
  l.cmd(0xb5, 0x040010);          // destination: VRAM, width 16
  l.cmd(0xeb, 0);
  l.cmd(0xec, (1 << 10) | 3);     // destination (3, 1)
  l.cmd(0xee, (1 << 10) | 1);     // 2 x 2
  l.cmd(0xea, 1);                 // 32 bit
  run_list(e, l);
  u32 v[2];
  std::memcpy(v, e.m.vram.data() + (1 * 16 + 3) * 4, 8);
  CHECK(v[0] == 1 && v[1] == 2);
  std::memcpy(v, e.m.vram.data() + (2 * 16 + 3) * 4, 8);
  CHECK(v[0] == 3 && v[1] == 4);
}

static void test_list_control() {
  Env e;
  // CALL / RET and the stall address: the list runs up to the stall and continues after sceGeListUpdateStallAddr
  ListBuilder l;
  l.cmd(0x10, 0x080000);
  l.cmd(0x0a, 0x900040);  // CALL the subroutine at kList + 0x40
  l.cmd(0x9c, 0x1234);    // after the return
  l.cmd(0x0f);
  l.cmd(0x0c);
  while (l.w.size() < 0x10) l.cmd(0);
  l.cmd(0x9d, 0x0abcde);  // the subroutine: 0x40
  l.cmd(0x0b);
  l.cmd(0x0c);
  upload(e, kList, l.w.data(), l.w.size() * 4);
  const u32 stall = kList + 8;  // the return lands on the instruction at +8, which is the stall address: stop there
  const u32 id = e.m.ge->enqueue(kList, stall, 0, 0, false);
  CHECK(e.m.ge->list_status(id) == Ge::kStalled);  // stalled, not done
  e.m.ge->update_stall(id, 0);
  CHECK(e.m.ge->list_status(id) == 0);
}

// A picture of thousands of overlapping primitives would cost sc x sc times more on the copy of the internal resolution than it does at 1x: once the copy's
// time budget for the picture is spent, the primitives are drawn at 1x only and still show on the copy (enlarged), instead of vanishing from it.
static void test_internal_resolution_budget() {
  const SpriteVertex a[2] = {{0xff0000ffu, 0, 0, 0, 0}, {0xff0000ffu, 40, 40, 0, 0}};
  const SpriteVertex b[2] = {{0xff00ff00u, 100, 100, 0, 0}, {0xff00ff00u, 140, 140, 0, 0}};
  for (long long budget : {0ll, 1ll}) {  // unlimited; spent by the first primitive
    Env e;
    e.m.ge->set_scale(2);
    e.m.ge->note_display(0x04000000, 512, 3);
    e.m.ge->set_hi_budget_ns(budget);
    upload(e, kVerts, a, sizeof a);
    upload(e, kVerts + 0x100, b, sizeof b);
    ListBuilder l;
    setup(l);
    l.cmd(0x12, 0x80011c);
    l.cmd(0x01, kVerts & 0xffffff);
    l.prim(6, 2);
    l.cmd(0x01, (kVerts + 0x100) & 0xffffff);
    l.prim(6, 2);
    run_list(e, l);
    CHECK(e.m.ge->hi_skipped() == (budget ? 1u : 0u));
    std::vector<u32> rgba;
    int w = 0, h = 0;
    CHECK(e.m.ge->hires_frame(0x04000000, 512, 3, rgba, w, h));
    CHECK(w == 960 && h == 544);
    auto px = [&](int x, int y) { return rgba[static_cast<size_t>(y) * w + x] & 0xffffffu; };
    CHECK(px(41, 41) == 0x0000ffu && px(40, 40) == 0x0000ffu);
    CHECK(px(201, 201) == 0x00ff00u && px(200, 200) == 0x00ff00u && px(279, 279) == 0x00ff00u && px(280, 280) != 0x00ff00u && px(199, 199) != 0x00ff00u);
  }
}

// Triangles (long thin ones included) cover exactly the pixels the top-left rule gives for their corners: the rasteriser finds the span of each row from
// the edge equations instead of testing the whole bounding box, and a span that is a pixel too narrow would lose pixels of a sliver.
static void test_triangle_coverage() {
  struct P { int x, y; };
  u32 seed = 12345;
  auto rnd = [&](int n) { seed = seed * 1664525u + 1013904223u; return static_cast<int>((seed >> 8) % static_cast<u32>(n)); };
  for (int iter = 0; iter < 400; ++iter) {
    Env e;
    P v[3];
    const bool sliver = iter % 2 == 0;
    for (int i = 0; i < 3; ++i) v[i] = {rnd(480), rnd(272)};
    if (sliver) {  // the third corner close to the line between the others
      v[2].x = std::min(479, std::max(0, (v[0].x + v[1].x) / 2 + rnd(5) - 2));
      v[2].y = std::min(271, std::max(0, (v[0].y + v[1].y) / 2 + rnd(5) - 2));
    }
    SpriteVertex vs[3];
    for (int i = 0; i < 3; ++i) vs[i] = {0xff0000ffu, static_cast<s16>(v[i].x), static_cast<s16>(v[i].y), 0, 0};
    upload(e, kVerts, vs, sizeof vs);
    ListBuilder l;
    setup(l);
    l.cmd(0x12, 0x80011c);
    l.cmd(0x01, kVerts & 0xffffff);
    l.prim(3, 3);
    run_list(e, l);
    // 2x coordinates keep every number an integer: the pixel centre of (x, y) is (2x + 1, 2y + 1)
    auto edge = [](P a, P b, int px, int py) { return (2 * b.x - 2 * a.x) * (py - 2 * a.y) - (px - 2 * a.x) * (2 * b.y - 2 * a.y); };
    P a = v[0], b = v[1], c = v[2];
    if (edge(a, b, 2 * c.x, 2 * c.y) == 0) continue;  // degenerate: nothing is drawn
    if (edge(a, b, 2 * c.x, 2 * c.y) < 0) std::swap(b, c);
    // (the exact area is the edge function at the third corner, whose sign orders the corners the way the rasteriser does)
    auto tl = [](P p, P q) { return (p.y == q.y && q.x > p.x) || q.y < p.y; };
    const bool t0 = tl(b, c), t1 = tl(c, a), t2 = tl(a, b);
    int wrong = 0;
    const int x0 = std::max(0, std::min({a.x, b.x, c.x}) - 2), x1 = std::min(479, std::max({a.x, b.x, c.x}) + 2);
    const int y0 = std::max(0, std::min({a.y, b.y, c.y}) - 2), y1 = std::min(271, std::max({a.y, b.y, c.y}) + 2);
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) {
        const int px = 2 * x + 1, py = 2 * y + 1;
        const int e0 = edge(b, c, px, py), e1 = edge(c, a, px, py), e2 = edge(a, b, px, py);
        const bool inside = (e0 > 0 || (e0 == 0 && t0)) && (e1 > 0 || (e1 == 0 && t1)) && (e2 > 0 || (e2 == 0 && t2));
        const bool drawn = (pixel(e, x, y) & 0xffffffu) == 0x0000ffu;
        wrong += inside != drawn;
      }
    CHECK(wrong == 0);
  }
}

int main() {
  test_internal_resolution_budget();
  test_triangle_coverage();
  test_clear_and_sprite();
  test_textured_sprite();
  test_clut_texture();
  test_clut_16_bit_formats();
  test_triangle_and_blend();
  test_depth();
  test_block_transfer();
  test_list_control();
  return finish();
}
