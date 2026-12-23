// SPDX-License-Identifier: GPL-3.0-or-later
// Software GE rasteriser, exhaustive state sweep: a few hundred draws with random but reproducible pipeline state (frame buffer format and
// masks, texture format/swizzle/CLUT/filters/wrap/function, blend, alpha, colour, stencil and depth tests, fog, logic op, primitive type, through and
// 3D coordinates) over random frame and depth buffer contents; the hash of both buffers after every draw is folded into one value and compared with the
// value the straightforward per-pixel implementation produced. The rasteriser is free to be restructured for speed but never to draw anything else.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "psprt/ge.hpp"
#include "test_util.hpp"

using namespace psprt;

namespace {

constexpr u32 kList = 0x48900000, kVerts = 0x08a00000, kTex = 0x08b00000, kClut = 0x08c00000, kFb = 0x04000000, kZb = 0x04088000;
constexpr int kW = 96, kH = 48, kStride = 128;

struct Rng {
  u64 s;
  u32 next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<u32>(s >> 16);
  }
  u32 below(u32 n) { return next() % n; }
  bool chance(u32 percent) { return below(100) < percent; }
};

struct Sweep {
  ::Env env;
  Ge& ge;
  Rng rng;
  u32 n = 0, at = kList;
  bool sprites_only;  // 2D sprites (rectangles in through mode), most of them unscaled
  Sweep(u64 seed, bool sprites) : ge(*env.m.ge), rng{seed}, sprites_only(sprites) {}
  u8* p(u32 a, u32 len = 1) { return env.m.host_ptr(a, len); }
  void put32(u32 a, u32 v) { std::memcpy(p(a, 4), &v, 4); }
  void put16(u32 a, u32 v) { std::memcpy(p(a, 2), &v, 2); }
  void cmd(u32 op, u32 data = 0) { put32(at + 4 * n++, op << 24 | (data & 0xffffff)); }
  void fcmd(u32 op, float v) {
    u32 b;
    std::memcpy(&b, &v, 4);
    cmd(op, b >> 8);
  }
  void fill_random(u32 addr, u32 len) {
    u8* d = p(addr, len);
    for (u32 i = 0; i + 4 <= len; i += 4) {
      const u32 lo = rng.next();
      const u32 hi = rng.next();
      const u32 v = lo ^ hi << 16;
      std::memcpy(d + i, &v, 4);
    }
  }
  u64 hash_buffers() const {
    u64 h = 0xcbf29ce484222325ull;
    auto fold = [&](const u8* d, size_t len) {
      for (size_t i = 0; i < len; ++i) h = (h ^ d[i]) * 0x100000001b3ull;
    };
    fold(env.m.vram.data(), static_cast<size_t>(kStride) * kH * 4);
    fold(env.m.vram.data() + (kZb - kFb), static_cast<size_t>(kStride) * kH * 2);
    return h;
  }

  // The draws of a state are keyed by their place in the source (and the vertex), not drawn in sequence: the order in which the operands of an
  // expression are evaluated is up to the compiler, and the sweep must be the same on every one.
  u64 seed = 0, salt = 0;
  u32 rnd32(u32 site) const {
    u64 x = seed + (static_cast<u64>(site) + 1) * 0x9e3779b97f4a7c15ull + salt * 0xd1b54a32d192ed03ull;
    x ^= x >> 30;
    x *= 0xbf58476d1ce4e5b9ull;
    x ^= x >> 27;
    x *= 0x94d049bb133111ebull;
    x ^= x >> 31;
    return static_cast<u32>(x >> 8);
  }
  u32 rnd(u32 site, u32 n) const { return rnd32(site) % n; }
  void draw_once();
};

#define RB(n) rnd(__COUNTER__, (n))
#define RC(percent) (rnd(__COUNTER__, 100) < (percent))
#define RN() rnd32(__COUNTER__)

void Sweep::draw_once() {
  n = 0;
  const u32 lo = rng.next();
  const u32 hi = rng.next();
  seed = static_cast<u64>(hi) << 32 | lo;
  salt = 0;
  const int fmt = static_cast<int>(RB(4));  // 565, 5551, 4444, 8888
  const bool through = sprites_only || RC(60);
  const bool tex = RC(75);
  // Target.
  cmd(0x9c, 0);
  cmd(0x9d, 0x040000 | kStride);
  cmd(0xd2, static_cast<u32>(fmt));
  const int sx = static_cast<int>(RB(8)), sy = static_cast<int>(RB(8));
  cmd(0xd4, static_cast<u32>(sx | sy << 10));
  cmd(0xd5, static_cast<u32>((kW - 1 - static_cast<int>(RB(8))) | (kH - 1 - static_cast<int>(RB(8))) << 10));
  cmd(0x9e, 0x088000);
  cmd(0x9f, 0x040000 | kStride);
  cmd(0x10, 0x080000);  // base: vertices in main RAM
  // Pixel pipeline state.
  const bool clear = RC(6);
  cmd(0xd3, clear ? (1 | (RB(8) << 8)) : 0);
  cmd(0x21, RC(55));  // blend
  cmd(0xdf, RB(16) | RB(16) << 4 | RB(6) << 8);
  cmd(0xe0, RN() & 0xffffff);
  cmd(0xe1, RN() & 0xffffff);
  cmd(0x22, RC(35));  // alpha test
  cmd(0xdb, RB(8) | (RN() & 0xff) << 8 | (RC(50) ? 0xff : RN() & 0xff) << 16);
  cmd(0x27, RC(20));  // colour test
  cmd(0xd8, RB(4));
  cmd(0xd9, RN() & 0xffffff);
  cmd(0xda, RC(50) ? 0xffffff : RN() & 0xffffff);
  cmd(0x24, RC(30));  // stencil test
  cmd(0xdc, (RC(45) ? 1u : RB(8)) | (RN() & 0xff) << 8 | (RC(50) ? 0xff : RN() & 0xff) << 16);  // often ALWAYS, as games do
  cmd(0xdd, RB(8) | RB(8) << 8 | RB(8) << 16);
  cmd(0x23, RC(40));  // depth test
  cmd(0xde, RB(8));
  cmd(0xe7, RC(30));
  cmd(0x28, RC(10));  // logic op
  cmd(0xe6, RB(16));
  cmd(0xe8, RC(25) ? (RN() & 0xffffff) : 0);
  cmd(0xe9, RC(25) ? (RN() & 0xff) : 0);
  cmd(0x50, RC(70));  // gouraud shading
  cmd(0x1d, 0);               // no culling
  cmd(0x1c, RC(50));  // clip planes
  cmd(0x55, RN() & 0xffffff);
  cmd(0x58, RN() & 0xff);
  const bool fog = !through && RC(30);
  cmd(0x1f, fog);
  if (fog) {
    fcmd(0xcd, 3.0f);
    fcmd(0xce, 0.25f);
    cmd(0xcf, RN() & 0xffffff);
  }
  // Texture.
  cmd(0x1e, tex);
  int tw_log = 4, th_log = 4, tfmt = 0;
  bool dxt = false;
  if (tex) {
    tfmt = static_cast<int>(RB(11));
    dxt = tfmt >= 8;
    tw_log = 2 + static_cast<int>(RB(5));
    th_log = 2 + static_cast<int>(RB(5));
    const int bufw = 1 << std::max(tw_log, 3);
    cmd(0xa0, kTex & 0xffffff);
    cmd(0xa8, ((kTex >> 8) & 0xff0000) | static_cast<u32>(bufw));
    cmd(0xb8, static_cast<u32>(tw_log | th_log << 8));
    cmd(0xc3, static_cast<u32>(tfmt));
    const int maxl = !dxt && RC(30) ? 1 + static_cast<int>(RB(3)) : 0;
    cmd(0xc2, (dxt ? 0 : (RC(30) ? 1 : 0)) | static_cast<u32>(maxl) << 16);
    for (int k = 1; k <= maxl; ++k) {
      const u32 a = kTex + 0x4000u * static_cast<u32>(k);
      cmd(0xa0 + static_cast<u32>(k), a & 0xffffff);
      cmd(0xa8 + static_cast<u32>(k), ((a >> 8) & 0xff0000) | static_cast<u32>(std::max(1 << (tw_log - k), 8)));
      cmd(0xb8 + static_cast<u32>(k), static_cast<u32>((tw_log - k > 0 ? tw_log - k : 0) | (th_log - k > 0 ? th_log - k : 0) << 8));
    }
    cmd(0xc6, (RC(50) ? 1u << 8 : 0u) | (maxl && RC(80) ? 4 + RB(4) : RB(2)));  // magnification bit; min filter nearest/linear/mipmapped
    cmd(0xc7, RB(2) | RB(2) << 8);
    cmd(0xc9, RB(5) | RB(2) << 8 | RB(2) << 16);
    cmd(0xca, RN() & 0xffffff);
    cmd(0xc8, RC(30) ? (1u | static_cast<u32>(static_cast<int8_t>(static_cast<int>(RB(64)) - 32)) << 16) : (static_cast<u32>(static_cast<int>(RB(16)) - 8) & 0xff) << 16);
    // Texture memory: random bytes (DXT blocks included), CLUT of 256 random entries.
    fill_random(kTex, 4096 * 4);
    fill_random(kClut, 1024);
    cmd(0xb0, kClut & 0xffffff);
    cmd(0xb1, 0);
    cmd(0xc5, RB(4) | RB(3) << 2 | (RC(50) ? 0xff : 0x3f) << 8 | RB(2) << 16);
    cmd(0xc4, 32);
    cmd(0xcb, 0);
  }
  // Vertices.
  const int count_tri = 3 + static_cast<int>(RB(5)) * 1;
  const u32 type = sprites_only ? 6 : RB(8) == 7 ? RB(3) : (RC(40) ? 6 : 3 + RB(3));  // points/lines/strips, sprites, triangles
  const u32 count = sprites_only ? 2 : type == 6 ? 2 * (1 + RB(3)) : type == 0 ? 3 : count_tri;
  const bool vcol = RC(85), vtex = tex && RC(95);
  const u32 vtype = (vtex ? (through ? 2u : 3u) : 0u) | (vcol ? 7u << 2 : 0u) | (through ? 2u << 7 | 1u << 23 : 3u << 7);
  // layout: tex (2 x size), colour, position
  u32 off = 0;
  const u32 tsz = through ? 2 : 4;
  if (vtex) off += 2 * tsz;
  const u32 col_off = off;
  if (vcol) off += 4;
  const u32 pos_off = off;
  off += through ? 6 : 12;
  const u32 maxal = (vcol || !through) ? 4 : 2;
  const u32 vsize = (off + maxal - 1) & ~(maxal - 1);
  const bool unscaled = through && type == 6 && count == 2 && RC(sprites_only ? 85 : 60);
  const bool inside = RC(75);
  const int u0 = inside ? static_cast<int>(RB((1u << tw_log) + 1)) : static_cast<int>(RB(3u << tw_log)) - (1 << tw_log), v0 = static_cast<int>(RB(2u << th_log));
  float x_first = 0, y_first = 0;
  for (u32 i = 0; i < count; ++i) {
    salt = i + 1;
    const u32 v = kVerts + i * vsize;
    float x = static_cast<float>(static_cast<int>(RB(kW + 24)) - 12) + (RC(40) ? 0.5f * static_cast<float>(RB(2)) : 0.0f);
    float y = static_cast<float>(static_cast<int>(RB(kH + 24)) - 12) + (RC(40) ? 0.25f * static_cast<float>(RB(4)) : 0.0f);
    if (unscaled && i == 1) {  // about the size of the texture, so that the texels of a row are one run
      x = x_first + static_cast<float>(1 + static_cast<int>(RB(1u << tw_log))) * (RC(20) ? -1.0f : 1.0f);
      y = y_first + static_cast<float>(1 + static_cast<int>(RB(1u << th_log))) * (RC(20) ? -1.0f : 1.0f);
    }
    const float z = static_cast<float>(RB(60000));
    if (i == 0) {
      x_first = x;
      y_first = y;
    }
    if (vtex) {
      int u = static_cast<int>(RB(2u << tw_log)), vv = static_cast<int>(RB(2u << th_log));
      if (unscaled && i == 1) {  // a sprite with one texel per pixel, as 2D games draw them
        u = u0 + static_cast<int>(x - x_first);
        vv = v0 + static_cast<int>(y - y_first);
      } else if (unscaled) {
        u = u0;
        vv = v0;
      }
      if (through) {
        put16(v, static_cast<u32>(u));
        put16(v + 2, static_cast<u32>(vv));
      } else {
        const float fu = static_cast<float>(u) / static_cast<float>(1 << tw_log), fv = static_cast<float>(vv) / static_cast<float>(1 << th_log);
        std::memcpy(p(v, 4), &fu, 4);
        std::memcpy(p(v + 4, 4), &fv, 4);
      }
    }
    if (vcol) put32(v + col_off, RN() | (RC(30) ? 0xff000000u : 0u));
    if (through) {
      put16(v + pos_off, static_cast<u32>(static_cast<int>(x)));
      put16(v + pos_off + 2, static_cast<u32>(static_cast<int>(y)));
      put16(v + pos_off + 4, static_cast<u32>(z));
    } else {
      // The viewport below maps NDC to the buffer: x in [-1, 1] -> [0, kW], y flipped; z in [-1, 1] -> depth range.
      const float nx = x / (kW / 2.0f) - 1.0f, ny = 1.0f - y / (kH / 2.0f), nz = z / 65535.0f * 1.6f - 0.8f;
      std::memcpy(p(v + pos_off, 4), &nx, 4);
      std::memcpy(p(v + pos_off + 4, 4), &ny, 4);
      std::memcpy(p(v + pos_off + 8, 4), &nz, 4);
    }
  }
  if (!through) {
    const float id43[12] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0}, id44[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    cmd(0x3a, 0);
    for (float f : id43) fcmd(0x3b, f);
    cmd(0x3c, 0);
    for (float f : id43) fcmd(0x3d, f);
    cmd(0x3e, 0);
    for (float f : id44) fcmd(0x3f, f);
    fcmd(0x42, kW / 2.0f);
    fcmd(0x43, -kH / 2.0f);
    fcmd(0x44, 32767);
    fcmd(0x45, 2048);
    fcmd(0x46, 2048);
    fcmd(0x47, 32767);
    cmd(0x4c, static_cast<u32>((2048 - kW / 2) * 16));
    cmd(0x4d, static_cast<u32>((2048 - kH / 2) * 16));
  }
  cmd(0x12, vtype);
  cmd(0x01, kVerts & 0xffffff);
  cmd(0x04, type << 16 | count);
  cmd(0x0f);
  cmd(0x0c);
  ge.enqueue(at, 0, 0, 0, false);
}

u64 run_sweep(u64 seed, int draws, bool sprites) {
  Sweep s(seed, sprites);
  s.fill_random(kFb, kStride * kH * 4);
  s.fill_random(kZb, kStride * kH * 2);
  u64 h = 0xcbf29ce484222325ull;
  u64 last = s.hash_buffers();
  int changed = 0;
  for (int i = 0; i < draws; ++i) {
    s.draw_once();
    const u64 now = s.hash_buffers();
    changed += now != last;
    last = now;
    if (std::getenv("PSPRT_GE_DRAWS")) std::printf("%llx %d %016llx\n", static_cast<unsigned long long>(seed), i, static_cast<unsigned long long>(now));
    h = (h ^ now) * 0x100000001b3ull;
    if (i % 32 == 31) {  // the buffers are refilled now and then so that the depth and stencil tests see both outcomes
      s.fill_random(kZb, kStride * kH * 2);
    }
  }
  if (std::getenv("PSPRT_GE_GOLDEN"))
    std::fprintf(stderr, "seed %llx: %d of %d draws changed the buffers; %llu prims, %llu triangles, %llu sprites\n", static_cast<unsigned long long>(seed), changed, draws,
                 static_cast<unsigned long long>(s.ge.prims), static_cast<unsigned long long>(s.ge.triangles), static_cast<unsigned long long>(s.ge.sprites));
  return h;
}

}  // namespace

int main() {
  // The reference values are those of the per-pixel implementation before the span rasteriser (PSPRT_GE_GOLDEN=1 prints the current ones).
  struct Case { u64 seed; int draws; bool sprites; u64 expected; };
  const Case cases[] = {
      {0x1234567, 400, false, 0xc597562548914c86ull},
      {0xdeadbeef1, 400, false, 0x5278a05097b09016ull},
      {0x5eed5eed5, 400, false, 0x69b3cc99dbfdbd80ull},
      {0xabcdef12345, 400, false, 0xc35a68f6ad702e11ull},
      {0x77aa11, 600, true, 0xf500d0eaa34c6d0eull},
      {0x99bb22, 600, true, 0xf3e6652f897f652dull},
      {0x55cc33, 600, true, 0x9f5c059a4af84312ull},
  };
  const bool print = std::getenv("PSPRT_GE_GOLDEN") != nullptr;
  for (const Case& c : cases) {
    const u64 h = run_sweep(c.seed, c.draws, c.sprites);
    if (print) std::printf("{0x%llx, %d, %s, 0x%016llxull},\n", static_cast<unsigned long long>(c.seed), c.draws, c.sprites ? "true" : "false", static_cast<unsigned long long>(h));
    else if (h != c.expected) {
      std::fprintf(stderr, "seed %llx: hash %016llx, expected %016llx\n", static_cast<unsigned long long>(c.seed), static_cast<unsigned long long>(h),
                   static_cast<unsigned long long>(c.expected));
      ++g_failures;
    }
  }
  return g_failures ? 1 : 0;
}
