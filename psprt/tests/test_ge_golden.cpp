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
      const u32 v = rng.next() ^ rng.next() << 16;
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

  void draw_once();
};

void Sweep::draw_once() {
  n = 0;
  const int fmt = static_cast<int>(rng.below(4));  // 565, 5551, 4444, 8888
  const bool through = sprites_only || rng.chance(60);
  const bool tex = rng.chance(75);
  // Target.
  cmd(0x9c, 0);
  cmd(0x9d, 0x040000 | kStride);
  cmd(0xd2, static_cast<u32>(fmt));
  const int sx = static_cast<int>(rng.below(8)), sy = static_cast<int>(rng.below(8));
  cmd(0xd4, static_cast<u32>(sx | sy << 10));
  cmd(0xd5, static_cast<u32>((kW - 1 - static_cast<int>(rng.below(8))) | (kH - 1 - static_cast<int>(rng.below(8))) << 10));
  cmd(0x9e, 0x088000);
  cmd(0x9f, 0x040000 | kStride);
  cmd(0x10, 0x080000);  // base: vertices in main RAM
  // Pixel pipeline state.
  const bool clear = rng.chance(6);
  cmd(0xd3, clear ? (1 | (rng.below(8) << 8)) : 0);
  cmd(0x21, rng.chance(55));  // blend
  cmd(0xdf, rng.below(16) | rng.below(16) << 4 | rng.below(6) << 8);
  cmd(0xe0, rng.next() & 0xffffff);
  cmd(0xe1, rng.next() & 0xffffff);
  cmd(0x22, rng.chance(35));  // alpha test
  cmd(0xdb, rng.below(8) | (rng.next() & 0xff) << 8 | (rng.chance(50) ? 0xff : rng.next() & 0xff) << 16);
  cmd(0x27, rng.chance(20));  // colour test
  cmd(0xd8, rng.below(4));
  cmd(0xd9, rng.next() & 0xffffff);
  cmd(0xda, rng.chance(50) ? 0xffffff : rng.next() & 0xffffff);
  cmd(0x24, rng.chance(30));  // stencil test
  cmd(0xdc, (rng.chance(45) ? 1u : rng.below(8)) | (rng.next() & 0xff) << 8 | (rng.chance(50) ? 0xff : rng.next() & 0xff) << 16);  // often ALWAYS, as games do
  cmd(0xdd, rng.below(8) | rng.below(8) << 8 | rng.below(8) << 16);
  cmd(0x23, rng.chance(40));  // depth test
  cmd(0xde, rng.below(8));
  cmd(0xe7, rng.chance(30));
  cmd(0x28, rng.chance(10));  // logic op
  cmd(0xe6, rng.below(16));
  cmd(0xe8, rng.chance(25) ? (rng.next() & 0xffffff) : 0);
  cmd(0xe9, rng.chance(25) ? (rng.next() & 0xff) : 0);
  cmd(0x50, rng.chance(70));  // gouraud shading
  cmd(0x1d, 0);               // no culling
  cmd(0x1c, rng.chance(50));  // clip planes
  cmd(0x55, rng.next() & 0xffffff);
  cmd(0x58, rng.next() & 0xff);
  const bool fog = !through && rng.chance(30);
  cmd(0x1f, fog);
  if (fog) {
    fcmd(0xcd, 3.0f);
    fcmd(0xce, 0.25f);
    cmd(0xcf, rng.next() & 0xffffff);
  }
  // Texture.
  cmd(0x1e, tex);
  int tw_log = 4, th_log = 4, tfmt = 0;
  bool dxt = false;
  if (tex) {
    tfmt = static_cast<int>(rng.below(11));
    dxt = tfmt >= 8;
    tw_log = 2 + static_cast<int>(rng.below(5));
    th_log = 2 + static_cast<int>(rng.below(5));
    const int bufw = 1 << std::max(tw_log, 3);
    cmd(0xa0, kTex & 0xffffff);
    cmd(0xa8, ((kTex >> 8) & 0xff0000) | static_cast<u32>(bufw));
    cmd(0xb8, static_cast<u32>(tw_log | th_log << 8));
    cmd(0xc3, static_cast<u32>(tfmt));
    const int maxl = !dxt && rng.chance(30) ? 1 + static_cast<int>(rng.below(3)) : 0;
    cmd(0xc2, (dxt ? 0 : (rng.chance(30) ? 1 : 0)) | static_cast<u32>(maxl) << 16);
    for (int k = 1; k <= maxl; ++k) {
      const u32 a = kTex + 0x4000u * static_cast<u32>(k);
      cmd(0xa0 + static_cast<u32>(k), a & 0xffffff);
      cmd(0xa8 + static_cast<u32>(k), ((a >> 8) & 0xff0000) | static_cast<u32>(std::max(1 << (tw_log - k), 8)));
      cmd(0xb8 + static_cast<u32>(k), static_cast<u32>((tw_log - k > 0 ? tw_log - k : 0) | (th_log - k > 0 ? th_log - k : 0) << 8));
    }
    cmd(0xc6, (rng.chance(50) ? 1u << 8 : 0u) | (maxl && rng.chance(80) ? 4 + rng.below(4) : rng.below(2)));  // magnification bit; min filter nearest/linear/mipmapped
    cmd(0xc7, rng.below(2) | rng.below(2) << 8);
    cmd(0xc9, rng.below(5) | rng.below(2) << 8 | rng.below(2) << 16);
    cmd(0xca, rng.next() & 0xffffff);
    cmd(0xc8, rng.chance(30) ? (1u | static_cast<u32>(static_cast<int8_t>(static_cast<int>(rng.below(64)) - 32)) << 16) : (static_cast<u32>(static_cast<int>(rng.below(16)) - 8) & 0xff) << 16);
    // Texture memory: random bytes (DXT blocks included), CLUT of 256 random entries.
    fill_random(kTex, 4096 * 4);
    fill_random(kClut, 1024);
    cmd(0xb0, kClut & 0xffffff);
    cmd(0xb1, 0);
    cmd(0xc5, rng.below(4) | rng.below(3) << 2 | (rng.chance(50) ? 0xff : 0x3f) << 8 | rng.below(2) << 16);
    cmd(0xc4, 32);
    cmd(0xcb, 0);
  }
  // Vertices.
  const int count_tri = 3 + static_cast<int>(rng.below(5)) * 1;
  const u32 type = sprites_only ? 6 : rng.below(8) == 7 ? rng.below(3) : (rng.chance(40) ? 6 : 3 + rng.below(3));  // points/lines/strips, sprites, triangles
  const u32 count = sprites_only ? 2 : type == 6 ? 2 * (1 + rng.below(3)) : type == 0 ? 3 : count_tri;
  const bool vcol = rng.chance(85), vtex = tex && rng.chance(95);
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
  const bool unscaled = through && type == 6 && count == 2 && rng.chance(sprites_only ? 85 : 60);
  const bool inside = rng.chance(75);
  const int u0 = inside ? static_cast<int>(rng.below((1u << tw_log) + 1)) : static_cast<int>(rng.below(3u << tw_log)) - (1 << tw_log), v0 = static_cast<int>(rng.below(2u << th_log));
  float x_first = 0, y_first = 0;
  for (u32 i = 0; i < count; ++i) {
    const u32 v = kVerts + i * vsize;
    float x = static_cast<float>(static_cast<int>(rng.below(kW + 24)) - 12) + (rng.chance(40) ? 0.5f * static_cast<float>(rng.below(2)) : 0.0f);
    float y = static_cast<float>(static_cast<int>(rng.below(kH + 24)) - 12) + (rng.chance(40) ? 0.25f * static_cast<float>(rng.below(4)) : 0.0f);
    if (unscaled && i == 1) {  // about the size of the texture, so that the texels of a row are one run
      x = x_first + static_cast<float>(1 + static_cast<int>(rng.below(1u << tw_log))) * (rng.chance(20) ? -1.0f : 1.0f);
      y = y_first + static_cast<float>(1 + static_cast<int>(rng.below(1u << th_log))) * (rng.chance(20) ? -1.0f : 1.0f);
    }
    const float z = static_cast<float>(rng.below(60000));
    if (i == 0) {
      x_first = x;
      y_first = y;
    }
    if (vtex) {
      int u = static_cast<int>(rng.below(2u << tw_log)), vv = static_cast<int>(rng.below(2u << th_log));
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
    if (vcol) put32(v + col_off, rng.next() | (rng.chance(30) ? 0xff000000u : 0u));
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
      {0x1234567, 400, false, 0xeeb8e46c349b0cc3ull},
      {0xdeadbeef1, 400, false, 0x06112d3aef35c1eeull},
      {0x5eed5eed5, 400, false, 0x5d34ebe82d59b546ull},
      {0xabcdef12345, 400, false, 0x1767e21626e5c298ull},
      {0x77aa11, 600, true, 0x02ae19beb9d8dd4aull},
      {0x99bb22, 600, true, 0xb427be5863ae011cull},
      {0x55cc33, 600, true, 0xd4f82f3af4944bf0ull},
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
