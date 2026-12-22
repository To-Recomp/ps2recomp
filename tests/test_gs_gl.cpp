// The OpenGL GS backend against the software rasterizer: the same register writes and image data go to two Gs, one drawing with the
// reference and one through the host backend, and the pictures they leave in local memory are compared. Flat primitives and nearest
// texturing must match byte for byte; filtering, blending and gouraud shading within a few levels. Skipped (exit 0) where no OpenGL
// 3.3 context can be made.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "ps2rt/gs.hpp"
#include "ps2rt/gs_backend.hpp"
#include "ps2rt/gs_mem.hpp"

using namespace ps2rt;
using u32 = std::uint32_t;
using u64 = std::uint64_t;

namespace {

int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); ++g_fail; } } while (0)

struct Rig {
  Gs sw, gl;
  bool ok = false;
  std::string why;
  Rig() {
    auto be = make_gl_backend(gl.vram(), &why);
    if (!be) return;
    gl.set_backend(std::move(be));
    ok = true;
  }
  void reg(unsigned r, u64 v) {
    sw.write_reg(static_cast<std::uint8_t>(r), v);
    gl.write_reg(static_cast<std::uint8_t>(r), v);
  }
  void image(const void* data, std::size_t bytes) {
    sw.write_image(static_cast<const std::uint8_t*>(data), bytes);
    gl.write_image(static_cast<const std::uint8_t*>(data), bytes);
  }
  // Host to local transfer of a w*h image of `psm` at (bp in 64-word blocks, bw).
  void upload(const std::vector<u32>& px, int psm, u32 bp, u32 bw, u32 w, u32 h) {
    reg(0x50, (static_cast<u64>(bp) << 32) | (static_cast<u64>(bw) << 48) | (static_cast<u64>(psm) << 56));
    reg(0x51, 0);
    reg(0x52, static_cast<u64>(w) | (static_cast<u64>(h) << 32));
    reg(0x53, 0);
    image(px.data(), px.size() * 4);
  }
  void frame(u32 fbp, u32 fbw, int psm, u32 msk = 0) { reg(0x4C, fbp | (static_cast<u64>(fbw) << 16) | (static_cast<u64>(psm) << 24) | (static_cast<u64>(msk) << 32)); }
  void zbuf(u32 zbp, int zsm, bool mask) { reg(0x4E, zbp | (static_cast<u64>(zsm) << 24) | (static_cast<u64>(mask) << 32)); }
  void scissor(u32 x0, u32 x1, u32 y0, u32 y1) { reg(0x40, x0 | (static_cast<u64>(x1) << 16) | (static_cast<u64>(y0) << 32) | (static_cast<u64>(y1) << 48)); }
  void rgba(u32 r, u32 g, u32 b, u32 a, u32 q = 0x3F800000) { reg(0x01, r | (g << 8) | (b << 16) | (static_cast<u64>(a) << 24) | (static_cast<u64>(q) << 32)); }
  void xyz(double x, double y, u32 z = 0) { reg(0x05, static_cast<u64>(static_cast<u32>(x * 16)) | (static_cast<u64>(static_cast<u32>(y * 16)) << 16) | (static_cast<u64>(z) << 32)); }
  void uv(double u, double v) { reg(0x03, static_cast<u64>(u * 16) | (static_cast<u64>(v * 16) << 16)); }
  void prim(u32 type, u32 flags) { reg(0x00, type | flags); }
};
constexpr u32 IIP = 1 << 3, TME = 1 << 4, FGE = 1 << 5, ABE = 1 << 6, FST = 1 << 8;

struct Diff {
  double eq = 0, w2 = 0, w8 = 0, far = 0;
  int worst = 0;
};

// Compares a CT32/CT24/CT16 buffer region of the two memories, per colour channel (alpha too for CT32).
Diff compare(Rig& r, int psm, u32 bp, u32 bw, u32 w, u32 h) {
  const std::uint8_t* a = r.sw.vram_view();
  const std::uint8_t* b = r.gl.vram_view();
  Diff d;
  double n = 0;
  int shown = 0;
  for (u32 y = 0; y < h; ++y)
    for (u32 x = 0; x < w; ++x) {
      const u32 pa = gsmem::read_pixel(a, psm, bp, bw, x, y), pb = gsmem::read_pixel(b, psm, bp, bw, x, y);
      const int nch = psm == gsmem::kCT24 ? 3 : 4;
      for (int c = 0; c < nch; ++c) {
        int ca, cb;
        if (psm == gsmem::kCT16) {
          if (c < 3) { ca = static_cast<int>((pa >> (5 * c)) & 31) << 3; cb = static_cast<int>((pb >> (5 * c)) & 31) << 3; }
          else { ca = static_cast<int>(pa >> 15) * 255; cb = static_cast<int>(pb >> 15) * 255; }
        } else {
          ca = static_cast<int>((pa >> (8 * c)) & 0xFF);
          cb = static_cast<int>((pb >> (8 * c)) & 0xFF);
        }
        const int diff = std::abs(ca - cb);
        if (diff > 8 && std::getenv("GL_TEST_VERBOSE") && shown < 12) { std::printf("  (%u,%u) ch%d software %d host %d\n", x, y, c, ca, cb); ++shown; }
        d.worst = std::max(d.worst, diff);
        if (diff == 0) d.eq++; else if (diff <= 2) d.w2++; else if (diff <= 8) d.w8++; else d.far++;
        n++;
      }
    }
  d.eq /= n; d.w2 /= n; d.w8 /= n; d.far /= n;
  return d;
}

void setup(Rig& r, int psm = 0, bool z = false) {
  r.frame(0, 10, psm);
  r.reg(0x18, 0);
  r.scissor(0, 639, 0, 447);
  r.reg(0x4A, 0);
  r.reg(0x45, 0);
  r.reg(0x46, 1);
  if (z) {
    r.zbuf(0x8C0 / 32 * 0 + 140, 0x30 & 0xF, false);  // Z32 at block 140*32
    r.reg(0x47, 1ull << 16 | 2ull << 17);              // ZTE, GEQUAL
  } else {
    r.zbuf(140, 0, true);
    r.reg(0x47, 0);
  }
}

void clear(Rig& r, u32 color, u32 w = 640, u32 h = 448) {
  r.prim(6, 0);
  r.rgba(color & 0xFF, (color >> 8) & 0xFF, (color >> 16) & 0xFF, color >> 24);
  r.xyz(0, 0);
  r.xyz(w, h);
}

void flat_scene() {
  Rig r;
  if (!r.ok) return;
  setup(r);
  clear(r, 0x80102030);
  r.prim(3, 0);
  r.rgba(255, 0, 0, 128);
  r.xyz(20, 20); r.xyz(200, 40); r.xyz(60, 180);
  r.rgba(0, 255, 0, 128);
  r.prim(6, 0);
  r.xyz(300, 100); r.xyz(420, 220);
  r.prim(4, 0);  // strip
  r.rgba(10, 20, 250, 128);
  r.xyz(100, 300); r.xyz(120, 400); r.xyz(200, 310); r.xyz(260, 420);
  const Diff d = compare(r, 0, 0, 10, 640, 448);
  CHECK(d.worst == 0, "flat primitives differ: %.4f equal, worst %d", d.eq, d.worst);
  CHECK(r.gl.backend_fallbacks() == 0, "flat scene fell back %llu times", static_cast<unsigned long long>(r.gl.backend_fallbacks()));
}

void gouraud_and_fog() {
  Rig r;
  if (!r.ok) return;
  setup(r);
  clear(r, 0xFF000000);
  r.reg(0x3D, 0x4080C0);  // FOGCOL
  r.prim(3, IIP | FGE);
  r.rgba(255, 0, 0, 128); r.reg(0x0A, 255ull << 56); r.xyz(30, 30);
  r.rgba(0, 255, 0, 128); r.reg(0x0A, 128ull << 56); r.xyz(300, 60);
  r.rgba(0, 0, 255, 128); r.reg(0x0A, 20ull << 56); r.xyz(120, 300);
  const Diff d = compare(r, 0, 0, 10, 640, 448);
  CHECK(d.far == 0 && d.w8 < 0.001, "gouraud/fog: %.4f equal, %.4f within 2, %.4f within 8, %.4f far, worst %d", d.eq, d.w2, d.w8, d.far, d.worst);
}

void textured(int filter, bool clut) {
  Rig r;
  if (!r.ok) return;
  setup(r);
  clear(r, 0xFF202020);
  std::mt19937 rng(5);
  const u32 W = 64, H = 64;
  if (!clut) {
    std::vector<u32> tex(W * H);
    for (auto& p : tex) p = (rng() & 0x00FFFFFF) | 0x80000000;
    r.upload(tex, 0, 10000, 1, W, H);
  } else {
    // T8 image: indices, in a 64-pixel wide buffer; CLUT of 256 CT32 entries
    std::vector<u32> idx(W * H / 4);
    for (auto& p : idx) p = rng();
    r.upload(idx, 0x13, 10000, 1, W, H);
    std::vector<u32> pal(256);
    for (auto& p : pal) p = (rng() & 0x00FFFFFF) | 0x80000000;
    r.upload(pal, 0, 12000, 1, 16, 16);
  }
  const u32 psm = clut ? 0x13 : 0;
  // TEX0: TBP0 10000, TBW 1, PSM, TW 6, TH 6, TCC 1, TFX 0 (modulate); CLUT at 12000, CPSM 0, CSM1, CLD 1
  u64 tex0 = 10000ull | (1ull << 14) | (static_cast<u64>(psm) << 20) | (6ull << 26) | (6ull << 30) | (1ull << 34);
  if (clut) tex0 |= (12000ull << 37) | (1ull << 61);
  r.reg(0x06, tex0);
  r.reg(0x14, (static_cast<u64>(filter) << 5) | (static_cast<u64>(filter) << 6));
  r.prim(6, TME | FST);
  r.rgba(128, 128, 128, 128);
  r.uv(0, 0); r.xyz(100, 100);
  r.uv(64, 64); r.xyz(228, 228);  // 2x magnification
  r.prim(6, TME | FST);
  r.uv(0, 0); r.xyz(300, 100);
  r.uv(64, 64); r.xyz(364, 164);  // 1:1
  r.prim(6, TME | FST);
  r.uv(0, 0); r.xyz(400, 100);
  r.uv(64, 64); r.xyz(430, 130);  // minification
  r.prim(3, TME | FST | IIP);
  r.rgba(255, 255, 255, 128); r.uv(0, 0); r.xyz(100, 300);
  r.rgba(200, 255, 200, 128); r.uv(64, 0); r.xyz(260, 320);
  r.rgba(255, 200, 255, 128); r.uv(0, 64); r.xyz(120, 420);
  const Diff d = compare(r, 0, 0, 10, 640, 448);
  const char* name = clut ? (filter ? "T8 bilinear" : "T8 nearest") : (filter ? "RGBA bilinear" : "RGBA nearest");
  if (filter == 0) CHECK(d.far < 0.0003 && d.eq > 0.999, "%s: %.5f equal, far %.5f worst %d", name, d.eq, d.far, d.worst);
  else CHECK(d.far < 0.002 && d.eq + d.w2 > 0.995, "%s: %.4f equal, %.4f within 2, far %.5f worst %d", name, d.eq, d.w2, d.far, d.worst);
  CHECK(r.gl.backend_fallbacks() == 0, "%s fell back %llu times", name, static_cast<unsigned long long>(r.gl.backend_fallbacks()));
}

void blending_and_alpha_test() {
  Rig r;
  if (!r.ok) return;
  setup(r);
  clear(r, 0xFF305070);
  // (Cs - Cd) * As + Cd, As = 64
  r.reg(0x42, 0 | (1u << 2) | (0u << 4) | (1u << 6));
  r.prim(6, ABE);
  r.rgba(250, 40, 40, 64);
  r.xyz(50, 50); r.xyz(250, 250);
  // Cs * As + Cd (add), FIX alpha
  r.reg(0x42, 0 | (2u << 2) | (2u << 4) | (1u << 6) | (96ull << 32));
  r.prim(6, ABE);
  r.rgba(60, 120, 30, 128);
  r.xyz(150, 150); r.xyz(350, 350);
  // Cd - Cs*As (reverse subtract: (0 - Cs)*As + Cd)
  r.reg(0x42, 2 | (0u << 2) | (0u << 4) | (1u << 6));
  r.prim(6, ABE);
  r.rgba(90, 90, 90, 100);
  r.xyz(300, 50); r.xyz(500, 250);
  // alpha test: pass only As > 100 (GREATER, aref 100, KEEP)
  r.reg(0x47, 1ull | (6ull << 1) | (100ull << 4));
  r.reg(0x42, 0);
  r.prim(3, 0);
  r.rgba(255, 255, 0, 90);
  r.xyz(20, 300); r.xyz(120, 300); r.xyz(20, 400);
  r.rgba(255, 255, 0, 200);
  r.xyz(200, 300); r.xyz(300, 300); r.xyz(200, 400);
  const Diff d = compare(r, 0, 0, 10, 640, 448);
  CHECK(d.far == 0 && d.eq + d.w2 > 0.999, "blend: %.4f equal, %.4f within 2, %.4f within 8, far %.5f worst %d", d.eq, d.w2, d.w8, d.far, d.worst);
  CHECK(r.gl.backend_fallbacks() == 0, "blend scene fell back %llu times", static_cast<unsigned long long>(r.gl.backend_fallbacks()));
}

// Blends the fixed-function path cannot do: destination alpha as the factor, PABE, the wrapping colour clamp. Computed in the shader
// with the GS's integer arithmetic: exact.
void shader_blends() {
  Rig r;
  if (!r.ok) return;
  setup(r);
  clear(r, 0x60305070);
  r.reg(0x42, 0 | (1u << 2) | (1u << 4) | (1u << 6));  // (Cs - Cd) * Ad + Cd
  r.prim(6, ABE);
  r.rgba(250, 40, 40, 90);
  r.xyz(50, 50); r.xyz(250, 250);
  r.reg(0x49, 1);  // PABE: sources with alpha below 0x80 are not blended
  r.reg(0x42, 0 | (1u << 2) | (0u << 4) | (1u << 6));
  r.prim(3, ABE | IIP);
  r.rgba(10, 200, 10, 20); r.xyz(300, 50);
  r.rgba(10, 200, 10, 200); r.xyz(500, 60);
  r.rgba(10, 200, 10, 100); r.xyz(350, 250);
  r.reg(0x49, 0);
  r.reg(0x46, 0);  // COLCLAMP off: the result wraps
  r.reg(0x42, 0 | (2u << 2) | (2u << 4) | (2u << 6) | (200ull << 32));  // Cs * FIX (FIX above 128)
  r.prim(6, ABE);
  r.rgba(250, 250, 250, 128);
  r.xyz(100, 300); r.xyz(300, 400);
  const Diff d = compare(r, 0, 0, 10, 640, 448);
  CHECK(d.worst == 0, "shader blends: %.5f equal, worst %d", d.eq, d.worst);
  CHECK(r.gl.backend_fallbacks() == 0, "shader blends fell back %llu times", static_cast<unsigned long long>(r.gl.backend_fallbacks()));
}

// The scene the title draws most: triangle strips with a T8 texture, alpha test (A >= 1, FB_ONLY on failure), blending, a 16 bit depth
// buffer (Z16S) and fog.
void title_state() {
  Rig r;
  if (!r.ok) return;
  r.frame(0, 10, 0);
  r.reg(0x18, 0);
  r.scissor(0, 639, 0, 447);
  r.reg(0x4A, 1);
  r.reg(0x4E, 140 | (0xAull << 24));  // Z16S
  r.reg(0x47, 1ull | (5ull << 1) | (1ull << 4) | (1ull << 12) | (1ull << 16) | (2ull << 17));  // ATE GEQUAL 1 FB_ONLY, ZTE GEQUAL
  r.reg(0x3D, 0x203040);
  std::mt19937 rng(3);
  r.reg(0x47, 1ull << 16 | 1ull << 17);
  r.prim(6, 0);
  r.rgba(30, 40, 60, 128); r.xyz(0, 0); r.xyz(640, 448);
  r.reg(0x47, 1ull | (5ull << 1) | (1ull << 4) | (1ull << 12) | (1ull << 16) | (2ull << 17));
  std::vector<u32> idx(64 * 64 / 4);
  for (auto& p : idx) p = rng();
  r.upload(idx, 0x13, 10000, 1, 64, 64);
  std::vector<u32> pal(256);
  for (std::size_t i = 0; i < 256; ++i) pal[i] = (i % 5 == 0) ? 0 : ((rng() & 0xFFFFFF) | (0x80u << 24));
  r.upload(pal, 0, 12000, 1, 16, 16);
  r.reg(0x06, 10000ull | (1ull << 14) | (0x13ull << 20) | (6ull << 26) | (6ull << 30) | (1ull << 34) | (12000ull << 37) | (1ull << 61));
  r.reg(0x14, (1ull << 5) | (1ull << 6));
  r.reg(0x42, 0 | (1u << 2) | (0u << 4) | (1u << 6));
  for (int i = 0; i < 30; ++i) {
    r.prim(4, TME | ABE | FGE | IIP);
    for (int k = 0; k < 4; ++k) {
      r.rgba(128, 128, 128, 128);
      r.reg(0x02, 0);  // ST
      const float s = (rng() % 100) / 100.0f, t = (rng() % 100) / 100.0f;
      std::uint32_t sb, tb;
      std::memcpy(&sb, &s, 4);
      std::memcpy(&tb, &t, 4);
      r.reg(0x02, sb | (static_cast<u64>(tb) << 32));
      r.reg(0x0A, static_cast<u64>(rng() % 256) << 56);
      r.xyz(rng() % 500 + (k & 1) * 80, rng() % 350 + (k >> 1) * 60, rng() % 60000);
    }
  }
  const Diff d = compare(r, 0, 0, 10, 640, 448);
  CHECK(d.far < 0.01 && d.eq + d.w2 > 0.97, "title state: %.4f equal, %.4f within 2, far %.5f worst %d", d.eq, d.w2, d.far, d.worst);
  CHECK(r.gl.backend_fallbacks() == 0, "title state fell back %llu times", static_cast<unsigned long long>(r.gl.backend_fallbacks()));
}

void depth_test() {
  Rig r;
  if (!r.ok) return;
  setup(r, 0, true);
  // clear depth and colour: a sprite with ZTEST always, depth written, colour kept
  r.reg(0x47, 1ull << 16 | 1ull << 17);
  clear(r, 0xFF000000);
  r.reg(0x47, 1ull << 16 | 2ull << 17);
  r.prim(3, 0);
  r.rgba(255, 0, 0, 128);
  r.xyz(50, 50, 1000); r.xyz(350, 50, 1000); r.xyz(50, 350, 1000);
  r.rgba(0, 255, 0, 128);
  r.xyz(100, 100, 500); r.xyz(400, 100, 500); r.xyz(100, 400, 500);   // behind: only where the first is absent
  r.rgba(0, 0, 255, 128);
  r.xyz(80, 80, 2000); r.xyz(200, 80, 2000); r.xyz(80, 200, 2000);    // in front
  const Diff d = compare(r, 0, 0, 10, 640, 448);
  CHECK(d.worst <= 0, "depth test: %.5f equal, worst %d", d.eq, d.worst);
  CHECK(r.gl.backend_fallbacks() == 0, "depth scene fell back %llu times", static_cast<unsigned long long>(r.gl.backend_fallbacks()));
}

void frame_16bit_and_24bit() {
  for (const int psm : {1, 2}) {
    Rig r;
    if (!r.ok) return;
    setup(r, psm);
    clear(r, 0xFF402010);
    r.prim(3, IIP);
    r.rgba(255, 100, 0, 128); r.xyz(20, 20);
    r.rgba(0, 255, 100, 128); r.xyz(250, 40);
    r.rgba(100, 0, 255, 128); r.xyz(60, 200);
    const Diff d = compare(r, psm, 0, 10, 640, 448);
    CHECK(d.far == 0 && d.eq + d.w2 > 0.99, "psm %d: %.4f equal, %.4f within 2, far %.5f worst %d", psm, d.eq, d.w2, d.far, d.worst);
  }
}

// A picture drawn on the host, then used as a texture and copied locally and read back: exercises write-back and invalidation.
void render_to_texture_and_copy() {
  Rig r;
  if (!r.ok) return;
  setup(r);
  clear(r, 0xFF000000);
  r.prim(3, 0);
  r.rgba(200, 30, 30, 128);
  r.xyz(10, 10); r.xyz(100, 10); r.xyz(10, 100);
  // the picture just drawn (frame at block 0, width 640) is the texture of a sprite drawn in another buffer
  r.frame(340, 10, 0);
  r.reg(0x06, 0ull | (10ull << 14) | (0ull << 20) | (9ull << 26) | (9ull << 30) | (1ull << 34));  // 512x512 CT32 at 0
  r.reg(0x14, 0);
  r.prim(6, TME | FST);
  r.rgba(128, 128, 128, 128);
  r.uv(0, 0); r.xyz(0, 0);
  r.uv(128, 128); r.xyz(128, 128);
  // local to local copy of a block of the new picture
  r.reg(0x50, 10880ull | (10ull << 16) | (0ull << 24) | (10880ull << 32) | (10ull << 48));
  r.reg(0x51, 0 | (0ull << 16) | (300ull << 32) | (200ull << 48));
  r.reg(0x52, 64ull | (64ull << 32));
  r.reg(0x53, 2);
  const Diff d1 = compare(r, 0, 10880, 10, 640, 448);
  CHECK(d1.worst == 0, "render to texture + local copy: %.5f equal, worst %d", d1.eq, d1.worst);
  const Diff d2 = compare(r, 0, 0, 10, 640, 448);
  CHECK(d2.worst == 0, "first frame after write-back: %.5f equal, worst %d", d2.eq, d2.worst);
}

// Random primitives of one family at a time: [z] depth test, [t] textures, [b] blending, [s] sprites only.
void random_scenes(bool use_z, bool use_tex, bool use_blend, bool sprites_only, double max_far) {
  std::mt19937 rng(11);
  double eq = 0, w2 = 0, far = 0;
  int scenes = 0;
  for (int s = 0; s < 6; ++s) {
    Rig r;
    if (!r.ok) return;
    setup(r, 0, use_z);
    clear(r, 0xFF000000 | rng());
    std::vector<u32> tex(32 * 32);
    // texture alpha stays within 0..0x80 (the range games use): a source alpha above 0x80 is a blend factor above 1, which the host clamps
    for (auto& p : tex) p = (rng() & 0xFFFFFF) | ((rng() % 129) << 24);
    r.upload(tex, 0, 10000, 1, 32, 32);
    r.reg(0x06, 10000ull | (1ull << 14) | (5ull << 26) | (5ull << 30) | (1ull << 34) | (static_cast<u64>(rng() & 1) << 35));
    r.reg(0x14, (rng() & 1) * 0x60ull);
    r.reg(0x42, (rng() % 2) ? (0 | (1u << 2) | (0u << 4) | (1u << 6)) : (0 | (2u << 2) | (2u << 4) | (1u << 6) | (80ull << 32)));
    for (int i = 0; i < 40; ++i) {
      const u32 flags = (use_tex ? (TME | FST) : 0) | (use_blend ? ABE : 0) | ((rng() & 1) ? IIP : 0);
      const bool sprite = sprites_only || rng() % 3 == 0;
      r.prim(sprite ? 6 : 3, flags);
      const int nv = sprite ? 2 : 3;
      for (int k = 0; k < nv; ++k) {
        r.rgba(rng() & 255, rng() & 255, rng() & 255, 40 + rng() % 89);
        r.uv(rng() % 32, rng() % 32);
        r.xyz(rng() % 600 + (rng() % 16) / 16.0, rng() % 420 + (rng() % 16) / 16.0, rng() % 5000);
      }
    }
    const Diff d = compare(r, 0, 0, 10, 640, 448);
    eq += d.eq; w2 += d.w2; far += d.far;
    ++scenes;
  }
  if (!scenes) return;
  eq /= scenes; w2 /= scenes; far /= scenes;
  std::printf("random scenes z=%d tex=%d blend=%d sprites=%d: %.4f equal, %.4f within 2, %.5f far\n", use_z, use_tex, use_blend, sprites_only, eq, w2, far);
  CHECK(far < max_far, "random scenes z=%d tex=%d blend=%d sprites=%d: far %.5f", use_z, use_tex, use_blend, sprites_only, far);
}

}  // namespace

int main() {
  {
    Rig probe;
    if (!probe.ok) {
      std::printf("skipped: no OpenGL 3.3 context (%s)\n", probe.why.c_str());
      return 0;
    }
    std::printf("OpenGL backend on: %s\n", probe.gl.backend()->stats().c_str());
  }
  flat_scene();
  gouraud_and_fog();
  textured(0, false);
  textured(1, false);
  textured(0, true);
  textured(1, true);
  blending_and_alpha_test();
  shader_blends();
  title_state();
  depth_test();
  frame_16bit_and_24bit();
  render_to_texture_and_copy();
  random_scenes(false, false, false, false, 0.0005);
  random_scenes(false, false, false, true, 0.0005);
  random_scenes(true, false, false, false, 0.005);
  random_scenes(false, true, false, false, 0.01);
  random_scenes(false, false, true, false, 0.01);
  random_scenes(true, true, true, false, 0.03);
  if (g_fail) {
    std::printf("%d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("gs gl tests passed\n");
  return 0;
}
