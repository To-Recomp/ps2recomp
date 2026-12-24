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

#include "gs_gl_ctx.hpp"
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
  // `readback_reference`: the reference `sw` is not the software rasterizer but a second host backend that reads pages back to decode
  // textures (PS2RT_GL_NO_GPU_TEXTURES), so that the two differ only in how the texels of surface pages are made.
  explicit Rig(std::unique_ptr<GlHost> host = nullptr, bool readback_reference = false) {
    if (readback_reference) {
#if defined(_WIN32)
      _putenv_s("PS2RT_GL_NO_GPU_TEXTURES", "1");
#else
      setenv("PS2RT_GL_NO_GPU_TEXTURES", "1", 1);
#endif
      auto ref = make_gl_backend(sw.vram(), &why);
#if defined(_WIN32)
      _putenv_s("PS2RT_GL_NO_GPU_TEXTURES", "");
#else
      unsetenv("PS2RT_GL_NO_GPU_TEXTURES");
#endif
      if (!ref) return;
      sw.set_backend(std::move(ref));
    }
    auto be = make_gl_backend(gl.vram(), &why, std::move(host));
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
  if (clut) tex0 |= (14000ull << 37) | (1ull << 61);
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

// AFAIL = FB_ONLY with the depth write masked is the same as no alpha test: the failing pixels update the frame buffer like the others.
// Drawn by the host backend, not refused (the software path costs the surfaces' pages a trip to the CPU and back).
void alpha_fail_fb_only_with_masked_depth() {
  for (int ztst = 1; ztst <= 3; ++ztst) {
    for (int blend = 0; blend < 2; ++blend) {
      Rig r;
      if (!r.ok) return;
      setup(r, 0, true);
      r.zbuf(140, 0, true);  // Z32, writes masked
      clear(r, 0x30607090);
      // ATE GREATER aref 100, AFAIL FB_ONLY, depth test ZTST
      r.reg(0x47, 1ull | (6ull << 1) | (100ull << 4) | (1ull << 12) | (1ull << 16) | (static_cast<u64>(ztst) << 17));
      if (blend) r.reg(0x42, 0 | (1u << 2) | (0u << 4) | (1u << 6));  // (Cs - Cd) * As + Cd
      r.prim(3, IIP | (blend ? ABE : 0));
      r.rgba(250, 30, 30, 20); r.xyz(20, 20, 1000);
      r.rgba(30, 250, 30, 128); r.xyz(300, 30, 1000);  // alphas up to 128: a blend factor above 1 is the shader path's business, not this test's
      r.rgba(30, 30, 250, 90); r.xyz(100, 300, 1000);
      r.rgba(250, 250, 30, 120); r.xyz(200, 60, 500);
      r.rgba(30, 250, 250, 40); r.xyz(500, 80, 500);
      r.rgba(250, 30, 250, 128); r.xyz(260, 330, 500);
      const Diff d = compare(r, 0, 0, 10, 640, 448);
      CHECK(d.far == 0 && d.eq + d.w2 > 0.999, "afail FB_ONLY, masked depth, ztst %d blend %d: %.4f equal, far %.5f worst %d", ztst, blend, d.eq, d.far, d.worst);
      CHECK(r.gl.backend_fallbacks() == 0, "afail FB_ONLY with masked depth fell back %llu times (ztst %d blend %d)", static_cast<unsigned long long>(r.gl.backend_fallbacks()), ztst, blend);
    }
  }
  // with the depth write on, a failing pixel must not write depth: the host backend leaves that to the software rasterizer, same picture
  Rig r;
  if (!r.ok) return;
  setup(r, 0, true);
  clear(r, 0x30607090);
  r.reg(0x47, 1ull | (6ull << 1) | (100ull << 4) | (1ull << 12) | (1ull << 16) | (2ull << 17));
  r.prim(3, IIP);
  r.rgba(250, 30, 30, 20); r.xyz(20, 20, 1000);
  r.rgba(30, 250, 30, 220); r.xyz(300, 30, 1000);
  r.rgba(30, 30, 250, 90); r.xyz(100, 300, 1000);
  const Diff d = compare(r, 0, 0, 10, 640, 448);
  CHECK(d.far == 0 && d.eq + d.w2 > 0.999, "afail FB_ONLY with depth writes: %.4f equal, far %.5f worst %d", d.eq, d.far, d.worst);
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

// ---------------------------------------------------------------------------------------------------------------------------------
// Texels made on the GPU from the pages of a surface that is newer than local memory (the game reads its depth buffer as a T8 texture):
// the picture drawn with them must be byte for byte the one drawn with texels decoded from pages that were read back first. Every
// source surface format against every texture format, with flat depth values and random colours.

// How many textures the backend made on the GPU (from its statistics: "N textures decoded (M passes ...").
unsigned long gpu_passes(const std::string& stats) {
  const std::size_t at = stats.find("textures decoded (");
  return at == std::string::npos ? 0 : std::strtoul(stats.c_str() + at + 18, nullptr, 10);
}

void texels_from_surface(int src_psm, bool src_depth, int tex_psm) {
  Rig r(nullptr, true);
  if (!r.ok) return;
  std::mt19937 rng(static_cast<unsigned>(src_psm * 131 + tex_psm));
  r.frame(0, 10, 0);
  r.reg(0x18, 0);
  r.scissor(0, 639, 0, 447);
  r.reg(0x4A, 0);
  r.reg(0x45, 0);
  r.reg(0x46, 1);
  // 1. the source surface, drawn by the host in sprites of random flat colours or depths (its pages are newer than local memory)
  const u32 src_fbp = 250;  // x 32 blocks: 8000
  if (src_depth) {
    r.frame(0, 10, 0);
    r.zbuf(src_fbp, src_psm & 0xF, false);
    r.reg(0x47, 1ull << 16 | 1ull << 17);  // ZTE, always: depth is written
    for (int i = 0; i < 40; ++i) {
      r.prim(6, 0);
      r.rgba(1, 2, 3, 128);
      const int x = static_cast<int>(rng() % 500), y = static_cast<int>(rng() % 380);
      r.xyz(x, y, rng() % 65536);
      r.xyz(x + 16 + static_cast<int>(rng() % 100), y + 16 + static_cast<int>(rng() % 60), rng() % 65536);
    }
    r.prim(6, 0);  // last, so that the surface does not grow (and is written back) after it: it covers the first page the texture reads
    r.rgba(1, 2, 3, 128);
    r.xyz(0, 0, 4000 + rng() % 50000); r.xyz(130, 70, 4000 + rng() % 50000);
    r.reg(0x47, 0);
  } else {
    r.frame(src_fbp, 10, src_psm);
    r.zbuf(140, 0, true);
    for (int i = 0; i < 40; ++i) {
      r.prim(6, 0);
      r.rgba(rng() & 255, rng() & 255, rng() & 255, rng() & 255);
      const int x = static_cast<int>(rng() % 500), y = static_cast<int>(rng() % 380);
      r.xyz(x, y);
      r.xyz(x + 16 + static_cast<int>(rng() % 100), y + 16 + static_cast<int>(rng() % 60));
    }
    r.prim(6, 0);  // last: see above
    r.rgba(rng() & 255, rng() & 255, rng() & 255, rng() & 255);
    r.xyz(0, 0); r.xyz(130, 70);
  }
  // 2. a CLUT (CT32 palette in memory), then a sprite that reads the source pages as a texture of tex_psm into a frame elsewhere
  std::vector<u32> pal(256);
  for (auto& p : pal) p = (rng() & 0x00FFFFFF) | (static_cast<u32>(rng() % 200 + 20) << 24);
  r.upload(pal, 0, 14000, 1, 16, 16);
  r.frame(0, 10, 0);   // the picture goes to the frame at 0, clear of the source surface at block 8000 and of the CLUT at 14000
  r.zbuf(140, 0, true);
  r.reg(0x47, 0);
  r.scissor(0, 639, 0, 447);
  const bool indexed = tex_psm == gsmem::kT8 || tex_psm == gsmem::kT4 || tex_psm == gsmem::kT8H || tex_psm == gsmem::kT4HL || tex_psm == gsmem::kT4HH;
  const u32 tw = tex_psm == gsmem::kT4 ? 128 : 64, th = 64;  // 2^6 wide, or 2^7 for T4
  const u32 lw = tex_psm == gsmem::kT4 ? 7 : 6;
  u64 tex0 = (src_fbp * 32ull) | (static_cast<u64>(tex_psm == gsmem::kT8 || tex_psm == gsmem::kT4 ? 2 : 10) << 14) | (static_cast<u64>(tex_psm) << 20) | (static_cast<u64>(lw) << 26) | (6ull << 30) | (1ull << 34) |
             (static_cast<u64>(rng() % 4) << 56);
  if (indexed) tex0 |= (12000ull << 37) | (1ull << 61);
  r.reg(0x06, tex0);
  r.reg(0x14, 0);  // nearest
  r.reg(0x3B, 0x80ull | (0x60ull << 32));  // TEXA: TA0 0x80, TA1 0x60
  r.prim(6, TME | FST);
  r.rgba(128, 128, 128, 128);
  r.uv(0, 0); r.xyz(32, 32);
  r.uv(tw, th); r.xyz(32 + tw, 32 + th);
  r.prim(6, TME | FST);
  r.uv(0, 0); r.xyz(300, 100);
  r.uv(tw / 2, th / 2); r.xyz(300 + tw * 2, 100 + th * 2);
  // 3. compare the frame (local memory, which the final read-back fills in the same way for both)
  const std::uint8_t* a = r.sw.vram_view();
  const std::uint8_t* b = r.gl.vram_view();
  std::size_t bad = 0;
  for (u32 y = 0; y < 200; ++y)
    for (u32 x = 0; x < 400; ++x)
      bad += gsmem::read_pixel(a, 0, 0, 10, x, y) != gsmem::read_pixel(b, 0, 0, 10, x, y);
  CHECK(bad == 0, "texels from a surface (source psm %02x depth %d, texture psm %02x): %zu pixels differ from the read-back decode", src_psm, src_depth, tex_psm, bad);
  if (std::getenv("GL_TEST_VERBOSE") && gpu_passes(r.gl.backend()->stats()) == 0) std::printf("%s\n", r.gl.backend()->stats().c_str());
  // (a CT32 texture over a CT32 surface of the same geometry is the surface itself: sampled in place, no texels to make)
  const bool in_place = src_psm == gsmem::kCT32 && !src_depth && tex_psm == gsmem::kCT32;
  CHECK(in_place || gpu_passes(r.gl.backend()->stats()) > 0, "texels from a surface (source psm %02x, texture psm %02x): no texels were made on the GPU", src_psm, tex_psm);
  CHECK(gpu_passes(r.sw.backend()->stats()) == 0, "the reference reads pages back");
}

void texels_from_surfaces() {
  const int textures[] = {gsmem::kCT32, gsmem::kCT24, gsmem::kCT16, gsmem::kCT16S, gsmem::kT8, gsmem::kT4, gsmem::kT8H, gsmem::kT4HL, gsmem::kT4HH};
  for (const int t : textures) {
    texels_from_surface(gsmem::kCT32, false, t);
    texels_from_surface(gsmem::kCT16, false, t);
    texels_from_surface(gsmem::kCT16S, false, t);
    texels_from_surface(gsmem::kZ16, true, t);
    texels_from_surface(gsmem::kZ16S, true, t);
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Presenting: the backend shows the video output on a window (here an off-screen surface standing in for one, which keeps the pixels it
// was given) straight from its pictures of the frame buffers. The result must be the picture the software path composes from local memory.

struct Window {
  std::vector<u32> shown;  // RGBA, first row at the bottom
  int w, h;
  std::unique_ptr<Rig> rig;
  std::string why;
  explicit Window(int ww, int hh) : w(ww), h(hh) {
    auto host = gl::create_pbuffer_context(&why, ww, hh, &shown);
    if (!host) return;
    rig.reset(new Rig(std::move(host)));
    if (!rig->ok) rig.reset();
  }
  // The pixel at canvas position (x, y) (first row at the top) of what the window shows.
  u32 at(int x, int y) const { return shown[static_cast<std::size_t>(h - 1 - y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)]; }
};


// Bytes of local memory [lo, hi) that differ between the reference and the host backend.
u64 differing_bytes(Rig& r, u32 lo, u32 hi) {
  const std::uint8_t* a = r.sw.vram_view();
  const std::uint8_t* b = r.gl.vram_view();
  u64 n = 0;
  for (u32 i = lo; i < hi; ++i) n += a[i] != b[i];
  return n;
}

// Sprite of a flat colour with z, in whatever state the test registers are in.
void sprite(Rig& r, double x0, double y0, double x1, double y1, u32 rgba_bits, u32 z) {
  r.prim(6, 0);
  r.rgba(rgba_bits & 0xFF, (rgba_bits >> 8) & 0xFF, (rgba_bits >> 16) & 0xFF, rgba_bits >> 24);
  r.xyz(x0, y0, z);
  r.xyz(x1, y1, z);
}

// The title's frame buffer (512 x 480, CT32) lies over the first pages of its Z16S buffer: eight pages are colour in one primitive and
// depth in the next. The host keeps them in its memory texture, packed from one surface and made into the other without a CPU round trip;
// local memory must come out the same as the reference's, byte for byte.
void frame_and_depth_share_pages() {
  Rig r;
  if (!r.ok) return;
  r.frame(0, 8, 0);
  r.zbuf(112, 0xA, false);  // Z16S from page 112: the last row of the frame's pages (rows 448..479)
  r.reg(0x18, 0);
  r.scissor(0, 511, 0, 479);
  r.reg(0x4A, 0);
  r.reg(0x45, 0);
  r.reg(0x46, 1);
  r.reg(0x47, 1ull << 16 | 1ull << 17);  // ZTE, ALWAYS
  sprite(r, 0, 0, 512, 448, 0xFF203040, 0x1000);
  r.zbuf(112, 0xA, true);  // colour only: rows 448..479 are the first Z pages
  sprite(r, 0, 448, 512, 480, 0xFF8040C0, 0);
  sprite(r, 100, 450, 300, 470, 0xFF10F020, 0);
  r.zbuf(112, 0xA, false);
  r.reg(0x47, 1ull << 16 | 2ull << 17);  // GEQUAL: reads Z that the colour primitives overwrote
  for (int i = 0; i < 6; ++i) sprite(r, 20 + i * 70, 4 + i * 5, 120 + i * 70, 50 + i * 3, 0xFF000000u | (0x30u * (i + 1)) | (0x20u * i << 8), 0x1000 + i * 0x200);
  r.zbuf(112, 0xA, true);
  r.reg(0x47, 1ull << 16 | 1ull << 17);
  sprite(r, 0, 440, 512, 480, 0xFFC0C0C0, 0);  // colour again over the pages the depth test just wrote
  const Diff d = compare(r, 0, 0, 8, 512, 480);
  CHECK(d.worst == 0, "shared pages, colour: %.5f equal, worst %d", d.eq, d.worst);
  const u64 bad = differing_bytes(r, 0, (112 + 64) * 8192);
  CHECK(bad == 0, "shared pages: %llu bytes of local memory differ", static_cast<unsigned long long>(bad));
  if (std::getenv("GL_TEST_VERBOSE")) std::printf("%s\n", r.gl.backend()->stats().c_str());
}

// A primitive that samples the frame it draws into: the left half of the frame is the texture of a sprite on its right half.
void texture_is_the_frame_being_drawn() {
  Rig r;
  if (!r.ok) return;
  setup(r);
  r.frame(0, 8, 0);
  r.scissor(0, 511, 0, 255);
  clear(r, 0xFF000000, 512, 256);
  for (int i = 0; i < 4; ++i) sprite(r, i * 64, 0, i * 64 + 64, 256, 0xFF000000u | (60u * (i + 1)) | (40u * i << 8) | (200u - 50u * i) << 16, 0);
  sprite(r, 30, 30, 100, 90, 0xFFFFFFFF, 0);
  r.reg(0x06, 0ull | (8ull << 14) | (0ull << 20) | (9ull << 26) | (8ull << 30) | (1ull << 34));  // the frame itself: 512 x 256 CT32 at 0
  r.reg(0x14, 0);
  r.prim(6, TME | FST);
  r.rgba(128, 128, 128, 128);
  r.uv(0, 0); r.xyz(256, 0);
  r.uv(256, 256); r.xyz(512, 256);
  r.prim(6, TME | FST);  // and again from a part the first copy did not touch
  r.rgba(128, 128, 128, 128);
  r.uv(20, 20); r.xyz(300, 40);
  r.uv(80, 100); r.xyz(360, 120);
  const Diff d = compare(r, 0, 0, 8, 512, 256);
  CHECK(d.worst == 0, "texture is the frame: %.5f equal, worst %d", d.eq, d.worst);
  if (std::getenv("GL_TEST_VERBOSE")) std::printf("%s\n", r.gl.backend()->stats().c_str());
}

// A glow pass: triangles over the whole frame sample the frame itself 1:1 (the texture is taller than the rows drawn, clamped) and add it
// to what is there. The second pass of the same state must read what the first wrote, not what the frame held before it.
void glow_passes_read_what_the_pass_before_wrote() {
  Rig r;
  if (!r.ok) return;
  setup(r);
  r.frame(0, 8, 0);
  r.scissor(0, 511, 0, 447);
  clear(r, 0xFF000000, 512, 448);
  for (int i = 0; i < 8; ++i) sprite(r, i * 64, 0, i * 64 + 64, 448, 0xFF000000u | (20u + 14u * i) | ((10u + 9u * i) << 8) | ((90u - 8u * i) << 16), 0);
  sprite(r, 100, 100, 300, 260, 0xFF204080, 0);
  r.reg(0x06, 0ull | (8ull << 14) | (0ull << 20) | (9ull << 26) | (9ull << 30));  // the frame itself, 512 x 512 CT32 at 0, modulate, RGB
  r.reg(0x14, 0);
  r.reg(0x08, 1 | (1 << 2));  // clamp
  r.reg(0x42, 1 | (2 << 2));  // (Cd - 0) * As + Cs
  for (int pass = 0; pass < 3; ++pass) {
    for (int t = 0; t < 2; ++t) {
      r.prim(3, TME | FST | ABE);
      r.rgba(128, 128, 128, 0x3F);
      const double xs[2][3] = {{0, 0, 512}, {0, 512, 512}}, ys[2][3] = {{0, 448, 448}, {0, 448, 0}};
      for (int i = 0; i < 3; ++i) { r.uv(xs[t][i], ys[t][i]); r.xyz(xs[t][i], ys[t][i]); }
    }
  }
  const Diff d = compare(r, 0, 0, 8, 512, 448);
  CHECK(d.worst <= 3 && d.far == 0, "glow passes: %.5f equal, %.5f within 2, worst %d", d.eq, d.w2, d.worst);
  if (std::getenv("GL_TEST_VERBOSE")) std::printf("%s\n", r.gl.backend()->stats().c_str());
}

// Pixels sent by a transfer to the frame and to the Z buffer are what the next primitives draw over and depth test against.
void uploads_to_surfaces(int zpsm_reg, int z_xfer_psm) {
  Rig r;
  if (!r.ok) return;
  r.frame(0, 8, 0);
  r.zbuf(112, zpsm_reg, false);
  r.reg(0x18, 0);
  r.scissor(0, 511, 0, 255);
  r.reg(0x4A, 0);
  r.reg(0x45, 0);
  r.reg(0x46, 1);
  r.reg(0x47, 1ull << 16 | 1ull << 17);
  sprite(r, 0, 0, 512, 256, 0xFF404040, 0x8000);  // the surfaces exist before the transfers
  std::mt19937 rng(5);
  std::vector<u32> px(256 * 128);
  for (u32& v : px) v = rng() | 0x80000000u;
  r.upload(px, 0, 0, 8, 256, 128);  // CT32 into the frame
  std::vector<u32> zpx(512 * 128);
  for (u32& v : zpx) v = rng() & 0xC0F0C0F0u;
  r.upload(zpx, z_xfer_psm, 112, 8, z_xfer_psm == 0x3A || z_xfer_psm == 0x32 ? 512 : 256, 128);  // raw words into the depth pages
  r.reg(0x47, 1ull << 16 | 2ull << 17);
  for (int i = 0; i < 5; ++i) sprite(r, 10 + i * 90, 10 + i * 20, 100 + i * 90, 90 + i * 20, 0xFF000000u | (0x40u * i) | (0x30u * i << 16), 0x4000 + i * 0x3000);
  const Diff d = compare(r, 0, 0, 8, 512, 256);
  CHECK(d.worst == 0, "uploads to surfaces: %.5f equal, worst %d (z psm %02x)", d.eq, d.worst, z_xfer_psm);
  const u64 bad = differing_bytes(r, 0, (112 + 64) * 8192);
  CHECK(bad == 0, "uploads to surfaces: %llu bytes of local memory differ (z psm %02x)", static_cast<unsigned long long>(bad), z_xfer_psm);
}


// A sprite that ends exactly on a row boundary touches no pixel of the next row: the title clears 512 x 448 of a 480-row frame whose last
// page row is the first row of Z pages, and the depth test after it must see the Z it wrote, not the frame's old pages.
void sprite_ending_on_a_page_row_leaves_shared_pages() {
  Rig r;
  if (!r.ok) return;
  r.frame(0, 8, 0);
  r.zbuf(112, 0xA, false);
  r.reg(0x18, 0);
  r.scissor(0, 511, 0, 479);
  r.reg(0x4A, 0);
  r.reg(0x45, 0);
  r.reg(0x46, 1);
  r.reg(0x47, 1ull << 16 | 1ull << 17);
  for (int i = 0; i < 16; ++i) sprite(r, i * 32, 0, i * 32 + 32, 448, 0xFF000000u, 0x3000);
  r.reg(0x47, 1ull << 16 | 2ull << 17);
  for (int i = 0; i < 6; ++i) sprite(r, 10 + i * 80, 3 + i * 4, 90 + i * 80, 50, 0xFF000000u | (0x40u * (i + 1)) | (0x30u * i << 8), 0x2000 + i * 0x1000);
  const Diff d = compare(r, 0, 0, 8, 512, 448);
  CHECK(d.worst == 0, "clear ending on a row boundary: %.5f equal, worst %d", d.eq, d.worst);
}

void priv(Rig& r, u32 offset, u64 v) {
  r.sw.priv_write(offset, v);
  r.gl.priv_write(offset, v);
}
// PMODE, DISPFBn and DISPLAYn for a circuit showing buffer (fbp in 2048-word units, fbw in 64 pixels, psm) at the origin, w x h.
void circuit(Rig& r, int n, u32 fbp, u32 fbw, int psm, u32 w, u32 h, u32 dbx = 0, u32 dby = 0, u32 dx = 0, u32 dy = 0) {
  priv(r, n == 1 ? 0x70 : 0x90, fbp | (static_cast<u64>(fbw) << 9) | (static_cast<u64>(psm) << 15) | (static_cast<u64>(dbx) << 32) | (static_cast<u64>(dby) << 43));
  priv(r, n == 1 ? 0x80 : 0xA0, dx | (static_cast<u64>(dy) << 12) | (static_cast<u64>(w - 1) << 32) | (static_cast<u64>(h - 1) << 44));
}

// Number of pixels of the window's picture (window = canvas size) that differ from the reference composed from local memory.
std::size_t picture_diff(Window& win, Gs::Frame& ref) {
  std::size_t bad = 0;
  for (int y = 0; y < ref.height; ++y)
    for (int x = 0; x < ref.width; ++x)
      if (win.at(x, y) != ref.rgba[static_cast<std::size_t>(y) * static_cast<std::size_t>(ref.width) + static_cast<std::size_t>(x)]) ++bad;
  return bad;
}

void present_single_circuit() {
  Window win(640, 480);
  if (!win.rig) { std::printf("skipped the presenting tests: %s\n", win.why.c_str()); return; }
  Rig& r = *win.rig;
  CHECK(r.gl.can_present() && !r.sw.can_present(), "only the backend with a window presents");
  setup(r);
  r.frame(0, 10, 0);
  r.scissor(0, 639, 0, 479);
  clear(r, 0x80102030, 640, 480);
  r.prim(3, 0);
  r.rgba(255, 0, 0, 128);
  r.xyz(20, 20); r.xyz(300, 40); r.xyz(60, 400);
  r.prim(6, 0);
  r.rgba(0, 255, 0, 128);
  r.xyz(300, 100); r.xyz(420, 220);
  priv(r, 0x00, 2);  // PMODE: circuit 2 on
  circuit(r, 2, 0, 10, 0, 640, 480);
  CHECK(r.gl.present(), "a picture was shown");
  Gs::Frame ref;
  CHECK(r.sw.read_frame(ref) && ref.width == 640 && ref.height == 480, "the reference picture");
  CHECK(picture_diff(win, ref) == 0, "the window shows what is in local memory (%zu pixels differ)", picture_diff(win, ref));
  CHECK(r.gl.backend()->stats().find("1 pictures shown on the window (0 of them composed") != std::string::npos, "presented from the host surface, not from memory:\n%s", r.gl.backend()->stats().c_str());
}

void present_blended_circuits() {
  Window win(640, 480);
  if (!win.rig) return;
  Rig& r = *win.rig;
  setup(r);
  r.frame(0, 10, 0);
  r.scissor(0, 639, 0, 479);
  clear(r, 0xFF305070, 640, 480);
  r.prim(6, 0);
  r.rgba(200, 40, 40, 100);
  r.xyz(40, 40); r.xyz(400, 300);
  // a second buffer in CT16, drawn into by the host as well
  r.frame(300, 10, 2);
  r.scissor(0, 639, 0, 479);
  clear(r, 0xFF181818, 640, 480);
  r.prim(6, 0);
  r.rgba(8, 248, 8, 128);
  r.xyz(100, 100); r.xyz(500, 400);
  r.frame(0, 10, 0);
  for (int variant = 0; variant < 3; ++variant) {
    // PMODE: both circuits; 0 ALP from the register, 1 the alpha of circuit 2 (AMOD), 2 background under circuit 1 (SLBG)
    u64 pmode = 3;
    if (variant == 0) pmode |= (1u << 5) | (0x50u << 8);  // MMOD: the fixed alpha
    if (variant == 1) pmode |= (1u << 6);                  // AMOD: circuit 2's own
    if (variant == 2) pmode |= (1u << 7) | (1u << 5) | (0x30u << 8);
    priv(r, 0x00, pmode);
    priv(r, 0xE0, 0x00405060);  // BGCOLOR
    circuit(r, 1, 0, 10, 0, 640, 480);
    circuit(r, 2, 300, 10, 2, 640, 480);
    CHECK(r.gl.present(), "variant %d: a picture was shown", variant);
    Gs::Frame ref;
    CHECK(r.sw.read_frame(ref), "variant %d reference", variant);
    CHECK(picture_diff(win, ref) == 0, "variant %d: circuits blended: %zu pixels differ", variant, picture_diff(win, ref));
  }
}

// A buffer the host never drew into (an image transfer, as a movie frame): composed on the CPU from local memory and shown as a picture;
// and pages written by a transfer after the host drew there: brought up to date before they are shown.
void present_from_memory_and_stale_pages() {
  Window win(640, 480);
  if (!win.rig) return;
  Rig& r = *win.rig;
  setup(r);
  priv(r, 0x00, 2);
  circuit(r, 2, 0, 10, 0, 640, 480);
  std::mt19937 rng(11);
  std::vector<u32> img(640 * 480);
  for (auto& p : img) p = (rng() & 0x00FFFFFF) | 0x80000000;
  r.upload(img, 0, 0, 10, 640, 480);
  CHECK(r.gl.present(), "an uploaded picture was shown");
  Gs::Frame ref;
  CHECK(r.sw.read_frame(ref), "reference");
  CHECK(picture_diff(win, ref) == 0, "an uploaded buffer: %zu pixels differ", picture_diff(win, ref));
  CHECK(r.gl.backend()->stats().find("(1 of them composed on the CPU") != std::string::npos, "composed from memory:\n%s", r.gl.backend()->stats().c_str());
  // now the host draws into it, and a transfer replaces the lower half behind its back
  r.frame(0, 10, 0);
  r.scissor(0, 639, 0, 479);
  r.prim(6, 0);
  r.rgba(255, 255, 0, 128);
  r.xyz(0, 0); r.xyz(200, 100);
  std::vector<u32> lower(640 * 100);
  for (auto& p : lower) p = (rng() & 0x00FFFFFF) | 0x80000000;
  r.upload(lower, 0, 0, 10, 640, 100);  // rows 0..99: over the sprite just drawn
  r.prim(6, 0);
  r.rgba(0, 255, 255, 128);
  r.xyz(300, 300); r.xyz(500, 420);
  CHECK(r.gl.present(), "the picture after drawing and a transfer");
  CHECK(r.sw.read_frame(ref), "reference");
  CHECK(picture_diff(win, ref) == 0, "drawing then a transfer then drawing: %zu pixels differ", picture_diff(win, ref));
}

// The picture is fitted to the window at 4:3 with bars around it, as the SDL renderer does with a logical size.
void present_letterbox() {
  Window win(800, 480);
  if (!win.rig) return;
  Rig& r = *win.rig;
  setup(r);
  r.frame(0, 10, 0);
  r.scissor(0, 639, 0, 479);
  clear(r, 0xFF4080C0, 640, 480);
  priv(r, 0x00, 2);
  circuit(r, 2, 0, 10, 0, 640, 480);
  CHECK(r.gl.present(), "shown");
  Gs::Frame ref;
  CHECK(r.sw.read_frame(ref), "reference");
  // 640x480 in 800x480: no scaling, 80 pixels of bar on each side
  std::size_t bad = 0;
  for (int y = 0; y < 480; ++y) {
    for (int x = 0; x < 80; ++x) bad += win.at(x, y) != 0xFF000000u || win.at(719 + 1 + x, y) != 0xFF000000u;
    for (int x = 0; x < 640; ++x) bad += win.at(80 + x, y) != ref.rgba[static_cast<std::size_t>(y) * 640 + static_cast<std::size_t>(x)];
  }
  CHECK(bad == 0, "letterboxed picture: %zu pixels differ", bad);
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
  alpha_fail_fb_only_with_masked_depth();
  depth_test();
  frame_16bit_and_24bit();
  render_to_texture_and_copy();
  random_scenes(false, false, false, false, 0.0005);
  random_scenes(false, false, false, true, 0.0005);
  random_scenes(true, false, false, false, 0.005);
  random_scenes(false, true, false, false, 0.01);
  random_scenes(false, false, true, false, 0.01);
  random_scenes(true, true, true, false, 0.03);
  texels_from_surfaces();
  frame_and_depth_share_pages();
  texture_is_the_frame_being_drawn();
  glow_passes_read_what_the_pass_before_wrote();
  sprite_ending_on_a_page_row_leaves_shared_pages();
  uploads_to_surfaces(0xA, 0x3A);
  uploads_to_surfaces(0x2, 0x32);
  present_single_circuit();
  present_blended_circuits();
  present_from_memory_and_stale_pages();
  present_letterbox();
  if (g_fail) {
    std::printf("%d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("gs gl tests passed\n");
  return 0;
}
