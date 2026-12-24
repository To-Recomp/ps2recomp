// SPDX-License-Identifier: GPL-3.0-or-later
// The OpenGL 3.3 core backend of the GS (see gs_backend.hpp and docs/adr/0005-gs-host-backend.md).
//
//  * Frame and depth buffers are host textures ("surfaces") keyed by their local-memory address, width and format. A surface is made from
//    local memory when a primitive first needs it and written back (only the pages drawn) when something reads the memory.
//  * Local memory also lives on the host as a texture of raw words (docs/adr/0009): surfaces are packed into it and made from it by
//    passes that use the page tables, so pages that two surfaces share change hands on the GPU and the CPU only sees raw words.
//  * Textures are decoded on the GPU from that texture on first use (CLUT expanded then) and cached against a per-page write counter.
//  * One generated-once ("uber") shader handles texture functions, wrap modes, filtering, fog and the alpha test; blending is fixed
//    function (dual-source blending carries the GS's alpha/128 factor).
//  * What the host path cannot draw exactly enough (lines and points, destination alpha test, PABE, wrapping colour clamp, odd frame
//    masks, alpha-fail variants that write one buffer only, dithering) is refused: the Gs draws it in software after the backend has
//    written back what it touches. A primitive that samples the frame it draws into samples a copy of it.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "gs_gl_api.hpp"
#include "gs_gl_ctx.hpp"
#include "gs_impl.hpp"
#include "ps2rt/gs_backend.hpp"
#include "ps2rt/gs_mem.hpp"

namespace ps2rt {

namespace {

using namespace gl;
using u8 = std::uint8_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;

constexpr u32 kVram = 4u << 20;
constexpr int kPages = static_cast<int>(kVram / 8192);

inline u32 rd32(const u8* p) { u32 v; std::memcpy(&v, p, 4); return v; }
inline u32 rd16(const u8* p) { std::uint16_t v; std::memcpy(&v, p, 2); return v; }

const char kVertexShader[] = R"(#version 330 core
layout(location = 0) in vec4 a0;   // x, y (pixels), z (0..1), fog
layout(location = 1) in vec4 a1;   // r, g, b, a (0..255)
layout(location = 2) in vec3 a2;   // u, v, 1 (texels) or s, t, q
layout(std140) uniform Params { ivec4 p0, p1, p2, p3, p4, p5, p6, p7, p8; vec4 f0, f1; };
out vec4 v_col; flat out vec4 v_colf; out vec3 v_tc; out float v_fog; flat out float v_fogf; out float v_z;
void main() {
  gl_Position = vec4(a0.x / f0.x * 2.0 - 1.0, a0.y / f0.y * 2.0 - 1.0, 0.0, 1.0);
  v_col = a1; v_colf = a1; v_tc = a2; v_fog = a0.w; v_fogf = a0.w; v_z = a0.z;
}
)";

const char kFragmentShader[] = R"(#version 330 core
layout(std140) uniform Params {
  ivec4 p0;  // tme, fst, tfx, tcc
  ivec4 p1;  // fge, ate, atst, aref
  ivec4 p2;  // fogr, fogg, fogb, fba
  ivec4 p3;  // tw, th, wms, wmt
  ivec4 p4;  // minu, maxu, minv, maxv
  ivec4 p5;  // mag_lin, min_lin, filt_differs, lcm
  ivec4 p6;  // lod_l, fmode (0 CT32, 1 CT24, 2 CT16), iip, blend in the shader
  ivec4 p7;  // ba, bb, bc, bd
  ivec4 p8;  // fix, pabe, colclamp, 0
  vec4 f0;   // target width, height, 0, lod_k
  vec4 f1;
};
uniform sampler2D u_tex;
uniform sampler2D u_dst;
in vec4 v_col; flat in vec4 v_colf; in vec3 v_tc; in float v_fog; flat in float v_fogf; in float v_z;
layout(location = 0, index = 0) out vec4 o_col;
layout(location = 0, index = 1) out vec4 o_src1;

int to8(float c) { return c <= 0.0 ? 0 : (c >= 255.0 ? 255 : int(c + 1e-4)); }
int ifloor(float x) { return int(floor(clamp(x, -1e6, 1e6))); }

ivec4 texel(int x, int y) {
  switch (p3.z) {
    case 0: x &= p3.x - 1; break;
    case 1: x = clamp(x, 0, p3.x - 1); break;
    case 2: x = clamp(x, p4.x, p4.y); break;
    default: x = (x & p4.x) | p4.y; break;
  }
  switch (p3.w) {
    case 0: y &= p3.y - 1; break;
    case 1: y = clamp(y, 0, p3.y - 1); break;
    case 2: y = clamp(y, p4.z, p4.w); break;
    default: y = (y & p4.z) | p4.w; break;
  }
  return ivec4(texelFetch(u_tex, ivec2(x, y), 0) * 255.0 + 0.5);
}

ivec4 sample_tex(float u, float v, bool lin) {
  if (!lin) return texel(ifloor(u + 0.002), ifloor(v + 0.002));
  int fu = ifloor(u * 16.0 + 0.02) - 8, fv = ifloor(v * 16.0 + 0.02) - 8;
  int u0 = fu >> 4, v0 = fv >> 4, wu = fu & 15, wv = fv & 15;
  ivec4 top = texel(u0, v0) * (16 - wu) + texel(u0 + 1, v0) * wu;
  ivec4 bot = texel(u0, v0 + 1) * (16 - wu) + texel(u0 + 1, v0 + 1) * wu;
  return (top * (16 - wv) + bot * wv) >> 8;
}

void main() {
  vec4 cc = p6.z != 0 ? v_col : v_colf;
  int r = to8(cc.r), g = to8(cc.g), b = to8(cc.b), a = to8(cc.a);
  if (p0.x != 0) {
    float u, v, qq = 1.0;
    if (p0.y != 0) { u = v_tc.x; v = v_tc.y; }
    else {
      qq = v_tc.z;
      if (qq != 0.0) { u = v_tc.x / qq * float(p3.x); v = v_tc.y / qq * float(p3.y); } else { u = 0.0; v = 0.0; }
    }
    bool lin = p5.x != 0;
    if (p5.z != 0) {
      float lod = f0.w;
      if (p0.y == 0 && p5.w == 0) { float aq = abs(qq); if (aq > 0.0) lod = -log2(aq) * float(1 << p6.x) + f0.w; }
      lin = lod > 0.0 ? p5.y != 0 : p5.x != 0;
    }
    ivec4 t = sample_tex(u, v, lin);
    if (p0.z == 0) {
      r = min(255, (t.r * r) >> 7); g = min(255, (t.g * g) >> 7); b = min(255, (t.b * b) >> 7);
      if (p0.w != 0) a = min(255, (t.a * a) >> 7);
    } else if (p0.z == 1) {
      r = t.r; g = t.g; b = t.b;
      if (p0.w != 0) a = t.a;
    } else {
      r = min(255, ((t.r * r) >> 7) + a); g = min(255, ((t.g * g) >> 7) + a); b = min(255, ((t.b * b) >> 7) + a);
      if (p0.w != 0) a = p0.z == 2 ? min(255, t.a + a) : t.a;
    }
  }
  if (p1.x != 0) {
    int F = to8(p6.z != 0 ? v_fog : v_fogf);
    r = (r * F + p2.x * (256 - F)) >> 8; g = (g * F + p2.y * (256 - F)) >> 8; b = (b * F + p2.z * (256 - F)) >> 8;
  }
  if (p1.y != 0) {
    int A = a, R = p1.w; bool pass;
    switch (p1.z) {
      case 0: pass = false; break;
      case 1: pass = true; break;
      case 2: pass = A < R; break;
      case 3: pass = A <= R; break;
      case 4: pass = A == R; break;
      case 5: pass = A >= R; break;
      case 6: pass = A > R; break;
      default: pass = A != R; break;
    }
    if (!pass) discard;
  }
  float src_a = float(a) / 128.0;
  int ao = a | (p2.w << 7);
  if (p6.w == 2) {  // the GS's blend equation on the colour already in the frame (a copy of it is bound to u_dst)
    ivec4 cd = ivec4(texelFetch(u_dst, ivec2(gl_FragCoord.xy), 0) * 255.0 + 0.5);
    int ad = p6.y == 0 ? cd.a : (p6.y == 1 ? 128 : (cd.a >= 128 ? 128 : 0));
    if (!(p8.y != 0 && (a & 0x80) == 0)) {
      ivec3 cs = ivec3(r, g, b), cdv = cd.rgb;
      int C = p7.z == 0 ? a : (p7.z == 1 ? ad : p8.x);
      ivec3 A = p7.x == 0 ? cs : (p7.x == 1 ? cdv : ivec3(0));
      ivec3 B = p7.y == 0 ? cs : (p7.y == 1 ? cdv : ivec3(0));
      ivec3 D = p7.w == 0 ? cs : (p7.w == 1 ? cdv : ivec3(0));
      ivec3 res = (((A - B) * C) >> 7) + D;
      res = p8.z != 0 ? clamp(res, 0, 255) : (res & 255);
      r = res.r; g = res.g; b = res.b;
    }
  }
  if (p6.y == 1) ao = 128;
  else if (p6.y == 2) { r = (r >> 3) << 3; g = (g >> 3) << 3; b = (b >> 3) << 3; ao = ((a >> 7) | p2.w) * 128; }
  o_col = vec4(float(r), float(g), float(b), float(min(ao, 255))) / 255.0;
  o_src1 = vec4(0.0, 0.0, 0.0, src_a);
  gl_FragDepth = v_z;
}
)";

// Shows the video output: a quad over the window, each fragment finds its canvas pixel and composes the two read circuits as the CPU
// does (Gs::frame_compose), with the same integer arithmetic. A circuit's picture is a host surface (colour, RGBA8, alpha as the GS keeps
// it: 0..255 for CT32, 0 or 128 for the other formats) or, for a CPU-composed picture, a texture of the finished canvas.
const char kPresentVertex[] = R"(#version 330 core
void main() {
  vec2 p = vec2(float(gl_VertexID & 1), float((gl_VertexID >> 1) & 1));
  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)";

const char kPresentFragment[] = R"(#version 330 core
uniform sampler2D s0;
uniform sampler2D s1;
uniform ivec4 l0;     // circuit 0 on the canvas: x, y, w, h (w <= 0: off)
uniform ivec4 l1;
uniform ivec4 t0;     // dbx, dby, double lines, 0
uniform ivec4 t1;
uniform ivec4 mode;   // mmod, amod, slbg, alp
uniform ivec4 bgc;    // background r, g, b, 0
uniform ivec2 canvas; // canvas width, height
uniform vec4 view;    // the canvas's rectangle on the window: x, y, w, h in pixels (y up)
out vec4 o;
void main() {
  vec2 p = gl_FragCoord.xy;
  int cx = clamp(int(floor((p.x - view.x) / view.z * float(canvas.x))), 0, canvas.x - 1);
  int cy = clamp(int(floor((view.y + view.w - p.y) / view.w * float(canvas.y))), 0, canvas.y - 1);
  ivec3 col0 = ivec3(0), col1 = ivec3(0);
  int al0 = 128, al1 = 128;
  bool has0 = l0.z > 0 && cx >= l0.x && cy >= l0.y && cx < l0.x + l0.z && cy < l0.y + l0.w;
  bool has1 = l1.z > 0 && cx >= l1.x && cy >= l1.y && cx < l1.x + l1.z && cy < l1.y + l1.w;
  if (has0) {
    ivec4 t = ivec4(texelFetch(s0, ivec2(t0.x + cx - l0.x, t0.y + ((cy - l0.y) >> t0.z)), 0) * 255.0 + 0.5);
    col0 = t.rgb; al0 = t.a;
  }
  if (has1) {
    ivec4 t = ivec4(texelFetch(s1, ivec2(t1.x + cx - l1.x, t1.y + ((cy - l1.y) >> t1.z)), 0) * 255.0 + 0.5);
    col1 = t.rgb; al1 = t.a;
  }
  ivec3 res = bgc.rgb;
  if (has1 && l0.z > 0) {
    ivec3 base = (has0 && mode.z == 0) ? col0 : bgc.rgb;
    int a = mode.x != 0 ? mode.w : (mode.y != 0 ? al1 : al0);
    a = min(a, 128);
    res = (col1 * a + base * (128 - a)) >> 7;
  } else if (has1) {
    res = col1;
  } else if (has0) {
    res = col0;
  }
  o = vec4(vec3(res) / 255.0, 1.0);
}
)";

// Texels made on the GPU from the memory texture (see kPackFragment): each fragment is one texel of the texture; its address in local
// memory is worked out with the page table of the texture's format (a texture of the table), the word that holds it is read from the
// memory texture, and the texel is taken out of the word and run through the CLUT or the colour format as TEXA says. The pages of
// surfaces that are newer than local memory were packed into the memory texture first, so a game that reads its Z buffer page by page as
// a T8 texture costs a few passes and no read-back, and no texel is decoded on the CPU.
const char kTexDecodeFragment[] = R"(#version 330 core
uniform usampler2D u_fwd;   // the texture format's page: unit offset by (x, y) inside the page
uniform usampler2D u_mem;   // local memory, 1024 words to a row
uniform sampler2D u_clut;   // 512 x 1: the CLUT as decoded with TEXA
uniform ivec4 a0;           // texture: tbp (blocks), pages per row, pw_sh, ph_sh
uniform ivec4 a1;           // texture: units per block, unit bits, kind, csa
uniform ivec4 a2;           // texture: cap_mask, ta0, ta1, aem
out vec4 o;

void main() {
  ivec2 p = ivec2(gl_FragCoord.xy);
  int pw = a0.z, ph = a0.w;
  int page = (p.y >> ph) * a0.y + (p.x >> pw);
  uint off = texelFetch(u_fwd, ivec2(p.x & ((1 << pw) - 1), p.y & ((1 << ph) - 1)), 0).r;
  uint unit = (uint(a0.x + page * 32) * uint(a1.x) + off) & uint(a2.x);
  uint bytepos = a1.y == 4 ? (unit >> 1) : (unit * uint(a1.y >> 3));
  int wi = int(bytepos >> 2);
  uint word = texelFetch(u_mem, ivec2(wi & 1023, wi >> 10), 0).r;
  int kind = a1.z;
  uint c;
  if (kind == 0) {          // CT32
    c = word;
  } else if (kind == 1) {   // CT24
    uint a = (a2.w != 0 && (word & 0xFFFFFFu) == 0u) ? 0u : uint(a2.y);
    c = (word & 0xFFFFFFu) | (a << 24);
  } else if (kind == 2) {   // CT16
    uint v = (bytepos & 2u) != 0u ? (word >> 16) : (word & 0xFFFFu);
    uint a = (a2.w != 0 && (v & 0x7FFFu) == 0u) ? 0u : (((v & 0x8000u) != 0u) ? uint(a2.z) : uint(a2.y));
    c = ((v & 31u) << 3) | (((v >> 5) & 31u) << 11) | (((v >> 10) & 31u) << 19) | (a << 24);
  } else {                  // indexed
    uint idx;
    if (kind == 3) idx = (word >> (8u * (bytepos & 3u))) & 255u;                                        // T8
    else if (kind == 4) { uint b = (word >> (8u * (bytepos & 3u))) & 255u; idx = ((unit & 1u) != 0u ? (b >> 4) : (b & 15u)) + uint(a1.w * 16); }  // T4
    else if (kind == 5) idx = word >> 24;                                                                // T8H
    else if (kind == 6) idx = ((word >> 24) & 15u) + uint(a1.w * 16);                                    // T4HL
    else idx = (word >> 28) + uint(a1.w * 16);                                                           // T4HH
    idx &= 511u;
    o = texelFetch(u_clut, ivec2(int(idx), 0), 0);
    return;
  }
  o = vec4(float(c & 255u), float((c >> 8) & 255u), float((c >> 16) & 255u), float(c >> 24)) / 255.0;
}
)";

// Local memory as a host texture of 1024 x 1024 32-bit words (8 KiB page = two rows), the meeting point of surfaces and memory: a
// surface's pages are packed into it (and the CPU reads it back raw, no swizzle) and are made from it (words that came from local memory
// by a raw upload, or from another surface's pixels: the title's frame buffer and depth buffer share pages). Both passes find a pixel's
// word with the page table of the surface's format (a texture of the table, as kTexDecodeFragment does).
const char kPackFragment[] = R"(#version 330 core
uniform usampler2D u_inv;   // the surface format's page: (y << pw | x) of the pixel that holds a unit
uniform sampler2D u_src;    // the surface (colour RGBA8 or depth)
uniform ivec4 b0;           // surface: page0, pages per row, pw_sh, ph_sh
uniform ivec4 b1;           // surface: kind (0 CT32, 1 CT16, 2 Z16), unit bits, 0, 0
out uvec4 o;

uint raw_of(ivec2 p) {
  if (b1.x == 2) return uint(floor(texelFetch(u_src, p, 0).r * 65535.0 + 0.5));
  ivec4 t = ivec4(texelFetch(u_src, p, 0) * 255.0 + 0.5);
  if (b1.x == 0) return uint(t.r) | (uint(t.g) << 8) | (uint(t.b) << 16) | (uint(t.a) << 24);
  return uint((t.r >> 3) | ((t.g >> 3) << 5) | ((t.b >> 3) << 10) | ((t.a >> 7) << 15));
}

void main() {
  ivec2 f = ivec2(gl_FragCoord.xy);
  int w = f.y * 1024 + f.x;
  int mp = w >> 11;
  int wu = w & 2047;
  int sp = mp - b0.x;
  int spx = sp % b0.y, spy = sp / b0.y;
  int spw = b0.z, sph = b0.w;
  uint word;
  if (b1.y == 32) {
    uint loc = texelFetch(u_inv, ivec2(wu & ((1 << spw) - 1), wu >> spw), 0).r;
    word = raw_of(ivec2((spx << spw) + int(loc & uint((1 << spw) - 1)), (spy << sph) + int(loc >> spw)));
  } else {
    int k0 = wu * 2, k1 = wu * 2 + 1;
    uint l0 = texelFetch(u_inv, ivec2(k0 & ((1 << spw) - 1), k0 >> spw), 0).r;
    uint l1 = texelFetch(u_inv, ivec2(k1 & ((1 << spw) - 1), k1 >> spw), 0).r;
    word = raw_of(ivec2((spx << spw) + int(l0 & uint((1 << spw) - 1)), (spy << sph) + int(l0 >> spw))) |
           (raw_of(ivec2((spx << spw) + int(l1 & uint((1 << spw) - 1)), (spy << sph) + int(l1 >> spw))) << 16);
  }
  o = uvec4(word, 0u, 0u, 0u);
}
)";

const char kUnpackFragment[] = R"(#version 330 core
uniform usampler2D u_fwd;   // the surface format's page: unit offset of the pixel (x, y) inside the page
uniform usampler2D u_mem;   // local memory, 1024 words to a row
uniform sampler2D u_z16;    // 256 x 256: the depth of every 16 bit value as the host computes it (so that depth tests see the same floats)
uniform ivec4 s0;           // surface: page0, pages per row, pw_sh, ph_sh
uniform ivec4 s1;           // surface: kind (0 CT32, 1 CT24, 2 CT16, 3 Z16), 0, 0, 0
out vec4 o;

void main() {
  ivec2 p = ivec2(gl_FragCoord.xy);
  int mp = s0.x + (p.y >> s0.w) * s0.y + (p.x >> s0.z);
  uint unit = texelFetch(u_fwd, ivec2(p.x & ((1 << s0.z) - 1), p.y & ((1 << s0.w) - 1)), 0).r;
  bool wide = s1.x >= 2;
  int w = mp * 2048 + (wide ? int(unit >> 1) : int(unit));
  uint v = texelFetch(u_mem, ivec2(w & 1023, w >> 10), 0).r;
  if (wide) v = (unit & 1u) != 0u ? (v >> 16) : (v & 0xFFFFu);
  if (s1.x == 3) {
    o = vec4(0.0);
    gl_FragDepth = texelFetch(u_z16, ivec2(int(v & 255u), int(v >> 8)), 0).r;
  } else if (s1.x == 0) {
    o = vec4(float(v & 255u), float((v >> 8) & 255u), float((v >> 16) & 255u), float(v >> 24)) / 255.0;
  } else if (s1.x == 1) {
    o = vec4(float(v & 255u), float((v >> 8) & 255u), float((v >> 16) & 255u), 128.0) / 255.0;
  } else {
    o = vec4(float((v & 31u) << 3), float(((v >> 5) & 31u) << 3), float(((v >> 10) & 31u) << 3), (v & 0x8000u) != 0u ? 128.0 : 0.0) / 255.0;
  }
}
)";

bool blend_supported(const GsDraw& d);
// The blend the fixed-function path cannot do exactly: it is computed in the shader against a copy of the frame.
inline bool shader_blend(const GsDraw& d) {
  if (!d.abe) return false;
  if (d.pabe || !d.colclamp) return true;
  if (d.bc == 1 && d.fpsm != gsmem::kCT24) return true;
  if (d.bc == 2 && d.fix > 128) return true;
  return !blend_supported(d);
}

// PS2RT_GL_PROFILE=1: inclusive wall time and call counts of the backend's main steps, printed with the statistics.
struct Prof {
  enum Slot { Draw, Texture, Decode, Acquire, Upload, Writeback, Flush, GpuDecode, kSlots };
  static bool on() {
    static const bool v = std::getenv("PS2RT_GL_PROFILE") != nullptr;
    return v;
  }
  static constexpr const char* kNames[kSlots] = {"draw", "texture", "decode_texture", "acquire", "upload_pages", "writeback", "flush_batch", "gpu_decode"};
  std::uint64_t ns[kSlots] = {}, n[kSlots] = {};
};
struct ProfScope {
  Prof* p;
  Prof::Slot slot;
  std::chrono::steady_clock::time_point t0;
  ProfScope(Prof* pr, Prof::Slot sl) : p(Prof::on() ? pr : nullptr), slot(sl) {
    if (p) t0 = std::chrono::steady_clock::now();
  }
  ~ProfScope() {
    if (p) {
      p->ns[slot] += static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count());
      ++p->n[slot];
    }
  }
};

inline bool debug_on() {
  static const bool v = std::getenv("PS2RT_GL_DEBUG") != nullptr;
  return v;
}

struct HVtx {
  float x, y, z, fog, r, g, b, a, t0, t1, t2;
};
static_assert(sizeof(HVtx) == 44);

// std140 block, see the shaders.
struct Params {
  std::int32_t p[9][4];
  float f0[4], f1[4];
};

struct TexKey {
  u32 tbp, tbw, psm, tw, th, csa, ta0, ta1;
  u64 clut;
  bool aem;
  bool operator<(const TexKey& o) const {
    return std::memcmp(this, &o, sizeof(TexKey)) < 0;  // padded: zero-initialised by the creator
  }
};

struct Tex {
  GLuint id = 0;
  int w = 0, h = 0;
  int page_lo = 0, page_hi = 0;
  u64 stamp = 0;  // the newest write counter of the pages when decoded
  u64 used = 0;
};

struct Surf {
  bool depth = false;
  int psm = 0;
  u32 bp = 0, bw = 0;
  int w = 0, h = 0;
  GLuint tex = 0;
  u64 lo = 0, hi = 0;  // the bytes of local memory the rows 0..h-1 occupy
  // Per page (8 KiB: pw x ph pixels, `ppr` pages to a row of pages): bit 0 the host picture is newer than local memory, bit 1 local
  // memory is newer than the host picture.
  int pw_sh = 5, ph_sh = 5, ppr = 1, prows = 1;
  u32 page0 = 0;  // bp / 32: the memory page of page (0, 0)
  std::vector<u8> st;
  int ndirty = 0, nstale = 0;
  std::vector<Surf*> alias;  // the other surfaces over some of the same memory
};

class GlBackend final : public GsBackend {
public:
  GlBackend(u8* vram, std::unique_ptr<Context> ctx) : vram_(vram), ctx_(std::move(ctx)) {}
  ~GlBackend() override {
    if (ctx_ && ctx_->make_current()) {
      for (auto& s : surfs_) gl_->DeleteTextures(1, &s->tex);
      for (auto& kv : texs_) gl_->DeleteTextures(1, &kv.second.id);
      ctx_->release();
    }
  }

  // The real initialisation: needs the loader of the context.
  bool setup(std::string* why) {
    if (!ctx_->make_current()) { *why = "cannot make the OpenGL context current"; return false; }
    gl_.reset(new Funcs);
    static thread_local Context* cur = nullptr;
    cur = ctx_.get();
    const char* miss = gl_->load([](const char* n) -> void* { return cur->proc(n); });
    if (miss) { *why = std::string("the OpenGL context lacks ") + miss; ctx_->release(); return false; }
    GLint major = 0, minor = 0;
    gl_->GetIntegerv(MAJOR_VERSION, &major);
    gl_->GetIntegerv(MINOR_VERSION, &minor);
    if (major < 3 || (major == 3 && minor < 3)) { *why = "OpenGL 3.3 is needed"; ctx_->release(); return false; }
    desc_ = ctx_->description();
    gl_->GenVertexArrays(1, &vao_);
    gl_->BindVertexArray(vao_);
    gl_->GenBuffers(1, &vbo_);
    gl_->BindBuffer(ARRAY_BUFFER, vbo_);
    gl_->BufferData(ARRAY_BUFFER, kVboBytes, nullptr, STREAM_DRAW);
    gl_->EnableVertexAttribArray(0);
    gl_->EnableVertexAttribArray(1);
    gl_->EnableVertexAttribArray(2);
    gl_->VertexAttribPointer(0, 4, FLOAT, FALSE_, sizeof(HVtx), reinterpret_cast<const void*>(0));
    gl_->VertexAttribPointer(1, 4, FLOAT, FALSE_, sizeof(HVtx), reinterpret_cast<const void*>(16));
    gl_->VertexAttribPointer(2, 3, FLOAT, FALSE_, sizeof(HVtx), reinterpret_cast<const void*>(32));
    gl_->GenBuffers(1, &ubo_);
    gl_->BindBuffer(UNIFORM_BUFFER, ubo_);
    gl_->BufferData(UNIFORM_BUFFER, sizeof(Params), nullptr, DYNAMIC_DRAW);
    gl_->BindBufferBase(UNIFORM_BUFFER, 0, ubo_);
    if (!build_program(why)) { ctx_->release(); return false; }
    gl_->GenVertexArrays(1, &pvao_);  // no attributes: the quads of the presenting and texture passes come from gl_VertexID
    if (ctx_->can_swap() && !build_present_program(why)) { ctx_->release(); return false; }
    if (!build_texture_program(why)) { ctx_->release(); return false; }
    if (!build_memory_programs(why)) { ctx_->release(); return false; }
    gl_->Enable(SCISSOR_TEST);
    gl_->Disable(DITHER);
    gl_->PixelStorei(UNPACK_ALIGNMENT, 4);
    gl_->PixelStorei(PACK_ALIGNMENT, 4);
    ctx_->release();
    return true;
  }

  const char* name() const override { return "gl"; }

  void begin() override {
    if (depth_++ == 0) ctx_->make_current();
  }
  void end() override {
    if (--depth_ == 0) ctx_->release();
  }

  bool draw(const GsDraw& d, const GsVtx* v, int n) override;
  void flush() override { flush_batch(); }
  bool can_present() const override { return ctx_->can_swap(); }
  bool present(const GsDisplay& d) override;
  bool present_rgba(int w, int h, const u32* rgba) override;
  void read_memory(u32 lo, u32 hi) override;
  void write_memory(u32 lo, u32 hi) override;
  std::string stats() const override;

private:
  bool build_program(std::string* why);
  bool build_present_program(std::string* why);
  bool build_texture_program(std::string* why);
  void present_quad(const GsDisplay& d, GLuint tex0, GLuint tex1);
  GLuint table_texture(const gsmem::Fmt& f, bool inverse);
  void decode_pass(GLuint dst, const GsDraw& d);
  bool refuse(const char* why) {
    ++refused_[why];
    return false;
  }
  bool refuse_text(const std::string& why) {
    ++refused_[why];
    return false;
  }
  Surf* surface(bool depth, int psm, u32 bp, u32 bw, int rows);
  Surf* find_surface(bool depth, int psm, u32 bp, u32 bw) {
    for (auto& up : surfs_)
      if (up->depth == depth && up->psm == psm && up->bp == bp && up->bw == bw) return up.get();
    return nullptr;
  }
  void destroy(Surf* s);
  void rebuild_aliases();
  void use_fbo(GLuint colour, GLuint depth, bool draw_colour);
  void drop_fbos();
  void upload_pages(Surf& s, int px0, int py0, int px1, int py1);
  void writeback_range(Surf& s, u64 lo, u64 hi);
  void pack_pages(Surf& s, u64 lo, u64 hi);
  void pack_run(Surf& s, u32 mpa, u32 mpb);
  void cpu_writeback_row(Surf& s, int py, int px, int e);
  void upload_pages_cpu(Surf& s, int px0, int py0, int px1, int py1);
  void wsync(u64 lo, u64 hi);
  void wload(u32 m0, u32 m1);
  bool build_memory_programs(std::string* why);
  static bool page_packable(const Surf& s, u32 mp);
  void acquire(Surf& s, int px0, int py0, int px1, int py1);
  void acquire_all(Surf& s) { acquire(s, 0, 0, s.ppr - 1, s.prows - 1); }
  GLuint texture(const GsDraw& d, bool* feedback);
  bool tex_after_write() {
    if (tex_hi_ <= tex_lo_ || epoch_ == batch_epoch_) return false;
    const std::size_t p1 = std::min<std::size_t>((tex_hi_ + 8191) / 8192, kPages);
    for (std::size_t p = tex_lo_ / 8192; p < p1; ++p)
      if (cwrite_ver_[p] > batch_epoch_) { ++n_hazard_; return true; }
    return false;
  }
  void decode_texture(const GsDraw& d, std::vector<u32>& out);
  void flush_batch();
  void bump(u64 lo, u64 hi);
  void sync_dirty(u64 lo, u64 hi);
  void bind_target(Surf* c, Surf* z);
  void apply_blend(const GsDraw& d, bool abe);

  u8* vram_;
  std::unique_ptr<Context> ctx_;
  std::unique_ptr<Funcs> gl_;
  int depth_ = 0;
  std::string desc_;
  GLuint vao_ = 0, vbo_ = 0, ubo_ = 0, prog_ = 0;
  GLuint pvao_ = 0, pprog_ = 0, ptex_ = 0;  // presenting: an empty vertex array, the program and the texture of a CPU-composed picture
  int ptex_w_ = 0, ptex_h_ = 0;
  GLint ploc_[10] = {};  // s0 s1 l0 l1 t0 t1 mode bgc canvas view
  GLuint rprog_ = 0, clut_tex_ = 0;  // texels made from the memory texture (kTexDecodeFragment): the program and the CLUT as a texture
  GLint rloc_[7] = {};               // u_fwd u_mem u_clut a0 a1 a2
  std::map<const gsmem::Fmt*, GLuint> fwd_tabs_, inv_tabs_;  // page tables of the formats as textures
  u64 n_tex_gpu_ = 0;
  bool gpu_textures_ = std::getenv("PS2RT_GL_NO_GPU_TEXTURES") == nullptr;  // debugging: read the pages back as before
  bool gpu_memory_ = std::getenv("PS2RT_GL_NO_GPU_MEMORY") == nullptr;      // debugging: surfaces are packed and made through the CPU as before
  u64 n_presented_ = 0, n_presented_cpu_ = 0;
  std::vector<std::unique_ptr<Surf>> surfs_;
  std::map<TexKey, Tex> texs_;
  u64 page_ver_[kPages] = {};
  u64 cwrite_ver_[kPages] = {};  // the epoch of the last draw into the page as a colour buffer
  u64 epoch_ = 1;
  u64 tick_ = 0;

  // The batch being collected.
  GsDraw cur_{};
  bool have_cur_ = false;
  u64 cur_key_ = 0;
  Surf* cur_c_ = nullptr;
  Surf* cur_z_ = nullptr;
  GLuint cur_tex_ = 0;
  // Bytes of local memory the texture of the batch was decoded from, and the pages the batch's primitives have written so far: a primitive that
  // samples memory an earlier one of the batch wrote is queued in a batch of its own (the texture is decoded again).
  u64 tex_lo_ = 0, tex_hi_ = 0, batch_epoch_ = 0;
  u64 n_hazard_ = 0;
  bool cur_fb_ = false;       // the texture is the frame being drawn: the primitive samples a copy of it (one primitive per batch)
  int fb_cols_ = 0, fb_rows_ = 0;  // the part of the frame the texture can reach
  GLuint fb_snap_ = 0;
  int fb_snap_w_ = 0, fb_snap_h_ = 0;
  u64 n_feedback_ = 0;
  // Local memory on the host (see kPackFragment): the texture, what each of its pages holds (0 nothing known, 1 equal to local memory,
  // 2 newer than local memory: some surface's pages were packed into it), the passes and the depth table.
  struct FboState {
    GLuint id = 0;
    int mode = -1;  // 1: colour attachment drawn, 0: none
  };
  std::map<std::pair<GLuint, GLuint>, FboState> fbos_;
  GLuint cur_fbo_ = 0;
  bool fbo_bound_ = false;
  static constexpr GLsizeiptr kVboBytes = 4 << 20;
  GLsizeiptr vbo_off_ = 0;
  GLuint mem_tex_ = 0, pack_prog_ = 0, unpack_prog_ = 0, z16_tex_ = 0;
  GLint pk_loc_[4] = {}, up_loc_[5] = {};  // u_inv u_src b0 b1; u_fwd u_mem u_z16 s0 s1
  u8 wst_[kPages] = {};
  int w_newer_ = 0;  // pages with wst_ == 2
  u64 n_packs_ = 0, n_pack_pages_ = 0, n_unpacks_ = 0, n_wsyncs_ = 0, n_wsync_pages_ = 0, n_cpu_wb_ = 0;
  Prof prof_;
  std::vector<u32> tex_pix_;  // the texels of the texture being decoded (kept between textures)
  u64 up_depth_px_ = 0, up_colour_px_ = 0, up_depth_n_ = 0, up_colour_n_ = 0;  // surface uploads from local memory
  std::vector<HVtx> verts_;
  std::vector<Surf*> others_;
  std::vector<u32> scratch_pix_;
  std::vector<float> scratch_z_;

  // CLUT hash cache.
  u64 clut_gen_seen_ = ~0ull;
  u64 clut_hash_ = 0;

  // statistics
  GLuint scratch_ = 0;
  int scratch_w_ = 0, scratch_h_ = 0;
  u64 n_shader_blends_ = 0;
  u64 n_draws_ = 0, n_batches_ = 0, n_tex_up_ = 0, n_tex_hit_ = 0, n_surf_new_ = 0, n_writebacks_ = 0, n_lost_ = 0, n_tex_surf_ = 0;
  std::map<std::string, u64> refused_;
  std::map<std::string, u64> wb_cause_;
  u64 wb_pixels_ = 0;
  const char* wb_why_ = "?";
};

bool GlBackend::build_program(std::string* why) {
  auto compile = [&](GLenum type, const char* src) -> GLuint {
    GLuint s = gl_->CreateShader(type);
    gl_->ShaderSource(s, 1, &src, nullptr);
    gl_->CompileShader(s);
    GLint ok = 0;
    gl_->GetShaderiv(s, COMPILE_STATUS, &ok);
    if (!ok) {
      char log[2048] = {};
      gl_->GetShaderInfoLog(s, sizeof log - 1, nullptr, log);
      *why = std::string(type == VERTEX_SHADER ? "vertex" : "fragment") + " shader: " + log;
      return 0;
    }
    return s;
  };
  GLuint vs = compile(VERTEX_SHADER, kVertexShader), fs = vs ? compile(FRAGMENT_SHADER, kFragmentShader) : 0;
  if (!vs || !fs) return false;
  prog_ = gl_->CreateProgram();
  gl_->AttachShader(prog_, vs);
  gl_->AttachShader(prog_, fs);
  gl_->BindAttribLocation(prog_, 0, "a0");
  gl_->BindAttribLocation(prog_, 1, "a1");
  gl_->BindAttribLocation(prog_, 2, "a2");
  gl_->BindFragDataLocationIndexed(prog_, 0, 0, "o_col");
  gl_->BindFragDataLocationIndexed(prog_, 0, 1, "o_src1");
  gl_->LinkProgram(prog_);
  GLint ok = 0;
  gl_->GetProgramiv(prog_, LINK_STATUS, &ok);
  if (!ok) {
    char log[2048] = {};
    gl_->GetProgramInfoLog(prog_, sizeof log - 1, nullptr, log);
    *why = std::string("program: ") + log;
    return false;
  }
  gl_->DeleteShader(vs);
  gl_->DeleteShader(fs);
  gl_->UseProgram(prog_);
  gl_->Uniform1i(gl_->GetUniformLocation(prog_, "u_tex"), 0);
  gl_->Uniform1i(gl_->GetUniformLocation(prog_, "u_dst"), 1);
  gl_->UniformBlockBinding(prog_, gl_->GetUniformBlockIndex(prog_, "Params"), 0);
  return true;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Page versions

void GlBackend::bump(u64 lo, u64 hi) {
  if (hi <= lo) return;
  const int p0 = static_cast<int>(lo / 8192), p1 = static_cast<int>(std::min<u64>((hi + 8191) / 8192, kPages));
  ++epoch_;
  for (int p = p0; p < p1; ++p) page_ver_[p] = epoch_;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Surfaces

// The framebuffer object with this colour and depth texture (0: none) attached, drawing to the colour attachment or to nothing.
// One framebuffer object per (colour, depth) pair that was drawn to: the batches alternate between the frame and the textures made on the
// GPU, and attaching again each time costs the driver a completeness check. The objects go when a texture does.
void GlBackend::use_fbo(GLuint colour, GLuint depth, bool draw_colour) {
  const auto key = std::make_pair(colour, depth);
  auto it = fbos_.find(key);
  if (it == fbos_.end()) {
    if (fbos_.size() >= 64) drop_fbos();
    FboState f;
    gl_->GenFramebuffers(1, &f.id);
    gl_->BindFramebuffer(FRAMEBUFFER, f.id);
    if (depth) gl_->FramebufferTexture2D(FRAMEBUFFER, DEPTH_ATTACHMENT, TEXTURE_2D, depth, 0);
    if (colour) gl_->FramebufferTexture2D(FRAMEBUFFER, COLOR_ATTACHMENT0, TEXTURE_2D, colour, 0);
    cur_fbo_ = f.id;
    fbo_bound_ = true;
    it = fbos_.emplace(key, f).first;
  }
  FboState& f = it->second;
  if (!fbo_bound_ || cur_fbo_ != f.id) {
    gl_->BindFramebuffer(FRAMEBUFFER, f.id);
    cur_fbo_ = f.id;
    fbo_bound_ = true;
  }
  const int mode = draw_colour ? 1 : 0;
  if (f.mode != mode) {
    const GLenum att = draw_colour ? COLOR_ATTACHMENT0 : NONE_;
    gl_->DrawBuffers(1, &att);
    f.mode = mode;
  }
}

void GlBackend::drop_fbos() {
  for (auto& kv : fbos_) gl_->DeleteFramebuffers(1, &kv.second.id);
  fbos_.clear();
  cur_fbo_ = 0;
  fbo_bound_ = false;
}

void GlBackend::rebuild_aliases() {
  for (auto& a : surfs_) {
    a->alias.clear();
    for (auto& b : surfs_)
      if (a != b && a->lo < b->hi && b->lo < a->hi) a->alias.push_back(b.get());
  }
}

void GlBackend::destroy(Surf* s) {
  n_lost_ += static_cast<u64>(s->ndirty);
  gl_->DeleteTextures(1, &s->tex);
  drop_fbos();
  for (auto it = surfs_.begin(); it != surfs_.end(); ++it)
    if (it->get() == s) { surfs_.erase(it); break; }
}

// The pixels of page (px, py) of the surface, read from local memory (rows or columns beyond the surface are left out).
// Makes the pixels of pages px0..px1 of page rows py0..py1 from local memory: raw words to the memory texture, then a pass that finds each
// pixel's word with the page table (formats it cannot do go through the CPU).
void GlBackend::upload_pages(Surf& s, int px0, int py0, int px1, int py1) {
  ProfScope prof_scope(&prof_, Prof::Upload);
  const int x0 = px0 << s.pw_sh, y0 = py0 << s.ph_sh;
  const int x1 = std::min(s.w, (px1 + 1) << s.pw_sh), y1 = std::min(s.h, (py1 + 1) << s.ph_sh);
  const int w = x1 - x0, h = y1 - y0;
  if (w <= 0 || h <= 0) return;
  if (debug_on() && s.page0 + static_cast<u32>(py0 * s.ppr + px0) <= 119 && s.page0 + static_cast<u32>(py1 * s.ppr + px1) >= 112) std::fprintf(stderr, "[gs-gl] unpack %s bp %u px %d..%d py %d..%d\n", s.depth ? "depth" : "colour", s.bp, px0, px1, py0, py1);
  const bool z16 = s.psm == gsmem::kZ16 || s.psm == gsmem::kZ16S;
  const bool fmt_ok = s.depth ? z16 : (s.psm == gsmem::kCT32 || s.psm == gsmem::kCT24 || s.psm == gsmem::kCT16 || s.psm == gsmem::kCT16S);
  if (!fmt_ok || s.page0 + static_cast<u32>(s.ppr * s.prows) > static_cast<u32>(kPages) || !gpu_memory_) {
    upload_pages_cpu(s, px0, py0, px1, py1);
    return;
  }
  (s.depth ? up_depth_px_ : up_colour_px_) += static_cast<u64>(w) * static_cast<u64>(h);
  ++(s.depth ? up_depth_n_ : up_colour_n_);
  for (int py = py0; py <= py1; ++py) wload(s.page0 + static_cast<u32>(py * s.ppr + px0), s.page0 + static_cast<u32>(py * s.ppr + px1));
  const gsmem::Fmt& f = gsmem::fmt_of(s.psm);
  if (s.depth) {
    use_fbo(0, s.tex, false);
    gl_->Enable(DEPTH_TEST);
    gl_->DepthFunc(ALWAYS);
    gl_->DepthMask(TRUE_);
  } else {
    use_fbo(s.tex, 0, true);
    gl_->Disable(DEPTH_TEST);
    gl_->ColorMask(TRUE_, TRUE_, TRUE_, TRUE_);
  }
  gl_->Disable(BLEND);
  gl_->Viewport(0, 0, s.w, s.h);
  gl_->Enable(SCISSOR_TEST);
  gl_->Scissor(x0, y0, w, h);
  gl_->UseProgram(unpack_prog_);
  gl_->BindVertexArray(pvao_);
  gl_->Uniform4i(up_loc_[3], static_cast<GLint>(s.page0), s.ppr, s.pw_sh, s.ph_sh);
  gl_->Uniform4i(up_loc_[4], s.depth ? 3 : (s.psm == gsmem::kCT32 ? 0 : (s.psm == gsmem::kCT24 ? 1 : 2)), 0, 0, 0);
  gl_->ActiveTexture(TEXTURE0 + 2);
  gl_->BindTexture(TEXTURE_2D, table_texture(f, false));
  gl_->ActiveTexture(TEXTURE0 + 3);
  gl_->BindTexture(TEXTURE_2D, mem_tex_);
  gl_->ActiveTexture(TEXTURE0 + 4);
  gl_->BindTexture(TEXTURE_2D, z16_tex_);
  gl_->DrawArrays(TRIANGLE_STRIP, 0, 4);
  gl_->ActiveTexture(TEXTURE0);
  gl_->UseProgram(prog_);
  gl_->BindVertexArray(vao_);
  ++n_unpacks_;
}

void GlBackend::upload_pages_cpu(Surf& s, int px0, int py0, int px1, int py1) {
  const gsmem::Fmt& f = gsmem::fmt_of(s.psm);
  const int x0 = px0 << s.pw_sh, y0 = py0 << s.ph_sh;
  const int x1 = std::min(s.w, (px1 + 1) << s.pw_sh), y1 = std::min(s.h, (py1 + 1) << s.ph_sh);
  const int w = x1 - x0, h = y1 - y0;
  if (w <= 0 || h <= 0) return;
  for (int py = py0; py <= py1; ++py) wsync(static_cast<u64>(s.page0 + static_cast<u32>(py * s.ppr + px0)) * 8192, static_cast<u64>(s.page0 + static_cast<u32>(py * s.ppr + px1) + 1) * 8192);
  gl_->BindTexture(TEXTURE_2D, s.tex);
  (s.depth ? up_depth_px_ : up_colour_px_) += static_cast<u64>(w) * static_cast<u64>(h);
  ++(s.depth ? up_depth_n_ : up_colour_n_);
  if (!s.depth) {
    scratch_pix_.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
    u32* out = scratch_pix_.data();
    const std::size_t ww = static_cast<std::size_t>(w);
    const u32 ux = static_cast<u32>(x0), uy = static_cast<u32>(y0);
    const u32 ux1 = static_cast<u32>(x1), uy1 = static_cast<u32>(y1);
    if (s.psm == gsmem::kCT32) {
      gsmem::for_each_index(f, s.bp, s.bw, ux, uy, ux1, uy1, [&](u32 x, u32 y, u32 idx) { out[(y - uy) * ww + (x - ux)] = rd32(vram_ + static_cast<std::size_t>(idx) * 4); });
    } else if (s.psm == gsmem::kCT24) {
      gsmem::for_each_index(f, s.bp, s.bw, ux, uy, ux1, uy1,
                            [&](u32 x, u32 y, u32 idx) { out[(y - uy) * ww + (x - ux)] = (rd32(vram_ + static_cast<std::size_t>(idx) * 4) & 0xFFFFFFu) | 0x80000000u; });
    } else {
      gsmem::for_each_index(f, s.bp, s.bw, ux, uy, ux1, uy1, [&](u32 x, u32 y, u32 idx) {
        const u32 v = rd16(vram_ + static_cast<std::size_t>(idx) * 2);
        out[(y - uy) * ww + (x - ux)] = ((v & 31u) << 3) | (((v >> 5) & 31u) << 11) | (((v >> 10) & 31u) << 19) | ((v & 0x8000u) ? 0x80000000u : 0u);
      });
    }
    gl_->TexSubImage2D(TEXTURE_2D, 0, x0, y0, w, h, RGBA, UNSIGNED_BYTE, scratch_pix_.data());
  } else {
    scratch_z_.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
    float* out = scratch_z_.data();
    const std::size_t ww = static_cast<std::size_t>(w);
    const u32 ux = static_cast<u32>(x0), uy = static_cast<u32>(y0);
    const bool z16 = s.psm == gsmem::kZ16 || s.psm == gsmem::kZ16S;
    const double scale = z16 ? 1.0 / 65535.0 : (s.psm == gsmem::kZ24 ? 1.0 / 16777215.0 : 1.0 / 4294967295.0);
    const u32 mask = s.psm == gsmem::kZ24 ? 0xFFFFFFu : 0xFFFFFFFFu;
    gsmem::for_each_index(f, s.bp, s.bw, ux, uy, static_cast<u32>(x1), static_cast<u32>(y1), [&](u32 x, u32 y, u32 idx) {
      const u32 raw = z16 ? rd16(vram_ + static_cast<std::size_t>(idx) * 2) : (rd32(vram_ + static_cast<std::size_t>(idx) * 4) & mask);
      out[(y - uy) * ww + (x - ux)] = static_cast<float>(static_cast<double>(raw) * scale);
    });
    gl_->TexSubImage2D(TEXTURE_2D, 0, x0, y0, w, h, DEPTH_COMPONENT, FLOAT, scratch_z_.data());
  }
}

Surf* GlBackend::surface(bool depth, int psm, u32 bp, u32 bw, int rows) {
  for (auto& up : surfs_) {
    Surf* s = up.get();
    if (s->depth == depth && s->psm == psm && s->bp == bp && s->bw == bw) {
      if (s->h >= rows) return s;
      // taller than it was: written back and made again from memory (rare once the scissor settles)
      wb_why_ = "surface grown";
      pack_pages(*s, 0, kVram);
      destroy(s);
      break;
    }
  }
  const gsmem::Fmt& f = gsmem::fmt_of(psm);
  u64 lo, hi;
  gs_page_range(f, bp, bw, 0, rows - 1, lo, hi);
  // A surface of another shape over the same memory (a whole page or more) is written back and forgotten; partial aliasing is
  // handled page by page (acquire).
  for (std::size_t i = 0; i < surfs_.size();) {
    Surf* o = surfs_[i].get();
    if (o->lo < hi && lo < o->hi && o->bp == bp && (o->psm != psm || o->depth != depth || o->bw != bw)) {
      wb_why_ = "another surface over the same memory";
      pack_pages(*o, 0, kVram);
      destroy(o);
      i = 0;
    } else {
      ++i;
    }
  }
  auto s = std::make_unique<Surf>();
  s->depth = depth;
  s->psm = psm;
  s->bp = bp;
  s->bw = bw;
  s->w = static_cast<int>(bw) * 64;
  s->h = rows;
  s->lo = lo;
  s->hi = hi;
  s->pw_sh = f.pw_sh;
  s->ph_sh = f.ph_sh;
  s->ppr = static_cast<int>(bw);
  s->prows = (rows + (1 << f.ph_sh) - 1) >> f.ph_sh;
  s->page0 = bp / 32;
  s->st.assign(static_cast<std::size_t>(s->ppr) * static_cast<std::size_t>(s->prows), 0);
  gl_->GenTextures(1, &s->tex);
  gl_->BindTexture(TEXTURE_2D, s->tex);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, NEAREST);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, NEAREST);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_S, CLAMP_TO_EDGE);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_T, CLAMP_TO_EDGE);
  gl_->TexImage2D(TEXTURE_2D, 0, depth ? DEPTH_COMPONENT32F : RGBA8, s->w, s->h, 0, depth ? DEPTH_COMPONENT : RGBA, depth ? FLOAT : UNSIGNED_BYTE, nullptr);
  upload_pages(*s, 0, 0, s->ppr - 1, s->prows - 1);
  ++n_surf_new_;
  surfs_.push_back(std::move(s));
  rebuild_aliases();
  return surfs_.back().get();
}

// The page of local memory page number `mp` (8 KiB) as a page of the surface, or -1.
static inline int surf_page(const Surf& s, u32 mp) {
  const u32 rel = mp - s.page0;
  if (mp < s.page0 || rel >= static_cast<u32>(s.ppr) * static_cast<u32>(s.prows)) return -1;
  return static_cast<int>(rel);
}

// Brings pages (px0..px1, py0..py1) of the surface up to date for use: pages another surface over the same memory holds newer data
// for are packed into the memory texture and become stale here (they are made from it just below), stale pages are made from memory.
void GlBackend::acquire(Surf& s, int px0, int py0, int px1, int py1) {
  ProfScope prof_scope(&prof_, Prof::Acquire);
  px0 = std::max(px0, 0); py0 = std::max(py0, 0);
  px1 = std::min(px1, s.ppr - 1); py1 = std::min(py1, s.prows - 1);
  if (px1 < px0 || py1 < py0) return;
  std::vector<Surf*>& others = others_;
  others.clear();
  // Only the surfaces that hold something newer over the pages of this box matter: the memory pages the box spans against those the two share.
  const u64 first = (static_cast<u64>(s.page0) + static_cast<u64>(py0) * static_cast<u64>(s.ppr) + static_cast<u64>(px0)) * 8192;
  const u64 last = (static_cast<u64>(s.page0) + static_cast<u64>(py1) * static_cast<u64>(s.ppr) + static_cast<u64>(px1) + 1) * 8192;
  for (Surf* o : s.alias)
    if (o->ndirty && o->lo < last && first < o->hi) others.push_back(o);
  for (Surf* o : others) {
    for (int py = py0; py <= py1; ++py)
      for (int px = px0; px <= px1;) {
        const u32 mp = s.page0 + static_cast<u32>(py * s.ppr + px);
        const int op = surf_page(*o, mp);
        if (op < 0 || !(o->st[static_cast<std::size_t>(op)] & 1)) { ++px; continue; }
        int e = px;  // a run of pages the other surface holds newer: one pass
        while (e + 1 <= px1) {
          const int oq = surf_page(*o, mp + static_cast<u32>(e + 1 - px));
          if (oq < 0 || !(o->st[static_cast<std::size_t>(oq)] & 1)) break;
          ++e;
        }
        wb_why_ = "another surface over some of the same memory";
        pack_run(*o, mp, mp + static_cast<u32>(e - px));
        for (int k = px; k <= e; ++k) {
          u8& b = s.st[static_cast<std::size_t>(py * s.ppr + k)];
          if (!(b & 1) && !(b & 2)) { b |= 2; ++s.nstale; }
        }
        px = e + 1;
      }
  }
  if (s.nstale == 0) return;
  for (int py = py0; py <= py1; ++py)
    for (int px = px0; px <= px1;) {
      if (!(s.st[static_cast<std::size_t>(py * s.ppr + px)] & 2)) { ++px; continue; }
      int e = px;
      while (e + 1 <= px1 && (s.st[static_cast<std::size_t>(py * s.ppr + e + 1)] & 2)) ++e;
      upload_pages(s, px, py, e, py);
      for (int k = px; k <= e; ++k) {
        s.st[static_cast<std::size_t>(py * s.ppr + k)] &= static_cast<u8>(~2);
        --s.nstale;
      }
      px = e + 1;
    }
}

// Can the page of local memory `mp`, which the surface holds, be packed on the GPU? (A format whose words are made of pixels alone, and
// all of the page's rows inside the picture: a page that is partly outside the surface lacks the pixels of the rest.)
bool GlBackend::page_packable(const Surf& s, u32 mp) {
  const bool ok = s.depth ? (s.psm == gsmem::kZ16 || s.psm == gsmem::kZ16S) : (s.psm == gsmem::kCT32 || s.psm == gsmem::kCT16 || s.psm == gsmem::kCT16S);
  if (!ok || mp >= static_cast<u32>(kPages)) return false;
  const u32 rel = mp - s.page0;
  return (((rel / static_cast<u32>(s.ppr)) + 1) << s.ph_sh) <= static_cast<u32>(s.h);
}

// Memory pages m0..m1 whose words the host texture does not hold yet are sent to it from local memory.
void GlBackend::wload(u32 m0, u32 m1) {
  if (m1 >= static_cast<u32>(kPages)) m1 = kPages - 1;
  gl_->BindTexture(TEXTURE_2D, mem_tex_);
  for (u32 m = m0; m <= m1;) {
    if (wst_[m] != 0) { ++m; continue; }
    u32 e = m;
    while (e + 1 <= m1 && wst_[e + 1] == 0) ++e;
    gl_->TexSubImage2D(TEXTURE_2D, 0, 0, static_cast<GLint>(m * 2), 1024, static_cast<GLsizei>((e - m + 1) * 2), RED_INTEGER, UNSIGNED_INT, vram_ + static_cast<std::size_t>(m) * 8192);
    for (u32 q = m; q <= e; ++q) wst_[q] = 1;
    m = e + 1;
  }
}

// Local memory [lo, hi) is made current from the host texture where that holds newer words (a read-back of raw words, nothing to unswizzle).
void GlBackend::wsync(u64 lo, u64 hi) {
  if (!w_newer_ || hi <= lo) return;
  const u32 p0 = static_cast<u32>(lo / 8192), p1 = static_cast<u32>(std::min<u64>((hi + 8191) / 8192, kPages));
  bool bound = false;
  for (u32 m = p0; m < p1;) {
    if (wst_[m] != 2) { ++m; continue; }
    u32 e = m;
    while (e + 1 < p1 && wst_[e + 1] == 2) ++e;
    if (!bound) {
      flush_batch();
      use_fbo(mem_tex_, 0, true);
      gl_->ReadBuffer(COLOR_ATTACHMENT0);
      bound = true;
    }
    gl_->ReadPixels(0, static_cast<GLint>(m * 2), 1024, static_cast<GLsizei>((e - m + 1) * 2), RED_INTEGER, UNSIGNED_INT, vram_ + static_cast<std::size_t>(m) * 8192);
    ++n_wsyncs_;
    n_wsync_pages_ += e - m + 1;
    for (u32 q = m; q <= e; ++q) wst_[q] = 1;
    w_newer_ -= static_cast<int>(e - m + 1);
    m = e + 1;
  }
}

// Packs the surface's dirty pages of memory pages mpa..mpb (consecutive, all of them dirty) into the memory texture; what the GPU cannot
// pack goes to local memory through the CPU.
void GlBackend::pack_run(Surf& s, u32 mpa, u32 mpb) {
  if (debug_on() && mpa <= 119 && mpb >= 112) std::fprintf(stderr, "[gs-gl] pack %s bp %u pages %u..%u (%s)\n", s.depth ? "depth" : "colour", s.bp, mpa, mpb, wb_why_);
  flush_batch();
  ++wb_cause_[wb_why_];
  for (u32 m = mpa; m <= mpb;) {
    const bool gpu = gpu_memory_ && page_packable(s, m);
    u32 e = m;
    while (e + 1 <= mpb && (gpu_memory_ && page_packable(s, e + 1)) == gpu) ++e;
    if (gpu) {
      const bool z16 = s.depth;
      const gsmem::Fmt& f = gsmem::fmt_of(s.psm);
      use_fbo(mem_tex_, 0, true);
      gl_->Disable(DEPTH_TEST);
      gl_->Disable(BLEND);
      gl_->ColorMask(TRUE_, TRUE_, TRUE_, TRUE_);
      gl_->Viewport(0, 0, 1024, 1024);
      gl_->Enable(SCISSOR_TEST);
      gl_->Scissor(0, static_cast<GLint>(m * 2), 1024, static_cast<GLsizei>((e - m + 1) * 2));
      gl_->UseProgram(pack_prog_);
      gl_->BindVertexArray(pvao_);
      gl_->Uniform4i(pk_loc_[2], static_cast<GLint>(s.page0), s.ppr, s.pw_sh, s.ph_sh);
      gl_->Uniform4i(pk_loc_[3], z16 ? 2 : (s.psm == gsmem::kCT32 ? 0 : 1), f.unit_bits, 0, 0);
      gl_->ActiveTexture(TEXTURE0 + 2);
      gl_->BindTexture(TEXTURE_2D, table_texture(f, true));
      gl_->ActiveTexture(TEXTURE0 + 3);
      gl_->BindTexture(TEXTURE_2D, s.tex);
      gl_->DrawArrays(TRIANGLE_STRIP, 0, 4);
      gl_->ActiveTexture(TEXTURE0);
      gl_->UseProgram(prog_);
      gl_->BindVertexArray(vao_);
      for (u32 q = m; q <= e; ++q) {
        if (wst_[q] != 2) ++w_newer_;
        wst_[q] = 2;
      }
      ++n_packs_;
      n_pack_pages_ += e - m + 1;
    } else {
      for (u32 q = m; q <= e;) {  // by rows of the surface's pages
        const u32 rel = q - s.page0;
        const int py = static_cast<int>(rel / static_cast<u32>(s.ppr)), px = static_cast<int>(rel % static_cast<u32>(s.ppr));
        int ee = px;
        while (ee + 1 < s.ppr && q + static_cast<u32>(ee + 1 - px) <= e) ++ee;
        wsync(static_cast<u64>(q) * 8192, (static_cast<u64>(q) + static_cast<u64>(ee - px) + 1) * 8192);  // the rest of these pages is in local memory
        cpu_writeback_row(s, py, px, ee);
        for (int k = px; k <= ee; ++k) {
          const u32 mp = q + static_cast<u32>(k - px);
          if (mp < static_cast<u32>(kPages)) {
            if (wst_[mp] == 2) --w_newer_;
            wst_[mp] = 0;
          }
        }
        q += static_cast<u32>(ee - px + 1);
      }
    }
    for (u32 q = m; q <= e; ++q) {
      u8& b = s.st[q - s.page0];
      if (b & 1) { b &= static_cast<u8>(~1); --s.ndirty; }
    }
    // The pictures other surfaces hold of these pages (a frame buffer's last rows are the next one's first) are as old as the pages were
    // when they made them: they must be made again before they are drawn into or packed, or their old rows overwrite the new ones.
    for (Surf* o : s.alias)
      for (u32 q = m; q <= e; ++q) {
        const int pi = surf_page(*o, q);
        if (pi < 0) continue;
        u8& b = o->st[static_cast<std::size_t>(pi)];
        if (!(b & 1) && !(b & 2)) { b |= 2; ++o->nstale; }
      }
    m = e + 1;
  }
}

// The dirty pages of the surface that touch bytes [lo, hi) of local memory are packed into the memory texture.
void GlBackend::pack_pages(Surf& s, u64 lo, u64 hi) {
  if (s.ndirty == 0) return;
  for (int py = 0; py < s.prows && s.ndirty; ++py)
    for (int px = 0; px < s.ppr;) {
      const int pi = py * s.ppr + px;
      auto want = [&](int i) {
        const u64 mb = static_cast<u64>(s.page0 + static_cast<u32>(i)) * 8192;
        return (s.st[static_cast<std::size_t>(i)] & 1) && mb < hi && lo < mb + 8192;
      };
      if (!want(pi)) { ++px; continue; }
      int e = px;
      while (e + 1 < s.ppr && want(pi + (e + 1 - px))) ++e;
      pack_run(s, s.page0 + static_cast<u32>(pi), s.page0 + static_cast<u32>(pi + (e - px)));
      px = e + 1;
    }
}

// Makes local memory [lo, hi) current from the surface s: its dirty pages there are packed and read back.
void GlBackend::writeback_range(Surf& s, u64 lo, u64 hi) {
  ProfScope prof_scope(&prof_, Prof::Writeback);
  pack_pages(s, lo, hi);
  wsync(lo, hi);
}

// The pages of the surface (one row of pages, px..e) read back through the CPU: the pixels are unswizzled one by one.
void GlBackend::cpu_writeback_row(Surf& s, int py, int px, int e) {
  ++n_cpu_wb_;
  if (!s.depth) {
    use_fbo(s.tex, 0, true);
    gl_->ReadBuffer(COLOR_ATTACHMENT0);
  } else {
    use_fbo(0, s.tex, false);
    gl_->ReadBuffer(NONE_);
  }
  const bool z16 = s.psm == gsmem::kZ16 || s.psm == gsmem::kZ16S;
  const double zscale = z16 ? 65535.0 : (s.psm == gsmem::kZ24 ? 16777215.0 : 4294967295.0);
  {
  const int x0 = px << s.pw_sh, y0 = py << s.ph_sh;
  const int x1 = std::min(s.w, (e + 1) << s.pw_sh), y1 = std::min(s.h, (py + 1) << s.ph_sh);
  const int w = x1 - x0, h = y1 - y0;
  if (w > 0 && h > 0) {
    ++n_writebacks_;
    wb_pixels_ += static_cast<u64>(w) * static_cast<u64>(h);
    if (!s.depth) {
      scratch_pix_.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
      gl_->ReadPixels(x0, y0, w, h, RGBA, UNSIGNED_BYTE, scratch_pix_.data());
      const gsmem::Fmt& fm = gsmem::fmt_of(s.psm);
      const u32* in = scratch_pix_.data();
      const std::size_t ww = static_cast<std::size_t>(w);
      const u32 ux = static_cast<u32>(x0), uy = static_cast<u32>(y0), ux1 = static_cast<u32>(x1), uy1 = static_cast<u32>(y1);
      if (s.psm == gsmem::kCT32) {
        gsmem::for_each_index(fm, s.bp, s.bw, ux, uy, ux1, uy1, [&](u32 x, u32 y, u32 idx) { std::memcpy(vram_ + static_cast<std::size_t>(idx) * 4, &in[(y - uy) * ww + (x - ux)], 4); });
      } else if (s.psm == gsmem::kCT24) {  // the top byte of the word stays
        gsmem::for_each_index(fm, s.bp, s.bw, ux, uy, ux1, uy1, [&](u32 x, u32 y, u32 idx) {
          u32 old = rd32(vram_ + static_cast<std::size_t>(idx) * 4);
          old = (old & 0xFF000000u) | (in[(y - uy) * ww + (x - ux)] & 0xFFFFFFu);
          std::memcpy(vram_ + static_cast<std::size_t>(idx) * 4, &old, 4);
        });
      } else {
        gsmem::for_each_index(fm, s.bp, s.bw, ux, uy, ux1, uy1, [&](u32 x, u32 y, u32 idx) {
          const u32 p = in[(y - uy) * ww + (x - ux)];
          const std::uint16_t raw = static_cast<std::uint16_t>(((p & 0xFF) >> 3) | ((((p >> 8) & 0xFF) >> 3) << 5) | ((((p >> 16) & 0xFF) >> 3) << 10) | ((p >> 31) << 15));
          std::memcpy(vram_ + static_cast<std::size_t>(idx) * 2, &raw, 2);
        });
      }
    } else {
      scratch_z_.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
      gl_->ReadPixels(x0, y0, w, h, DEPTH_COMPONENT, FLOAT, scratch_z_.data());
      const gsmem::Fmt& fm = gsmem::fmt_of(s.psm);
      const float* in = scratch_z_.data();
      const std::size_t ww = static_cast<std::size_t>(w);
      const u32 ux = static_cast<u32>(x0), uy = static_cast<u32>(y0), ux1 = static_cast<u32>(x1), uy1 = static_cast<u32>(y1);
      gsmem::for_each_index(fm, s.bp, s.bw, ux, uy, ux1, uy1, [&](u32 x, u32 y, u32 idx) {
        const double zf = in[(y - uy) * ww + (x - ux)];
        const double zz = std::floor(zf * zscale + 0.5);
        const u32 raw = zz <= 0 ? 0u : (zz >= zscale ? static_cast<u32>(zscale) : static_cast<u32>(zz));
        if (z16) {
          const std::uint16_t r16 = static_cast<std::uint16_t>(raw);
          std::memcpy(vram_ + static_cast<std::size_t>(idx) * 2, &r16, 2);
        } else if (s.psm == gsmem::kZ24) {
          u32 old = rd32(vram_ + static_cast<std::size_t>(idx) * 4);
          old = (old & 0xFF000000u) | (raw & 0xFFFFFFu);
          std::memcpy(vram_ + static_cast<std::size_t>(idx) * 4, &old, 4);
        } else {
          std::memcpy(vram_ + static_cast<std::size_t>(idx) * 4, &raw, 4);
        }
      });
    }
  }
  }
}

bool GlBackend::build_texture_program(std::string* why) {
  auto compile = [&](GLenum type, const char* src) -> GLuint {
    GLuint s = gl_->CreateShader(type);
    gl_->ShaderSource(s, 1, &src, nullptr);
    gl_->CompileShader(s);
    GLint ok = 0;
    gl_->GetShaderiv(s, COMPILE_STATUS, &ok);
    if (!ok) {
      char log[2048] = {};
      gl_->GetShaderInfoLog(s, sizeof log - 1, nullptr, log);
      *why = std::string("texture pass ") + (type == VERTEX_SHADER ? "vertex" : "fragment") + " shader: " + log;
      return 0;
    }
    return s;
  };
  GLuint vs = compile(VERTEX_SHADER, kPresentVertex), fs = vs ? compile(FRAGMENT_SHADER, kTexDecodeFragment) : 0;
  if (!vs || !fs) return false;
  rprog_ = gl_->CreateProgram();
  gl_->AttachShader(rprog_, vs);
  gl_->AttachShader(rprog_, fs);
  gl_->LinkProgram(rprog_);
  GLint ok = 0;
  gl_->GetProgramiv(rprog_, LINK_STATUS, &ok);
  if (!ok) {
    char log[2048] = {};
    gl_->GetProgramInfoLog(rprog_, sizeof log - 1, nullptr, log);
    *why = std::string("texture pass program: ") + log;
    return false;
  }
  gl_->DeleteShader(vs);
  gl_->DeleteShader(fs);
  static const char* const names[6] = {"u_fwd", "u_mem", "u_clut", "a0", "a1", "a2"};
  for (int i = 0; i < 6; ++i) rloc_[i] = gl_->GetUniformLocation(rprog_, names[i]);
  gl_->UseProgram(rprog_);
  gl_->Uniform1i(rloc_[0], 2);  // texture units: 0 and 1 belong to the drawing shader's texture and frame copy
  gl_->Uniform1i(rloc_[1], 3);
  gl_->Uniform1i(rloc_[2], 4);
  gl_->UseProgram(prog_);
  gl_->GenTextures(1, &clut_tex_);
  gl_->BindTexture(TEXTURE_2D, clut_tex_);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, NEAREST);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, NEAREST);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_S, CLAMP_TO_EDGE);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_T, CLAMP_TO_EDGE);
  gl_->TexImage2D(TEXTURE_2D, 0, RGBA8, 512, 1, 0, RGBA, UNSIGNED_BYTE, nullptr);
  return true;
}

bool GlBackend::build_memory_programs(std::string* why) {
  auto build = [&](const char* fragment, GLuint* prog, const char* what) -> bool {
    auto compile = [&](GLenum type, const char* src) -> GLuint {
      GLuint sh = gl_->CreateShader(type);
      gl_->ShaderSource(sh, 1, &src, nullptr);
      gl_->CompileShader(sh);
      GLint ok = 0;
      gl_->GetShaderiv(sh, COMPILE_STATUS, &ok);
      if (!ok) {
        char log[2048] = {};
        gl_->GetShaderInfoLog(sh, sizeof log - 1, nullptr, log);
        *why = std::string(what) + (type == VERTEX_SHADER ? " vertex" : " fragment") + " shader: " + log;
        return 0;
      }
      return sh;
    };
    GLuint vs = compile(VERTEX_SHADER, kPresentVertex), fs = vs ? compile(FRAGMENT_SHADER, fragment) : 0;
    if (!vs || !fs) return false;
    *prog = gl_->CreateProgram();
    gl_->AttachShader(*prog, vs);
    gl_->AttachShader(*prog, fs);
    gl_->LinkProgram(*prog);
    GLint ok = 0;
    gl_->GetProgramiv(*prog, LINK_STATUS, &ok);
    if (!ok) {
      char log[2048] = {};
      gl_->GetProgramInfoLog(*prog, sizeof log - 1, nullptr, log);
      *why = std::string(what) + " program: " + log;
      return false;
    }
    gl_->DeleteShader(vs);
    gl_->DeleteShader(fs);
    return true;
  };
  if (!build(kPackFragment, &pack_prog_, "memory pack") || !build(kUnpackFragment, &unpack_prog_, "memory unpack")) return false;
  static const char* const pk[4] = {"u_inv", "u_src", "b0", "b1"};
  static const char* const up[5] = {"u_fwd", "u_mem", "u_z16", "s0", "s1"};
  for (int i = 0; i < 4; ++i) pk_loc_[i] = gl_->GetUniformLocation(pack_prog_, pk[i]);
  for (int i = 0; i < 5; ++i) up_loc_[i] = gl_->GetUniformLocation(unpack_prog_, up[i]);
  gl_->UseProgram(pack_prog_);
  gl_->Uniform1i(pk_loc_[0], 2);  // texture units: 0 and 1 belong to the drawing shader's texture and frame copy
  gl_->Uniform1i(pk_loc_[1], 3);
  gl_->UseProgram(unpack_prog_);
  gl_->Uniform1i(up_loc_[0], 2);
  gl_->Uniform1i(up_loc_[1], 3);
  gl_->Uniform1i(up_loc_[2], 4);
  gl_->UseProgram(prog_);
  auto nearest = [&]() {
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, NEAREST);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, NEAREST);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_S, CLAMP_TO_EDGE);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_T, CLAMP_TO_EDGE);
  };
  gl_->GenTextures(1, &mem_tex_);
  gl_->BindTexture(TEXTURE_2D, mem_tex_);
  nearest();
  gl_->TexImage2D(TEXTURE_2D, 0, R32UI, 1024, 1024, 0, RED_INTEGER, UNSIGNED_INT, nullptr);
  // the depth of every 16 bit value, as the host computes it for the vertices and for the CPU uploads (double, then float)
  std::vector<float> z(65536);
  for (std::size_t i = 0; i < z.size(); ++i) z[i] = static_cast<float>(static_cast<double>(i) * (1.0 / 65535.0));
  gl_->GenTextures(1, &z16_tex_);
  gl_->BindTexture(TEXTURE_2D, z16_tex_);
  nearest();
  gl_->TexImage2D(TEXTURE_2D, 0, R32F, 256, 256, 0, RED, FLOAT, z.data());
  return true;
}

// The page table of a format as an integer texture of one page (pw x ph): forward, the unit offset of the pixel (x, y); inverse, indexed by
// a unit offset (x = low bits, y = high bits), the pixel (y << pw | x) that holds it.
GLuint GlBackend::table_texture(const gsmem::Fmt& f, bool inverse) {
  auto& cache = inverse ? inv_tabs_ : fwd_tabs_;
  const auto it = cache.find(&f);
  if (it != cache.end()) return it->second;
  const int w = 1 << f.pw_sh, h = 1 << f.ph_sh;
  std::vector<std::uint16_t> tab(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
  for (int i = 0; i < w * h; ++i) {
    if (!inverse) tab[static_cast<std::size_t>(i)] = f.pix[i];
    else tab[f.pix[i]] = static_cast<std::uint16_t>(i);
  }
  GLuint id = 0;
  gl_->GenTextures(1, &id);
  gl_->BindTexture(TEXTURE_2D, id);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, NEAREST);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, NEAREST);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_S, CLAMP_TO_EDGE);
  gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_T, CLAMP_TO_EDGE);
  gl_->PixelStorei(UNPACK_ALIGNMENT, 2);
  gl_->TexImage2D(TEXTURE_2D, 0, R16UI, w, h, 0, RED_INTEGER, UNSIGNED_SHORT, tab.data());
  gl_->PixelStorei(UNPACK_ALIGNMENT, 4);
  cache[&f] = id;
  return id;
}

// The texels of d's texture are made into `dst` (an RGBA8 texture of the texture's size) from the memory texture, which holds the words of
// every page the texture lives on.
void GlBackend::decode_pass(GLuint dst, const GsDraw& d) {
  ProfScope prof_scope(&prof_, Prof::GpuDecode);
  const gsmem::Fmt& tf = *d.tfmt;
  int kind;
  switch (d.tpsm) {
    case gsmem::kCT32: kind = 0; break;
    case gsmem::kCT24: kind = 1; break;
    case gsmem::kCT16: case gsmem::kCT16S: kind = 2; break;
    case gsmem::kT8: kind = 3; break;
    case gsmem::kT4: kind = 4; break;
    case gsmem::kT8H: kind = 5; break;
    case gsmem::kT4HL: kind = 6; break;
    default: kind = 7; break;
  }
  use_fbo(dst, 0, true);
  gl_->Disable(SCISSOR_TEST);
  gl_->Disable(DEPTH_TEST);
  gl_->Disable(BLEND);
  gl_->ColorMask(TRUE_, TRUE_, TRUE_, TRUE_);
  gl_->Viewport(0, 0, d.tw, d.th);
  gl_->UseProgram(rprog_);
  gl_->BindVertexArray(pvao_);
  const u32 ppr_t = tf.wide ? ((d.tbw + 1) >> 1) : d.tbw;
  gl_->Uniform4i(rloc_[3], static_cast<GLint>(d.tbp), static_cast<GLint>(ppr_t ? ppr_t : 1), tf.pw_sh, tf.ph_sh);
  gl_->Uniform4i(rloc_[4], tf.upb, tf.unit_bits, kind, static_cast<GLint>(d.csa));
  gl_->Uniform4i(rloc_[5], static_cast<GLint>(tf.cap_mask), static_cast<GLint>(d.ta0), static_cast<GLint>(d.ta1), d.aem ? 1 : 0);
  gl_->ActiveTexture(TEXTURE0 + 2);
  gl_->BindTexture(TEXTURE_2D, table_texture(tf, false));
  gl_->ActiveTexture(TEXTURE0 + 3);
  gl_->BindTexture(TEXTURE_2D, mem_tex_);
  gl_->ActiveTexture(TEXTURE0 + 4);
  gl_->BindTexture(TEXTURE_2D, clut_tex_);
  if (kind >= 3) gl_->TexSubImage2D(TEXTURE_2D, 0, 0, 0, 512, 1, RGBA, UNSIGNED_BYTE, d.clut);
  gl_->DrawArrays(TRIANGLE_STRIP, 0, 4);
  gl_->ActiveTexture(TEXTURE0);
  gl_->UseProgram(prog_);
  gl_->BindVertexArray(vao_);
  gl_->Enable(SCISSOR_TEST);
  ++n_tex_gpu_;
}

void GlBackend::sync_dirty(u64 lo, u64 hi) {
  for (auto& up : surfs_)
    if (up->ndirty && up->lo < hi && lo < up->hi) pack_pages(*up, lo, hi);
  wsync(lo, hi);
}

void GlBackend::read_memory(u32 lo, u32 hi) {
  flush_batch();
  wb_why_ = "read by the software rasterizer, a transfer or the display";
  sync_dirty(lo, hi);
}

// Local memory [lo, hi) changed: the surfaces' pages over it are out of date (and any newer data they held there is gone).
void GlBackend::write_memory(u32 lo, u32 hi) {
  flush_batch();
  bump(lo, hi);
  {
    const u32 p0 = lo / 8192, p1 = std::min<u32>((hi + 8191) / 8192, kPages);
    for (u32 m = p0; m < p1; ++m) {
      if (wst_[m] == 2) --w_newer_;
      wst_[m] = 0;
    }
  }
  for (auto& up : surfs_) {
    Surf& s = *up;
    if (!(s.lo < hi && lo < s.hi)) continue;
    const u32 m0 = lo / 8192, m1 = (hi + 8191) / 8192;
    for (u32 mp = std::max(m0, s.page0); mp < m1; ++mp) {
      const int pi = surf_page(s, mp);
      if (pi < 0) { if (mp >= s.page0 + static_cast<u32>(s.ppr * s.prows)) break; continue; }
      u8& b = s.st[static_cast<std::size_t>(pi)];
      if (b & 1) { --s.ndirty; ++n_lost_; }
      if (!(b & 2)) ++s.nstale;
      b = 2;
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Textures

void GlBackend::decode_texture(const GsDraw& d, std::vector<u32>& out) {
  ProfScope prof_scope(&prof_, Prof::Decode);
  const int w = d.tw, h = d.th;
  out.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
  const gsmem::Fmt& f = *d.tfmt;
  u32* o = out.data();
  const std::size_t ww = static_cast<std::size_t>(w);
  const u32 uw = static_cast<u32>(w), uh = static_cast<u32>(h);
  const u8* v8 = vram_;
  const u32* clut = d.clut;
  // one loop per format: the page walk calls the lambda for every texel, so a switch inside it would be taken per texel
  const auto each = [&](auto&& fn) { gsmem::for_each_index(f, d.tbp, d.tbw, 0, 0, uw, uh, fn); };
  switch (d.tpsm) {
    case gsmem::kCT32: case gsmem::kZ32: each([&](u32 x, u32 y, u32 idx) { o[y * ww + x] = rd32(v8 + static_cast<std::size_t>(idx) * 4); }); break;
    case gsmem::kCT24: case gsmem::kZ24:
      each([&](u32 x, u32 y, u32 idx) {
        const u32 v = rd32(v8 + static_cast<std::size_t>(idx) * 4);
        const u32 a = (d.aem && (v & 0xFFFFFF) == 0) ? 0 : d.ta0;
        o[y * ww + x] = (v & 0xFFFFFFu) | (a << 24);
      });
      break;
    case gsmem::kCT16: case gsmem::kCT16S: case gsmem::kZ16: case gsmem::kZ16S:
      each([&](u32 x, u32 y, u32 idx) {
        const u32 v = rd16(v8 + static_cast<std::size_t>(idx) * 2);
        const u32 a = (d.aem && (v & 0x7FFF) == 0) ? 0 : ((v & 0x8000) ? d.ta1 : d.ta0);
        o[y * ww + x] = ((v & 31u) << 3) | (((v >> 5) & 31u) << 11) | (((v >> 10) & 31u) << 19) | (a << 24);
      });
      break;
    case gsmem::kT8: each([&](u32 x, u32 y, u32 idx) { o[y * ww + x] = clut[v8[idx]]; }); break;
    case gsmem::kT4: {
      const u32 base = d.csa * 16;
      each([&](u32 x, u32 y, u32 idx) { o[y * ww + x] = clut[(base + ((v8[idx >> 1] >> ((idx & 1) * 4)) & 0xF)) & 0x1FF]; });
      break;
    }
    case gsmem::kT8H: each([&](u32 x, u32 y, u32 idx) { o[y * ww + x] = clut[rd32(v8 + static_cast<std::size_t>(idx) * 4) >> 24]; }); break;
    case gsmem::kT4HL: {
      const u32 base = d.csa * 16;
      each([&](u32 x, u32 y, u32 idx) { o[y * ww + x] = clut[(base + ((rd32(v8 + static_cast<std::size_t>(idx) * 4) >> 24) & 0xF)) & 0x1FF]; });
      break;
    }
    case gsmem::kT4HH: {
      const u32 base = d.csa * 16;
      each([&](u32 x, u32 y, u32 idx) { o[y * ww + x] = clut[(base + (rd32(v8 + static_cast<std::size_t>(idx) * 4) >> 28)) & 0x1FF]; });
      break;
    }
    default: std::fill(out.begin(), out.end(), 0u); break;
  }
}

GLuint GlBackend::texture(const GsDraw& d, bool* feedback) {
  ProfScope prof_scope(&prof_, Prof::Texture);
  *feedback = false;
  tex_lo_ = tex_hi_ = 0;
  const int th = (d.wmt == 3 || d.wms == 3) ? 1024 : d.th;
  // A host surface of the same geometry is the texture itself (the texels the wrap modes can reach must lie inside it). When it is the
  // frame being drawn the caller samples a copy of it.
  const int max_col = d.wms == 2 ? d.maxu : (d.wms <= 1 ? d.tw - 1 : 1023), max_row = d.wmt == 2 ? d.maxv : (d.wmt <= 1 ? d.th - 1 : 1023);
  if (d.tpsm == gsmem::kCT32) {
    for (auto& up : surfs_) {
      Surf* s = up.get();
      if (!s->depth && s->psm == gsmem::kCT32 && s->bp == d.tbp && s->bw == d.tbw && (s == cur_c_ || (max_col < s->w && max_row < s->h))) {
        acquire_all(*s);
        if (s == cur_c_) {
          // The frame being drawn: the primitive samples what the frame holds, not what local memory held when a texture was decoded
          // (the primitives of one fan or one glow pass read what the one before wrote). The texels it reaches are checked per primitive.
          *feedback = true;
          fb_cols_ = std::min(max_col + 1, s->w);
          fb_rows_ = std::min(max_row + 1, s->h);
          return 0;
        }
        ++n_tex_surf_;
        return s->tex;
      }
    }
  }
  u64 lo, hi;
  gs_page_range(*d.tfmt, d.tbp, d.tbw, 0, th - 1, lo, hi);
  tex_lo_ = lo;
  tex_hi_ = hi;
  const bool indexed = d.tpsm == gsmem::kT8 || d.tpsm == gsmem::kT4 || d.tpsm == gsmem::kT8H || d.tpsm == gsmem::kT4HL || d.tpsm == gsmem::kT4HH;
  TexKey key;
  std::memset(&key, 0, sizeof key);
  key.tbp = d.tbp; key.tbw = d.tbw; key.psm = static_cast<u32>(d.tpsm); key.tw = static_cast<u32>(d.tw); key.th = static_cast<u32>(d.th);
  key.csa = (d.tpsm == gsmem::kT8 || d.tpsm == gsmem::kT8H) ? 0 : d.csa;
  if (!indexed) { key.ta0 = d.ta0; key.ta1 = d.ta1; key.aem = d.aem; }
  if (indexed) {
    if (d.clut_gen != clut_gen_seen_) {
      u64 h = 14695981039346656037ull;
      for (int i = 0; i < 512; ++i) h = (h ^ d.clut[i]) * 1099511628211ull;
      clut_hash_ = h;
      clut_gen_seen_ = d.clut_gen;
    }
    key.clut = clut_hash_;
  }
  const int p0 = static_cast<int>(lo / 8192), p1 = static_cast<int>(std::min<u64>((hi + 8191) / 8192, kPages));
  u64 newest = 0;
  for (int p = p0; p < p1; ++p) newest = std::max(newest, page_ver_[p]);
  auto it = texs_.find(key);
  if (it != texs_.end() && it->second.stamp >= newest) {
    it->second.used = ++tick_;
    ++n_tex_hit_;
    return it->second.id;
  }
  wb_why_ = "texture decoded from memory";
  if (debug_on()) {
    static int shown = 0;
    for (auto& up : surfs_)
      if (up->ndirty && up->lo < hi && lo < up->hi && shown < 14) {
        ++shown;
        std::fprintf(stderr, "[gs-gl] texture psm %02x bp %u bw %u %dx%d wrap %d,%d region %d-%d,%d-%d overlaps dirty surface %s psm %02x bp %u bw %u %dx%d\n", d.tpsm, d.tbp, d.tbw, d.tw, d.th, d.wms, d.wmt, d.minu, d.maxu, d.minv, d.maxv,
                     up->depth ? "depth" : "colour", up->psm, up->bp, up->bw, up->w, up->h);
      }
  }
  Tex& t = texs_[key];
  const bool fresh = !t.id;
  if (fresh) {
    gl_->GenTextures(1, &t.id);
    gl_->BindTexture(TEXTURE_2D, t.id);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, NEAREST);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, NEAREST);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_S, CLAMP_TO_EDGE);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_T, CLAMP_TO_EDGE);
  }
  // The words the texels live in: exactly the pages the texture's rows occupy.
  u64 tlo, thi;
  gs_page_range(*d.tfmt, d.tbp, d.tbw, 0, d.th - 1, tlo, thi);
  const bool on_gpu = gpu_memory_ && gpu_textures_ && d.tpsm != gsmem::kZ32 && d.tpsm != gsmem::kZ24 && d.tpsm != gsmem::kZ16 && d.tpsm != gsmem::kZ16S && thi <= kVram;
  if (on_gpu) {
    // surfaces that are newer than local memory over those pages are packed into the memory texture, the rest of the pages are sent to it
    for (auto& up : surfs_)
      if (up->ndirty && up->lo < thi && tlo < up->hi) pack_pages(*up, tlo, thi);
    wload(static_cast<u32>(tlo / 8192), static_cast<u32>((thi - 1) / 8192));
    gl_->BindTexture(TEXTURE_2D, t.id);
    if (fresh || t.w != d.tw || t.h != d.th) gl_->TexImage2D(TEXTURE_2D, 0, RGBA8, d.tw, d.th, 0, RGBA, UNSIGNED_BYTE, nullptr);
    decode_pass(t.id, d);
  } else {
    for (auto& up : surfs_)
      if (up->ndirty && up->lo < hi && lo < up->hi) writeback_range(*up, lo, hi);
    std::vector<u32>& pix = tex_pix_;
    wsync(lo, hi);
    decode_texture(d, pix);
    gl_->BindTexture(TEXTURE_2D, t.id);
    if (fresh || t.w != d.tw || t.h != d.th) gl_->TexImage2D(TEXTURE_2D, 0, RGBA8, d.tw, d.th, 0, RGBA, UNSIGNED_BYTE, pix.data());
    else gl_->TexSubImage2D(TEXTURE_2D, 0, 0, 0, d.tw, d.th, RGBA, UNSIGNED_BYTE, pix.data());
  }
  t.w = d.tw; t.h = d.th; t.page_lo = p0; t.page_hi = p1; t.stamp = epoch_; t.used = ++tick_;
  ++n_tex_up_;
  // Keep the cache bounded.
  if (texs_.size() > 1500) {
    std::vector<std::map<TexKey, Tex>::iterator> order;
    for (auto i2 = texs_.begin(); i2 != texs_.end(); ++i2) order.push_back(i2);
    std::sort(order.begin(), order.end(), [](auto a, auto b) { return a->second.used < b->second.used; });
    for (std::size_t i = 0; i < order.size() / 2; ++i) {
      if (order[i]->second.id == t.id) continue;
      gl_->DeleteTextures(1, &order[i]->second.id);
      drop_fbos();
      texs_.erase(order[i]);
    }
    return t.id;  // t is still valid: it is the newest and was skipped
  }
  return t.id;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Drawing

void GlBackend::apply_blend(const GsDraw& d, bool abe) {
  if (!abe || shader_blend(d)) {
    gl_->Disable(BLEND);
    return;
  }
  // value = (A - B) * C + D per colour; coefficient of Cs = (ds, as - bs) as (k, m): k + m*C, likewise Cd.
  const int as = d.ba == 0, ad = d.ba == 1, bs = d.bb == 0, bd = d.bb == 1, ds = d.bd == 0, dd = d.bd == 1;
  int ks = ds, ms = as - bs, kd = dd, md = ad - bd;
  const bool ct24 = d.fpsm == gsmem::kCT24;
  GLenum cfac, icfac;
  if (d.bc == 0) { cfac = SRC1_ALPHA; icfac = ONE_MINUS_SRC1_ALPHA; }
  else { cfac = CONSTANT_ALPHA; icfac = ONE_MINUS_CONSTANT_ALPHA; }
  if (d.bc == 1 && ct24) gl_->BlendColor(0, 0, 0, 1.0f);
  else if (d.bc == 2) gl_->BlendColor(0, 0, 0, static_cast<float>(d.fix) / 128.0f);
  auto factor = [&](int k, int m, bool* ok) -> GLenum {
    if (k == 0 && m == 0) return ZERO;
    if (k == 1 && m == 0) return ONE;
    if (k == 0 && m == 1) return cfac;
    if (k == 1 && m == -1) return icfac;
    *ok = false;
    return ZERO;
  };
  bool ok = true;
  GLenum eq = FUNC_ADD, fs, fd;
  if (md == -1 && kd == 0) {           // subtract C * Cd
    eq = FUNC_SUBTRACT; fs = factor(ks, ms, &ok); fd = cfac;
  } else if (ms == -1 && ks == 0) {    // Cd * f - C * Cs
    eq = FUNC_REVERSE_SUBTRACT; fs = cfac; fd = factor(kd, md, &ok);
  } else {
    fs = factor(ks, ms, &ok); fd = factor(kd, md, &ok);
  }
  (void)ok;  // checked before the draw
  gl_->Enable(BLEND);
  gl_->BlendEquationSeparate(eq, FUNC_ADD);
  gl_->BlendFuncSeparate(fs, fd, ONE, ZERO);
}

bool blend_supported(const GsDraw& d) {
  const int as = d.ba == 0, ad = d.ba == 1, bs = d.bb == 0, bd = d.bb == 1, ds = d.bd == 0, dd = d.bd == 1;
  if (d.ba == 3 || d.bb == 3 || d.bd == 3) return false;
  const int ks = ds, ms = as - bs, kd = dd, md = ad - bd;
  auto in_set = [](int k, int m) { return (k == 0 && m == 0) || (k == 1 && m == 0) || (k == 0 && m == 1) || (k == 1 && m == -1); };
  if (md == -1 && kd == 0) return in_set(ks, ms);
  if (ms == -1 && ks == 0) return in_set(kd, md);
  return in_set(ks, ms) && in_set(kd, md);
}

// Two draws that need the same host state (the primitive type and the key, which counts register writes, do not matter: games rewrite
// registers with the values they already hold). The CLUT counts only for indexed textures, by contents.
bool same_state(const GsDraw& a, const GsDraw& b) {
#define SAME(f) (a.f == b.f)
  if (!(SAME(iip) && SAME(tme) && SAME(fge) && SAME(abe) && SAME(fst) && SAME(sx0) && SAME(sx1) && SAME(sy0) && SAME(sy1) && SAME(ofx) && SAME(ofy) &&
        SAME(fpsm) && SAME(fbp) && SAME(fbw) && SAME(fbmsk) && SAME(fba) && SAME(zpsm) && SAME(ztst) && SAME(zbp) && SAME(zmsk) && SAME(ate) && SAME(atst) &&
        SAME(afail) && SAME(aref) && SAME(date) && SAME(ba) && SAME(bb) && SAME(bc) && SAME(bd) && SAME(fix) && SAME(pabe) && SAME(colclamp) && SAME(fogr) &&
        SAME(fogg) && SAME(fogb) && SAME(dthe)))
    return false;
  if (!a.tme) return true;
  if (!(SAME(tpsm) && SAME(tbp) && SAME(tbw) && SAME(csa) && SAME(tw) && SAME(th) && SAME(tcc) && SAME(tfx) && SAME(wms) && SAME(wmt) && SAME(minu) &&
        SAME(maxu) && SAME(minv) && SAME(maxv) && SAME(mag_lin) && SAME(min_lin) && SAME(lcm) && SAME(lod_l) && SAME(lod_k) && SAME(ta0) && SAME(ta1) && SAME(aem)))
    return false;
#undef SAME
  const bool indexed = a.tpsm == gsmem::kT8 || a.tpsm == gsmem::kT4 || a.tpsm == gsmem::kT8H || a.tpsm == gsmem::kT4HL || a.tpsm == gsmem::kT4HH;
  if (!indexed || a.clut_gen == b.clut_gen) return true;
  return std::memcmp(a.clut, b.clut, 512 * sizeof(u32)) == 0;
}

bool GlBackend::draw(const GsDraw& d0, const GsVtx* v, int n) {
  ProfScope prof_scope(&prof_, Prof::Draw);
  // AFAIL = FB_ONLY with the depth buffer write masked: a pixel that fails the alpha test updates the frame buffer (and, with the mask,
  // nothing else), exactly as one that passes does, and the depth test gates both alike. The test changes nothing: draw it without.
  // (The title's decals and the courtyard's shadows are drawn this way; refusing them sent every such primitive through the software
  // rasterizer and made the frame and depth pages travel to the CPU and back.)
  GsDraw relaxed;
  const GsDraw* pd = &d0;
  if (d0.ate && d0.afail == 1 && d0.atst != 1 && d0.zmsk) {
    relaxed = d0;
    relaxed.ate = false;
    pd = &relaxed;
  }
  const GsDraw& d = *pd;
  if (const char* want = debug_on() ? std::getenv("PS2RT_GL_PRINT_DRAW") : nullptr) {
    if (n_draws_ == std::strtoull(want, nullptr, 0))
      std::fprintf(stderr, "[gs-gl] draw %llu: type %d n %d iip %d tme %d fge %d abe %d fst %d scissor %d..%d x %d..%d ofs %d,%d fpsm %02x fbp %u fbw %u fbmsk %08x zpsm %02x zbp %u ztst %d zmsk %d ate %d atst %d afail %d aref %u ba %d bb %d bc %d bd %d fix %d tpsm %02x tbp %u tbw %u tw %d th %d tcc %d tfx %d wms %d wmt %d mag %d min %d v0 (%d,%d,z %u) v1 (%d,%d)%s\n",
                   static_cast<unsigned long long>(n_draws_), d.type, n, d.iip, d.tme, d.fge, d.abe, d.fst, d.sy0, d.sy1, d.sx0, d.sx1, d.ofx, d.ofy, d.fpsm, d.fbp, d.fbw, d.fbmsk, d.zpsm, d.zbp, d.ztst, d.zmsk, d.ate, d.atst, d.afail, d.aref, d.ba, d.bb, d.bc, d.bd, d.fix, d.tpsm, d.tbp, d.tbw, d.tw, d.th, d.tcc, d.tfx, d.wms, d.wmt, d.mag_lin, d.min_lin,
                   v[0].x, v[0].y, v[0].z, n > 1 ? v[1].x : 0, n > 1 ? v[1].y : 0, n > 2 ? "" : "");
  }
  if (debug_on() && std::getenv("PS2RT_GL_SPRITES") && d.type == 6 && d.fbp == 3584) std::fprintf(stderr, "[gs-gl] sprite %llu x %lld..%lld y %lld..%lld tme %d abe %d ate %d zmsk %d ztst %d fbmsk %08x zbp %u\n", static_cast<unsigned long long>(n_draws_), static_cast<long long>((v[0].x - d.ofx) >> 4), static_cast<long long>((v[1].x - d.ofx) >> 4), static_cast<long long>((v[0].y - d.ofy) >> 4), static_cast<long long>((v[1].y - d.ofy) >> 4), d.tme, d.abe, d.ate, d.zmsk, d.ztst, d.fbmsk, d.zbp);
  ++n_draws_;
  if (d.type < 3 && d.type != 6) return refuse("point or line");
  if (d.date) return refuse("destination alpha test");
  if (d.dthe) return refuse("dithering");
  if (d.ate && d.afail != 0 && d.atst != 1) {
    // FB_ONLY with a blend whose result a failing pixel (alpha 0) leaves unchanged: the pixel is dropped. Only its alpha channel (FBA)
    // would differ.
    const bool fails_only_at_zero = (d.atst == 5 && d.aref == 1) || (d.atst == 6 && d.aref == 0) || (d.atst == 7 && d.aref == 0);
    const bool neutral = d.abe && d.bc == 0 && d.bd == 1 && d.ba != 1 && d.bb != 0;
    if (!(d.afail == 1 && fails_only_at_zero && neutral && !d.pabe)) {
      char b[120];
      std::snprintf(b, sizeof b, "alpha test fail mode (afail %d atst %d aref %d abe %d ztst %d zmsk %d)", d.afail, d.atst, d.aref, d.abe ? 1 : 0, d.ztst, d.zmsk ? 1 : 0);
      return refuse_text(b);
    }
  }
  if (d.fbw == 0 || d.fbw > 32) return refuse("frame width");
  const bool f16 = d.fbits == 16;
  const u32 m = d.fbmsk;
  if (f16 && m != 0) return refuse("frame mask on 16 bit frame");
  for (int c = 0; c < 4; ++c) {
    const u32 byte = (m >> (8 * c)) & 0xFF;
    if (byte != 0 && byte != 0xFF) return refuse("partial frame mask");
  }
  if (d.tme) {
    if (d.tw > 1024 || d.th > 1024) return refuse("texture size");
    if (d.tbw == 0) return refuse("texture width");
  }
  const bool use_z = d.ztst >= 2 || d.ztst == 0 || !d.zmsk;
  // Rows of the frame this primitive reaches (inside the scissor), in steps of 64: a surface is made as tall as what is drawn, not as
  // the scissor allows (games leave it at the largest value).
  int ymax_i = -1;
  for (int i = 0; i < n; ++i) ymax_i = std::max(ymax_i, static_cast<int>(((static_cast<std::int64_t>(v[i].y) - d.ofy) >> 4) + 1));
  const int need = std::min(std::min(std::max(d.sy1, 0), 2047) + 1, std::max(ymax_i + 1, 1));
  const int rows_c = std::min(2048, (need + 31) & ~31);

  if (have_cur_ && !tex_after_write() && (d.key == cur_key_ || same_state(d, cur_)) && cur_c_->h >= rows_c && (!cur_z_ || cur_z_->h >= rows_c)) {
    // same state: surfaces and texture are as they were
    cur_key_ = d.key;
  } else {
    flush_batch();
    cur_ = d;
    cur_key_ = d.key;
    // never shorter than before: a taller surface replaces a shorter one once
    int rc = rows_c;
    if (Surf* old = find_surface(false, d.fpsm, d.fbp, d.fbw)) rc = std::max(rc, old->h);
    int rz = rows_c;
    if (use_z) if (Surf* old = find_surface(true, d.zpsm, d.zbp, d.fbw)) rz = std::max(rz, old->h);
    const int rows = std::max(rc, rz);
    cur_c_ = surface(false, d.fpsm, d.fbp, d.fbw, rows);
    cur_z_ = use_z ? surface(true, d.zpsm, d.zbp, d.fbw, rows) : nullptr;
    // the depth buffer may have replaced the colour surface when they overlap (a frame that aliases its own depth buffer)
    cur_c_ = find_surface(false, d.fpsm, d.fbp, d.fbw);
    if (!cur_c_) return refuse("frame and depth buffer overlap");
    cur_tex_ = 0;
    cur_fb_ = false;
    if (d.tme) cur_tex_ = texture(d, &cur_fb_);
    have_cur_ = true;
  }
  GsVtx tmp[4];
  std::memcpy(tmp, v, sizeof(GsVtx) * static_cast<std::size_t>(n));
  const double zmax = d.zbits == 16 ? 65535.0 : (d.zpsm == gsmem::kZ24 ? 16777215.0 : 4294967295.0);
  auto mk = [&](const GsVtx& a, const GsVtx& prov, float px, float py, float t0, float t1, float t2) {
    HVtx h;
    h.x = px;
    h.y = py;
    h.z = static_cast<float>(std::min<double>(a.z, zmax) / zmax);
    const GsVtx& c = d.iip ? a : prov;
    h.fog = static_cast<float>(c.fog);
    h.r = static_cast<float>(c.rgba & 0xFF);
    h.g = static_cast<float>((c.rgba >> 8) & 0xFF);
    h.b = static_cast<float>((c.rgba >> 16) & 0xFF);
    h.a = static_cast<float>(c.rgba >> 24);
    h.t0 = t0; h.t1 = t1; h.t2 = t2;
    return h;
  };
  auto tc = [&](const GsVtx& a, float& t0, float& t1, float& t2, bool sprite) {
    if (d.fst) { t0 = static_cast<float>(a.u) / 16.0f; t1 = static_cast<float>(a.v) / 16.0f; t2 = 1.0f; }
    else if (sprite) {  // sprites interpolate the perspective-divided coordinates linearly
      if (a.q != 0) { t0 = a.s / a.q; t1 = a.t / a.q; } else { t0 = t1 = 0; }
      t2 = 1.0f;
    } else { t0 = a.s; t1 = a.t; t2 = a.q; }
  };
  float vx[3], vy[3];
  for (int i = 0; i < n; ++i) {
    vx[i] = static_cast<float>(static_cast<double>(static_cast<std::int64_t>(tmp[i].x) - d.ofx) / 16.0);
    vy[i] = static_cast<float>(static_cast<double>(static_cast<std::int64_t>(tmp[i].y) - d.ofy) / 16.0);
  }
  if (cur_fb_) {
    // The texels the primitive can reach (one more than the vertices' range for the filter) must lie in the frame surface the copy holds.
    float lo[2] = {1e30f, 1e30f}, hi[2] = {-1e30f, -1e30f};
    bool ok = true;
    for (int i = 0; i < n && ok; ++i) {
      float t0, t1, t2;
      tc(tmp[i], t0, t1, t2, n == 2);
      if (!d.fst && !(t2 > 0)) { ok = false; break; }
      const float u = d.fst ? t0 : t0 / t2 * static_cast<float>(d.tw), v = d.fst ? t1 : t1 / t2 * static_cast<float>(d.th);
      lo[0] = std::min(lo[0], u); hi[0] = std::max(hi[0], u);
      lo[1] = std::min(lo[1], v); hi[1] = std::max(hi[1], v);
    }
    const int wrap[2] = {d.wms, d.wmt}, size[2] = {d.tw, d.th}, reg_hi[2] = {d.maxu, d.maxv}, have[2] = {cur_c_->w, cur_c_->h};
    for (int k = 0; k < 2 && ok; ++k) {
      if (!(lo[k] > -1e8f && hi[k] < 1e8f)) { ok = false; break; }
      const float filt = (d.mag_lin || d.min_lin) ? 0.5f : 0.0f;  // a bilinear read also takes the texel before and after
      const int a = static_cast<int>(std::floor(lo[k] - filt)), b = static_cast<int>(std::floor(hi[k] + filt));
      int reach;  // the highest texel index a read can land on
      if (wrap[k] >= 2) reach = wrap[k] == 2 ? reg_hi[k] : 1023;
      else if (wrap[k] == 1) reach = std::min(b, size[k] - 1);  // clamped: the texels past the edge read the edge
      else if (a >= 0 && b < size[k]) reach = b;
      else reach = size[k] - 1;  // repeat, leaving the texture: the read wraps, the last texel is among those read
      ok = reach < have[k];
    }
    if (!ok) {
      if (debug_on()) {
        static int shown = 0;
        if (shown++ < 12) std::fprintf(stderr, "[gs-gl] feedback refused: type %d n %d u %.1f..%.1f v %.1f..%.1f texture %dx%d wrap %d,%d region %d,%d,%d,%d frame %dx%d fst %d tbp %u tbw %u fbp %u fbw %u\n", d.type, n, lo[0], hi[0], lo[1], hi[1], d.tw, d.th, d.wms, d.wmt, d.minu, d.maxu, d.minv, d.maxv, cur_c_->w, cur_c_->h, d.fst, d.tbp, d.tbw, d.fbp, d.fbw);
      }
      return refuse("feedback texels outside the frame surface");
    }
  }
  // The pixels the primitive can change: its box inside the scissor. The surfaces are brought up to date for them before it is queued.
  float xmin, xmax, ymin, ymax;
  if (n == 3) {
    xmin = std::min({vx[0], vx[1], vx[2]}); xmax = std::max({vx[0], vx[1], vx[2]});
    ymin = std::min({vy[0], vy[1], vy[2]}); ymax = std::max({vy[0], vy[1], vy[2]});
  } else {
    xmin = std::min(vx[0], vx[1]); xmax = std::max(vx[0], vx[1]);
    ymin = std::min(vy[0], vy[1]); ymax = std::max(vy[0], vy[1]);
  }
  // The last row and column a pixel centre can lie in: a sprite that ends on a row boundary does not touch the next row, and marking it
  // would make a frame buffer's page (and the depth pages it shares) newer than they are.
  const int ya = std::max(d.sy0, static_cast<int>(std::floor(ymin))), yb = std::min(d.sy1, static_cast<int>(std::ceil(ymax - 0.5f)) - 1);
  const int xa = std::max(d.sx0, static_cast<int>(std::floor(xmin))), xb = std::min(d.sx1, static_cast<int>(std::ceil(xmax - 0.5f)) - 1);
  if (yb >= ya && xb >= xa) {
    Surf* targets[2] = {cur_c_, cur_z_};
    for (Surf* s : targets) {
      if (!s) continue;
      acquire(*s, std::max(0, xa) >> s->pw_sh, std::max(0, ya) >> s->ph_sh, std::min(s->w - 1, xb) >> s->pw_sh, std::min(s->h - 1, yb) >> s->ph_sh);
    }
    if (!have_cur_) {  // a write-back flushed the batch: the state of the next vertices is the same
      have_cur_ = true;
      cur_ = d;
    }
    for (Surf* s : targets) {
      if (!s) continue;
      const int px0 = std::max(0, xa) >> s->pw_sh, px1 = std::min(s->w - 1, xb) >> s->pw_sh;
      const int py0 = std::max(0, ya) >> s->ph_sh, py1 = std::min(s->h - 1, yb) >> s->ph_sh;
      ++epoch_;
      for (int py = py0; py <= py1; ++py)
        for (int px = px0; px <= px1; ++px) {
          u8& b = s->st[static_cast<std::size_t>(py * s->ppr + px)];
          if (!(b & 1)) { b |= 1; ++s->ndirty; }
          page_ver_[(s->page0 + static_cast<u32>(py * s->ppr + px)) % kPages] = epoch_;
          if (!s->depth) cwrite_ver_[(s->page0 + static_cast<u32>(py * s->ppr + px)) % kPages] = epoch_;
        }
    }
  } else {
    return true;  // nothing of it is inside the scissor
  }
  if (n == 3) {
    for (int i = 0; i < 3; ++i) {
      float t0, t1, t2;
      tc(tmp[i], t0, t1, t2, false);
      verts_.push_back(mk(tmp[i], tmp[2], vx[i], vy[i], t0, t1, t2));
    }
  } else {  // sprite: corners of the box, colour, fog and depth from the second vertex
    const GsVtx &a = tmp[0], &b = tmp[1];
    const float x0 = vx[0], y0 = vy[0], x1 = vx[1], y1 = vy[1];
    float ua, va, wa, ub, vb, wb;
    tc(a, ua, va, wa, true);
    tc(b, ub, vb, wb, true);
    const HVtx c00 = mk(b, b, x0, y0, ua, va, wa), c10 = mk(b, b, x1, y0, ub, va, wa), c01 = mk(b, b, x0, y1, ua, vb, wa), c11 = mk(b, b, x1, y1, ub, vb, wb);
    verts_.push_back(c00); verts_.push_back(c10); verts_.push_back(c01);
    verts_.push_back(c10); verts_.push_back(c11); verts_.push_back(c01);
  }
  if (verts_.size() > 3 * 4096 || shader_blend(d) || cur_fb_) flush_batch();
  return true;
}

void GlBackend::flush_batch() {
  ProfScope prof_scope(&prof_, Prof::Flush);
  batch_epoch_ = epoch_;
  if (verts_.empty() || !have_cur_) {
    verts_.clear();
    have_cur_ = false;
    return;
  }
  const GsDraw& d = cur_;
  Surf* c = cur_c_;
  Surf* z = cur_z_;
  ++n_batches_;
  use_fbo(c->tex, z ? z->tex : 0, true);
  if (debug_on()) {
    const GLenum st = gl_->CheckFramebufferStatus(FRAMEBUFFER);
    if (st != FRAMEBUFFER_COMPLETE) std::fprintf(stderr, "[gs-gl] framebuffer status 0x%x (colour %dx%d psm %02x, depth %s)\n", st, c->w, c->h, c->psm, z ? "yes" : "no");
  }
  gl_->Viewport(0, 0, c->w, c->h);
  const int sx = std::max(d.sx0, 0), sy = std::max(d.sy0, 0);
  const int sw = std::min(d.sx1, c->w - 1) - sx + 1, sh = std::min(d.sy1, c->h - 1) - sy + 1;
  gl_->Scissor(sx, sy, std::max(sw, 0), std::max(sh, 0));
  gl_->Enable(SCISSOR_TEST);
  // masks
  const u32 m = d.fbmsk;
  const bool wr = ((m >> 0) & 0xFF) == 0, wg = ((m >> 8) & 0xFF) == 0, wb = ((m >> 16) & 0xFF) == 0;
  bool wa = ((m >> 24) & 0xFF) == 0;
  if (d.fpsm == gsmem::kCT24) wa = false;
  gl_->ColorMask(wr, wg, wb, wa);
  if (z) {
    gl_->Enable(DEPTH_TEST);
    static const GLenum fn[4] = {NEVER, ALWAYS, GEQUAL, GREATER};
    gl_->DepthFunc(fn[d.ztst & 3]);
    gl_->DepthMask(!d.zmsk);
  } else {
    gl_->Disable(DEPTH_TEST);
    gl_->DepthMask(FALSE_);
  }
  apply_blend(d, d.abe);
  Params p;
  std::memset(&p, 0, sizeof p);
  const int fmode = d.fpsm == gsmem::kCT32 ? 0 : (d.fpsm == gsmem::kCT24 ? 1 : 2);
  const std::int32_t pv[9][4] = {{d.tme, d.fst, d.tfx, d.tcc},
                                 {d.fge, d.ate, d.atst, static_cast<std::int32_t>(d.aref)},
                                 {d.fogr, d.fogg, d.fogb, static_cast<std::int32_t>(d.fba)},
                                 {d.tw, d.th, d.wms, d.wmt},
                                 {d.minu, d.maxu, d.minv, d.maxv},
                                 {d.mag_lin, d.min_lin, d.filt_differs, d.lcm},
                                 {d.lod_l, fmode, d.iip, shader_blend(d) ? 2 : 0},
                                 {d.ba, d.bb, d.bc, d.bd},
                                 {d.fix, d.pabe, d.colclamp, 0}};
  std::memcpy(p.p, pv, sizeof pv);
  p.f0[0] = static_cast<float>(c->w);
  p.f0[1] = static_cast<float>(c->h);
  p.f0[3] = static_cast<float>(d.lod_k);
  gl_->BindBuffer(UNIFORM_BUFFER, ubo_);
  gl_->BufferSubData(UNIFORM_BUFFER, 0, sizeof p, &p);
  if (cur_fb_) {
    // render to texture onto itself: the primitive reads the frame as it was before it (a copy of the part it can reach)
    const int cw = std::min(fb_cols_, c->w), ch = std::min(fb_rows_, c->h);
    if (fb_snap_w_ < c->w || fb_snap_h_ < c->h) {
      if (!fb_snap_) gl_->GenTextures(1, &fb_snap_);
      fb_snap_w_ = std::max(fb_snap_w_, c->w);
      fb_snap_h_ = std::max(fb_snap_h_, c->h);
      gl_->BindTexture(TEXTURE_2D, fb_snap_);
      gl_->TexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, NEAREST);
      gl_->TexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, NEAREST);
      gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_S, CLAMP_TO_EDGE);
      gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_T, CLAMP_TO_EDGE);
      gl_->TexImage2D(TEXTURE_2D, 0, RGBA8, fb_snap_w_, fb_snap_h_, 0, RGBA, UNSIGNED_BYTE, nullptr);
    }
    gl_->ActiveTexture(TEXTURE0);
    gl_->BindTexture(TEXTURE_2D, fb_snap_);
    gl_->ReadBuffer(COLOR_ATTACHMENT0);
    gl_->CopyTexSubImage2D(TEXTURE_2D, 0, 0, 0, 0, 0, cw, ch);
    ++n_feedback_;
    if (debug_on() && (n_feedback_ & 1023) == 1) std::fprintf(stderr, "[gs-gl] feedback primitive %llu: texture %dx%d at bp %u bw %u, frame bp %u %dx%d\n", static_cast<unsigned long long>(n_feedback_), cw, ch, d.tbp, d.tbw, d.fbp, c->w, c->h);
  } else if (d.tme) {
    gl_->ActiveTexture(TEXTURE0);
    gl_->BindTexture(TEXTURE_2D, cur_tex_);
  }
  if (shader_blend(d)) {
    // the pixels the batch (one primitive) can touch, copied before it draws
    float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
    for (const HVtx& hv : verts_) { x0 = std::min(x0, hv.x); y0 = std::min(y0, hv.y); x1 = std::max(x1, hv.x); y1 = std::max(y1, hv.y); }
    const int bx0 = std::max(sx, static_cast<int>(std::floor(x0))), by0 = std::max(sy, static_cast<int>(std::floor(y0)));
    const int bx1 = std::min(sx + sw - 1, static_cast<int>(std::ceil(x1))), by1 = std::min(sy + sh - 1, static_cast<int>(std::ceil(y1)));
    if (scratch_w_ < c->w || scratch_h_ < c->h) {
      if (!scratch_) gl_->GenTextures(1, &scratch_);
      scratch_w_ = std::max(scratch_w_, c->w);
      scratch_h_ = std::max(scratch_h_, c->h);
      gl_->ActiveTexture(TEXTURE0 + 1);
      gl_->BindTexture(TEXTURE_2D, scratch_);
      gl_->TexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, NEAREST);
      gl_->TexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, NEAREST);
      gl_->TexImage2D(TEXTURE_2D, 0, RGBA8, scratch_w_, scratch_h_, 0, RGBA, UNSIGNED_BYTE, nullptr);
    }
    gl_->ActiveTexture(TEXTURE0 + 1);
    gl_->BindTexture(TEXTURE_2D, scratch_);
    if (bx1 >= bx0 && by1 >= by0) {
      gl_->ReadBuffer(COLOR_ATTACHMENT0);
      gl_->CopyTexSubImage2D(TEXTURE_2D, 0, bx0, by0, bx0, by0, bx1 - bx0 + 1, by1 - by0 + 1);
    }
    gl_->ActiveTexture(TEXTURE0);
    ++n_shader_blends_;
  }
  // the vertices go to the next part of a ring: a new store for every batch cost the driver a buffer each time; the ring is replaced
  // (the old one is orphaned, the GPU keeps what it reads) when it is full
  const GLsizeiptr vbytes = static_cast<GLsizeiptr>(verts_.size() * sizeof(HVtx));
  gl_->BindBuffer(ARRAY_BUFFER, vbo_);
  if (vbo_off_ + vbytes > kVboBytes) {
    gl_->BufferData(ARRAY_BUFFER, kVboBytes, nullptr, STREAM_DRAW);
    vbo_off_ = 0;
  }
  gl_->BufferSubData(ARRAY_BUFFER, vbo_off_, vbytes, verts_.data());
  gl_->DrawArrays(TRIANGLES, static_cast<GLint>(vbo_off_ / static_cast<GLsizeiptr>(sizeof(HVtx))), static_cast<GLsizei>(verts_.size()));
  vbo_off_ += vbytes;
  verts_.clear();
  have_cur_ = false;
  if (debug_on()) {
    const GLenum e = gl_->GetError();
    if (e) std::fprintf(stderr, "[gs-gl] GL error 0x%x after a batch\n", e);
  }
}

bool GlBackend::build_present_program(std::string* why) {
  auto compile = [&](GLenum type, const char* src) -> GLuint {
    GLuint s = gl_->CreateShader(type);
    gl_->ShaderSource(s, 1, &src, nullptr);
    gl_->CompileShader(s);
    GLint ok = 0;
    gl_->GetShaderiv(s, COMPILE_STATUS, &ok);
    if (!ok) {
      char log[2048] = {};
      gl_->GetShaderInfoLog(s, sizeof log - 1, nullptr, log);
      *why = std::string("present ") + (type == VERTEX_SHADER ? "vertex" : "fragment") + " shader: " + log;
      return 0;
    }
    return s;
  };
  GLuint vs = compile(VERTEX_SHADER, kPresentVertex), fs = vs ? compile(FRAGMENT_SHADER, kPresentFragment) : 0;
  if (!vs || !fs) return false;
  pprog_ = gl_->CreateProgram();
  gl_->AttachShader(pprog_, vs);
  gl_->AttachShader(pprog_, fs);
  gl_->LinkProgram(pprog_);
  GLint ok = 0;
  gl_->GetProgramiv(pprog_, LINK_STATUS, &ok);
  if (!ok) {
    char log[2048] = {};
    gl_->GetProgramInfoLog(pprog_, sizeof log - 1, nullptr, log);
    *why = std::string("present program: ") + log;
    return false;
  }
  gl_->DeleteShader(vs);
  gl_->DeleteShader(fs);
  static const char* const names[10] = {"s0", "s1", "l0", "l1", "t0", "t1", "mode", "bgc", "canvas", "view"};
  for (int i = 0; i < 10; ++i) ploc_[i] = gl_->GetUniformLocation(pprog_, names[i]);
  gl_->UseProgram(pprog_);
  gl_->Uniform1i(ploc_[0], 0);
  gl_->Uniform1i(ploc_[1], 1);
  gl_->UseProgram(prog_);
  return true;
}

// Draws the canvas of `d` (its circuits' pictures are tex0 and tex1) on the window, fitted at 4:3, and swaps.
void GlBackend::present_quad(const GsDisplay& d, GLuint tex0, GLuint tex1) {
  int dw = 0, dh = 0;
  ctx_->drawable_size(&dw, &dh);
  if (dw <= 0 || dh <= 0 || d.width <= 0 || d.height <= 0) return;
  // the picture is shown at 4:3 whatever its pixel size, as the renderer of the SDL front end does with a logical size
  const double lw = d.width, lh = d.width * 3.0 / 4.0;
  const double scale = std::min(dw / lw, dh / lh);
  const int vw = std::max(1, static_cast<int>(lw * scale)), vh = std::max(1, static_cast<int>(lh * scale));
  const int vx = (dw - vw) / 2, vy = (dh - vh) / 2;
  flush_batch();
  gl_->BindFramebuffer(FRAMEBUFFER, 0);
  fbo_bound_ = false;
  gl_->Disable(SCISSOR_TEST);
  gl_->Disable(DEPTH_TEST);
  gl_->Disable(BLEND);
  gl_->ColorMask(TRUE_, TRUE_, TRUE_, TRUE_);
  gl_->Viewport(0, 0, dw, dh);
  gl_->ClearColor(0, 0, 0, 1);
  gl_->Clear(COLOR_BUFFER_BIT);
  gl_->Viewport(vx, vy, vw, vh);
  gl_->UseProgram(pprog_);
  gl_->BindVertexArray(pvao_);
  const GsCircuit& c0 = d.c[0];
  const GsCircuit& c1 = d.c[1];
  const int dl = d.double_lines ? 1 : 0;
  gl_->Uniform4i(ploc_[2], c0.on ? c0.x : 0, c0.y, c0.on ? c0.w : 0, c0.h);
  gl_->Uniform4i(ploc_[3], c1.on ? c1.x : 0, c1.y, c1.on ? c1.w : 0, c1.h);
  gl_->Uniform4i(ploc_[4], static_cast<GLint>(c0.dbx), static_cast<GLint>(c0.dby), dl, 0);
  gl_->Uniform4i(ploc_[5], static_cast<GLint>(c1.dbx), static_cast<GLint>(c1.dby), dl, 0);
  gl_->Uniform4i(ploc_[6], d.mmod, d.amod, d.slbg, static_cast<GLint>(d.alp));
  gl_->Uniform4i(ploc_[7], static_cast<GLint>(d.bg & 0xFF), static_cast<GLint>((d.bg >> 8) & 0xFF), static_cast<GLint>((d.bg >> 16) & 0xFF), 0);
  gl_->Uniform2i(ploc_[8], d.width, d.height);
  gl_->Uniform4f(ploc_[9], static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vw), static_cast<float>(vh));
  gl_->ActiveTexture(TEXTURE0 + 1);
  gl_->BindTexture(TEXTURE_2D, tex1 ? tex1 : tex0);
  gl_->ActiveTexture(TEXTURE0);
  gl_->BindTexture(TEXTURE_2D, tex0);
  gl_->DrawArrays(TRIANGLE_STRIP, 0, 4);
  gl_->UseProgram(prog_);
  gl_->BindVertexArray(vao_);
  gl_->Enable(SCISSOR_TEST);
  ctx_->swap();
  ++n_presented_;
}

bool GlBackend::present(const GsDisplay& d) {
  if (!ctx_->can_swap()) return false;
  Surf* s[2] = {nullptr, nullptr};
  for (int i = 0; i < 2; ++i) {
    const GsCircuit& c = d.c[i];
    if (!c.on) continue;
    s[i] = find_surface(false, c.psm, c.fbp, c.fbw);
    if (!s[i]) return false;
    const int rows = ((c.h - 1) >> (d.double_lines ? 1 : 0)) + 1;
    if (static_cast<int>(c.dby) + rows > s[i]->h || static_cast<int>(c.dbx) + c.w > s[i]->w) return false;  // part of it was never drawn
  }
  if (!s[0] && !s[1]) return false;
  flush_batch();
  for (int i = 0; i < 2; ++i) {
    if (!s[i]) continue;
    const GsCircuit& c = d.c[i];
    const int rows = ((c.h - 1) >> (d.double_lines ? 1 : 0)) + 1;
    // memory that is newer than the host picture (a transfer, the software rasterizer) comes in first
    acquire(*s[i], static_cast<int>(c.dbx) >> s[i]->pw_sh, static_cast<int>(c.dby) >> s[i]->ph_sh, (static_cast<int>(c.dbx) + c.w - 1) >> s[i]->pw_sh,
            (static_cast<int>(c.dby) + rows - 1) >> s[i]->ph_sh);
  }
  present_quad(d, s[0] ? s[0]->tex : 0, s[1] ? s[1]->tex : 0);
  return true;
}

bool GlBackend::present_rgba(int w, int h, const u32* rgba) {
  if (!ctx_->can_swap() || w <= 0 || h <= 0) return false;
  if (!ptex_) {
    gl_->GenTextures(1, &ptex_);
    gl_->BindTexture(TEXTURE_2D, ptex_);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, NEAREST);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, NEAREST);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_S, CLAMP_TO_EDGE);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_T, CLAMP_TO_EDGE);
  }
  gl_->BindTexture(TEXTURE_2D, ptex_);
  if (ptex_w_ != w || ptex_h_ != h) {
    gl_->TexImage2D(TEXTURE_2D, 0, RGBA8, w, h, 0, RGBA, UNSIGNED_BYTE, rgba);
    ptex_w_ = w;
    ptex_h_ = h;
  } else {
    gl_->TexSubImage2D(TEXTURE_2D, 0, 0, 0, w, h, RGBA, UNSIGNED_BYTE, rgba);
  }
  GsDisplay d;
  d.width = w;
  d.height = h;
  d.c[0].on = true;
  d.c[0].w = w;
  d.c[0].h = h;
  present_quad(d, ptex_, 0);
  ++n_presented_cpu_;
  return true;
}

std::string GlBackend::stats() const {
  std::string out = "GS gl: " + desc_ + "\n";
  char b[512];
  if (n_presented_ || n_presented_cpu_) {
    std::snprintf(b, sizeof b, "GS gl: %llu pictures shown on the window (%llu of them composed on the CPU from local memory, the rest straight from host surfaces)\n", static_cast<unsigned long long>(n_presented_),
                  static_cast<unsigned long long>(n_presented_cpu_));
    out += b;
  }
  std::snprintf(b, sizeof b, "GS gl: %llu primitives, %llu batches (%llu with the blend in the shader), %llu textures decoded (%llu passes made texels on the GPU from surfaces), %llu cache hits, %llu textures from surfaces, %llu surfaces made, %llu write-backs, %llu dirty surfaces dropped\n",
                static_cast<unsigned long long>(n_draws_), static_cast<unsigned long long>(n_batches_), static_cast<unsigned long long>(n_shader_blends_), static_cast<unsigned long long>(n_tex_up_),
                static_cast<unsigned long long>(n_tex_gpu_), static_cast<unsigned long long>(n_tex_hit_), static_cast<unsigned long long>(n_tex_surf_), static_cast<unsigned long long>(n_surf_new_),
                static_cast<unsigned long long>(n_writebacks_), static_cast<unsigned long long>(n_lost_));
  out += b;
  for (const auto& up : surfs_) {
    char sb[200];
    std::snprintf(sb, sizeof sb, "GS gl: surface %s psm %02x bp %u bw %u %dx%d bytes %llx-%llx\n", up->depth ? "depth" : "colour", up->psm, up->bp, up->bw, up->w, up->h, static_cast<unsigned long long>(up->lo), static_cast<unsigned long long>(up->hi));
    out += sb;
  }
  for (const auto& kv : wb_cause_) out += "GS gl: " + std::to_string(kv.second) + " write-backs: " + kv.first + "\n";
  out += "GS gl: " + std::to_string(wb_pixels_) + " pixels written back\n";
  out += "GS gl: memory texture: " + std::to_string(n_packs_) + " pack passes (" + std::to_string(n_pack_pages_) + " pages), " + std::to_string(n_unpacks_) + " unpack passes, " + std::to_string(n_wsyncs_) + " read-backs (" + std::to_string(n_wsync_pages_) + " pages), " + std::to_string(n_cpu_wb_) + " rows of pages read back through the CPU\n";
  out += "GS gl: surface uploads from local memory: colour " + std::to_string(up_colour_n_) + " runs / " + std::to_string(up_colour_px_) + " pixels, depth " + std::to_string(up_depth_n_) + " runs / " + std::to_string(up_depth_px_) + " pixels\n";
  if (n_hazard_) out += "GS gl: " + std::to_string(n_hazard_) + " primitives sampled memory an earlier primitive of their batch wrote (batch flushed, texture decoded again)\n";
  if (n_feedback_) out += "GS gl: " + std::to_string(n_feedback_) + " primitives sampled a copy of the frame they draw into\n";
  if (Prof::on())
    for (int i = 0; i < Prof::kSlots; ++i) {
      char pb[160];
      std::snprintf(pb, sizeof pb, "GS gl: profile %-16s %9llu calls %9.3f s (inclusive)\n", Prof::kNames[i], static_cast<unsigned long long>(prof_.n[i]), static_cast<double>(prof_.ns[i]) * 1e-9);
      out += pb;
    }
  for (const auto& kv : refused_) out += "GS gl: refused " + std::to_string(kv.second) + " x " + kv.first + "\n";
  return out;
}

}  // namespace

bool gl_backend_built() { return true; }

std::unique_ptr<GsBackend> make_gl_backend(std::uint8_t* vram, std::string* why, std::unique_ptr<GlHost> host) {
  std::string reason;
  auto ctx = host ? std::move(host) : gl::create_context(&reason);
  if (!ctx) {
    if (why) *why = reason;
    return nullptr;
  }
  auto be = std::make_unique<GlBackend>(vram, std::move(ctx));
  if (!be->setup(&reason)) {
    if (why) *why = reason;
    return nullptr;
  }
  return be;
}

}  // namespace ps2rt
