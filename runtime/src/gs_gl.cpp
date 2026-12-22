// SPDX-License-Identifier: GPL-3.0-or-later
// The OpenGL 3.3 core backend of the GS (see gs_backend.hpp and docs/adr/0005-gs-host-backend.md).
//
//  * Frame and depth buffers are host textures ("surfaces") keyed by their local-memory address, width and format. A surface is made from
//    local memory when a primitive first needs it and written back (only the rectangle drawn) when something reads the memory.
//  * Textures are decoded from local memory on first use (CLUT expanded then) and cached against a per-page write counter.
//  * One generated-once ("uber") shader handles texture functions, wrap modes, filtering, fog and the alpha test; blending is fixed
//    function (dual-source blending carries the GS's alpha/128 factor).
//  * What the host path cannot draw exactly enough (lines and points, destination alpha test, PABE, wrapping colour clamp, odd frame
//    masks, alpha-fail variants that write one buffer only, dithering, feedback loops) is refused: the Gs draws it in software after
//    the backend has written back what it touches.
#include <algorithm>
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

bool blend_supported(const GsDraw& d);
// The blend the fixed-function path cannot do exactly: it is computed in the shader against a copy of the frame.
inline bool shader_blend(const GsDraw& d) {
  if (!d.abe) return false;
  if (d.pabe || !d.colclamp) return true;
  if (d.bc == 1 && d.fpsm != gsmem::kCT24) return true;
  if (d.bc == 2 && d.fix > 128) return true;
  return !blend_supported(d);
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
    gl_->GenFramebuffers(1, &fbo_);
    if (!build_program(why)) { ctx_->release(); return false; }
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
  void read_memory(u32 lo, u32 hi) override;
  void write_memory(u32 lo, u32 hi) override;
  std::string stats() const override;

private:
  bool build_program(std::string* why);
  bool refuse(const char* why) {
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
  void upload_pages(Surf& s, int px0, int py0, int px1, int py1);
  void writeback_range(Surf& s, u64 lo, u64 hi);
  void acquire(Surf& s, int px0, int py0, int px1, int py1);
  void acquire_all(Surf& s) { acquire(s, 0, 0, s.ppr - 1, s.prows - 1); }
  GLuint texture(const GsDraw& d, bool* feedback);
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
  GLuint vao_ = 0, vbo_ = 0, ubo_ = 0, fbo_ = 0, prog_ = 0;
  std::vector<std::unique_ptr<Surf>> surfs_;
  std::map<TexKey, Tex> texs_;
  u64 page_ver_[kPages] = {};
  u64 epoch_ = 1;
  u64 tick_ = 0;

  // The batch being collected.
  GsDraw cur_{};
  bool have_cur_ = false;
  u64 cur_key_ = 0;
  Surf* cur_c_ = nullptr;
  Surf* cur_z_ = nullptr;
  GLuint cur_tex_ = 0;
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

void GlBackend::destroy(Surf* s) {
  n_lost_ += static_cast<u64>(s->ndirty);
  gl_->DeleteTextures(1, &s->tex);
  for (auto it = surfs_.begin(); it != surfs_.end(); ++it)
    if (it->get() == s) { surfs_.erase(it); break; }
}

// The pixels of page (px, py) of the surface, read from local memory (rows or columns beyond the surface are left out).
void GlBackend::upload_pages(Surf& s, int px0, int py0, int px1, int py1) {
  const gsmem::Fmt& f = gsmem::fmt_of(s.psm);
  const int x0 = px0 << s.pw_sh, y0 = py0 << s.ph_sh;
  const int x1 = std::min(s.w, (px1 + 1) << s.pw_sh), y1 = std::min(s.h, (py1 + 1) << s.ph_sh);
  const int w = x1 - x0, h = y1 - y0;
  if (w <= 0 || h <= 0) return;
  gl_->BindTexture(TEXTURE_2D, s.tex);
  if (!s.depth) {
    scratch_pix_.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
    for (int y = 0; y < h; ++y) {
      u32* row = &scratch_pix_[static_cast<std::size_t>(y) * static_cast<std::size_t>(w)];
      for (int x = 0; x < w; ++x) {
        const u32 idx = gsmem::index_of(f, s.bp, s.bw, static_cast<u32>(x0 + x), static_cast<u32>(y0 + y));
        if (s.psm == gsmem::kCT32) row[x] = rd32(vram_ + static_cast<std::size_t>(idx) * 4);
        else if (s.psm == gsmem::kCT24) row[x] = (rd32(vram_ + static_cast<std::size_t>(idx) * 4) & 0xFFFFFFu) | 0x80000000u;
        else {
          const u32 v = rd16(vram_ + static_cast<std::size_t>(idx) * 2);
          row[x] = ((v & 31u) << 3) | (((v >> 5) & 31u) << 11) | (((v >> 10) & 31u) << 19) | ((v & 0x8000u) ? 0x80000000u : 0u);
        }
      }
    }
    gl_->TexSubImage2D(TEXTURE_2D, 0, x0, y0, w, h, RGBA, UNSIGNED_BYTE, scratch_pix_.data());
  } else {
    scratch_z_.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
    const bool z16 = s.psm == gsmem::kZ16 || s.psm == gsmem::kZ16S;
    const double scale = z16 ? 1.0 / 65535.0 : (s.psm == gsmem::kZ24 ? 1.0 / 16777215.0 : 1.0 / 4294967295.0);
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) {
        const u32 idx = gsmem::index_of(f, s.bp, s.bw, static_cast<u32>(x0 + x), static_cast<u32>(y0 + y));
        u32 raw = z16 ? rd16(vram_ + static_cast<std::size_t>(idx) * 2) : rd32(vram_ + static_cast<std::size_t>(idx) * 4);
        if (s.psm == gsmem::kZ24) raw &= 0xFFFFFFu;
        scratch_z_[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)] = static_cast<float>(static_cast<double>(raw) * scale);
      }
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
      writeback_range(*s, 0, kVram);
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
      writeback_range(*o, 0, kVram);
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
  return surfs_.back().get();
}

// The page of local memory page number `mp` (8 KiB) as a page of the surface, or -1.
static inline int surf_page(const Surf& s, u32 mp) {
  const u32 rel = mp - s.page0;
  if (mp < s.page0 || rel >= static_cast<u32>(s.ppr) * static_cast<u32>(s.prows)) return -1;
  return static_cast<int>(rel);
}

// Brings pages (px0..px1, py0..py1) of the surface up to date for use: pages another surface over the same memory holds newer data
// for are written back and become stale here, stale pages are read from local memory.
void GlBackend::acquire(Surf& s, int px0, int py0, int px1, int py1) {
  px0 = std::max(px0, 0); py0 = std::max(py0, 0);
  px1 = std::min(px1, s.ppr - 1); py1 = std::min(py1, s.prows - 1);
  if (px1 < px0 || py1 < py0) return;
  std::vector<Surf*>& others = others_;
  others.clear();
  for (auto& up : surfs_) {
    Surf* o = up.get();
    if (o != &s && o->ndirty && o->lo < s.hi && s.lo < o->hi) others.push_back(o);
  }
  if (!others.empty()) {
    for (int py = py0; py <= py1; ++py)
      for (int px = px0; px <= px1; ++px) {
        const int pi = py * s.ppr + px;
        const u32 mp = s.page0 + static_cast<u32>(pi);
        for (Surf* o : others) {
          if (o->ndirty == 0) continue;
          const int op = surf_page(*o, mp);
          if (op < 0 || !(o->st[static_cast<std::size_t>(op)] & 1)) continue;
          wb_why_ = "another surface over some of the same memory";
          writeback_range(*o, static_cast<u64>(mp) * 8192, static_cast<u64>(mp) * 8192 + 8192);
          u8& b = s.st[static_cast<std::size_t>(pi)];
          if (!(b & 1) && !(b & 2)) { b |= 2; ++s.nstale; }
        }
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

// Writes the dirty pages of the surface that touch bytes [lo, hi) of local memory back to it.
void GlBackend::writeback_range(Surf& s, u64 lo, u64 hi) {
  if (s.ndirty == 0) return;
  flush_batch();
  ++wb_cause_[wb_why_];
  gl_->BindFramebuffer(FRAMEBUFFER, fbo_);
  gl_->Disable(SCISSOR_TEST);
  if (!s.depth) {
    gl_->FramebufferTexture2D(FRAMEBUFFER, DEPTH_ATTACHMENT, TEXTURE_2D, 0, 0);
    gl_->FramebufferTexture2D(FRAMEBUFFER, COLOR_ATTACHMENT0, TEXTURE_2D, s.tex, 0);
    gl_->ReadBuffer(COLOR_ATTACHMENT0);
  } else {
    const GLenum none = NONE_;
    gl_->FramebufferTexture2D(FRAMEBUFFER, COLOR_ATTACHMENT0, TEXTURE_2D, 0, 0);
    gl_->FramebufferTexture2D(FRAMEBUFFER, DEPTH_ATTACHMENT, TEXTURE_2D, s.tex, 0);
    gl_->DrawBuffers(1, &none);
    gl_->ReadBuffer(NONE_);
  }
  const bool z16 = s.psm == gsmem::kZ16 || s.psm == gsmem::kZ16S;
  const double zscale = z16 ? 65535.0 : (s.psm == gsmem::kZ24 ? 16777215.0 : 4294967295.0);
  for (int py = 0; py < s.prows; ++py)
    for (int px = 0; px < s.ppr;) {
      const int pi = py * s.ppr + px;
      const u64 mb = static_cast<u64>(s.page0 + static_cast<u32>(pi)) * 8192;
      const bool want = (s.st[static_cast<std::size_t>(pi)] & 1) && mb < hi && lo < mb + 8192;
      if (!want) { ++px; continue; }
      int e = px;  // a run of such pages in this row of pages: one read
      for (;;) {
        if (e + 1 >= s.ppr) break;
        const int qi = pi + (e + 1 - px);
        const u64 qb = static_cast<u64>(s.page0 + static_cast<u32>(qi)) * 8192;
        if (!((s.st[static_cast<std::size_t>(qi)] & 1) && qb < hi && lo < qb + 8192)) break;
        ++e;
      }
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
          for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
              const u32 p = scratch_pix_[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)];
              const u32 idx = gsmem::index_of(fm, s.bp, s.bw, static_cast<u32>(x0 + x), static_cast<u32>(y0 + y));
              if (s.psm == gsmem::kCT32) {
                std::memcpy(vram_ + static_cast<std::size_t>(idx) * 4, &p, 4);
              } else if (s.psm == gsmem::kCT24) {  // the top byte of the word stays
                u32 old = rd32(vram_ + static_cast<std::size_t>(idx) * 4);
                old = (old & 0xFF000000u) | (p & 0xFFFFFFu);
                std::memcpy(vram_ + static_cast<std::size_t>(idx) * 4, &old, 4);
              } else {
                const std::uint16_t raw = static_cast<std::uint16_t>(((p & 0xFF) >> 3) | ((((p >> 8) & 0xFF) >> 3) << 5) | ((((p >> 16) & 0xFF) >> 3) << 10) | ((p >> 31) << 15));
                std::memcpy(vram_ + static_cast<std::size_t>(idx) * 2, &raw, 2);
              }
            }
        } else {
          scratch_z_.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
          gl_->ReadPixels(x0, y0, w, h, DEPTH_COMPONENT, FLOAT, scratch_z_.data());
          const gsmem::Fmt& fm = gsmem::fmt_of(s.psm);
          for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
              const double zf = scratch_z_[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)];
              const double zz = std::floor(zf * zscale + 0.5);
              const u32 raw = zz <= 0 ? 0u : (zz >= zscale ? static_cast<u32>(zscale) : static_cast<u32>(zz));
              const u32 idx = gsmem::index_of(fm, s.bp, s.bw, static_cast<u32>(x0 + x), static_cast<u32>(y0 + y));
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
            }
        }
      }
      for (int k = px; k <= e; ++k) {
        s.st[static_cast<std::size_t>(py * s.ppr + k)] &= static_cast<u8>(~1);
        --s.ndirty;
      }
      px = e + 1;
    }
  if (s.depth) {
    const GLenum back = COLOR_ATTACHMENT0;
    gl_->DrawBuffers(1, &back);
  }
  gl_->Enable(SCISSOR_TEST);
}

void GlBackend::sync_dirty(u64 lo, u64 hi) {
  for (auto& up : surfs_)
    if (up->ndirty && up->lo < hi && lo < up->hi) writeback_range(*up, lo, hi);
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
  const int w = d.tw, h = d.th;
  out.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
  const gsmem::Fmt& f = *d.tfmt;
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const u32 idx = gsmem::index_of(f, d.tbp, d.tbw, static_cast<u32>(x), static_cast<u32>(y));
      u32 c = 0;
      switch (d.tpsm) {
        case gsmem::kCT32: case gsmem::kZ32: c = rd32(vram_ + static_cast<std::size_t>(idx) * 4); break;
        case gsmem::kCT24: case gsmem::kZ24: {
          const u32 v = rd32(vram_ + static_cast<std::size_t>(idx) * 4);
          const u32 a = (d.aem && (v & 0xFFFFFF) == 0) ? 0 : d.ta0;
          c = (v & 0xFFFFFFu) | (a << 24);
          break;
        }
        case gsmem::kCT16: case gsmem::kCT16S: case gsmem::kZ16: case gsmem::kZ16S: {
          const u32 v = rd16(vram_ + static_cast<std::size_t>(idx) * 2);
          const u32 a = (d.aem && (v & 0x7FFF) == 0) ? 0 : ((v & 0x8000) ? d.ta1 : d.ta0);
          c = ((v & 31u) << 3) | (((v >> 5) & 31u) << 11) | (((v >> 10) & 31u) << 19) | (a << 24);
          break;
        }
        case gsmem::kT8: c = d.clut[vram_[idx]]; break;
        case gsmem::kT4: c = d.clut[(d.csa * 16 + ((vram_[idx >> 1] >> ((idx & 1) * 4)) & 0xF)) & 0x1FF]; break;
        case gsmem::kT8H: c = d.clut[rd32(vram_ + static_cast<std::size_t>(idx) * 4) >> 24]; break;
        case gsmem::kT4HL: c = d.clut[(d.csa * 16 + ((rd32(vram_ + static_cast<std::size_t>(idx) * 4) >> 24) & 0xF)) & 0x1FF]; break;
        case gsmem::kT4HH: c = d.clut[(d.csa * 16 + (rd32(vram_ + static_cast<std::size_t>(idx) * 4) >> 28)) & 0x1FF]; break;
        default: break;
      }
      out[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)] = c;
    }
}

GLuint GlBackend::texture(const GsDraw& d, bool* feedback) {
  *feedback = false;
  const int th = (d.wmt == 3 || d.wms == 3) ? 1024 : d.th;
  // A host surface of the same geometry is the texture itself (the texels the wrap modes can reach must lie inside it).
  const int max_col = d.wms == 2 ? d.maxu : (d.wms <= 1 ? d.tw - 1 : 1023), max_row = d.wmt == 2 ? d.maxv : (d.wmt <= 1 ? d.th - 1 : 1023);
  if (d.tpsm == gsmem::kCT32) {
    for (auto& up : surfs_) {
      Surf* s = up.get();
      if (!s->depth && s->psm == gsmem::kCT32 && s->bp == d.tbp && s->bw == d.tbw && max_col < s->w && max_row < s->h) {
        if (s == cur_c_) { *feedback = true; return 0; }
        acquire_all(*s);
        ++n_tex_surf_;
        return s->tex;
      }
    }
  }
  u64 lo, hi;
  gs_page_range(*d.tfmt, d.tbp, d.tbw, 0, th - 1, lo, hi);
  wb_why_ = "texture decoded from memory";
  if (std::getenv("PS2RT_GL_DEBUG")) {
    static int shown = 0;
    for (auto& up : surfs_)
      if (up->ndirty && up->lo < hi && lo < up->hi && shown < 14) {
        ++shown;
        std::fprintf(stderr, "[gs-gl] texture psm %02x bp %u bw %u %dx%d wrap %d,%d region %d-%d,%d-%d overlaps dirty surface %s psm %02x bp %u bw %u %dx%d\n", d.tpsm, d.tbp, d.tbw, d.tw, d.th, d.wms, d.wmt, d.minu, d.maxu, d.minv, d.maxv,
                     up->depth ? "depth" : "colour", up->psm, up->bp, up->bw, up->w, up->h);
      }
  }
  sync_dirty(lo, hi);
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
  Tex& t = texs_[key];
  std::vector<u32> pix;
  decode_texture(d, pix);
  if (!t.id) {
    gl_->GenTextures(1, &t.id);
    gl_->BindTexture(TEXTURE_2D, t.id);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, NEAREST);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, NEAREST);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_S, CLAMP_TO_EDGE);
    gl_->TexParameteri(TEXTURE_2D, TEXTURE_WRAP_T, CLAMP_TO_EDGE);
  }
  gl_->BindTexture(TEXTURE_2D, t.id);
  gl_->TexImage2D(TEXTURE_2D, 0, RGBA8, d.tw, d.th, 0, RGBA, UNSIGNED_BYTE, pix.data());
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

bool GlBackend::draw(const GsDraw& d, const GsVtx* v, int n) {
  ++n_draws_;
  if (d.type < 3 && d.type != 6) return refuse("point or line");
  if (d.date) return refuse("destination alpha test");
  if (d.dthe) return refuse("dithering");
  if (d.ate && d.afail != 0 && d.atst != 1) {
    // FB_ONLY with a blend whose result a failing pixel (alpha 0) leaves unchanged: the pixel is dropped. Only its alpha channel (FBA)
    // would differ.
    const bool fails_only_at_zero = (d.atst == 5 && d.aref == 1) || (d.atst == 6 && d.aref == 0) || (d.atst == 7 && d.aref == 0);
    const bool neutral = d.abe && d.bc == 0 && d.bd == 1 && d.ba != 1 && d.bb != 0;
    if (!(d.afail == 1 && fails_only_at_zero && neutral && !d.pabe)) return refuse("alpha test fail mode");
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

  if (have_cur_ && (d.key == cur_key_ || same_state(d, cur_)) && cur_c_->h >= rows_c && (!cur_z_ || cur_z_->h >= rows_c)) {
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
    if (d.tme) {
      bool feedback = false;
      cur_tex_ = texture(d, &feedback);
      if (feedback) return refuse("texture is the frame being drawn");
    }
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
  auto px = [&](const GsVtx& a) { return static_cast<float>(static_cast<double>(static_cast<std::int64_t>(a.x) - d.ofx) / 16.0); };
  auto py = [&](const GsVtx& a) { return static_cast<float>(static_cast<double>(static_cast<std::int64_t>(a.y) - d.ofy) / 16.0); };
  // The pixels the primitive can change: its box inside the scissor. The surfaces are brought up to date for them before it is queued.
  float xmin, xmax, ymin, ymax;
  if (n == 3) {
    xmin = std::min({px(tmp[0]), px(tmp[1]), px(tmp[2])}); xmax = std::max({px(tmp[0]), px(tmp[1]), px(tmp[2])});
    ymin = std::min({py(tmp[0]), py(tmp[1]), py(tmp[2])}); ymax = std::max({py(tmp[0]), py(tmp[1]), py(tmp[2])});
  } else {
    xmin = std::min(px(tmp[0]), px(tmp[1])); xmax = std::max(px(tmp[0]), px(tmp[1]));
    ymin = std::min(py(tmp[0]), py(tmp[1])); ymax = std::max(py(tmp[0]), py(tmp[1]));
  }
  const int ya = std::max(d.sy0, static_cast<int>(std::floor(ymin))), yb = std::min(d.sy1, static_cast<int>(std::ceil(ymax)));
  const int xa = std::max(d.sx0, static_cast<int>(std::floor(xmin))), xb = std::min(d.sx1, static_cast<int>(std::ceil(xmax)));
  if (yb >= ya && xb >= xa) {
    Surf* targets[2] = {cur_c_, cur_z_};
    for (Surf* s : targets) {
      if (!s) continue;
      acquire(*s, std::max(0, xa) >> s->pw_sh, std::max(0, ya) >> s->ph_sh, std::min(s->w - 1, xb) >> s->pw_sh, std::min(s->h - 1, yb) >> s->ph_sh);
    }
    have_cur_ = true;  // a write-back flushed the batch: the state of the next vertices is the same
    cur_ = d;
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
        }
    }
  } else {
    return true;  // nothing of it is inside the scissor
  }
  if (n == 3) {
    for (int i = 0; i < 3; ++i) {
      float t0, t1, t2;
      tc(tmp[i], t0, t1, t2, false);
      verts_.push_back(mk(tmp[i], tmp[2], px(tmp[i]), py(tmp[i]), t0, t1, t2));
    }
  } else {  // sprite: corners of the box, colour, fog and depth from the second vertex
    const GsVtx &a = tmp[0], &b = tmp[1];
    const float x0 = px(a), y0 = py(a), x1 = px(b), y1 = py(b);
    float ua, va, wa, ub, vb, wb;
    tc(a, ua, va, wa, true);
    tc(b, ub, vb, wb, true);
    const HVtx c00 = mk(b, b, x0, y0, ua, va, wa), c10 = mk(b, b, x1, y0, ub, va, wa), c01 = mk(b, b, x0, y1, ua, vb, wa), c11 = mk(b, b, x1, y1, ub, vb, wb);
    verts_.push_back(c00); verts_.push_back(c10); verts_.push_back(c01);
    verts_.push_back(c10); verts_.push_back(c11); verts_.push_back(c01);
  }
  if (verts_.size() > 3 * 4096 || shader_blend(d)) flush_batch();
  return true;
}

void GlBackend::flush_batch() {
  if (verts_.empty() || !have_cur_) {
    verts_.clear();
    have_cur_ = false;
    return;
  }
  const GsDraw& d = cur_;
  Surf* c = cur_c_;
  Surf* z = cur_z_;
  ++n_batches_;
  gl_->BindFramebuffer(FRAMEBUFFER, fbo_);
  gl_->FramebufferTexture2D(FRAMEBUFFER, COLOR_ATTACHMENT0, TEXTURE_2D, c->tex, 0);
  gl_->FramebufferTexture2D(FRAMEBUFFER, DEPTH_ATTACHMENT, TEXTURE_2D, z ? z->tex : 0, 0);
  const GLenum att = COLOR_ATTACHMENT0;
  gl_->DrawBuffers(1, &att);
  if (std::getenv("PS2RT_GL_DEBUG")) {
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
  if (d.tme) {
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
  gl_->BindBuffer(ARRAY_BUFFER, vbo_);
  gl_->BufferData(ARRAY_BUFFER, static_cast<GLsizeiptr>(verts_.size() * sizeof(HVtx)), verts_.data(), STREAM_DRAW);
  gl_->DrawArrays(TRIANGLES, 0, static_cast<GLsizei>(verts_.size()));
  verts_.clear();
  have_cur_ = false;
  if (std::getenv("PS2RT_GL_DEBUG")) {
    const GLenum e = gl_->GetError();
    if (e) std::fprintf(stderr, "[gs-gl] GL error 0x%x after a batch\n", e);
  }
}

std::string GlBackend::stats() const {
  std::string out = "GS gl: " + desc_ + "\n";
  char b[256];
  std::snprintf(b, sizeof b, "GS gl: %llu primitives, %llu batches (%llu with the blend in the shader), %llu textures decoded, %llu cache hits, %llu textures from surfaces, %llu surfaces made, %llu write-backs, %llu dirty surfaces dropped\n",
                static_cast<unsigned long long>(n_draws_), static_cast<unsigned long long>(n_batches_), static_cast<unsigned long long>(n_shader_blends_), static_cast<unsigned long long>(n_tex_up_),
                static_cast<unsigned long long>(n_tex_hit_), static_cast<unsigned long long>(n_tex_surf_), static_cast<unsigned long long>(n_surf_new_),
                static_cast<unsigned long long>(n_writebacks_), static_cast<unsigned long long>(n_lost_));
  out += b;
  for (const auto& up : surfs_) {
    char sb[200];
    std::snprintf(sb, sizeof sb, "GS gl: surface %s psm %02x bp %u bw %u %dx%d bytes %llx-%llx\n", up->depth ? "depth" : "colour", up->psm, up->bp, up->bw, up->w, up->h, static_cast<unsigned long long>(up->lo), static_cast<unsigned long long>(up->hi));
    out += sb;
  }
  for (const auto& kv : wb_cause_) out += "GS gl: " + std::to_string(kv.second) + " write-backs: " + kv.first + "\n";
  out += "GS gl: " + std::to_string(wb_pixels_) + " pixels written back\n";
  for (const auto& kv : refused_) out += "GS gl: refused " + std::to_string(kv.second) + " x " + kv.first + "\n";
  return out;
}

}  // namespace

bool gl_backend_built() { return true; }

std::unique_ptr<GsBackend> make_gl_backend(std::uint8_t* vram, std::string* why) {
  std::string reason;
  auto ctx = gl::create_context(&reason);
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
