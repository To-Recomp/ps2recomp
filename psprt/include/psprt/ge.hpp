// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Software Graphics Engine: a display-list interpreter and rasterizer that draws into guest memory (VRAM or RAM).
//
// Execution model: lists run synchronously. enqueue() and update_stall() execute the list up to its stall address, FINISH/END, so by the time
// the HLE call returns every list is either complete or stalled and sceGeDrawSync/ListSync never have to wait. Lists are queued in order: a
// stalled list holds back the ones behind it (a head-queued list goes in front). FINISH/SIGNAL events are collected and delivered to the guest
// callbacks (in interrupt context) when the HLE call has run the queue.
//
// Callback arguments (call_guest, interrupt context): signal_func(signal & 0xffff, signal_arg, list id), finish_func(finish data & 0xffff, finish_arg, list id).
// The callback used is the one whose id was given to enqueue (cbid); an unknown id delivers nothing. The events of a run are delivered when
// enqueue / update_stall have finished running the queue (so a callback may queue lists again). SIGNAL behaviours: handler
// (1 suspend, 2 continue, 3 pause: all continue at once), 8 sync (nothing), 0x10 JUMP, 0x11 CALL, 0x12 RET, 0x13/0x14 RJUMP/RCALL (relative to
// BASE/OFFSETADDR), 0x15/0x16 OJUMP/OCALL (relative to ORIGIN). The signal acts when the END command that follows it executes.
//
// Supported: every state command of the game's lists (matrices with data ports, viewport/offset/scissor, enables, texture state with all
// formats incl. CLUT4/8/16/32 and DXT1/3/5, swizzling, CLUT load with shift/mask/start, tex funcs, blend, alpha/stencil/depth tests, logic op,
// colour/alpha mask, clear mode, fog (linear in the view z), lighting (ambient, diffuse, specular, powered diffuse; directional/point/spot; separate
// specular colour) written after the hardware's equations (PPSSPP's software renderer, itself checked against a PSP), texture matrix generation, block transfer),
// vertex decoding of every component type (weights up to 8 with BONE matrices; morph vertices use the first target), index 8/16/32, through mode,
// points, lines, line strips, triangles, strips, fans and rectangles (rect/sprite through mode is exact pixel for pixel; sampling is
// nearest in 2D and perspective-correct, bilinear when the mag filter asks for it, in 3D).
// The alpha channel of the frame buffer is its stencil: only the stencil operations write it (a draw with the stencil test off keeps the old alpha);
// 5551 has one stencil bit, 4444 four, 565 none (it compares as 0).
// Limits: BEZIER/SPLINE are skipped (logged), BBOX always reports "visible" (BJUMP never jumps), no dithering; blend, fog and texture-function
// arithmetic rounds within one level of the hardware, environment-mapped texgen falls back to UV, a command budget of 100M per run aborts runaway lists,
// the vertex z range is clipped only at the near plane, framebuffer/z writes need the range to be backed by memory.
#include <map>
#include <string>
#include <vector>

#include "psprt/state.hpp"
#include "psprt/types.hpp"

namespace psprt {

class Machine;

struct GeCallbackData {
  u32 signal_func, signal_arg, finish_func, finish_arg;
};

struct GeEvent {
  bool finish;
  int cb;
  u32 value, list;
};

class Ge {
 public:
  enum Status { kDone = 0, kQueued = 1, kDrawing = 2, kStalled = 3, kPaused = 4 };

  explicit Ge(Machine& m);
  // Queues a list (stall 0 = none) and runs the queue. Returns the list id (>= 1). `arg` (the pspGeListArgs pointer) is not used.
  u32 enqueue(u32 list, u32 stall, u32 cbid, u32 arg, bool head);
  // Moves the stall address of a list and runs the queue. Returns 0.
  s32 update_stall(u32 id, u32 stall);
  // Status of a list (kDone for finished/unknown ids); draw_status() is kDone when no list is pending.
  s32 list_status(u32 id) const;
  int draw_status() const;
  // Drops every unfinished list (sceGeBreak).
  void cancel_all();

  u32 set_callback(u32 signal_func, u32 signal_arg, u32 finish_func, u32 finish_arg);  // returns its id (>= 0)
  bool unset_callback(u32 id);
  void on_vblank() {}
  void sync(Ar& ar);  // save state: registers, matrices, the lists a stall holds back; the hi-res copies are made again

  // Internal resolution 1..4. With n > 1 every primitive drawn into a buffer the display has shown is drawn a second time, by the same code with its
  // screen coordinates multiplied by n, into a copy of that buffer that has n times the pixels each way (the same pixel format, so blending, the alpha
  // test, the stencil in the alpha channel and the write masks are the hardware's at every size; textures are still read from guest memory, and the level
  // of detail is the one of the 1x draw). The guest never sees the copy: only the picture of the display is made from it (hires_frame). What other code
  // writes into the buffer (the CPU, a DMA, the block transfer) is noticed by comparing the guest's buffer with what the GE left there, and copied in.
  void set_scale(int n);
  // How long the copies may be drawn on in one picture (wall clock, nanoseconds; 0: without limit; the default is 8 ms, PSPRT_HI_BUDGET_MS changes it). A
  // picture of thousands of overlapping primitives (the swirl into a battle) costs sc x sc times more on a copy and would hold the game back to a few
  // pictures a second: the primitives after the budget is spent are drawn at 1x only and the reconcile copies their pixels into the copy, enlarged.
  void set_hi_budget_ns(long long ns) { hi_budget_ns_ = ns; }
  u64 hi_skipped() const { return hi_skipped_; }  // primitives drawn at 1x only because the budget was spent
  int scale() const { return sc_; }
  // sceDisplaySetFrameBuf: the buffer is shown from now on, so it gets a copy (the first frames of a buffer are drawn without one).
  void note_display(u32 addr, u32 linesize, u32 format);
  // The picture of the display buffer at the internal resolution (RGBA, 480*n x 272*n); false when that buffer has no copy yet.
  bool hires_frame(u32 addr, u32 linesize, u32 format, std::vector<u32>& rgba, int& w, int& h);

  // Statistics: how often each command number was executed, and the primitives drawn.
  std::map<u32, u64> command_counts;
  u64 prims = 0, triangles = 0, sprites = 0;
  u64 sprite_pixels = 0, triangle_pixels = 0, textured_pixels = 0, blended_pixels = 0;  // pixels the rasteriser covered (before the tests)
  // Primitives (and patch commands) drawn with state the rasteriser may only approximate: lighting, fog, stencil test, DXT textures, morphing,
  // skinning, indexed vertices, patches. Printed with PSPRT_STATS; a feature that never shows up in a game's pictures needs no further work.
  std::map<std::string, u64> features;

 private:
  struct List {
    int id, cb;
    u32 start, pc, stall;
    std::vector<u32> calls;
    int state;
  };
  struct TexLevel {
    int bufw = 0, w = 0, h = 0, vrows = 0;
    const u8* mem = nullptr;
    u32 bytes = 0;  // how far the level reaches from mem
  };
  struct Tex {
    u32 addr = 0;
    int bufw = 0, w = 0, h = 0, fmt = 0;
    bool swizzle = false, clamp_u = false, clamp_v = false, linear = false;
    int vrows = 0;
    int clut_fmt = 0, clut_shift = 0, clut_mask = 0xff, clut_start = 0;
    const u8* mem = nullptr;
    // Mipmaps: levels[0] is the base image (the fields above); `levels_n` counts the levels the hardware may use (TEXMODE bits 16..18 + 1).
    TexLevel levels[8];
    int levels_n = 1;
    int min_filter = 0;       // TEXFILTER bits 0..2: 0 nearest, 1 linear, 4 nearest/mip-nearest, 5 linear/mip-nearest, 6 nearest/mip-linear, 7 linear/mip-linear
    int lod_mode = 0;         // TEXLEVEL bits 0..1: 0 auto, 1 constant, 2 slope
    float lod_bias = 0;       // TEXLEVEL bits 16..23, signed, in sixteenths
  };
  struct Vtx {
    float x, y, z, iw;   // screen position (pixels, depth in 0..65535), 1/w (1 in through mode)
    float u, v;          // texture coordinates (texels in through mode; multiplied by iw otherwise)
    float c[4];          // colour 0..255 (r, g, b, a)
    float sc[3];         // secondary (separate specular) colour 0..255, added after the texture function
    float fog;           // 0..1, 1 = no fog
  };

  struct Target;
  // ---- internal resolution ----
  struct Hi {
    u32 addr = 0, zaddr = 0;
    int stride = 0, fmt = 0, zstride = 0;
    std::vector<u8> fb, ref, z;  // the copy, the guest's buffer as the GE left it, the copy of the depth buffer
    int dx0 = 0, dy0 = 0, dx1 = 0, dy1 = 0;  // what the GE drew since `ref` was brought up to date (1x pixels, x1/y1 exclusive)
  };
  struct DispBuf {
    u32 addr;
    int stride, fmt;
  };
  Hi* hi_for(const Target& T);
  void hi_pass(int type, std::vector<Vtx>& verts, int n);
  void hi_reconcile(Hi& h);
  void hi_sync_ref(Hi& h);
  void hi_replicate(Hi& h, int x0, int y0, int x1, int y1);
  void note_dirty(float x0, float y0, float x1, float y1);
  int sc_ = 1;  // [video] resolution
  int hs_ = 1;  // scale of the primitive being drawn: 1 on the guest's buffers, sc_ on a copy
  std::vector<Hi> hi_;
  std::vector<DispBuf> displays_;
  long long hi_budget_ns_ = -1, hi_spent_ns_ = 0;  // -1: not read yet
  u64 hi_picture_ = ~0ull, hi_skipped_ = 0;
  Hi* hi_cur_ = nullptr;  // the copy the primitive being drawn updates (the 1x draw records what it touches in its dirty box)
  void run();
  void deliver_events();
  u8* mem(u32 addr, u32 len) const;
  void exec(List& l, u32 op, u32 data);
  void prim(u32 data);
  void transfer();
  void load_clut();
  struct VLayout {
    int size = 0, wo = 0, to = 0, co = 0, no = 0, po = 0;
    int wfmt = 0, tfmt = 0, cfmt = 0, nfmt = 0, pfmt = 0, nw = 0;
    bool through = false;
  } vl_;
  void decode_vertex(const u8* p, Vtx& out) const;
  void to_screen(Vtx& v) const;
  void draw(int type, Vtx* v, int n);
  void tri3d(const Vtx& a, const Vtx& b, const Vtx& c);
  void tri(const Vtx& a, const Vtx& b, const Vtx& c3);
  void rect(const Vtx& a, const Vtx& b);
  void line(const Vtx& a, const Vtx& b);
  void point(const Vtx& a);
  void fragment(int x, int y, float z, float iw, float u, float v, const float* col, const float* sc, float fog);
  bool setup_target();
  bool setup_tex();
  // How a primitive samples its texture: decided once from the level of detail (the same for every pixel of the primitive).
  struct Plan {
    int l0 = 0, l1 = -1;  // the level, and the second level of a blend (-1: none)
    bool lin0 = false, lin1 = false;
    float f = 0, ru0 = 1, rv0 = 1, ru1 = 1, rv1 = 1;  // blend weight of l1; texel scale of each level relative to the base image
  };
  u32 texel(const TexLevel& L, int x, int y) const;
  u32 texel_dxt(const TexLevel& L, int x, int y) const;
  struct RowDecoder;  // the texels of a row of one level as 8888 (ge_raster.cpp)
  u32 level_nearest(const TexLevel& L, float ru, float rv, float u, float v) const;
  u32 level_linear(const TexLevel& L, float ru, float rv, float u, float v) const;
  u32 sample(float u, float v) const;
  u32 sample_blend(float u, float v) const;
  void set_lod(float texels_per_pixel);
  void ensure_clut();
  void blend_px(const Target& T, const int* src, u32 old, int* res) const;
  void tex_func(const Target& T, int& r, int& g, int& b, int& a, u32 tx) const;
  void shade(const Target& T, int x, int y, float z, int r, int g, int b, int a, u32 tx, const int* sc, int fogf) const;
  void clear_fragment(const Target& T, int x, int y, float z, int r, int g, int b, int a) const;
  struct SimplePlan;  // what composite_simple works out once per primitive (ge_raster.cpp)
  void plan_simple(SimplePlan& P, const Target& T, int r, int g, int b, int a) const;
  void composite_simple(const SimplePlan& P, const Target& T, int y, int x0, int n, const u32* texels, int r, int g, int b, int a, const u32* vcol = nullptr) const;
  bool texture_overlaps_target(const Target& T) const;
  void clear_row(const Target& T, int y, int x0, int x1, float z, int r, int g, int b, int a) const;
  void signal_event(bool finish, const List& l, u32 value);
  u32 rel_addr(u32 data) const;
  float fl(u32 idx) const;

  u32 reg_[256] = {};
  float world_[12] = {}, view_[12] = {}, proj_[16] = {}, tgen_[12] = {}, bone_[96] = {};
  u32 world_i_ = 0, view_i_ = 0, proj_i_ = 0, tgen_i_ = 0, bone_i_ = 0;
  u32 base_ = 0, offset_addr_ = 0, origin_ = 0, vaddr_ = 0, iaddr_ = 0;
  u8 clut_raw_[1024] = {};
  u32 clut_dec_[512] = {};  // the CLUT in 8888 (256 entries in the 32-bit format, else 512), valid when clut_ok_ and decoded for clut_dec_fmt_
  int clut_dec_fmt_ = -1;
  bool clut_ok_ = false;
  u32 prev_signal_ = 0;
  bool prev_was_signal_ = false;

  // Per-draw snapshot.
  struct Target {
    u8 *fb = nullptr, *zb = nullptr;
    u32 fb_addr = 0, zb_addr = 0;
    int fb_stride = 0, z_stride = 0, fmt = 3;
    int sx1 = 0, sy1 = 0, sx2 = 0, sy2 = 0;  // scissor, x2/y2 exclusive
    bool through = false;
    bool clear = false, clear_color = false, clear_alpha = false, clear_depth = false;
    bool blend = false, atest = false, stest = false, ztest = false, zwrite = false, logic = false, tex = false, fog = false, flat = false;
    int tfunc = 0;
    bool talpha = false, tdouble = false;
    // The registers the pixel pipeline reads, decoded once per draw.
    u32 wmask = 0, pm16 = 0;  // colour/alpha write mask (a set bit keeps the old value) and its packing to the 16-bit format
    int env[3] = {};          // texture environment colour
    bool ctest = false;
    u32 cfunc = 0, cmask = 0, cref = 0;
    u32 afunc = 0;
    int amask = 0, aref = 0;  // alpha test: the reference already masked
    int fogc[3] = {};
    u32 sfunc = 0, sop_fail = 0, sop_zfail = 0, sop_pass = 0;
    int sref = 0, smask = 0;
    u32 zfunc = 0;
    u32 bsrc = 0, bdst = 0, beq = 0;
    int fixa[4] = {}, fixb[4] = {};
    u32 lop = 0;
  } t_;
  Tex tex_;
  Plan plan_;
  float lod_ = 0;  // level of detail (log2 of texels per pixel plus the bias) of the primitive being drawn
  Machine& m_;

  std::vector<List> queue_;
  int next_id_ = 1;
  std::vector<GeEvent> events_;
  std::vector<GeCallbackData> cbs_;
  std::vector<bool> cb_used_;
};


}  // namespace psprt
