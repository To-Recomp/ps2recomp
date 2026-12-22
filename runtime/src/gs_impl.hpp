// SPDX-License-Identifier: GPL-3.0-or-later
// Private state of the Graphics Synthesizer (see gs.hpp / gs_draw.cpp / gs.cpp).
#pragma once

#include <atomic>
#include <mutex>
#include <cstdint>
#include <cstring>

#include "ps2rt/gs.hpp"
#include "ps2rt/gs_mem.hpp"

namespace ps2rt {

struct Gs::Impl {
  using u8 = std::uint8_t;
  using u16 = std::uint16_t;
  using u32 = std::uint32_t;
  using u64 = std::uint64_t;
  using i32 = std::int32_t;
  using i64 = std::int64_t;

  explicit Impl(u8* vram_ptr);
  ~Impl();

  u8* vram;

  // ---- drawing environment ----
  struct Context {
    u64 tex0 = 0, tex1 = 0, clamp = 0, xyoffset = 0, scissor = 0, alpha = 0, test = 0, fba = 0, frame = 0, zbuf = 0;
    u64 miptbp1 = 0, miptbp2 = 0;
  } ctx[2];
  u64 prim = 0, prmodecont = 1, prmode = 0;
  u32 rgba = 0;       // RGBAQ.R/G/B/A packed (R in the low byte)
  u32 q_bits = 0x3F800000u;  // RGBAQ.Q (float bits)
  std::atomic<u64> stat_pixels{0};  // diagnostics (several threads draw sprites of one batch)
  u64 stat_prims = 0;
  u32 s_bits = 0, t_bits = 0;
  u64 uv = 0, fog = 0, texclut = 0, scanmsk = 0, texa = 0, fogcol = 0, dimx = 0, dthe = 0, colclamp = 1, pabe = 0;
  u64 bitbltbuf = 0, trxpos = 0, trxreg = 0, trxdir = 0;

  // ---- vertex queue ----
  struct Vtx {
    i32 x = 0, y = 0;     // 12.4 fixed point, before XYOFFSET
    u32 z = 0;
    u32 rgba = 0;
    u32 fog = 0;
    float s = 0, t = 0, q = 1;
    u32 u = 0, v = 0;     // UV registers, 12.4 fixed point texel coordinates
  };
  Vtx vq[3];
  int vn = 0;

  // ---- CLUT buffer ----
  u32 clut_raw[512] = {};
  u8 clut_is16[512] = {};
  u32 clut_rgba[512] = {};   // decoded with TEXA
  bool clut_dirty = false;
  u32 cbp0 = 0, cbp1 = 0;

  // ---- transfers ----
  bool xfer_active = false;
  int xfer_dir = 0;                  // TRXDIR of the active transfer (0 host->local, 1 local->host)
  int xpsm = 0;
  u32 xbp = 0, xbw = 0, xsax = 0, xsay = 0, xw = 0, xh = 0, xorder = 0;
  u64 xtotal = 0, xdone = 0;
  u8 carry[4] = {};
  int ncarry = 0;
  u8 rbuf[4] = {};
  int rpos = 0, rlen = 0;

  // ---- privileged registers / interrupts ----
  u64 priv[0x10] = {};   // by offset >> 4 for the display registers (offsets below 0x100)
  std::mutex pmu;        // csr, imr, irq, siglblid and the display registers: the EE reads them while the GS is drawing
  u32 csr = 0;           // flags 0..4
  u32 imr = 0x7F00;
  u64 siglblid = 0;
  bool irq = false;

  // ---- drawing (gs_draw.cpp) ----
  void write_reg(u8 reg, u64 value);
  void event(u8 reg, u64 value);  // SIGNAL, FINISH, LABEL: the interrupt state only
  void kick(u64 xyz, bool has_f, bool do_kick);
  void load_clut(const Context& c);
  void rebuild_clut();

  // ---- transfers (gs.cpp) ----
  void start_transfer(int dir);
  void host_write(const u8* data, std::size_t bytes);
  void host_read(u8* out, std::size_t bytes);
  void local_copy();
  bool frame_compose(Frame& out);

  struct Draw;
  void draw_primitive();
  void draw_triangle(const Draw& d, const Vtx& a, const Vtx& b, const Vtx& c);
  void draw_line(const Draw& d, const Vtx& a, const Vtx& b);
  // mode 0: draw now (large sprites may use several threads); 1: from the vertex queue, may be queued in the batch; 2: run by a
  // batch worker (no queueing, no nested threads).
  void draw_sprite(const Draw& d, const Vtx& a, const Vtx& b, int mode);
  // Textured blits that do not overlap are collected and drawn in parallel; every other access to the drawing state or to local
  // memory finishes the batch first (flush_batch), so the result is the same as drawing them one by one in order.
  struct Batch;
  Batch* batch = nullptr;
  bool batch_has = false;
  bool defer_sprite(const Draw& d, const Vtx& a, const Vtx& b, i64 x0, i64 y0, i64 x1, i64 y1);
  // Triangles are collected the same way and drawn in bands of rows, one thread per band, each band drawing its triangles in the
  // order they were kicked (every pixel is owned by one band, so the result does not depend on the number of threads). The rules
  // that keep a batch equal to drawing one by one are in defer_tri().
  struct TriJob;
  struct TriBatch;
  TriBatch* tris = nullptr;
  bool tris_has = false;
  u64 state_ver = 0;   // counts writes to registers a primitive captures; equal versions and PRIM attributes give equal Draws
  u64 draw_key = 0;    // the key of the Draw being built by draw_primitive()
  bool defer_tri(const Draw& d, const TriJob& job);
  void raster_tri(const Draw& d, const TriJob& job, int y0, int y1, u64& count);
  void flush_tris();
  void flush_sprites();
  void flush_batch();  // both of the above
  bool pending() const { return batch_has || tris_has; }
  int raster_threads = -1;  // -1: the host's pool, 0: no extra threads (tests compare the two)
  void draw_point(const Draw& d, const Vtx& a);
  struct Frag;
  void pixel(const Draw& d, const Frag& f, u64& count);
  u32 tex_fetch(const Draw& d, int u, int v) const;
  u32 tex_sample(const Draw& d, double u, double v, bool linear) const;
};

}  // namespace ps2rt
