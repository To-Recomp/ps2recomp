// SPDX-License-Identifier: GPL-3.0-or-later
// Software GPU: GP0 command decoder + rasterizer, GP1 display control, GPUSTAT/GPUREAD and video timing (psx-spx "GPU").
#include "ps1rt/gpu.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>

#include "gpu_png.hpp"
#include "ps1rt/machine.hpp"

namespace ps1rt {
namespace {

constexpr int kVramW = 1024, kVramH = 512;

// Ordered dither offsets added to the 8-bit colour before it is cut to 5 bits (indexed [y&3][x&3] with VRAM coordinates).
constexpr int kDither[4][4] = {{-4, 0, -3, 1}, {2, -2, 3, -1}, {-3, 1, -4, 0}, {3, -1, 2, -2}};

constexpr int sx11(u32 v) { return static_cast<int>(static_cast<s32>(v << 21) >> 21); }  // sign-extend 11 bits

// floor(a / b) for b > 0
inline s64 floordiv(s64 a, s64 b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }
// a / b rounded to nearest (ties up), b > 0
inline s64 divround(s64 a, s64 b) { return floordiv(2 * a + b, 2 * b); }

inline int clamp255(s64 v) { return v < 0 ? 0 : v > 255 ? 255 : static_cast<int>(v); }

struct Vtx {
  int x = 0, y = 0;        // screen position (drawing offset already applied)
  int u = 0, v = 0;        // texture coordinates (0..255)
  int r = 0, g = 0, b = 0; // colour (0..255)
};

}  // namespace

struct Gpu::Impl {
  explicit Impl(Machine& machine) : m(machine), vram(kVramW * kVramH, 0) {
    tgt.px = vram.data();
    reset();
  }

  Machine& m;
  std::vector<u16> vram;

  // GP0 draw-mode state (E1..E6).
  u32 tpx = 0, tpy = 0, semi = 0, depth = 0;
  bool dither = false, draw_display = false, tex_disable = false, xflip = false, yflip = false;
  u32 twin_raw = 0;  // E2 value as written (for GP1(10h))
  int tw_mx = 0, tw_my = 0, tw_ox = 0, tw_oy = 0;
  u32 da_tl_raw = 0, da_br_raw = 0, off_raw = 0;
  int da_x1 = 0, da_y1 = 0, da_x2 = 0, da_y2 = 0, off_x = 0, off_y = 0;
  bool set_mask = false, check_mask = false;
  u32 clut_x = 0, clut_y = 0;

  // Display state (GP1).
  u32 disp_x = 0, disp_y = 0, hr1 = 0x200, hr2 = 0xc00, vr1 = 0x10, vr2 = 0x100, dmode = 0, dma_dir = 0;
  bool disp_off = true, irq_flag = false, allow_tex_disable = false;
  u32 latch = 0;  // GPUREAD value outside a VRAM->CPU transfer

  // GP0 command assembly.
  enum class St { Idle, Params, PolyLine, CpuToVram } st = St::Idle;
  u32 buf[16] = {};
  u32 have = 0, need = 0;
  // polyline
  Vtx pl_prev;
  u32 pl_n = 0, pl_color = 0;
  bool pl_got_color = false;
  // CPU->VRAM
  int tx0 = 0, ty0 = 0, tw = 0, th = 0;
  u32 t_pos = 0, t_total = 0;  // pixels moved / to move
  // VRAM->CPU
  bool rd_active = false;
  int rx0 = 0, ry0 = 0, rw = 0, rh = 0;
  u32 r_pos = 0, r_total = 0;

  // Internal resolution. VRAM above stays the game's 1024x512 (everything the program can read or time depends on it only); with `sc` > 1 every drawing
  // command is also rasterized into `hv`, a copy of VRAM with sc times the pixels in each direction, by the same code with the coordinates multiplied
  // (textures are still read from the 1x VRAM), and the display shows that copy. Uploads, fills and copies reach both.
  int sc = 1;
  std::vector<u16> hv;
  struct Target {
    u16* px = nullptr;
    int stride = kVramW, scale = 1;
  } tgt;
  int cx1 = 0, cy1 = 0, cx2 = 0, cy2 = 0;  // the clip box of the current target (the drawing area, scaled)
  int lim_w = 1023, lim_h = 511;           // the largest polygon the hardware draws, scaled

  // Timing.
  u64 origin = 0;       // CPU cycle of scanline 0 of the current frame
  bool vb_raised = false;
  u64 frames = 0;
  u32 field = 0;

  // ---- timing helpers -------------------------------------------------------------------------------------------------------------
  bool pal() const { return (dmode >> 3) & 1; }
  u32 cps() const { return pal() ? 2168 : 2153; }  // 3413 (3406) video clocks at 53.69 (53.20) MHz in 33.87 MHz CPU cycles
  u32 lines() const { return pal() ? 314 : 263; }
  u32 vblank_line() const { return pal() ? 256 : 240; }
  u64 frame_cycles() const { return static_cast<u64>(cps()) * lines(); }
  u64 pos_in_frame() const {
    const u64 now = m.cpu.cycles;
    return now >= origin ? (now - origin) % frame_cycles() : 0;
  }
  u32 cur_line() const { return static_cast<u32>(pos_in_frame() / cps()); }
  bool in_vblank() const { return cur_line() >= vblank_line(); }
  bool in_hblank() const { return pos_in_frame() % cps() >= static_cast<u64>(cps()) * 2560 / 3413; }

  void tick(u64 now) {
    for (;;) {
      const u64 vb = origin + static_cast<u64>(vblank_line()) * cps();
      if (!vb_raised && now >= vb) {
        vb_raised = true;
        ++frames;
        m.raise(Irq::VBlank);
        continue;
      }
      const u64 end = origin + frame_cycles();
      if (now >= end) {
        origin = end;
        vb_raised = false;
        field ^= 1;
        continue;
      }
      break;
    }
  }

  // ---- registers ------------------------------------------------------------------------------------------------------------------
  u32 gpustat() const {
    u32 s = tpx | tpy << 4 | semi << 5 | depth << 7 | (dither ? 1u << 9 : 0) | (draw_display ? 1u << 10 : 0) | (set_mask ? 1u << 11 : 0) |
            (check_mask ? 1u << 12 : 0) | 1u << 13 | ((dmode >> 7) & 1) << 14 | (tex_disable ? 1u << 15 : 0);
    s |= ((dmode >> 6) & 1) << 16 | (dmode & 3) << 17 | ((dmode >> 2) & 1) << 19 | ((dmode >> 3) & 1) << 20 | ((dmode >> 4) & 1) << 21 |
         ((dmode >> 5) & 1) << 22 | (disp_off ? 1u << 23 : 0) | (irq_flag ? 1u << 24 : 0);
    s |= 1u << 26 | (rd_active ? 1u << 27 : 0) | 1u << 28 | dma_dir << 29;
    u32 req = 0;
    switch (dma_dir) {
      case 0: req = 0; break;
      case 1: req = 1; break;
      case 2: req = 1; break;                 // ready to receive a DMA block (bit 28)
      case 3: req = rd_active ? 1 : 0; break;  // ready to send VRAM to CPU (bit 27)
    }
    s |= req << 25;
    // Bit 31: in interlaced mode the field being drawn; otherwise 0 in vblank and the odd/even scanline during the picture.
    if ((dmode >> 5) & 1) s |= field << 31;
    else if (!in_vblank()) s |= (cur_line() & 1) << 31;
    return s;
  }

  u32 gpuread() {
    if (rd_active) {
      u32 w = 0;
      for (int k = 0; k < 2; ++k) {
        const u32 i = r_pos < r_total ? r_pos : r_total ? r_total - 1 : 0;
        const int px = (rx0 + static_cast<int>(i % rw)) & 1023, py = (ry0 + static_cast<int>(i / rw)) & 511;
        w |= static_cast<u32>(vram[py * kVramW + px]) << (16 * k);
        if (r_pos < r_total) ++r_pos;
      }
      if (r_pos >= r_total) rd_active = false;
      latch = w;
      return w;
    }
    return latch;
  }

  void reset() {
    tpx = tpy = semi = depth = 0;
    dither = draw_display = tex_disable = xflip = yflip = false;
    twin_raw = 0;
    tw_mx = tw_my = tw_ox = tw_oy = 0;
    da_tl_raw = da_br_raw = off_raw = 0;
    da_x1 = da_y1 = da_x2 = da_y2 = off_x = off_y = 0;
    set_mask = check_mask = false;
    disp_x = disp_y = 0;
    hr1 = 0x200;
    hr2 = 0xc00;
    vr1 = 0x10;
    vr2 = 0x100;
    dmode = 0;
    dma_dir = 0;
    disp_off = true;
    irq_flag = false;
    allow_tex_disable = false;
    reset_fifo();
  }
  void reset_fifo() {
    st = St::Idle;
    have = need = 0;
    rd_active = false;
  }

  void gp1(u32 w) {
    const u32 op = w >> 24, a = w & 0xffffff;
    switch (op) {
      case 0x00: reset(); latch = 0; break;
      case 0x01: reset_fifo(); break;
      case 0x02: irq_flag = false; break;
      case 0x03: disp_off = a & 1; break;
      case 0x04: dma_dir = a & 3; break;
      case 0x05: disp_x = a & 0x3ff; disp_y = (a >> 10) & 0x1ff; break;
      case 0x06: hr1 = a & 0xfff; hr2 = (a >> 12) & 0xfff; break;
      case 0x07: vr1 = a & 0x3ff; vr2 = (a >> 10) & 0x3ff; break;
      case 0x08: dmode = a & 0xff; break;
      case 0x09: allow_tex_disable = a & 1; break;
      default:
        if (op >= 0x10 && op <= 0x1f) {
          switch (a & 0xf) {
            case 2: latch = twin_raw; break;
            case 3: latch = da_tl_raw; break;
            case 4: latch = da_br_raw; break;
            case 5: latch = off_raw; break;
            case 7: latch = 2; break;  // GPU version: "new" GPU type
            case 8: latch = 0; break;
            default: break;            // keeps the previous latch value
          }
        }
        break;
    }
  }

  // ---- VRAM transfers -------------------------------------------------------------------------------------------------------------
  static void rect_args(u32 xy, u32 wh, int& x, int& y, int& w, int& h) {
    x = xy & 0x3ff;
    y = (xy >> 16) & 0x1ff;
    w = static_cast<int>(((wh & 0x3ff) - 1) & 0x3ff) + 1;
    h = static_cast<int>((((wh >> 16) & 0x1ff) - 1) & 0x1ff) + 1;
  }

  // ---- internal resolution ----------------------------------------------------------------------------------------------------
  void to_1x() {
    tgt = {vram.data(), kVramW, 1};
    cx1 = da_x1;
    cy1 = da_y1;
    cx2 = da_x2;
    cy2 = da_y2;
    lim_w = 1023;
    lim_h = 511;
  }
  void to_hi() {
    tgt = {hv.data(), kVramW * sc, sc};
    cx1 = da_x1 * sc;
    cy1 = da_y1 * sc;
    cx2 = (da_x2 + 1) * sc - 1;
    cy2 = (da_y2 + 1) * sc - 1;
    lim_w = 1023 * sc;
    lim_h = 511 * sc;
  }
  Vtx scaled(Vtx v) const {
    v.x *= sc;
    v.y *= sc;
    return v;
  }
  // The hi-res copy of the whole VRAM from the 1x one (a scale change, a loaded state): every pixel repeated sc x sc times.
  void rebuild_hv() {
    if (sc <= 1) {
      hv.clear();
      hv.shrink_to_fit();
      return;
    }
    hv.assign(static_cast<size_t>(kVramW) * sc * kVramH * sc, 0);
    for (int y = 0; y < kVramH; ++y) {
      u16* row0 = &hv[static_cast<size_t>(y) * sc * kVramW * sc];
      for (int x = 0; x < kVramW; ++x)
        for (int k = 0; k < sc; ++k) row0[x * sc + k] = vram[y * kVramW + x];
      for (int k = 1; k < sc; ++k) std::memcpy(row0 + static_cast<size_t>(k) * kVramW * sc, row0, sizeof(u16) * kVramW * sc);
    }
  }
  void set_scale(int n) {
    n = std::clamp(n, 1, 4);
    if (n == sc) return;
    sc = n;
    rebuild_hv();
    to_1x();
  }

  void write_masked(int x, int y, u16 v) {
    u16& d = vram[(y & 511) * kVramW + (x & 1023)];
    if (check_mask && (d & 0x8000)) {
      return;
    }
    d = v | (set_mask ? 0x8000 : 0);
    if (sc > 1) {  // the same pixel, sc x sc times, each by its own mask bit
      const int hw = kVramW * sc;
      for (int j = 0; j < sc; ++j)
        for (int i = 0; i < sc; ++i) {
          u16& h = hv[static_cast<size_t>(((y & 511) * sc + j)) * hw + (x & 1023) * sc + i];
          h = v | (set_mask ? 0x8000 : 0);
        }
    }
  }

  void cpu_to_vram_word(u32 w) {
    for (int k = 0; k < 2 && t_pos < t_total; ++k, ++t_pos) {
      write_masked(tx0 + static_cast<int>(t_pos % tw), ty0 + static_cast<int>(t_pos / tw), static_cast<u16>(w >> (16 * k)));
    }
    if (t_pos >= t_total) st = St::Idle;
  }

  void fill() {
    const u32 c = buf[0];
    const u16 px = static_cast<u16>(((c & 0xff) >> 3) | (((c >> 8) & 0xff) >> 3) << 5 | (((c >> 16) & 0xff) >> 3) << 10);
    const int x = buf[1] & 0x3f0, y = (buf[1] >> 16) & 0x1ff;
    const int w = static_cast<int>((((buf[2] & 0x3ff) + 0xf) & ~0xfu)), h = static_cast<int>((buf[2] >> 16) & 0x1ff);
    for (int j = 0; j < h; ++j) {
      u16* row = &vram[((y + j) & 511) * kVramW];
      for (int i = 0; i < w; ++i) row[(x + i) & 1023] = px;
    }
    if (sc > 1) {
      const int hw = kVramW * sc;
      for (int j = 0; j < h; ++j)
        for (int b = 0; b < sc; ++b) {
          u16* row = &hv[static_cast<size_t>(((y + j) & 511) * sc + b) * hw];
          for (int i = 0; i < w; ++i)
            for (int a = 0; a < sc; ++a) row[((x + i) & 1023) * sc + a] = px;
        }
    }
  }

  void vram_to_vram() {
    int sx, sy, dx, dy, w, h, w2, h2;
    rect_args(buf[1], buf[3], sx, sy, w, h);
    rect_args(buf[2], buf[3], dx, dy, w2, h2);
    std::vector<u16> tmp(static_cast<size_t>(w) * h);
    for (int j = 0; j < h; ++j)
      for (int i = 0; i < w; ++i) tmp[static_cast<size_t>(j) * w + i] = vram[((sy + j) & 511) * kVramW + ((sx + i) & 1023)];
    // The hi-res copy moves its own pixels (what was drawn there at sc times the detail), not the 1x ones repeated.
    std::vector<u16> htmp;
    const int hw = kVramW * sc, W = w * sc, H = h * sc;
    if (sc > 1) {
      htmp.resize(static_cast<size_t>(W) * H);
      for (int j = 0; j < h; ++j)
        for (int b = 0; b < sc; ++b)
          for (int i = 0; i < w; ++i)
            for (int a = 0; a < sc; ++a)
              htmp[static_cast<size_t>(j * sc + b) * W + (i * sc + a)] = hv[static_cast<size_t>(((sy + j) & 511) * sc + b) * hw + (((sx + i) & 1023) * sc + a)];
    }
    for (int j = 0; j < h; ++j)
      for (int i = 0; i < w; ++i) {
        u16& d = vram[((dy + j) & 511) * kVramW + ((dx + i) & 1023)];
        const bool skip = check_mask && (d & 0x8000);
        write_masked(dx + i, dy + j, tmp[static_cast<size_t>(j) * w + i]);
        if (sc > 1 && !skip)
          for (int b = 0; b < sc; ++b)
            for (int a = 0; a < sc; ++a)
              hv[static_cast<size_t>(((dy + j) & 511) * sc + b) * hw + (((dx + i) & 1023) * sc + a)] =
                  htmp[static_cast<size_t>(j * sc + b) * W + (i * sc + a)] | (set_mask ? 0x8000 : 0);
      }
  }

  // ---- rasterizer -----------------------------------------------------------------------------------------------------------------
  // Per-primitive state.
  bool p_tex = false, p_raw = false, p_semi = false, p_dith = false;

  // Fetches a texel (RGB555 + bit15; 0 = transparent) at texture coordinates u,v after the texture window.
  u16 texel(int u, int v) const {
    u = (u & ~(tw_mx * 8)) | ((tw_ox & tw_mx) * 8);
    v = (v & ~(tw_my * 8)) | ((tw_oy & tw_my) * 8);
    const int bx = static_cast<int>(tpx) * 64, by = static_cast<int>(tpy) * 256;
    const u16* row = &vram[((by + v) & 511) * kVramW];
    if (depth == 0) {
      const u16 hw = row[(bx + (u >> 2)) & 1023];
      const int idx = (hw >> ((u & 3) * 4)) & 0xf;
      return vram[(clut_y & 511) * kVramW + ((clut_x * 16 + idx) & 1023)];
    }
    if (depth == 1) {
      const u16 hw = row[(bx + (u >> 1)) & 1023];
      const int idx = (hw >> ((u & 1) * 8)) & 0xff;
      return vram[(clut_y & 511) * kVramW + ((clut_x * 16 + idx) & 1023)];
    }
    return row[(bx + u) & 1023];
  }

  // Final pixel write. r,g,b are 8-bit; `texel_semi` says whether semi-transparency applies to this pixel.
  inline void put(int x, int y, int r, int g, int b, bool semi_px, bool dith) {
    u16& d = tgt.px[static_cast<size_t>(y) * tgt.stride + x];
    if (check_mask && (d & 0x8000)) return;
    if (dith) {
      const int dv = kDither[(y / tgt.scale) & 3][(x / tgt.scale) & 3];
      r = clamp255(r + dv);
      g = clamp255(g + dv);
      b = clamp255(b + dv);
    }
    int r5 = r >> 3, g5 = g >> 3, b5 = b >> 3;
    if (semi_px) {
      const int br = d & 31, bg = (d >> 5) & 31, bb = (d >> 10) & 31;
      switch (semi) {
        case 0: r5 = (br + r5) >> 1; g5 = (bg + g5) >> 1; b5 = (bb + b5) >> 1; break;
        case 1: r5 = std::min(31, br + r5); g5 = std::min(31, bg + g5); b5 = std::min(31, bb + b5); break;
        case 2: r5 = std::max(0, br - r5); g5 = std::max(0, bg - g5); b5 = std::max(0, bb - b5); break;
        default: r5 = std::min(31, br + (r5 >> 2)); g5 = std::min(31, bg + (g5 >> 2)); b5 = std::min(31, bb + (b5 >> 2)); break;
      }
    }
    d = static_cast<u16>(r5 | g5 << 5 | b5 << 10 | (set_mask ? 0x8000 : 0));
  }

  // One pixel of a polygon/rectangle/line: colour (r,g,b) and, when textured, texture coordinates u,v.
  inline void shade(int x, int y, int r, int g, int b, int u, int v) {
    if (!p_tex) {
      put(x, y, r, g, b, p_semi, p_dith);
      return;
    }
    const u16 t = texel(u, v);
    if (t == 0) return;
    const bool semi_px = p_semi && (t & 0x8000);
    if (p_raw) {
      put(x, y, (t & 31) << 3, ((t >> 5) & 31) << 3, ((t >> 10) & 31) << 3, semi_px, false);
    } else {
      put(x, y, std::min(255, (((t & 31) << 3) * r) >> 7), std::min(255, ((((t >> 5) & 31) << 3) * g) >> 7),
          std::min(255, ((((t >> 10) & 31) << 3) * b) >> 7), semi_px, p_dith);
    }
  }

  void triangle(Vtx a, Vtx b, Vtx c, bool gouraud) {
    const int minx0 = std::min({a.x, b.x, c.x}), maxx0 = std::max({a.x, b.x, c.x});
    const int miny0 = std::min({a.y, b.y, c.y}), maxy0 = std::max({a.y, b.y, c.y});
    if (maxx0 - minx0 > lim_w || maxy0 - miny0 > lim_h) return;  // the hardware drops oversized polygons
    const int minx = std::max(minx0, cx1), maxx = std::min(maxx0, cx2);
    const int miny = std::max(miny0, cy1), maxy = std::min(maxy0, cy2);
    if (minx > maxx || miny > maxy) return;
    s64 area = static_cast<s64>(b.x - a.x) * (c.y - a.y) - static_cast<s64>(b.y - a.y) * (c.x - a.x);
    if (area == 0) return;
    if (area < 0) {
      std::swap(b, c);
      area = -area;
    }
    // Edge functions are >= 0 inside; edges that are not top/left are excluded by a bias of -1.
    auto topleft = [](const Vtx& p, const Vtx& q) { return q.y < p.y || (q.y == p.y && q.x > p.x); };
    const int bias_ab = topleft(a, b) ? 0 : -1, bias_bc = topleft(b, c) ? 0 : -1, bias_ca = topleft(c, a) ? 0 : -1;
    const int ab_dx = b.x - a.x, ab_dy = b.y - a.y, bc_dx = c.x - b.x, bc_dy = c.y - b.y, ca_dx = a.x - c.x, ca_dy = a.y - c.y;

    // Plane gradients (16.16) of the interpolated attributes.
    const bool use_col = gouraud, use_uv = p_tex;
    s64 gx[5] = {}, gy[5] = {}, base[5] = {};
    const int A[5] = {a.r, a.g, a.b, a.u, a.v}, B[5] = {b.r, b.g, b.b, b.u, b.v}, C[5] = {c.r, c.g, c.b, c.u, c.v};
    for (int k = 0; k < 5; ++k) {
      if ((k < 3 && !use_col) || (k >= 3 && !use_uv)) continue;
      const s64 d1 = B[k] - A[k], d2 = C[k] - A[k];
      gx[k] = divround((d1 * (c.y - a.y) - d2 * (b.y - a.y)) * 65536, area);
      gy[k] = divround((d2 * (b.x - a.x) - d1 * (c.x - a.x)) * 65536, area);
      base[k] = (static_cast<s64>(A[k]) << 16) + (k < 3 ? 0x8000 : 0x40);
    }

    for (int y = miny; y <= maxy; ++y) {
      int eab = ab_dx * (y - a.y) - ab_dy * (minx - a.x) + bias_ab;
      int ebc = bc_dx * (y - b.y) - bc_dy * (minx - b.x) + bias_bc;
      int eca = ca_dx * (y - c.y) - ca_dy * (minx - c.x) + bias_ca;
      s64 val[5];
      for (int k = 0; k < 5; ++k) val[k] = base[k] + gx[k] * (minx - a.x) + gy[k] * (y - a.y);
      bool seen = false;
      for (int x = minx; x <= maxx; ++x) {
        if ((eab | ebc | eca) >= 0) {
          seen = true;
          shade(x, y, use_col ? clamp255(val[0] >> 16) : a.r, use_col ? clamp255(val[1] >> 16) : a.g, use_col ? clamp255(val[2] >> 16) : a.b,
                static_cast<int>(val[3] >> 16) & 0xff, static_cast<int>(val[4] >> 16) & 0xff);
        } else if (seen) {
          break;
        }
        eab -= ab_dy;
        ebc -= bc_dy;
        eca -= ca_dy;
        for (int k = 0; k < 5; ++k) val[k] += gx[k];
      }
    }
  }

  void line(const Vtx& a, const Vtx& b, bool gouraud) {
    const int dx = b.x - a.x, dy = b.y - a.y;
    if (std::abs(dx) > 1023 || std::abs(dy) > 511) return;
    const int S = tgt.scale;
    const int n = std::max(std::abs(dx), std::abs(dy));
    for (int i = 0; i <= n; ++i) {
      const int x = n ? a.x + static_cast<int>(divround(static_cast<s64>(dx) * i, n)) : a.x;
      const int y = n ? a.y + static_cast<int>(divround(static_cast<s64>(dy) * i, n)) : a.y;
      if (x < da_x1 || x > da_x2 || y < da_y1 || y > da_y2) continue;  // the 1x drawing area decides, whatever the target
      int r = a.r, g = a.g, bl = a.b;
      if (gouraud && n) {
        r += static_cast<int>(divround(static_cast<s64>(b.r - a.r) * i, n));
        g += static_cast<int>(divround(static_cast<s64>(b.g - a.g) * i, n));
        bl += static_cast<int>(divround(static_cast<s64>(b.b - a.b) * i, n));
      }
      for (int jb = 0; jb < S; ++jb)
        for (int ia = 0; ia < S; ++ia) put(x * S + ia, y * S + jb, r, g, bl, p_semi, p_dith && gouraud);
    }
  }

  // On the hi-res target each texel and each pixel of the 1x rectangle becomes a block of sc x sc.
  void rectangle(int x0, int y0, int w, int h, int u0, int v0, int r, int g, int b) {
    const int S = tgt.scale;
    for (int j = 0; j < h * S; ++j) {
      const int y = y0 * S + j;
      if (y < cy1 || y > cy2) continue;
      const int v = (yflip ? v0 - j / S : v0 + j / S) & 0xff;
      for (int i = 0; i < w * S; ++i) {
        const int x = x0 * S + i;
        if (x < cx1 || x > cx2) continue;
        shade(x, y, r, g, b, (xflip ? u0 - i / S : u0 + i / S) & 0xff, v);
      }
    }
  }

  // The same primitive on the 1x VRAM and, with an internal resolution, on its hi-res copy.
  void draw_triangle(const Vtx& a, const Vtx& b, const Vtx& c, bool gouraud) {
    to_1x();
    triangle(a, b, c, gouraud);
    if (sc > 1) {
      to_hi();
      triangle(scaled(a), scaled(b), scaled(c), gouraud);
      to_1x();
    }
  }
  void draw_line(const Vtx& a, const Vtx& b, bool gouraud) {
    to_1x();
    line(a, b, gouraud);
    if (sc > 1) {
      to_hi();
      line(a, b, gouraud);
      to_1x();
    }
  }
  void draw_rectangle(int x0, int y0, int w, int h, int u0, int v0, int r, int g, int b) {
    to_1x();
    rectangle(x0, y0, w, h, u0, v0, r, g, b);
    if (sc > 1) {
      to_hi();
      rectangle(x0, y0, w, h, u0, v0, r, g, b);
      to_1x();
    }
  }

  // ---- command execution ----------------------------------------------------------------------------------------------------------
  static void set_rgb(Vtx& v, u32 w) {
    v.r = w & 0xff;
    v.g = (w >> 8) & 0xff;
    v.b = (w >> 16) & 0xff;
  }
  void set_xy(Vtx& v, u32 w) const {
    v.x = sx11(w) + off_x;
    v.y = sx11(w >> 16) + off_y;
  }
  void set_texpage(u32 attr) {
    tpx = attr & 15;
    tpy = (attr >> 4) & 1;
    semi = (attr >> 5) & 3;
    depth = (attr >> 7) & 3;
    if (depth == 3) depth = 2;
  }
  void set_clut(u32 attr) {
    clut_x = attr & 0x3f;
    clut_y = (attr >> 6) & 0x1ff;
  }

  void begin_command(u32 w) {
    const u32 c = w >> 24;
    rd_active = false;
    buf[0] = w;
    have = 1;
    need = 1;
    if (c == 0x02) need = 3;
    else if (c >= 0x20 && c <= 0x3f) {
      const u32 verts = (c & 8) ? 4 : 3;
      need = 1 + verts * ((c & 4) ? 2 : 1) + ((c & 0x10) ? verts - 1 : 0);
    } else if (c >= 0x40 && c <= 0x5f) {
      if (c & 8) {
        st = St::PolyLine;
        pl_n = 0;
        pl_got_color = false;
        return;
      }
      need = (c & 0x10) ? 4 : 3;
    } else if (c >= 0x60 && c <= 0x7f) {
      need = 2 + ((c & 4) ? 1 : 0) + (((c >> 3) & 3) == 0 ? 1 : 0);
    } else if (c >= 0x80 && c <= 0x9f) need = 4;
    else if ((c >= 0xa0 && c <= 0xbf) || (c >= 0xc0 && c <= 0xdf)) need = 3;
    if (need == 1) execute();
    else st = St::Params;
  }

  void gp0(u32 w) {
    switch (st) {
      case St::Idle: begin_command(w); break;
      case St::Params:
        buf[have++] = w;
        if (have == need) {
          st = St::Idle;
          execute();
        }
        break;
      case St::PolyLine: polyline_word(w); break;
      case St::CpuToVram: cpu_to_vram_word(w); break;
    }
  }

  void polyline_word(u32 w) {
    const u32 c = buf[0] >> 24;
    const bool shaded = c & 0x10;
    if (pl_n >= 2 && !pl_got_color && (w & 0xf000f000) == 0x50005000) {
      st = St::Idle;
      return;
    }
    if (shaded && pl_n > 0 && !pl_got_color) {
      pl_color = w;
      pl_got_color = true;
      return;
    }
    Vtx v;
    set_rgb(v, (pl_n == 0 || !shaded) ? buf[0] : pl_color);
    set_xy(v, w);
    if (pl_n > 0) {
      p_tex = false;
      p_semi = c & 2;
      p_dith = dither;
      draw_line(pl_prev, v, shaded);
    }
    pl_prev = v;
    ++pl_n;
    pl_got_color = false;
  }

  void execute() {
    const u32 c = buf[0] >> 24;
    if (c == 0x02) return fill();
    if (c == 0x1f) {
      irq_flag = true;
      m.raise(Irq::Gpu);
      return;
    }
    if (c >= 0x20 && c <= 0x3f) return draw_polygon(c);
    if (c >= 0x40 && c <= 0x5f) {
      Vtx a, b;
      const bool shaded = c & 0x10;
      set_rgb(a, buf[0]);
      set_xy(a, buf[1]);
      u32 i = 2;
      if (shaded) set_rgb(b, buf[i++]);
      else set_rgb(b, buf[0]);
      set_xy(b, buf[i]);
      p_tex = false;
      p_semi = c & 2;
      p_dith = dither;
      return draw_line(a, b, shaded);
    }
    if (c >= 0x60 && c <= 0x7f) return draw_rect(c);
    if (c >= 0x80 && c <= 0x9f) return vram_to_vram();
    if (c >= 0xa0 && c <= 0xbf) {
      int w, h;
      rect_args(buf[1], buf[2], tx0, ty0, w, h);
      tw = w;
      th = h;
      t_pos = 0;
      t_total = static_cast<u32>(w) * h;
      st = St::CpuToVram;
      return;
    }
    if (c >= 0xc0 && c <= 0xdf) {
      rect_args(buf[1], buf[2], rx0, ry0, rw, rh);
      r_pos = 0;
      r_total = static_cast<u32>(rw) * rh;
      rd_active = true;
      return;
    }
    const u32 a = buf[0];
    switch (c) {
      case 0xe1:
        set_texpage(a);
        dither = (a >> 9) & 1;
        draw_display = (a >> 10) & 1;
        tex_disable = (a >> 11) & 1;
        xflip = (a >> 12) & 1;
        yflip = (a >> 13) & 1;
        break;
      case 0xe2:
        twin_raw = a & 0xfffff;
        tw_mx = a & 31;
        tw_my = (a >> 5) & 31;
        tw_ox = (a >> 10) & 31;
        tw_oy = (a >> 15) & 31;
        break;
      case 0xe3:
        da_tl_raw = a & 0xfffff;
        da_x1 = a & 0x3ff;
        da_y1 = (a >> 10) & 0x1ff;
        break;
      case 0xe4:
        da_br_raw = a & 0xfffff;
        da_x2 = a & 0x3ff;
        da_y2 = (a >> 10) & 0x1ff;
        break;
      case 0xe5:
        off_raw = a & 0x3fffff;
        off_x = sx11(a);
        off_y = sx11(a >> 11);
        break;
      case 0xe6:
        set_mask = a & 1;
        check_mask = (a >> 1) & 1;
        break;
      default: break;  // NOP, cache clear, unknown
    }
  }

  void draw_polygon(u32 c) {
    const bool gouraud = c & 0x10, quad = c & 8, textured = c & 4;
    const int verts = quad ? 4 : 3;
    Vtx v[4];
    u32 idx = 1;
    for (int i = 0; i < verts; ++i) {
      set_rgb(v[i], (i > 0 && gouraud) ? buf[idx++] : buf[0]);
      set_xy(v[i], buf[idx++]);
      if (textured) {
        const u32 uv = buf[idx++];
        v[i].u = uv & 0xff;
        v[i].v = (uv >> 8) & 0xff;
        if (i == 0) set_clut(uv >> 16);
        else if (i == 1) set_texpage(uv >> 16);
      }
    }
    p_tex = textured;
    p_raw = c & 1;
    p_semi = c & 2;
    p_dith = dither && (gouraud || (textured && !p_raw));
    draw_triangle(v[0], v[1], v[2], gouraud);
    if (quad) draw_triangle(v[1], v[2], v[3], gouraud);
  }

  void draw_rect(u32 c) {
    const bool textured = c & 4;
    Vtx p;
    set_rgb(p, buf[0]);
    set_xy(p, buf[1]);
    u32 idx = 2;
    int u0 = 0, v0 = 0;
    if (textured) {
      const u32 uv = buf[idx++];
      u0 = uv & 0xff;
      v0 = (uv >> 8) & 0xff;
      set_clut(uv >> 16);
    }
    int w, h;
    switch ((c >> 3) & 3) {
      case 0: w = buf[idx] & 0x3ff; h = (buf[idx] >> 16) & 0x1ff; break;
      case 1: w = h = 1; break;
      case 2: w = h = 8; break;
      default: w = h = 16; break;
    }
    p_tex = textured;
    p_raw = c & 1;
    p_semi = c & 2;
    p_dith = false;  // sprites and rectangles are never dithered
    draw_rectangle(p.x, p.y, w, h, u0, v0, p.r, p.g, p.b);
  }

  // ---- display --------------------------------------------------------------------------------------------------------------------
  static int hres_of(u32 dm) {
    if ((dm >> 6) & 1) return 368;
    static const int w[4] = {256, 320, 512, 640};
    return w[dm & 3];
  }
  int display_height() const {
    int h = static_cast<int>(vr2) - static_cast<int>(vr1);
    if (h <= 0) h = pal() ? 256 : 240;
    h = std::min(h, 288);
    return (((dmode >> 5) & 1) && ((dmode >> 2) & 1)) ? h * 2 : h;
  }

  static u32 rgb555(u16 p) {
    const u32 r = p & 31, g = (p >> 5) & 31, b = (p >> 10) & 31;
    return 0xff000000u | (b << 3 | b >> 2) << 16 | (g << 3 | g >> 2) << 8 | (r << 3 | r >> 2);
  }
};

Gpu::Gpu(Machine& machine) : impl_(new Impl(machine)) {}

void Gpu::sync(Ar& ar) {
  Impl& g = *impl_;
  ar.tag(0x47505531);
  ar(g.vram)(g.tpx)(g.tpy)(g.semi)(g.depth)(g.dither)(g.draw_display)(g.tex_disable)(g.xflip)(g.yflip)(g.twin_raw)(g.tw_mx)(g.tw_my)(g.tw_ox)(g.tw_oy);
  ar(g.da_tl_raw)(g.da_br_raw)(g.off_raw)(g.da_x1)(g.da_y1)(g.da_x2)(g.da_y2)(g.off_x)(g.off_y)(g.set_mask)(g.check_mask)(g.clut_x)(g.clut_y);
  ar(g.disp_x)(g.disp_y)(g.hr1)(g.hr2)(g.vr1)(g.vr2)(g.dmode)(g.dma_dir)(g.disp_off)(g.irq_flag)(g.allow_tex_disable)(g.latch);
  ar(g.st)(g.buf)(g.have)(g.need)(g.pl_prev)(g.pl_n)(g.pl_color)(g.pl_got_color)(g.tx0)(g.ty0)(g.tw)(g.th)(g.t_pos)(g.t_total);
  ar(g.rd_active)(g.rx0)(g.ry0)(g.rw)(g.rh)(g.r_pos)(g.r_total)(g.origin)(g.vb_raised)(g.frames)(g.field);
  if (!ar.saving()) g.rebuild_hv();  // the hi-res copy is not part of a state: it is made again from VRAM
}

void Gpu::set_scale(int scale) { impl_->set_scale(scale); }
int Gpu::scale() const { return impl_->sc; }
Gpu::~Gpu() { delete impl_; }

u32 Gpu::read(u32 offset, unsigned size) {
  const u32 v = (offset & 4) ? impl_->gpustat() : impl_->gpuread();
  const u32 shift = (offset & 3) * 8;
  return size >= 4 ? v : (v >> shift) & ((1u << (8 * size)) - 1);
}

void Gpu::write(u32 offset, unsigned, u32 value) {
  if (offset & 4) impl_->gp1(value);
  else impl_->gp0(value);
}

void Gpu::tick(u64 now) { impl_->tick(now); }

void Gpu::dma_write(const u32* words, u32 count) {
  for (u32 i = 0; i < count; ++i) impl_->gp0(words[i]);
}

void Gpu::dma_read(u32* out, u32 count) {
  for (u32 i = 0; i < count; ++i) out[i] = impl_->gpuread();
}

const u16* Gpu::vram() const { return impl_->vram.data(); }

bool Gpu::display(std::vector<u32>& rgba, int& width, int& height) const {
  const Impl& g = *impl_;
  if (g.disp_off) return false;
  width = Impl::hres_of(g.dmode);
  height = g.display_height();
  rgba.resize(static_cast<size_t>(width) * height);
  const bool bpp24 = (g.dmode >> 4) & 1;
  if (g.sc > 1 && !bpp24) {  // the hi-res copy of the same area
    const int S = g.sc, hw = kVramW * S;
    width *= S;
    height *= S;
    rgba.resize(static_cast<size_t>(width) * height);
    for (int y = 0; y < height; ++y) {
      const u16* row = &g.hv[static_cast<size_t>(((g.disp_y + y / S) & 511) * S + y % S) * hw];
      u32* out = &rgba[static_cast<size_t>(y) * width];
      for (int x = 0; x < width; ++x) out[x] = Impl::rgb555(row[(((g.disp_x + x / S) & 1023) * S) + x % S]);
    }
    return true;
  }
  for (int y = 0; y < height; ++y) {
    const u16* row = &g.vram[((g.disp_y + y) & 511) * kVramW];
    u32* out = &rgba[static_cast<size_t>(y) * width];
    if (!bpp24) {
      for (int x = 0; x < width; ++x) out[x] = Impl::rgb555(row[(g.disp_x + x) & 1023]);
    } else {
      // Packed 3 bytes per pixel (R,G,B) across the little-endian halfwords of the row.
      auto byte_at = [&](int i) { return static_cast<u32>((row[(g.disp_x + (i >> 1)) & 1023] >> ((i & 1) * 8)) & 0xff); };
      for (int x = 0; x < width; ++x) out[x] = 0xff000000u | byte_at(3 * x + 2) << 16 | byte_at(3 * x + 1) << 8 | byte_at(3 * x);
    }
  }
  if (g.sc > 1) {  // 24-bit pictures (movies) are decoded at 1x: shown at the same size as everything else
    const int S = g.sc, W = width * S, H = height * S;
    std::vector<u32> big(static_cast<size_t>(W) * H);
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x) big[static_cast<size_t>(y) * W + x] = rgba[static_cast<size_t>(y / S) * width + x / S];
    rgba.swap(big);
    width = W;
    height = H;
  }
  return true;
}

u64 Gpu::frames() const { return impl_->frames; }

bool Gpu::save_png(const std::string& path, bool whole_vram) const {
  std::vector<u32> img;
  int w = 0, h = 0;
  if (whole_vram) {
    w = kVramW;
    h = kVramH;
    img.resize(static_cast<size_t>(w) * h);
    for (size_t i = 0; i < img.size(); ++i) img[i] = Impl::rgb555(impl_->vram[i]);
  } else if (!display(img, w, h)) {
    return false;
  }
  return write_png(path, img, w, h);
}

u32 Gpu::cycles_per_scanline() const { return impl_->cps(); }
bool Gpu::in_vblank() const { return impl_->in_vblank(); }
bool Gpu::in_hblank() const { return impl_->in_hblank(); }

}  // namespace ps1rt
