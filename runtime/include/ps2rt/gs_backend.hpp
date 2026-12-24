// SPDX-License-Identifier: GPL-3.0-or-later
// The seam between the GS's register file and what draws: the Gs (gs.hpp) decodes registers, assembles primitives from the vertex queue
// and runs image transfers; a GsBackend draws the assembled primitives into local memory. Local memory is the source of truth: a
// backend that keeps its pictures elsewhere (the OpenGL one) writes them back before anything reads local memory and forgets them
// when something else writes it.
//
//   software  the rasterizer in gs_draw.cpp, the reference: it draws into local memory itself and has nothing to synchronise.
//   gl        OpenGL 3.3 core (gs_gl.hpp): frame and depth buffers are host textures bound to their local memory address, textures are
//             decoded from local memory on first use, memory is written back lazily.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "ps2rt/gs_mem.hpp"

namespace ps2rt {

// One vertex as the GS holds it when the primitive is kicked.
struct GsVtx {
  std::int32_t x = 0, y = 0;  // 12.4 fixed point, before XYOFFSET
  std::uint32_t z = 0;
  std::uint32_t rgba = 0;     // R in the low byte
  std::uint32_t fog = 0;
  float s = 0, t = 0, q = 1;
  std::uint32_t u = 0, v = 0;  // UV registers, 12.4 fixed point texel coordinates
};

// Everything a primitive needs from the drawing environment (the context its PRIM selects, PRMODE when PRMODECONT is clear, and the
// global registers), decoded.
struct GsDraw {
  int type = 0;  // 0 point, 1 line, 2 line strip, 3 triangle, 4 strip, 5 fan, 6 sprite (the vertices given are one primitive)
  bool iip = false, tme = false, fge = false, abe = false, fst = false;
  int sx0 = 0, sx1 = 0, sy0 = 0, sy1 = 0;  // scissor, inclusive
  std::int32_t ofx = 0, ofy = 0;           // XYOFFSET minus half a pixel (12.4): the origin of the rasterizer's pixel grid
  // frame
  int fpsm = 0, fbits = 32;
  const gsmem::Fmt* ffmt = nullptr;
  std::uint32_t fbp = 0, fbw = 0, fbmsk = 0, fba = 0;  // fbp in blocks (FBP * 32)
  // z
  int zpsm = 0, zbits = 32, ztst = 1;  // ztst: 0 never, 1 always (also ZTE=0), 2 greater or equal, 3 greater
  const gsmem::Fmt* zfmt = nullptr;
  std::uint32_t zbp = 0, zmax = 0;
  bool zmsk = false;
  // tests
  bool ate = false, date = false, datm = false;
  int atst = 0, afail = 0;
  std::uint32_t aref = 0;
  // blend
  int ba = 0, bb = 0, bc = 0, bd = 0;
  int fix = 0;
  bool pabe = false, colclamp = true, dthe = false;
  int fogr = 0, fogg = 0, fogb = 0;
  int dither[16] = {};
  // texture
  int tpsm = 0;
  const gsmem::Fmt* tfmt = nullptr;
  std::uint32_t tbp = 0, tbw = 0, csa = 0;
  int tw = 1, th = 1;
  bool tcc = false;
  int tfx = 0;
  int wms = 0, wmt = 0;
  int minu = 0, maxu = 0, minv = 0, maxv = 0;
  bool mag_lin = false, min_lin = false, filt_differs = false, lcm = false;
  int lod_l = 0;
  double lod_k = 0;
  std::uint32_t ta0 = 0, ta1 = 0;
  bool aem = false;
  const std::uint32_t* clut = nullptr;  // the CLUT buffer decoded with TEXA (512 entries, 0xAABBGGRR), valid until the next primitive
  std::uint64_t clut_gen = 0;           // changes whenever the CLUT buffer's contents may have
  std::uint64_t key = 0;                // equal keys: the same drawing state (a batch can share it)
};

// One read circuit of the video output (PMODE.EN1 / EN2) as the privileged registers describe it, and the whole output: what Gs::read_frame
// composes into a picture. `x`, `y`, `w`, `h` place the circuit on the output canvas (after the magnification division); the canvas is
// `width` x `height`.
struct GsCircuit {
  bool on = false;
  int psm = 0;
  std::uint32_t fbp = 0, fbw = 0, dbx = 0, dby = 0;  // fbp in blocks (FBP * 32)
  int x = 0, y = 0, w = 0, h = 0;
};
struct GsDisplay {
  GsCircuit c[2];
  int width = 0, height = 0;
  bool double_lines = false;  // SMODE2 INT and FFMD: each frame buffer line is shown on two output lines
  bool mmod = false, amod = false, slbg = false;
  std::uint32_t alp = 0, bg = 0;  // PMODE.ALP and BGCOLOR (0x00BBGGRR)
};

// An OpenGL context that belongs to someone else (the window of the SDL front end) and that the host backend draws with instead of
// making a context of its own: it can also show the picture on the window (swap). The backend makes it current on whichever thread it
// draws on, one at a time.
class GlHost {
public:
  virtual ~GlHost() = default;
  virtual bool make_current() = 0;
  virtual void release() = 0;
  virtual void* proc(const char* name) = 0;
  virtual std::string description() = 0;  // the driver's renderer string
  // True for a context that draws to a window: drawable_size() is the size in pixels of its back buffer and swap() puts what was drawn
  // there on the screen. The backend presents pictures only on such a context.
  virtual bool can_swap() const { return false; }
  virtual void drawable_size(int* width, int* height) { *width = *height = 0; }
  virtual void swap() {}
};

class GsBackend {
public:
  virtual ~GsBackend() = default;
  virtual const char* name() const = 0;

  // Brackets a run of calls from one thread (the host backend makes its context current for it).
  virtual void begin() {}
  virtual void end() {}

  // Draws one primitive (`n` vertices: 1 point, 2 line or sprite, 3 triangle; strips and fans arrive as triangles). Returns false,
  // having drawn nothing, when the backend cannot: the Gs then asks the backend for the memory the primitive touches (read_memory),
  // draws it with the software rasterizer and tells the backend what changed (write_memory).
  virtual bool draw(const GsDraw& d, const GsVtx* v, int n) = 0;

  // Queued primitives reach the backend's own pictures (not necessarily local memory).
  virtual void flush() = 0;

  // Local memory is about to be read by something other than the backend (an image transfer out, a local copy, the video output, a
  // screenshot, the software rasterizer): bytes [lo, hi) must hold the current pictures.
  virtual void read_memory(std::uint32_t lo, std::uint32_t hi) = 0;
  // Bytes [lo, hi) of local memory were written by something other than the backend: its pictures of them are out of date.
  virtual void write_memory(std::uint32_t lo, std::uint32_t hi) = 0;

  // True when the backend draws on a window (a GlHost with a drawable): present() and present_rgba() show pictures there.
  virtual bool can_present() const { return false; }
  // Shows the video output straight from the backend's own pictures of the frame buffers (no write-back to local memory, no CPU
  // composition). False, having shown nothing, when it cannot: a circuit has no host picture of its buffer. The caller then composes the
  // picture from local memory and gives it to present_rgba().
  virtual bool present(const GsDisplay& /*d*/) { return false; }
  // Shows a picture the CPU composed (0xAABBGGRR, alpha ignored): width x height pixels, fitted to the window at 4:3.
  virtual bool present_rgba(int /*width*/, int /*height*/, const std::uint32_t* /*rgba*/) { return false; }

  // Counters and reasons for the exit summary.
  virtual std::string stats() const { return std::string(); }
};

// The OpenGL 3.3 core backend, drawing into the given local memory (the one the Gs owns). Returns null with `why` set when no
// context can be made (no EGL, no device, no GL 3.3). Defined in gs_gl.cpp, which is part of the library only when ps2rt is built
// with PS2RT_GL.
// With `host` the backend draws with that context instead of making its own (which needs no window and has no way to show a picture).
std::unique_ptr<GsBackend> make_gl_backend(std::uint8_t* vram, std::string* why, std::unique_ptr<GlHost> host = nullptr);
// True when this build has the OpenGL backend.
bool gl_backend_built();

}  // namespace ps2rt
