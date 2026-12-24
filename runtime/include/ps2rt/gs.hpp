// SPDX-License-Identifier: GPL-3.0-or-later
// The Graphics Synthesizer: 4 MiB of local memory, the drawing registers and a software rasterizer, plus the privileged registers
// that define what the video output shows. Fed by the GIF (see gif.hpp).
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>
#include <memory>

#include "ps2rt/gs_backend.hpp"

namespace ps2rt {

class Gs {
public:
  using u8 = std::uint8_t;
  using u32 = std::uint32_t;
  using u64 = std::uint64_t;

  Gs();

  // Drawing registers by their register-descriptor address (PRIM 0x00, RGBAQ 0x01, ST 0x02, UV 0x03, XYZF2 0x04, XYZ2 0x05, TEX0_1 0x06,
  // TEX0_2 0x07, CLAMP_1/2 0x08/0x09, FOG 0x0A, XYZF3 0x0C, XYZ3 0x0D, TEX1_1/2 0x14/0x15, TEX2_1/2 0x16/0x17, XYOFFSET_1/2 0x18/0x19,
  // PRMODECONT 0x1A, PRMODE 0x1B, TEXCLUT 0x1C, SCANMSK 0x22, MIPTBP1/2 0x34-0x37, TEXA 0x3B, FOGCOL 0x3D, TEXFLUSH 0x3F,
  // SCISSOR_1/2 0x40/0x41, ALPHA_1/2 0x42/0x43, DIMX 0x44, DTHE 0x45, COLCLAMP 0x46, TEST_1/2 0x47/0x48, PABE 0x49, FBA_1/2 0x4A/0x4B,
  // FRAME_1/2 0x4C/0x4D, ZBUF_1/2 0x4E/0x4F, BITBLTBUF 0x50, TRXPOS 0x51, TRXREG 0x52, TRXDIR 0x53, HWREG 0x54, SIGNAL 0x60,
  // FINISH 0x61, LABEL 0x62). Vertex-kick registers draw when enough vertices are queued.
  void write_reg(u8 reg, u64 value);
  // Image data for a host-to-local transfer in progress (GIF IMAGE packets and HWREG writes); `bytes` is a multiple of 4 or the last
  // chunk of a transfer. Also serves local-to-host reads through read_image().
  void write_image(const u8* data, std::size_t bytes);
  // Local-to-host transfer (TRXDIR 1): the next `bytes` bytes of the area selected by BITBLTBUF/TRXPOS/TRXREG.
  void read_image(u8* out, std::size_t bytes);

  // One step of a GIF packet stream, as the GIF hands it to a GS that draws on another thread (see execute()).
  struct Op {
    enum Kind : u8 { kReg, kImage, kSetQ };
    u64 a = 0, b = 0;  // kReg: a is the value; kImage: the 16 bytes (a low, b high); kSetQ: a is the Q bits
    u8 kind = kReg, reg = 0;
  };
  // Runs write_reg / write_image / set_q for each op, in order, under one lock.
  void execute(const Op* ops, std::size_t count);
  // SIGNAL, FINISH and LABEL (0x60-0x62) only change the interrupt state the EE reads (CSR, SIGLBLID), never the drawing state: a GIF
  // that queues the rest of the stream for another thread applies these at once, in stream order, so what the EE sees does not
  // depend on how far the drawing has got. Does not take the drawing lock.
  void write_event(u8 reg, u64 value);
  // Writes the ops from the next batch on (at most `max_ops`, 0: until the end) with a snapshot of the GS before them to `path`, for
  // replay checks (replay.hpp). False when the file cannot be created.
  bool start_capture(const std::string& path, std::uint64_t max_ops);
  // How many threads draw the triangles of a batch: -1 the host's share (default), 0 none: every primitive is drawn the moment it
  // is kicked, on the calling thread. The picture is the same either way (tests draw random scenes both ways and compare memory).
  void set_raster_threads(int n);
  // Called before any access that needs the drawing to have caught up (reading local memory back, RESET, vram()). Set by a Gif that
  // queues its stream; never called with the drawing lock held.
  void set_drain(std::function<void()> fn) { drain_ = std::move(fn); }

  // RGBAQ.Q (IEEE float bits). The GIF's packed ST format carries Q, and the packed RGBAQ format takes the Q written last: the GIF
  // reads and writes it through these (addition to the interface).
  u32 q() const;
  void set_q(u32 bits);

  // The backend that draws (see gs_backend.hpp); null selects the software rasterizer. Set before anything is drawn.
  void set_backend(std::unique_ptr<GsBackend> backend);
  GsBackend* backend() const;
  // Primitives the backend refused and the software rasterizer drew instead.
  std::uint64_t backend_fallbacks() const;
  // Sends everything this Gs is given to `other` as well (which has a backend of its own and local memory of its own, `compare` then
  // measures how far the two pictures are apart): the host backend as a shadow of the reference. Not owned; set before any drawing.
  void set_shadow(Gs* other);
  // Compares the frame and depth buffers the primitives so far drew into against the shadow's (both brought up to date first) and
  // returns a report: per buffer, how many bytes are equal, within 2, within 8, further off.
  std::string compare_shadow();

  // Privileged registers; `offset` is the address minus 0x12000000 (PMODE 0x0000, SMODE1 0x0010, SMODE2 0x0020, SRFSH 0x0030, SYNCH1
  // 0x0040, SYNCH2 0x0050, SYNCV 0x0060, DISPFB1 0x0070, DISPLAY1 0x0080, DISPFB2 0x0090, DISPLAY2 0x00A0, EXTBUF 0x00B0, EXTDATA
  // 0x00C0, EXTWRITE 0x00D0, BGCOLOR 0x00E0, CSR 0x1000, IMR 0x1010, BUSDIR 0x1040, SIGLBLID 0x1080).
  u64 priv_read(u32 offset);
  void priv_write(u32 offset, u64 value);
  // CSR bits the GS itself owns (SIGNAL 0, FINISH 1, HSINT 2, VSINT 3, EDWINT 4 ...); the hardware layer ORs in the vertical-blank and
  // field bits it tracks. Writing CSR with a bit set acknowledges it.
  u32 csr_bits() const;

  // True when a SIGNAL or FINISH event raised the GS interrupt since the last call (INTC cause 0), honouring IMR.
  bool take_interrupt();

  // The picture the video output shows now: both read circuits composed over the background according to PMODE, DISPFBn and DISPLAYn,
  // as 8-bit RGBA, width x height pixels (the DISPLAY size, interlaced frames shown as whole frames).
  struct Frame {
    int width = 0, height = 0;
    std::vector<u32> rgba;  // 0xAABBGGRR per pixel (R in the low byte), alpha 0xFF
  };
  bool read_frame(Frame& out);
  // True when the backend shows pictures on a window of its own (see GsBackend::present): the front end then calls present() and does
  // not need read_frame().
  bool can_present() const;
  // Shows the video output on that window. False when there is nothing to show.
  bool present();
  // Changes whenever the GS was given anything that can change the picture (drawing registers, image data, the display registers): a
  // window that sees the same number again has nothing new to compose.
  std::uint64_t generation() const { return gen_.load(std::memory_order_relaxed); }
  // A rectangle of local memory as the drawing pipeline reads it: pixel format `psm` (0 CT32, 1 CT24, 2 CT16, 10 CT16S), buffer base
  // `bp` in blocks of 64 words (TBP0, or FBP * 32), buffer width `bw` in units of 64 pixels. Same 0xAABBGGRR layout as Frame, alpha
  // 0xFF. For diagnostics (runner --dump-vram).
  void read_image(int psm, u32 bp, u32 bw, u32 x, u32 y, u32 w, u32 h, std::vector<u32>& rgba);

  // What the program sent so far (diagnostics): bytes of image data and writes per drawing register (decimal register addresses).
  std::string stats() const;

  // The drawing state that is not in local memory (registers, vertex queue, CLUT buffer, transfer in progress), as bytes. With vram()
  // this is everything a replay needs to continue from this point (see replay.hpp). load_state returns false for bytes that are not
  // a state of this version.
  void save_state(std::vector<u8>& out);
  bool load_state(const u8* data, std::size_t bytes);

  // Local memory. Sprites drawn in bulk are queued and run in parallel; asking for the memory finishes them first. vram() is for code
  // that may write it (tests): a backend that keeps pictures elsewhere writes them back and forgets them. vram_view() only reads.
  u8* vram();
  const u8* vram_view();
  static constexpr std::size_t kVramSize = 4u << 20;

  struct Impl;

private:
  mutable std::recursive_mutex mu_;  // the GS is driven by the GIF worker, read by the EE threads and by the screenshot
  std::atomic<std::uint64_t> gen_{0};
  std::uint64_t stat_regs_[128] = {};
  std::uint64_t stat_last_[128] = {};  // the last value written to each register
  std::uint64_t stat_image_bytes_ = 0;
  std::vector<u8> vram_;
  std::function<void()> drain_;
  Impl* impl_;
  struct Capture;
  Capture* cap_ = nullptr;  // PS2RT_CAPTURE_GS
  Gs* shadow_ = nullptr;
public:
  ~Gs();
  Gs(const Gs&) = delete;
  Gs& operator=(const Gs&) = delete;
};

}  // namespace ps2rt
