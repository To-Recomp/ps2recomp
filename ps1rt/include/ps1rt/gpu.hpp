// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <string>
#include <vector>

#include "ps1rt/device.hpp"
#include "ps1rt/state.hpp"

namespace ps1rt {

class Machine;

// The GPU: GP0 (0x1f801810 write: drawing and VRAM commands), GP1 (0x1f801814 write: display control), GPUREAD (0x1f801810 read) and
// GPUSTAT (0x1f801814 read). The device base is 0x1f801810, so offset 0 = GP0/GPUREAD, offset 4 = GP1/GPUSTAT. 1024x512 16-bit VRAM,
// a software rasterizer for every GP0 primitive (polygons, lines, rectangles, sprites, fills, VRAM copies) with textures (4/8/15-bit,
// CLUT), semi-transparency, dithering, masking and the drawing area/offset. It also owns the video timing: it raises Irq::VBlank once per
// frame and keeps GPUSTAT's field/vblank bits, so that VSync loops in the game terminate.
class Gpu : public Device {
public:
  explicit Gpu(Machine& machine);
  ~Gpu() override;
  u32 read(u32 offset, unsigned size) override;
  void write(u32 offset, unsigned size, u32 value) override;
  void tick(u64 now) override;
  void sync(Ar& ar);  // save state: the registers, the memory and the progress of whatever the device is doing

  // DMA channel 2 (the Dma unit walks linked lists in RAM and hands the words of each packet over).
  void dma_write(const u32* words, u32 count);  // words go to GP0 as if written one by one
  void dma_read(u32* out, u32 count);           // words come from GPUREAD (VRAM to CPU transfer in progress)

  // The 1024x512 VRAM, row-major, one u16 (RGB555 + mask bit) per pixel.
  const u16* vram() const;
  // The picture the display shows now, 32-bit 0xAABBGGRR (little endian R,G,B,A bytes), width x height as set by GP1(06h/07h/08h) (15 and
  // 24-bit modes; a blanked display gives black). Returns false while the display is disabled.
  bool display(std::vector<u32>& rgba, int& width, int& height) const;
  // Internal resolution 1..4: with n > 1 everything drawn is also rasterized into a copy of VRAM with n times the pixels each way (by the same code,
  // the coordinates multiplied; textures are read from the 1x VRAM), and display() returns that copy, n times as wide and high (24-bit pictures, which the
  // MDEC decodes at 1x, are repeated). Nothing the program can see or time changes: only display() and save_png(). Call it between two frames.
  void set_scale(int n);
  int scale() const;
  // Number of vertical blanks so far (the frame counter), for the front-end's pacing.
  u64 frames() const;
  // Writes the display (or the whole VRAM when `whole_vram`) as a PNG.
  bool save_png(const std::string& path, bool whole_vram = false) const;

  // Horizontal blank / dot clock figures the timers need.
  u32 cycles_per_scanline() const;
  bool in_vblank() const;
  bool in_hblank() const;

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps1rt
