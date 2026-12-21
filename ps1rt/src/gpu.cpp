// SPDX-License-Identifier: GPL-3.0-or-later
// PLACEHOLDER: replaced by the GPU implementation.
#include "ps1rt/gpu.hpp"
namespace ps1rt {
struct Gpu::Impl { std::vector<u16> vram = std::vector<u16>(1024 * 512); u64 frames = 0; };
Gpu::Gpu(Machine&) : impl_(new Impl) {}
Gpu::~Gpu() { delete impl_; }
u32 Gpu::read(u32, unsigned) { return 0; }
void Gpu::write(u32, unsigned, u32) {}
void Gpu::tick(u64) {}
void Gpu::dma_write(const u32*, u32) {}
void Gpu::dma_read(u32* o, u32 n) { for (u32 i = 0; i < n; ++i) o[i] = 0; }
const u16* Gpu::vram() const { return impl_->vram.data(); }
bool Gpu::display(std::vector<u32>&, int&, int&) const { return false; }
u64 Gpu::frames() const { return impl_->frames; }
bool Gpu::save_png(const std::string&, bool) const { return false; }
u32 Gpu::cycles_per_scanline() const { return 2146; }
bool Gpu::in_vblank() const { return false; }
bool Gpu::in_hblank() const { return false; }
}  // namespace ps1rt
