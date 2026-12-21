// SPDX-License-Identifier: GPL-3.0-or-later
// PLACEHOLDER: replaced by the SPU implementation.
#include "ps1rt/spu.hpp"
namespace ps1rt {
struct Spu::Impl {};
Spu::Spu(Machine&) : impl_(new Impl) {}
Spu::~Spu() { delete impl_; }
u32 Spu::read(u32, unsigned) { return 0; }
void Spu::write(u32, unsigned, u32) {}
void Spu::tick(u64) {}
void Spu::dma_write(const u32*, u32) {}
void Spu::dma_read(u32* o, u32 n) { for (u32 i = 0; i < n; ++i) o[i] = 0; }
void Spu::render(s16* out, u32 frames) { for (u32 i = 0; i < frames * 2; ++i) out[i] = 0; }
}  // namespace ps1rt
