// SPDX-License-Identifier: GPL-3.0-or-later
// PLACEHOLDER: replaced by the MDEC implementation.
#include "ps1rt/mdec.hpp"
namespace ps1rt {
struct Mdec::Impl {};
Mdec::Mdec(Machine&) : impl_(new Impl) {}
Mdec::~Mdec() { delete impl_; }
u32 Mdec::read(u32, unsigned) { return 0; }
void Mdec::write(u32, unsigned, u32) {}
void Mdec::dma_write(const u32*, u32) {}
void Mdec::dma_read(u32* o, u32 n) { for (u32 i = 0; i < n; ++i) o[i] = 0; }
}  // namespace ps1rt
