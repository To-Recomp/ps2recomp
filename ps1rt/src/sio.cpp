// SPDX-License-Identifier: GPL-3.0-or-later
// PLACEHOLDER: replaced by the controller / memory card implementation.
#include "ps1rt/sio.hpp"
namespace ps1rt {
struct Sio::Impl {};
Sio::Sio(Machine&) : impl_(new Impl) {}
Sio::~Sio() { delete impl_; }
u32 Sio::read(u32, unsigned) { return 0; }
void Sio::write(u32, unsigned, u32) {}
void Sio::tick(u64) {}
void Sio::set_pad(unsigned, u16, u8, u8, u8, u8, bool) {}
bool Sio::set_memcard(unsigned, const std::string&) { return false; }
u8* Sio::memcard_image(unsigned) { return nullptr; }
void Sio::memcard_dirty(unsigned) {}
void Sio::flush() {}
}  // namespace ps1rt
