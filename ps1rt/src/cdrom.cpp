// SPDX-License-Identifier: GPL-3.0-or-later
// PLACEHOLDER: replaced by the CD-ROM controller implementation.
#include "ps1rt/cdrom.hpp"
namespace ps1rt {
struct Cdrom::Impl {};
Cdrom::Cdrom(Machine&) : impl_(new Impl) {}
Cdrom::~Cdrom() { delete impl_; }
u32 Cdrom::read(u32, unsigned) { return 0; }
void Cdrom::write(u32, unsigned, u32) {}
void Cdrom::tick(u64) {}
bool Cdrom::open(const std::string&, std::string* e) { if (e) *e = "not implemented"; return false; }
bool Cdrom::has_disc() const { return false; }
void Cdrom::dma_read(u32* o, u32 n) { for (u32 i = 0; i < n; ++i) o[i] = 0; }
bool Cdrom::audio_frame(s16&, s16&) { return false; }
bool Cdrom::read_user_sectors(u32, u32, u8*) { return false; }
}  // namespace ps1rt
