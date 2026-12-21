// SPDX-License-Identifier: GPL-3.0-or-later
// PLACEHOLDER: replaced by the BIOS high-level emulation.
#include "ps1rt/kernel.hpp"
namespace ps1rt {
struct Kernel::Impl {};
Kernel::Kernel(Machine&) : impl_(new Impl) {}
Kernel::~Kernel() { delete impl_; }
void Kernel::boot(u32, u32) {}
void Kernel::bios_call(Cpu&, u32, u32) {}
void Kernel::syscall(Cpu&, u32) {}
void Kernel::brk(Cpu&, u32, u32) {}
void Kernel::interrupt(Cpu&) {}
}  // namespace ps1rt
