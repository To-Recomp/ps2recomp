// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Shared by ge.cpp and ge_raster.cpp.
#include "psprt/cpu.hpp"

namespace psprt {

// Host pointer for `len` bytes of guest memory (VRAM ranges are checked against the 2 MiB: the mirror does not wrap inside a block), or nullptr.
u8* ge_mem(Cpu& c, u32 a, u32 len);

}  // namespace psprt
