// SPDX-License-Identifier: GPL-3.0-or-later
// A PNG writer without zlib: stored deflate blocks, CRC-32 and Adler-32 computed here. Used for frame dumps.
#pragma once
#include <cstdio>
#include <string>

#include "psprt/types.hpp"

namespace psprt {
bool write_png_rgba(const std::string& path, u32 width, u32 height, const u8* rgba);
}
