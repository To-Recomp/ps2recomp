// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <string>
#include <vector>

#include "ps1rt/types.hpp"

namespace ps1rt {

// Writes `rgba` (0xAABBGGRR pixels, width*height of them) as an 8-bit RGB PNG. zlib is not available, so the image data is stored in
// uncompressed deflate blocks. Returns false when the file cannot be written.
bool write_png(const std::string& path, const std::vector<u32>& rgba, int width, int height);

}  // namespace ps1rt
