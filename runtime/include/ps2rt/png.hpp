// SPDX-License-Identifier: GPL-3.0-or-later
// A minimal PNG writer (uncompressed deflate blocks) for screenshots and test output.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace ps2rt {

// `rgba` holds width*height pixels as 0xAABBGGRR words. False when the file cannot be written.
bool write_png(const std::string& path, int width, int height, const std::vector<std::uint32_t>& rgba);

}  // namespace ps2rt
