// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <vector>

#include "psprt/machine.hpp"

namespace psprt {

// The frame buffer the game last set with sceDisplaySetFrameBuf as a 480x272 RGBA8888 image (0xAABBGGRR words); w and h receive the size.
std::vector<u32> read_display(Machine& m, int& w, int& h);

}  // namespace psprt
