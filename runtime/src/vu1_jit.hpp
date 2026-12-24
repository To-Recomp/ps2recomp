// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 machine code back end (ADR 0010): a planned block (vu1_block.hpp) written out as x86-64 code that does what the block engine's
// threaded code does for it, bit for bit.
#pragma once

#include "vu1_block.hpp"

#ifdef PS2RT_VU1_SSE

namespace ps2rt::vu1::jit {

// x86-64 with AVX2 and executable memory the process may map (Linux, Windows).
bool available();
// Writes the block out and fills b.fn / b.code; false when it cannot (no memory): the block then runs as threaded code.
bool compile(Core& c, blk::Block& b);

}  // namespace ps2rt::vu1::jit

#endif
