// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

namespace ps2recomp::allegrex {

// The VFPU has 128 single-precision registers, addressed as 8 matrices (mtx) of 4x4. A 7-bit register field names a vector or a matrix;
// these helpers turn one into the flat indices (0..127) of the registers it covers. Index = mtx * 4 + column + row * 32.

// `n` elements (1..4): fills regs[0..n-1] with the registers of vector `field`.
inline void vfpu_vector(std::uint8_t regs[4], unsigned n, unsigned field) {
  const unsigned mtx = (field >> 2) & 7, col = field & 3;
  unsigned row = 0, transpose = (field >> 5) & 1;
  switch (n) {
    case 1: transpose = 0; row = (field >> 5) & 3; break;
    case 2: row = (field >> 5) & 2; break;
    case 3: row = (field >> 6) & 1; break;
    default: row = (field >> 5) & 2; break;
  }
  for (unsigned i = 0; i < n; ++i) {
    unsigned index = mtx * 4;
    index += transpose ? ((row + i) & 3) + col * 32 : col + ((row + i) & 3) * 32;
    regs[i] = static_cast<std::uint8_t>(index);
  }
}

// `n`x`n` matrix: regs[j * 4 + i] is the register at row i, column j of the matrix (the same layout PPSSPP's GetMatrixRegs uses).
inline void vfpu_matrix(std::uint8_t regs[16], unsigned n, unsigned field) {
  const unsigned mtx = (field >> 2) & 7, col = field & 3;
  unsigned row = 0, transpose = (field >> 5) & 1;
  switch (n) {
    case 1: transpose = 0; row = (field >> 5) & 3; break;
    case 2: row = (field >> 5) & 2; break;
    case 3: row = (field >> 6) & 1; break;
    default: row = (field >> 5) & 2; break;
  }
  for (unsigned i = 0; i < n; ++i)
    for (unsigned j = 0; j < n; ++j) {
      unsigned index = mtx * 4;
      index += transpose ? ((row + i) & 3) + ((col + j) & 3) * 32 : ((col + j) & 3) + ((row + i) & 3) * 32;
      regs[j * 4 + i] = static_cast<std::uint8_t>(index);
    }
}

}  // namespace ps2recomp::allegrex
