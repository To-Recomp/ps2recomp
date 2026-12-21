// SPDX-License-Identifier: GPL-3.0-or-later
// Tables and pure functions shared by the IPU's source files: the MPEG-1/2 VLC tables, scans and matrices (ISO/IEC 13818-2 Annex B
// and section 7), the IDCT and the colour-space conversions.
#pragma once

#include "ps2rt/cpu.hpp"

namespace ps2rt {
namespace ipu_detail {

struct VlcCode {
  u16 code;
  u8 len;
};
struct RlCode {  // a run/level pair of table B-14 or B-15; the sign bit follows the code
  u16 code;
  u8 len;
  s8 run;
  s8 level;
};

extern const RlCode kB14[111], kB15[111];
// Escape and end-of-block codes of the two tables.
constexpr VlcCode kEscape = {1, 6}, kEobB14 = {2, 2}, kEobB15 = {6, 4};
extern const VlcCode kMbaTable[36];     // values 1..33, escape (33), stuffing (34), end (35)
extern const VlcCode kCbpTable[64];     // indexed by coded_block_pattern
extern const VlcCode kMotionTable[17];  // |motion_code| 0..16 without the sign bit

extern const u8 kZigzag[64], kAlternateScan[64], kDefaultIntra[64], kNonlinearQuant[32];

// One entry of a 16-bit direct lookup of a coefficient table.
struct RlEntry {
  s8 run;
  s8 level;
  u8 len;   // bits of the code (the sign bit is not included)
  u8 kind;  // 0 invalid, 1 coefficient, 2 end of block, 3 escape
};
const RlEntry* rl_lookup(bool table_b15);  // 65536 entries indexed by the next 16 bits of the stream

// Macroblock address increment: indexed by the next 11 bits.
struct MbaEntry {
  u8 value;
  u8 len;
  u8 kind;  // 0 invalid, 1 value, 2 escape (adds 33), 3 stuffing
};
const MbaEntry* mba_lookup();
// Coded block pattern: indexed by the next 9 bits; len 0 when invalid.
struct CbpEntry {
  u8 cbp;
  u8 len;
};
const CbpEntry* cbp_lookup();

// Inverse DCT of an 8x8 block of dequantised coefficients (raster order, -2048..2047). Fixed point, 16-bit cosine constants,
// 64-bit accumulation and one rounding at the end; the result is within one unit of the exact double-precision transform. The
// output is saturated to -256..255 like the 9-bit result of the IPU's IDCT.
void idct8x8(const s32* coef, s32* out);

// Colour-space conversion. The luma plane is 16x16, the chroma planes 8x8 (4:2:0), all unsigned 8-bit.
struct CscParams {
  bool rgb16 = false;  // output RGBA5551 instead of RGBA8888
  bool dither = false; // 4x4 ordered dither before reducing to 5 bits (RGB16 only)
  bool sgn = false;    // signed RGB32: R, G and B XOR 0x80 (offset binary); not applied to RGB16
  u32 th0 = 0, th1 = 0;
};
void csc_macroblock(const u8* y, const u8* cb, const u8* cr, const CscParams& p, u8* out);  // 1024 or 512 bytes
void pack_macroblock(const u8* rgb32, bool indx4, bool dither, const u16* clut, u8* out);   // 512 or 128 bytes

}  // namespace ipu_detail
}  // namespace ps2rt
