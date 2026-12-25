// SPDX-License-Identifier: GPL-3.0-or-later
// The IPU's bitstream commands: FDEC, VDEC, IDEC, BDEC, SETIQ, SETVQ, and the block decoder with its IDCT (ISO/IEC 13818-2 clause 7).
#include <cmath>
#include <cstring>

#include "ipu_impl.hpp"
#include "ps2rt/ipu.hpp"

namespace ps2rt {

namespace ipu_detail {

namespace {

// 8-point inverse DCT basis, c[u][x] = round(2^16 * c(u)/2 * cos((2x+1) u pi / 16)) with c(0) = 1/sqrt(2). Built once with the C
// library's cosine: the constants are integers after rounding and are not close to a rounding boundary, so they are the same on every
// host.
struct CosTable {
  s32 c[8][8];
  CosTable() {
    const double pi = 3.14159265358979323846;
    for (int u = 0; u < 8; ++u) {
      for (int x = 0; x < 8; ++x) {
        const double a = (u == 0 ? std::sqrt(0.5) : 1.0) * 0.5 * std::cos((2 * x + 1) * u * pi / 16.0);
        c[u][x] = static_cast<s32>(std::lround(a * 65536.0));
      }
    }
  }
};

int clamp_range(s64 v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : static_cast<int>(v)); }

}  // namespace

// Separable transform: the row pass keeps the full 16-bit fraction (|sum| < 2^29 for 12-bit coefficients), the column pass
// accumulates in 64 bits and the single rounding (half up) divides by 2^32. The only error is the rounding of the constants (at most
// 2^-17 each), which stays below 0.1 even for a block of 64 random full-scale coefficients, so the result differs from the exactly
// rounded transform by at most one unit and only for values that are within 0.1 of a half. A block without AC coefficients (very
// common) is exactly (DC + 4) / 8 rounded down.
void idct8x8(const s32* f, s32* out) {
  static const CosTable t;
  bool ac = false;
  for (int i = 1; i < 64 && !ac; ++i) ac = f[i] != 0;
  if (!ac) {
    const s32 v = f[0] + 4;
    const int r = clamp_range(v >= 0 ? v / 8 : -((-v + 7) / 8), -256, 255);
    for (int i = 0; i < 64; ++i) out[i] = r;
    return;
  }
  s32 tmp[64];
  for (int y = 0; y < 8; ++y) {
    const s32* row = f + y * 8;
    for (int x = 0; x < 8; ++x) {
      s32 acc = 0;
      for (int u = 0; u < 8; ++u) acc += t.c[u][x] * row[u];
      tmp[y * 8 + x] = acc;
    }
  }
  constexpr s64 kBias = (1ll << 31) + (1ll << 48);  // rounding term plus an offset that keeps the shifted value non-negative
  for (int x = 0; x < 8; ++x) {
    for (int y = 0; y < 8; ++y) {
      s64 acc = 0;
      for (int v = 0; v < 8; ++v) acc += static_cast<s64>(t.c[v][y]) * tmp[v * 8 + x];
      const s64 r = ((acc + kBias) >> 32) - (1ll << 16);
      out[y * 8 + x] = clamp_range(r, -256, 255);
    }
  }
}

}  // namespace ipu_detail

namespace {

// Table B-12 and B-13: dct_dc_size_luminance / chrominance, indexed by size (0..11).
constexpr u16 kDcLumCode[12] = {0x4, 0x0, 0x1, 0x5, 0x6, 0xe, 0x1e, 0x3e, 0x7e, 0xfe, 0x1fe, 0x1ff};
constexpr u8 kDcLumLen[12] = {3, 2, 2, 3, 3, 4, 5, 6, 7, 8, 9, 9};
constexpr u16 kDcChromaCode[12] = {0x0, 0x1, 0x2, 0x6, 0xe, 0x1e, 0x3e, 0x7e, 0xfe, 0x1fe, 0x3fe, 0x3ff};
constexpr u8 kDcChromaLen[12] = {2, 2, 2, 3, 4, 5, 6, 7, 8, 9, 10, 10};

// Macroblock type flags of the MPEG-2 tables, as VDEC reports them: 16 quant, 8 motion forward, 4 motion backward, 2 pattern, 1 intra.
struct MbTypeCode {
  u8 code, len, flags;
};
constexpr MbTypeCode kTypeI[] = {{1, 1, 1}, {1, 2, 17}};                                                               // B-2
constexpr MbTypeCode kTypeP[] = {{1, 1, 10}, {1, 2, 2}, {1, 3, 8}, {3, 5, 1}, {2, 5, 26}, {1, 5, 18}, {1, 6, 17}};    // B-3
constexpr MbTypeCode kTypeB[] = {{2, 2, 12}, {3, 2, 14}, {2, 3, 4},  {3, 3, 6},  {2, 4, 8},  {3, 4, 10},
                                 {3, 5, 1},  {2, 5, 30}, {3, 6, 26}, {2, 6, 22}, {1, 6, 17}};                       // B-4
constexpr MbTypeCode kTypeD[] = {{1, 1, 1}};                                                                          // MPEG-1 D pictures

constexpr u32 kCtrlAs = 1u << 20, kCtrlIvf = 1u << 21, kCtrlQst = 1u << 22, kCtrlMp1 = 1u << 23;

}  // namespace

unsigned Ipu::quant_scale(unsigned code) const { return (ctrl_ & kCtrlQst) ? ipu_detail::kNonlinearQuant[code & 31] : (code & 31) * ((ctrl_ & kCtrlMp1) ? 1 : 2); }

void Ipu::reset_dc_predictors() {
  const s32 v = 128 << ((ctrl_ >> 16) & 3);  // 1 << (7 + intra_dc_precision)
  dc_pred_[0] = dc_pred_[1] = dc_pred_[2] = v;
}

// macroblock_type for the picture type in IPU_CTRL.PCT (1 I, 2 P, 3 B, 4 D; anything else decodes as I). Consumes the code. `ok` turns
// false when the stream ends inside it; an invalid code consumes nothing, counts an error and reads as an intra macroblock.
u32 Ipu::mb_type(unsigned pct, bool& ok) {
  const MbTypeCode* t = kTypeI;
  std::size_t n = sizeof kTypeI / sizeof kTypeI[0];
  switch (pct) {
    case 2: t = kTypeP; n = sizeof kTypeP / sizeof kTypeP[0]; break;
    case 3: t = kTypeB; n = sizeof kTypeB / sizeof kTypeB[0]; break;
    case 4: t = kTypeD; n = sizeof kTypeD / sizeof kTypeD[0]; break;
    default: break;
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (peek(t[i].len) == t[i].code) {
      ok = skip(t[i].len);
      return t[i].flags;
    }
  }
  if (short_of(6)) ok = false;  // the longest macroblock_type code is 6 bits
  else ++unit_errors_;
  return 1;
}

// One 8x8 block. Intra blocks start with the DC coefficient (size VLC and differential, predicted per component), both kinds then
// run through the run/level codes up to end-of-block. Dequantisation follows 7.4 (intra: QF*W*q/16, non-intra: (2*QF+sign)*W*q/32,
// both /8 and /16 with oddification in MPEG-1, saturation to -2048..2047, MPEG-2 mismatch control); the result is the IDCT output,
// saturated to 0..255 for intra blocks (the DC predictors start at 128, so a flat intra block already is a pixel value). Returns false when the stream ran dry (the caller rolls back).
bool Ipu::decode_block(bool intra, unsigned cc, unsigned qscale, s32* samples) {
  using namespace ipu_detail;
  const bool mpeg1 = (ctrl_ & kCtrlMp1) != 0;
  const u8* scan = (ctrl_ & kCtrlAs) ? kAlternateScan : kZigzag;
  const u8* w = intra ? intra_matrix_ : nonintra_matrix_;
  const RlEntry* lut = rl_lookup(intra && (ctrl_ & kCtrlIvf));
  s32 f[64] = {};
  unsigned i = 0;
  if (intra) {
    const u16* codes = cc == 0 ? kDcLumCode : kDcChromaCode;
    const u8* lens = cc == 0 ? kDcLumLen : kDcChromaLen;
    const u32 bits = peek(10);
    unsigned size = 12;
    for (unsigned s = 0; s < 12; ++s) {
      if ((bits >> (10 - lens[s])) == codes[s]) {
        size = s;
        break;
      }
    }
    if (size == 12) {  // not a code of the table: count it and read it as size 0 without consuming anything
      if (short_of(10)) return false;
      ++unit_errors_;
      size = 0;
    } else if (!skip(lens[size])) {
      return false;
    }
    s32 diff = 0;
    if (size) {
      u32 n;
      if (!get(size, n)) return false;
      diff = n >= (1u << (size - 1)) ? static_cast<s32>(n) : static_cast<s32>(n) - static_cast<s32>((1u << size) - 1);
    }
    dc_pred_[cc] += diff;
    const s32 dc = dc_pred_[cc] * (8 >> ((ctrl_ >> 16) & 3));
    f[0] = dc < -2048 ? -2048 : (dc > 2047 ? 2047 : dc);
    i = 1;
  }
  bool first = !intra;  // a non-intra block's first coefficient uses the short code "1s" for (run 0, level 1)
  for (;;) {
    const u32 top = peek(16);
    s32 run, level;
    if (first && (top & 0x8000)) {
      if (!skip(2)) return false;
      run = 0;
      level = (top & 0x4000) ? -1 : 1;
    } else {
      const RlEntry e = lut[top];
      if (e.kind == 0) {  // not a code: stop reading this block here
        if (short_of(16)) return false;
        ++unit_errors_;
        break;
      }
      if (e.kind == 2) {
        if (!skip(e.len)) return false;
        break;
      }
      if (e.kind == 3) {
        u32 r, l;
        if (!skip(6) || !get(6, r)) return false;
        run = static_cast<s32>(r);
        if (mpeg1) {  // 8-bit level; 0x00 and 0x80 announce an 8-bit extension for |level| > 127
          if (!get(8, l)) return false;
          if (l == 0) {
            if (!get(8, l)) return false;
            level = static_cast<s32>(l);
          } else if (l == 0x80) {
            if (!get(8, l)) return false;
            level = static_cast<s32>(l) - 256;
          } else {
            level = static_cast<s32>(static_cast<s8>(static_cast<u8>(l)));
          }
        } else {  // 12-bit two's complement level
          if (!get(12, l)) return false;
          level = (l & 0x800) ? static_cast<s32>(l) - 4096 : static_cast<s32>(l);
        }
      } else {
        u32 sign;
        if (!skip(e.len) || !get(1, sign)) return false;
        run = e.run;
        level = sign ? -e.level : e.level;
      }
    }
    first = false;
    i += static_cast<unsigned>(run);
    if (i > 63) {  // a run beyond the block: invalid stream, end the block
      ++unit_errors_;
      break;
    }
    const unsigned pos = scan[i++];
    s32 v;
    if (intra) {
      v = level * w[pos] * static_cast<s32>(qscale) / (mpeg1 ? 8 : 16);
    } else {
      const s32 sgn = level > 0 ? 1 : -1;
      v = (2 * level + sgn) * w[pos] * static_cast<s32>(qscale) / (mpeg1 ? 16 : 32);
    }
    if (mpeg1 && v != 0 && (v & 1) == 0) v += v > 0 ? -1 : 1;  // MPEG-1 forces odd values
    f[pos] = v < -2048 ? -2048 : (v > 2047 ? 2047 : v);
  }
  if (!mpeg1) {  // mismatch control (7.4.4): an even coefficient sum toggles the last coefficient's parity
    s32 sum = 0;
    for (int k = 0; k < 64; ++k) sum += f[k];
    if ((sum & 1) == 0) f[63] ^= 1;
  }
  ipu_detail::idct8x8(f, samples);
  if (intra) {
    for (int k = 0; k < 64; ++k) {
      const s32 v = samples[k];
      samples[k] = v < 0 ? 0 : (v > 255 ? 255 : v);
    }
  }
  return true;
}

// ---------------------------------------------------------------------------------------------------------------------- commands

// FDEC: skips FB bits, then returns the next 32 bits of the stream without consuming them. Skipping a slice_start_code
// (00 00 01 01..AF) marks the DC predictors for reset at the next intra macroblock, which is where a slice begins.
bool Ipu::cmd_fdec(u32 cmd) {
  const Snapshot snap = snapshot();
  const s64 start = bitpos_;
  const unsigned fb = cmd & 63;
  const u32 head = fb >= 32 ? peek(32) : 0;
  if (!skip(fb) || !ensure(32)) {
    restore(snap);
    return false;
  }
  if (fb >= 32 && head >= 0x101 && head <= 0x1AF) dc_reset_pending_ = true;
  cmd_data_ = peek(32);
  commit(static_cast<u64>(bitpos_ - start));
  update_start_code_flags();
  return true;
}

// VDEC: skips FB bits and decodes one VLC chosen by bits 27..26: 0 macroblock_address_increment (B-1; one code per command: 1..33, 34 for stuffing, 35 for an escape), 1
// macroblock_type (B-2/B-3/B-4 by PCT), 2 motion_code (B-10, signed), 3 dmvector (B-11). IPU_CMD then reads the value in bits
// 15..0 (motion codes and dmvectors as 16-bit two's complement) and the number of bits the code used in bits 31..16. An invalid
// code reads as 0 with length 0 and consumes nothing.
bool Ipu::cmd_vdec(u32 cmd) {
  using namespace ipu_detail;
  const Snapshot snap = snapshot();
  const s64 start = bitpos_;
  auto fail = [&] {
    restore(snap);
    return false;
  };
  if (!skip(cmd & 63)) return fail();
  const s64 code_start = bitpos_;
  s32 value = 0;
  switch ((cmd >> 26) & 3) {
    case 0: {
      // One code per command: an escape reads as 35 and a stuffing code (MPEG-1) as 34, and the library loops (adds 33 for an escape, nothing for
      // stuffing) until it gets an increment of 1..33. Folding the escape and the increment behind it into one answer made 33 + 1 read as
      // "stuffing" and 33 + 2 as another "escape", so the library read one code too many and lost the stream on any run of 34 skipped macroblocks.
      const MbaEntry e = mba_lookup()[peek(11)];
      if (e.kind == 0) {
        if (short_of(11)) return fail();
        ++unit_errors_;
        break;
      }
      if (!skip(e.len)) return fail();
      value = e.kind == 1 ? e.value : e.kind == 2 ? 35 : 34;
      break;
    }
    case 1: {
      bool ok = true;
      value = static_cast<s32>(mb_type((ctrl_ >> 24) & 7, ok));
      if (!ok) return fail();
      break;
    }
    case 2: {
      bool found = false;
      for (unsigned m = 0; m < 17 && !found; ++m) {
        if (peek(kMotionTable[m].len) == kMotionTable[m].code) {
          found = true;
          if (!skip(kMotionTable[m].len)) return fail();
          value = static_cast<s32>(m);
          if (m) {
            u32 sign;
            if (!get(1, sign)) return fail();
            if (sign) value = -value;
          }
        }
      }
      if (!found) {
        if (short_of(10)) return fail();
        ++unit_errors_;
      }
      break;
    }
    default: {
      const u32 b = peek(2);
      const unsigned len = (b & 2) ? 2 : 1;
      if (!skip(len)) return fail();
      value = (b & 2) ? ((b & 1) ? -1 : 1) : 0;
      break;
    }
  }
  const u32 len = static_cast<u32>(bitpos_ - code_start);
  cmd_data_ = (static_cast<u32>(value) & 0xFFFFu) | (len << 16);
  commit(static_cast<u64>(bitpos_ - start));
  update_start_code_flags();
  return true;
}

// IDEC: one intra macroblock: macroblock_type (+ one dct_type bit when DTD, + quantiser_scale_code when the type has the quant flag),
// six intra blocks, then CSC to RGB32 (OFM 0) or RGB16 (OFM 1) with dithering (DTE) and signed output (SGN). With dct_type 1 the luma
// blocks hold field lines: blocks 0/1 the even lines, blocks 2/3 the odd lines.
bool Ipu::cmd_idec(u32 cmd) {
  using namespace ipu_detail;
  const Snapshot snap = snapshot();
  const s64 start = bitpos_;
  auto fail = [&] {
    restore(snap);
    return false;
  };
  const bool dtd = (cmd >> 24) & 1, sgn = (cmd >> 25) & 1, dte = (cmd >> 26) & 1, ofm = (cmd >> 27) & 1;
  unsigned qsc = (cmd >> 16) & 31;
  if (!skip(cmd & 63)) return fail();
  if (dc_reset_pending_) {
    reset_dc_predictors();
    dc_reset_pending_ = false;
  }
  bool ok = true;
  // IDEC decodes an intra macroblock whatever the type flags say; they only decide whether a quantiser_scale_code follows.
  const u32 flags = mb_type((ctrl_ >> 24) & 7, ok);
  if (!ok) return fail();
  u32 dct_type = 0;
  if (dtd && !(ctrl_ & kCtrlMp1) && !get(1, dct_type)) return fail();
  if (flags & 16) {
    if (!get(5, qsc)) return fail();
  }
  const unsigned qs = quant_scale(qsc);
  s32 blk[6][64];
  for (unsigned b = 0; b < 6; ++b) {
    if (!decode_block(true, b < 4 ? 0 : b - 3, qs, blk[b])) return fail();
  }
  u8 y[256], cb[64], cr[64];
  for (unsigned b = 0; b < 4; ++b) {
    const unsigned xo = (b & 1) * 8, yo = (b >> 1) * 8;
    for (unsigned r = 0; r < 8; ++r) {
      const unsigned line = dct_type ? 2 * r + (b >> 1) : yo + r;
      for (unsigned c = 0; c < 8; ++c) y[line * 16 + xo + c] = static_cast<u8>(blk[b][r * 8 + c]);
    }
  }
  for (unsigned k = 0; k < 64; ++k) {
    cb[k] = static_cast<u8>(blk[4][k]);
    cr[k] = static_cast<u8>(blk[5][k]);
  }
  CscParams p;
  p.rgb16 = ofm;
  p.dither = dte;
  p.sgn = sgn;
  p.th0 = th0_;
  p.th1 = th1_;
  const std::size_t bytes = ofm ? 512 : 1024, at = out_.size();
  out_.resize(at + bytes);
  csc_macroblock(y, cb, cr, p, out_.data() + at);
  stats_.out_qwords += bytes / 16;
  commit(static_cast<u64>(bitpos_ - start));
  update_start_code_flags();
  return true;
}

// BDEC: the blocks of one macroblock, without colour conversion. Intra (MBI) macroblocks have all six blocks; otherwise
// coded_block_pattern (B-9) is read first and only the flagged blocks (bit 5 = first luma block .. bit 0 = Cr) follow. The six
// 8x8 blocks come out as signed halfwords in the layout of a macroblock (768 bytes): luma as a 16x16 raster, then Cb and Cr as 8x8
// rasters; blocks that are not coded are zeros; intra blocks are the IDCT result saturated to 0..255, non-intra blocks the signed
// residual. With DT (field DCT) luma blocks 0/1 hold the even lines and 2/3 the odd lines, so they are interleaved on output (as in
// PCSX2); without it blocks 0/1 are the top half and 2/3 the bottom. IPU_CTRL.CBP shows the pattern. DCR resets the DC predictors.
bool Ipu::cmd_bdec(u32 cmd) {
  using namespace ipu_detail;
  const Snapshot snap = snapshot();
  const s64 start = bitpos_;
  auto fail = [&] {
    restore(snap);
    return false;
  };
  const bool mbi = (cmd >> 27) & 1, dcr = (cmd >> 26) & 1;
  const unsigned qs = quant_scale((cmd >> 16) & 31);
  if (!skip(cmd & 63)) return fail();
  if (dcr || dc_reset_pending_) {
    reset_dc_predictors();
    dc_reset_pending_ = false;
  }
  unsigned cbp = 0x3F;
  if (!mbi) {
    const CbpEntry e = cbp_lookup()[peek(9)];
    if (e.len == 0) {
      if (short_of(9)) return fail();
      ++unit_errors_;
      cbp = 0;
    } else {
      if (!skip(e.len)) return fail();
      cbp = e.cbp;
    }
  }
  s32 blk[64];
  s16 res[6][64] = {};
  for (unsigned b = 0; b < 6; ++b) {
    if (!(cbp & (32u >> b))) continue;
    if (!decode_block(mbi, b < 4 ? 0 : b - 3, qs, blk)) return fail();
    for (unsigned k = 0; k < 64; ++k) res[b][k] = static_cast<s16>(blk[k]);
  }
  if (!mbi) dc_reset_pending_ = true;  // a non-intra macroblock restarts DC prediction (7.2.1)
  ctrl_ = (ctrl_ & ~(0x3Fu << 8)) | (cbp << 8);
  const bool field = (cmd >> 25) & 1;
  s16 mb[384];
  for (unsigned b = 0; b < 4; ++b) {
    const unsigned col = (b & 1) * 8;
    for (unsigned r = 0; r < 8; ++r) {
      const unsigned line = field ? 2 * r + (b >> 1) : (b >> 1) * 8 + r;
      std::memcpy(mb + line * 16 + col, res[b] + r * 8, 8 * sizeof(s16));
    }
  }
  std::memcpy(mb + 256, res[4], 64 * sizeof(s16));
  std::memcpy(mb + 320, res[5], 64 * sizeof(s16));
  const std::size_t at = out_.size();
  out_.resize(at + sizeof mb);
  std::memcpy(out_.data() + at, mb, sizeof mb);
  stats_.out_qwords += sizeof mb / 16;
  commit(static_cast<u64>(bitpos_ - start));
  update_start_code_flags();
  return true;
}

// SETIQ: 64 bytes in zig-zag order become the intra (bit 27 clear) or non-intra quantiser matrix.
bool Ipu::cmd_setiq(u32 cmd) {
  const Snapshot snap = snapshot();
  const s64 start = bitpos_;
  if (!skip(cmd & 63) || !ensure(512)) {
    restore(snap);
    return false;
  }
  u8 data[64];
  read_bytes(data, 64);
  u8* m = (cmd >> 27) & 1 ? nonintra_matrix_ : intra_matrix_;
  for (int i = 0; i < 64; ++i) m[ipu_detail::kZigzag[i]] = data[i];
  commit(static_cast<u64>(bitpos_ - start));
  return true;
}

// SETVQ: 32 bytes, sixteen little-endian RGBA5551 entries of the VQ colour table.
bool Ipu::cmd_setvq(u32 cmd) {
  const Snapshot snap = snapshot();
  const s64 start = bitpos_;
  if (!skip(cmd & 63) || !ensure(256)) {
    restore(snap);
    return false;
  }
  u8 data[32];
  read_bytes(data, 32);
  for (int i = 0; i < 16; ++i) vq_clut_[i] = static_cast<u16>(data[2 * i] | (data[2 * i + 1] << 8));
  commit(static_cast<u64>(bitpos_ - start));
  return true;
}

}  // namespace ps2rt
