// SPDX-License-Identifier: GPL-3.0-or-later
// H.264 entropy decoding support: bit reader, CABAC engine, CAVLC residual blocks and the small constant tables.
#include <algorithm>
#include <mutex>

#include "h264_internal.hpp"

namespace psprt::h264 {

// ---------------------------------------------------------------------------------------------------------------------------------
// BitReader
// ---------------------------------------------------------------------------------------------------------------------------------
void BitReader::init(const u8* d, size_t n) {
  d_ = d;
  n_ = n;
  size_ = n * 8;
  pos_ = 0;
  bad_ = false;
  stop_ = 0;
  size_t i = n;
  while (i > 0 && d[i - 1] == 0) --i;
  if (i > 0) {
    int tz = 0;
    while (!((d[i - 1] >> tz) & 1)) ++tz;
    stop_ = (i - 1) * 8 + (7 - tz);
  }
}

u32 BitReader::peek(int n) const {
  size_t byte = pos_ >> 3;
  u64 v = 0;
  if (byte + 8 <= n_) {
    for (int i = 0; i < 8; ++i) v = (v << 8) | d_[byte + i];
  } else {
    for (int i = 0; i < 8; ++i) v = (v << 8) | (byte + i < n_ ? d_[byte + i] : 0);
  }
  v <<= (pos_ & 7);
  return static_cast<u32>(v >> (64 - n));
}

u32 BitReader::read(int n) {
  if (n == 0) return 0;
  u32 v = peek(n);
  pos_ += n;
  return v;
}

u32 BitReader::ue() {
  u32 v = peek(32);
  if (v == 0) {
    pos_ += 32;
    bad_ = true;
    return 0;
  }
  int lz = static_cast<int>(clz_nonzero(v));
  if (lz <= 15) {
    int len = 2 * lz + 1;
    pos_ += len;
    return (v >> (32 - len)) - 1;
  }
  pos_ += lz + 1;
  u32 bits = read(lz);
  return ((1u << lz) - 1) + bits;
}

s32 BitReader::se() {
  u32 k = ue();
  s32 v = static_cast<s32>((k + 1) >> 1);
  return (k & 1) ? v : -v;
}

u32 BitReader::te(u32 max) {
  if (max > 1) return ue();
  return read1() ^ 1;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// CABAC
// ---------------------------------------------------------------------------------------------------------------------------------
const u8 kTransIdxLps[64] = {0,  0,  1,  2,  2,  4,  4,  5,  6,  7,  8,  9,  9,  11, 11, 12, 13, 13, 15, 15, 16, 16,
                             18, 18, 19, 19, 21, 21, 22, 22, 23, 24, 24, 25, 26, 26, 27, 27, 28, 29, 29, 30, 30, 30,
                             31, 32, 32, 33, 33, 33, 34, 34, 35, 35, 35, 36, 36, 36, 37, 37, 37, 38, 38, 63};

void Cabac::refill() {
  for (int i = 0; i < 4; ++i) {
    u32 b = 0;
    if (p_ < n_) {
      b = base_[p_];
    } else {
      ++over_;
    }
    ++p_;
    value_ = (value_ << 8) | b;
  }
  k_ += 32;
}

void Cabac::init(const u8* d, size_t n) {
  base_ = d;
  n_ = n;
  restart(0);
}

void Cabac::restart(size_t pos) {
  p_ = pos;
  over_ = 0;
  value_ = 0;
  k_ = -9;  // the first 9 bits form codIOffset
  range_ = 510;
  refill();  // k_ = 23, value_ = 32 bits
}

int Cabac::decode(u8& ctx) {
  if (k_ < 8) refill();
  u32 s = ctx >> 1;
  u32 mps = ctx & 1;
  u32 lps = kRangeLps[s][(range_ >> 6) & 3];
  range_ -= lps;
  u64 scaled = static_cast<u64>(range_) << k_;
  if (value_ < scaled) {
    ctx = static_cast<u8>((s < 62 ? (s + 1) << 1 : s << 1) | mps);
    if (range_ < 256) {
      range_ <<= 1;
      --k_;
    }
    return static_cast<int>(mps);
  }
  value_ -= scaled;
  range_ = lps;
  int bit = static_cast<int>(mps ^ 1);
  if (s == 0) mps ^= 1;
  ctx = static_cast<u8>((kTransIdxLps[s] << 1) | mps);
  int sh = static_cast<int>(clz_nonzero(range_)) - 23;
  range_ <<= sh;
  k_ -= sh;
  return bit;
}

int Cabac::bypass() {
  if (k_ < 8) refill();
  --k_;
  u64 scaled = static_cast<u64>(range_) << k_;
  if (value_ >= scaled) {
    value_ -= scaled;
    return 1;
  }
  return 0;
}

int Cabac::terminate() {
  if (k_ < 8) refill();
  range_ -= 2;
  u64 scaled = static_cast<u64>(range_) << k_;
  if (value_ >= scaled) return 1;
  if (range_ < 256) {
    range_ <<= 1;
    --k_;
  }
  return 0;
}

size_t Cabac::byte_pos_after_terminate() const {
  // Bits consumed by the arithmetic decoder (9 bits of offset plus every renormalisation shift).
  size_t bits = p_ * 8 - static_cast<size_t>(k_);
  return (bits + 7) >> 3;
}

void cabac_init_contexts(u8* ctx, int slice_qp, int idc) {
  int q = std::clamp(slice_qp, 0, 51);
  for (int i = 0; i < 1024; ++i) {
    int m = idc < 0 ? kCabacInitI[i][0] : kCabacInitPB[idc][i][0];
    int n = idc < 0 ? kCabacInitI[i][1] : kCabacInitPB[idc][i][1];
    int pre = std::clamp(((m * q) >> 4) + n, 1, 126);
    if (pre <= 63) {
      ctx[i] = static_cast<u8>((63 - pre) << 1);
    } else {
      ctx[i] = static_cast<u8>(((pre - 64) << 1) | 1);
    }
  }
  ctx[276] = static_cast<u8>(63 << 1);  // end_of_slice: not adaptive (terminate is used instead)
}

// ---------------------------------------------------------------------------------------------------------------------------------
// CAVLC
// ---------------------------------------------------------------------------------------------------------------------------------
namespace {

// A table of prefix codes decoded with one lookup of `bits` bits; entries are (length << 8) | value, length 0 = no such code.
struct Vlc {
  int bits = 0;
  std::vector<u16> t;
  void build(int nbits, const u8* len, const u8* code, int n, int value_base = 0) {
    bits = nbits;
    t.assign(size_t(1) << nbits, 0);
    for (int i = 0; i < n; ++i) {
      int l = len[i];
      if (l == 0) continue;
      u32 c = code[i];
      u32 lo = c << (nbits - l);
      u32 cnt = 1u << (nbits - l);
      for (u32 j = 0; j < cnt; ++j) t[lo + j] = static_cast<u16>((l << 8) | (i + value_base));
    }
  }
  int decode(BitReader& br, int& value) const {
    u16 e = t[br.peek(bits)];
    int l = e >> 8;
    if (l == 0) return 0;
    br.skip(l);
    value = e & 255;
    return l;
  }
};

struct CavlcTables {
  Vlc coeff_token[4];
  Vlc chroma_dc_token;
  Vlc total_zeros[15];
  Vlc chroma_dc_total_zeros[3];
  Vlc run_before[7];
  CavlcTables() {
    static const int kBits[4] = {16, 14, 10, 6};
    for (int i = 0; i < 4; ++i) coeff_token[i].build(kBits[i], kCoeffTokenLen[i], kCoeffTokenBits[i], 68);
    chroma_dc_token.build(8, kChromaDcCoeffTokenLen, kChromaDcCoeffTokenBits, 20);
    for (int i = 0; i < 15; ++i) total_zeros[i].build(9, kTotalZerosLen[i], kTotalZerosBits[i], 16);
    for (int i = 0; i < 3; ++i) chroma_dc_total_zeros[i].build(3, kChromaDcTotalZerosLen[i], kChromaDcTotalZerosBits[i], 4);
    for (int i = 0; i < 7; ++i) run_before[i].build(11, kRunBeforeLen[i], kRunBeforeBits[i], 16);
  }
};

const CavlcTables& cavlc_tables() {
  static const CavlcTables t;
  return t;
}

}  // namespace

int cavlc_residual_block(BitReader& br, int nC, int max_coeff, s16* coeffs) {
  const CavlcTables& T = cavlc_tables();
  for (int i = 0; i < max_coeff; ++i) coeffs[i] = 0;
  int tok = 0;
  int l;
  if (nC < 0) {
    l = T.chroma_dc_token.decode(br, tok);
  } else {
    int cls = nC < 2 ? 0 : nC < 4 ? 1 : nC < 8 ? 2 : 3;
    l = T.coeff_token[cls].decode(br, tok);
  }
  if (!l) return -1;
  int total = tok >> 2;
  int t1s = tok & 3;
  if (total > max_coeff) return -1;
  if (total == 0) return 0;

  s32 level[16];
  int suffix_len = (total > 10 && t1s < 3) ? 1 : 0;
  for (int i = 0; i < total; ++i) {
    if (i < t1s) {
      level[i] = br.read1() ? -1 : 1;
      continue;
    }
    // level_prefix
    int prefix = 0;
    while (br.peek(1) == 0) {
      br.skip(1);
      if (++prefix > 31 || br.overrun()) return -1;
    }
    br.skip(1);
    int code = std::min(15, prefix) << suffix_len;
    int size = (prefix == 14 && suffix_len == 0) ? 4 : prefix >= 15 ? prefix - 3 : suffix_len;
    if (size > 0) code += static_cast<int>(br.read(size));
    if (prefix >= 15 && suffix_len == 0) code += 15;
    if (prefix >= 16) code += (1 << (prefix - 3)) - 4096;
    if (i == t1s && t1s < 3) code += 2;
    level[i] = (code & 1) ? (-code - 1) >> 1 : (code + 2) >> 1;
    if (suffix_len == 0) suffix_len = 1;
    int absl = level[i] < 0 ? -level[i] : level[i];
    if (suffix_len < 6 && absl > (3 << (suffix_len - 1))) ++suffix_len;
  }

  int zeros_left = 0;
  if (total < max_coeff) {
    int tz = 0;
    if (nC < 0) {
      if (!T.chroma_dc_total_zeros[total - 1].decode(br, tz)) return -1;
    } else {
      if (!T.total_zeros[total - 1].decode(br, tz)) return -1;
    }
    zeros_left = tz;
  }
  int pos = total + zeros_left - 1;  // scan position of the highest coefficient
  if (pos >= max_coeff) return -1;
  for (int i = 0; i < total; ++i) {
    coeffs[pos] = static_cast<s16>(level[i]);
    if (i + 1 < total) {
      int run = 0;
      if (zeros_left > 0) {
        if (!T.run_before[std::min(zeros_left, 7) - 1].decode(br, run)) return -1;
        if (run > zeros_left) return -1;
        zeros_left -= run;
      }
      pos -= 1 + run;
    }
  }
  return br.overrun() ? -1 : total;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Small tables
// ---------------------------------------------------------------------------------------------------------------------------------
const u8 kZigzag4x4[16] = {0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15};

const u8 kQpChroma[52] = {0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
                          26, 27, 28, 29, 29, 30, 31, 32, 32, 33, 34, 34, 35, 35, 36, 36, 37, 37, 37, 38, 38, 38, 39, 39, 39, 39};

// coded_block_pattern for me(v), Table 9-4 (ChromaArrayType 1 or 2)
const u8 kCbpIntra[48] = {47, 31, 15, 0,  23, 27, 29, 30, 7,  11, 13, 14, 39, 43, 45, 46, 16, 3,  5,  10, 12, 19, 21, 26,
                          28, 35, 37, 42, 44, 1,  2,  4,  8,  17, 18, 20, 24, 6,  9,  22, 25, 32, 33, 34, 36, 40, 38, 41};
const u8 kCbpInter[48] = {0,  16, 1,  2,  4,  8,  32, 3,  5,  10, 12, 15, 47, 7,  11, 13, 14, 6,  9,  31, 35, 37, 42, 44,
                          33, 34, 36, 40, 39, 43, 45, 46, 17, 18, 20, 24, 19, 21, 26, 28, 23, 27, 29, 30, 22, 25, 38, 41};

const u8 kAlpha[52] = {0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  4,  4,  5,  6,  7,  8,  9,  10, 12, 13,
                       15, 17, 20, 22, 25, 28, 32, 36, 40, 45, 50, 56, 63, 71, 80, 90, 101, 113, 127, 144, 162, 182, 203, 226, 255, 255};
const u8 kBeta[52] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,  0,  0,  0,  2,  2,  2,  3,  3,  3,  3,  4,  4,  4,
                      6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13, 14, 14, 15, 15, 16, 16, 17, 17, 18, 18};
const u8 kTc0[52][3] = {{0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},
                        {0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},  {0, 0, 0},
                        {0, 0, 0},  {0, 0, 1},  {0, 0, 1},  {0, 0, 1},  {0, 0, 1},  {0, 1, 1},  {0, 1, 1},  {1, 1, 1},
                        {1, 1, 1},  {1, 1, 1},  {1, 1, 1},  {1, 1, 2},  {1, 1, 2},  {1, 1, 2},  {1, 1, 2},  {1, 2, 3},
                        {1, 2, 3},  {2, 2, 3},  {2, 2, 4},  {2, 3, 4},  {2, 3, 4},  {3, 3, 5},  {3, 4, 6},  {3, 4, 6},
                        {4, 5, 7},  {4, 5, 8},  {4, 6, 9},  {5, 7, 10}, {6, 8, 11}, {6, 8, 13}, {7, 10, 14}, {8, 11, 16},
                        {9, 12, 18}, {10, 13, 20}, {11, 15, 23}, {13, 17, 25}};

}  // namespace psprt::h264
