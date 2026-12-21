// SPDX-License-Identifier: GPL-3.0-or-later
#include "cdrom_xa.hpp"

#include <algorithm>

namespace ps1rt::xa {
namespace {

constexpr int kPos[4] = {0, 60, 115, 98};
constexpr int kNeg[4] = {0, 0, -52, -55};

// psx-spx "25-point zigzag interpolation": row i-1 holds the weight of the sample i steps back, column k the k-th of the seven outputs.
constexpr s16 kZig[29][7] = {
    {0, 0, 0, 0, -0x0001, +0x0002, -0x0005},       {0, 0, 0, -0x0001, +0x0003, -0x0008, +0x0011},
    {0, 0, -0x0001, +0x0003, -0x0008, +0x0010, -0x0023}, {0, -0x0002, +0x0003, -0x0008, +0x0011, -0x0023, +0x0046},
    {0, 0, -0x0002, +0x0006, -0x0010, +0x002B, -0x0017}, {-0x0002, +0x0003, -0x0005, +0x0005, +0x000A, +0x001A, -0x0044},
    {+0x000A, -0x0013, +0x001F, -0x001B, +0x006B, -0x00EB, +0x015B}, {-0x0022, +0x003C, -0x004A, +0x00A6, -0x016D, +0x027B, -0x0347},
    {+0x0041, -0x004B, +0x00B3, -0x01A8, +0x0350, -0x0548, +0x080E}, {-0x0054, +0x00A2, -0x0192, +0x0372, -0x0623, +0x0AFA, -0x1249},
    {+0x0034, -0x00E3, +0x02B1, -0x05BF, +0x0BCD, -0x16FA, +0x3C07}, {+0x0009, +0x0132, -0x039E, +0x09B8, -0x1780, +0x53E0, +0x53E0},
    {-0x010A, -0x0043, +0x04F8, -0x11B4, +0x6794, +0x3C07, -0x16FA}, {+0x0400, -0x0267, -0x05A6, +0x74BB, +0x234C, -0x1249, +0x0AFA},
    {-0x0A78, +0x0C9D, +0x7939, +0x0C9D, -0x0A78, +0x080E, -0x0548}, {+0x234C, +0x74BB, -0x05A6, -0x0267, +0x0400, -0x0347, +0x027B},
    {+0x6794, -0x11B4, +0x04F8, -0x0043, -0x010A, +0x015B, -0x00EB}, {-0x1780, +0x09B8, -0x039E, +0x0132, +0x0009, -0x0044, +0x001A},
    {+0x0BCD, -0x05BF, +0x02B1, -0x00E3, +0x0034, -0x0017, +0x002B}, {-0x0623, +0x0372, -0x0192, +0x00A2, -0x0054, +0x0046, -0x0023},
    {+0x0350, -0x01A8, +0x00B3, -0x004B, +0x0041, -0x0023, +0x0010}, {-0x016D, +0x00A6, -0x004A, +0x003C, -0x0022, +0x0011, -0x0008},
    {+0x006B, -0x001B, +0x001F, -0x0013, +0x000A, -0x0005, +0x0002}, {+0x000A, +0x0005, -0x0005, +0x0003, -0x0001, 0, 0},
    {-0x0010, +0x0006, -0x0002, 0, 0, 0, 0},       {+0x0011, -0x0008, +0x0003, -0x0002, +0x0001, 0, 0},
    {-0x0008, +0x0003, -0x0001, 0, 0, 0, 0},       {+0x0003, -0x0001, 0, 0, 0, 0, 0},
    {-0x0001, 0, 0, 0, 0, 0, 0},
};

inline s16 clamp16(s32 v) { return static_cast<s16>(std::min<s32>(0x7fff, std::max<s32>(-0x8000, v))); }

}  // namespace

void Decoder::block(const u8* g, int header_byte, int select, bool eight_bit, int chan, std::vector<s16>& out) {
  const int hdr = g[header_byte];
  int range = hdr & 0xf;
  if (range > 12) range = 9;  // reserved shifts behave like 9
  const int filter = (hdr >> 4) & 3;
  const int f0 = kPos[filter], f1 = kNeg[filter];
  s32 old = old_[chan], older = older_[chan];
  for (int j = 0; j < 28; ++j) {
    s32 v;
    if (eight_bit) {
      v = (static_cast<s32>(static_cast<s8>(g[16 + j * 4 + select])) * 256) >> range;
    } else {
      s32 t = (g[16 + j * 4 + (select >> 1)] >> ((select & 1) * 4)) & 0xf;
      t = (t ^ 8) - 8;  // sign-extend 4 bits
      v = (t * 4096) >> range;
    }
    const s32 s = clamp16(v + (old * f0 + older * f1 + 32) / 64);
    out.push_back(static_cast<s16>(s));
    older = old;
    old = s;
  }
  old_[chan] = old;
  older_[chan] = older;
}

void Decoder::decode(const u8* data, u8 ci, std::vector<s16>& left, std::vector<s16>& right) {
  const bool stereo = (ci & 3) == 1;
  const bool eight = (ci & 0x30) == 0x10;
  for (int g = 0; g < 18; ++g) {
    const u8* grp = data + 128 * g;
    if (!eight) {
      for (int blk = 0; blk < 4; ++blk) {
        if (stereo) {
          block(grp, 4 + blk * 2, blk * 2, false, 0, left);
          block(grp, 5 + blk * 2, blk * 2 + 1, false, 1, right);
        } else {
          block(grp, 4 + blk * 2, blk * 2, false, 0, left);
          block(grp, 5 + blk * 2, blk * 2 + 1, false, 0, left);
        }
      }
    } else {
      for (int blk = 0; blk < 4; ++blk) {
        if (stereo) {
          if (blk & 1) block(grp, 4 + blk, blk, true, 1, right);
          else block(grp, 4 + blk, blk, true, 0, left);
        } else {
          block(grp, 4 + blk, blk, true, 0, left);
        }
      }
    }
  }
}

void Resampler::reset() {
  for (auto& c : ring_)
    for (s16& s : c) s = 0;
  p_ = 0;
  six_ = 6;
}

void Resampler::push(s16 l, s16 r, std::vector<Frame>& out) {
  ring_[0][p_ & 31] = l;
  ring_[1][p_ & 31] = r;
  ++p_;
  if (--six_ != 0) return;
  six_ = 6;
  for (int k = 0; k < 7; ++k) {
    s32 sl = 0, sr = 0;
    for (u32 i = 1; i <= 29; ++i) {
      const s32 w = kZig[i - 1][k];
      sl += ring_[0][(p_ - i) & 31] * w;
      sr += ring_[1][(p_ - i) & 31] * w;
    }
    out.push_back({clamp16(sl >> 15), clamp16(sr >> 15)});
  }
}

}  // namespace ps1rt::xa
