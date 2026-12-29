// SPDX-License-Identifier: GPL-3.0-or-later
// Private to the CD-ROM controller: CD-ROM XA ADPCM decoding and the 37800/18900 Hz -> 44100 Hz zigzag resampler.
#pragma once
#include <vector>

#include "ps1rt/types.hpp"

namespace ps1rt::xa {

struct Frame {
  s16 l = 0, r = 0;
};

// Decodes the 18 128-byte sound groups (2304 bytes) of one sector. The filter history (old/older sample per channel) carries over from
// sector to sector, as on the hardware.
class Decoder {
public:
  void reset() { old_[0] = old_[1] = older_[0] = older_[1] = 0; }
  template <class A> void sync(A& ar) { ar(old_)(older_); }
  // `ci` is the subheader coding info (bit0 stereo, bit2 18900 Hz, bit4 8-bit). Appends the samples of each channel at the native rate to
  // `left`/`right` (mono: `left` only).
  void decode(const u8* data, u8 ci, std::vector<s16>& left, std::vector<s16>& right);

private:
  void block(const u8* group, int header_byte, int select, bool eight_bit, int chan, std::vector<s16>& out);
  s32 old_[2] = {0, 0}, older_[2] = {0, 0};
};

// Six input samples (37800 Hz) become seven output frames (44100 Hz) through a 29-tap zigzag filter per output phase.
class Resampler {
public:
  void reset();
  template <class A> void sync(A& ar) { ar(ring_)(p_)(six_); }
  void push(s16 l, s16 r, std::vector<Frame>& out);

private:
  s16 ring_[2][32] = {};
  u32 p_ = 0;
  int six_ = 6;
};

}  // namespace ps1rt::xa
