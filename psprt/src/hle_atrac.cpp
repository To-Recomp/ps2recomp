// SPDX-License-Identifier: GPL-3.0-or-later
// sceAtrac3plus: .at3 streams that sit completely in the game's buffer, decoded one frame per sceAtracDecodeData call.
//
// Positions are counted in the decoded stream (frame n = output samples [2048n, 2048n+2048)). The signal starts at
// first_valid = start offset of the file + codec delay (0x170). Loop points of the `smpl` chunk are counted from the codec delay only.
// A call decodes the frame holding the next position and returns the part of it from that position on: the first call is short
// (the delay is skipped), a loop jump into the middle of a frame gives a short block as well, and the end of the signal ends the last
// block. The jump itself happens once a block has gone past the loop end, so the rest of that frame is played first.
#include <algorithm>
#include <cstring>

#include "kernel_internal.hpp"
#include "psprt/atrac3plus.hpp"
#include "psprt/audio.hpp"
#include "psprt/dispatch.hpp"

namespace psprt {

AtracTrack AtracTrack::from_file(const At3File& f) {
  AtracTrack t;
  t.channels = f.channels;
  t.frame_count = f.frame_count;
  t.first_valid = f.start_offset + At3File::kCodecDelay;
  const u32 last = f.frame_count ? f.frame_count * kAtracSamples - 1 : 0;
  t.end_sample = f.total_samples == 0 ? last : std::min(last, f.total_samples + t.first_valid - 1);
  if (f.has_loop()) {
    t.loop_start = f.loops[0].start + At3File::kCodecDelay;
    t.loop_end = std::min(f.loops[0].end + At3File::kCodecDelay, t.end_sample);
    if (t.loop_end <= t.loop_start) t.loop_start = t.loop_end = 0;
  }
  return t;
}

AtracPlayer::AtracPlayer(const AtracTrack& t, std::unique_ptr<AtracFrameDecoder> dec)
    : t_(t), dec_(std::move(dec)), tmp_(static_cast<size_t>(kAtracSamples) * std::max(1u, t.channels)), pos_(t.first_valid) {}

u32 AtracPlayer::set_loop_num(s32 n) {
  if (t_.loop_end == 0) return kAtracErrNoLoopInfo;
  loop_num_ = n;
  return 0;
}

u32 AtracPlayer::decode(s16* out, u32* samples, u32* finish) {
  *samples = 0;
  *finish = 0;
  const u32 frame = pos_ / kAtracSamples, offset = pos_ % kAtracSamples;
  if (pos_ > t_.end_sample || frame >= t_.frame_count) {
    *finish = 1;
    return kAtracErrAllDataDecoded;
  }
  const u32 frame_last = pos_ | (kAtracSamples - 1);
  const u32 count = frame_last <= t_.end_sample ? kAtracSamples - offset : t_.end_sample + 1 - pos_;

  if (frame != next_frame_) {  // after a jump: the overlap with the previous frames has to be rebuilt
    dec_->reset();
    for (u32 f = frame >= 2 ? frame - 2 : 0; f < frame; ++f) dec_->decode(f, tmp_.data());
  }
  if (!dec_->decode(frame, tmp_.data())) {
    next_frame_ = ~0u;
    return kAtracErrApiFail;
  }
  next_frame_ = frame + 1;

  const s16* src = tmp_.data() + static_cast<size_t>(offset) * t_.channels;
  if (t_.channels == 1) {
    for (u32 i = 0; i < count; ++i) out[i * 2] = out[i * 2 + 1] = src[i];
  } else {
    std::memcpy(out, src, static_cast<size_t>(count) * 4);
  }
  *samples = count;
  *finish = t_.end_sample < pos_ + count ? (loop_num_ == 0 ? 1 : 0) : 0;
  pos_ += count;
  if (t_.loop_end != 0 && loop_num_ != 0 && pos_ > t_.loop_end) {
    pos_ = t_.loop_start;
    if (loop_num_ > 0) --loop_num_;
  }
  return 0;
}

namespace {

constexpr u32 kMaxIds = 6;
constexpr u32 kRemainAllInMemory = 0xffffffffu;  // PSP_ATRAC_ALLDATA_IS_ON_MEMORY
constexpr u64 kSetDataUs = 1500, kDecodeUs = 2000;

// Frames come straight out of the game's buffer.
class GuestFrames : public AtracFrameDecoder {
 public:
  GuestFrames(const u8* data, size_t block_align, unsigned channels) : data_(data), block_(block_align), ok_(dec_.init(channels, static_cast<unsigned>(block_align))) {}
  bool ok() const { return ok_; }
  void reset() override { dec_.reset(); }
  bool decode(u32 frame, s16* out) override {
    return dec_.decode_frame(data_ + static_cast<size_t>(frame) * block_, block_, out) == static_cast<int>(kAtracSamples);
  }

 private:
  const u8* data_;
  size_t block_;
  Atrac3plusDecoder dec_;
  bool ok_;
};

std::unique_ptr<AtracPlayer> g_atrac[kMaxIds];

AtracPlayer* player(u32 id) { return id < kMaxIds ? g_atrac[id].get() : nullptr; }

void AtracSetDataAndGetID(Cpu& c) {
  const u32 addr = arg(c, 0);
  u32 size = arg(c, 1);
  if (static_cast<s32>(size) < 0) size = 0x10000000;
  const u32 p = addr & 0x3fffffffu;
  if (p >= kRamBase && p < kRamBase + kRamSize) size = std::min(size, kRamBase + kRamSize - p);
  const u8* buf = guest_ptr(c, addr, size);
  if (!buf || size == 0) return ret(c, kAtracErrUnknownFormat);
  At3File f;
  if (!f.parse(buf, size) || f.channels > 2 || f.frame_count == 0) return ret(c, kAtracErrUnknownFormat);
  u32 id = 0;
  while (id < kMaxIds && g_atrac[id]) ++id;
  if (id == kMaxIds) return ret(c, kAtracErrNoId);
  auto dec = std::make_unique<GuestFrames>(buf + f.data_offset, f.block_align, f.channels);
  if (!dec->ok()) return ret(c, kAtracErrBadCodecParams);
  g_atrac[id] = std::make_unique<AtracPlayer>(AtracTrack::from_file(f), std::move(dec));
  block_current(c, WaitType::Delay, 0, true, kSetDataUs);
  ret(c, id);
}

void AtracReleaseAtracID(Cpu& c) {
  if (!player(arg(c, 0))) return ret(c, kAtracErrBadId);
  g_atrac[arg(c, 0)].reset();
  ret(c, 0);
}

// sceAtracDecodeData(id, out, &samples, &finish, &remain)
void AtracDecodeData(Cpu& c) {
  AtracPlayer* a = player(arg(c, 0));
  if (!a) return ret(c, kAtracErrBadId);
  const u32 out_addr = arg(c, 1);
  s16 pcm[kAtracSamples * 2];
  u32 samples = 0, finish = 0;
  const u32 rc = a->decode(pcm, &samples, &finish);
  if (rc == 0 && out_addr) {
    u8* out = guest_ptr(c, out_addr, samples * 4);
    if (out) std::memcpy(out, pcm, static_cast<size_t>(samples) * 4);
  }
  if (arg(c, 2) && guest_ptr(c, arg(c, 2), 4)) wr32(c, arg(c, 2), samples);
  if (arg(c, 3) && guest_ptr(c, arg(c, 3), 4)) wr32(c, arg(c, 3), finish);
  if (rc == 0 && arg(c, 4) && guest_ptr(c, arg(c, 4), 4)) wr32(c, arg(c, 4), kRemainAllInMemory);
  if (rc == 0 || rc == kAtracErrApiFail) block_current(c, WaitType::Delay, 0, true, kDecodeUs);
  ret(c, rc);
}

void AtracGetRemainFrame(Cpu& c) {
  if (!player(arg(c, 0))) return ret(c, kAtracErrBadId);
  if (!guest_ptr(c, arg(c, 1), 4)) return ret(c, kErrIllegalAddr);
  wr32(c, arg(c, 1), kRemainAllInMemory);
  ret(c, 0);
}

void AtracSetLoopNum(Cpu& c) {
  AtracPlayer* a = player(arg(c, 0));
  if (!a) return ret(c, kAtracErrBadId);
  ret(c, a->set_loop_num(static_cast<s32>(arg(c, 1))));
}

void AtracGetInternalErrorInfo(Cpu& c) {
  if (!player(arg(c, 0))) return ret(c, kAtracErrBadId);
  if (arg(c, 1) && guest_ptr(c, arg(c, 1), 4)) wr32(c, arg(c, 1), 0);
  ret(c, 0);
}

}  // namespace

void register_hle_atrac() {
  register_hle("sceAtracSetDataAndGetID", AtracSetDataAndGetID);
  register_hle("sceAtracReleaseAtracID", AtracReleaseAtracID);
  register_hle("sceAtracDecodeData", AtracDecodeData);
  register_hle("sceAtracGetRemainFrame", AtracGetRemainFrame);
  register_hle("sceAtracSetLoopNum", AtracSetLoopNum);
  register_hle("sceAtracGetInternalErrorInfo", AtracGetInternalErrorInfo);
}

}  // namespace psprt
