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

#include "psprt/atrac3plus.hpp"
#include "psprt/audio.hpp"
#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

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
  prof::Scope stage(prof::kAtrac);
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

bool AtracPlayer::reset_position(u32 sample) {
  if (sample > t_.end_sample - t_.first_valid) return false;
  pos_ = t_.first_valid + sample;
  next_frame_ = ~0u;
  return true;
}

bool atrac_buffer_info(const AtracTrack& t, u32 addr, u32 size, u32 data_offset, u32 block_align, u32 sample, AtracBufferInfo* out) {
  if (sample > t.end_sample - t.first_valid) return false;
  const u32 frame = (t.first_valid + sample) / kAtracSamples;
  const u32 read_pos = data_offset + frame * block_align;
  *out = {addr, size, std::min(size, read_pos + block_align), read_pos, 0, 0, 0, 0};
  return true;
}

namespace {

constexpr u32 kMaxIds = 6;
constexpr u32 kAtracErrBadSample = 0x80630015;
constexpr u32 kAtracErrSecondBufferNotNeeded = 0x80630022;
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
// Where the file of each id sits in guest memory.
struct AtracBuf {
  u32 addr = 0, size = 0, data_offset = 0, block_align = 0;
} g_buf[kMaxIds];

AtracPlayer* player(u32 id) { return id < kMaxIds ? g_atrac[id].get() : nullptr; }

void AtracSetDataAndGetID(Cpu& c) {
  const u32 addr = ARG(0);
  u32 size = ARG(1);
  if (static_cast<s32>(size) < 0) size = 0x10000000;
  const u32 p = addr & 0x1fffffffu;
  if (p - kRamBase < kRamSize) size = std::min(size, kRamBase + kRamSize - p);
  const u8* buf = c.m.host_ptr(addr, size);
  if (!buf || size == 0) { RETV(kAtracErrUnknownFormat); return; }
  At3File f;
  if (!f.parse(buf, size) || f.channels > 2 || f.frame_count == 0) { RETV(kAtracErrUnknownFormat); return; }
  u32 id = 0;
  while (id < kMaxIds && g_atrac[id]) ++id;
  if (id == kMaxIds) { RETV(kAtracErrNoId); return; }
  auto dec = std::make_unique<GuestFrames>(buf + f.data_offset, f.block_align, f.channels);
  if (!dec->ok()) { RETV(kAtracErrBadCodecParams); return; }
  g_atrac[id] = std::make_unique<AtracPlayer>(AtracTrack::from_file(f), std::move(dec));
  g_buf[id] = {addr, size, static_cast<u32>(f.data_offset), f.block_align};
  RETV(id);
  c.m.block(WaitKind::Delay, 0, kSetDataUs, false, Cont::Keep);
}

void AtracReleaseAtracID(Cpu& c) {
  if (!player(ARG(0))) { RETV(kAtracErrBadId); return; }
  g_atrac[ARG(0)].reset();
  RETV(0);
}

// sceAtracDecodeData(id, out, &samples, &finish, &remain)
void AtracDecodeData(Cpu& c) {
  AtracPlayer* a = player(ARG(0));
  if (!a) { RETV(kAtracErrBadId); return; }
  const u32 out_addr = ARG(1);
  s16 pcm[kAtracSamples * 2];
  u32 samples = 0, finish = 0;
  const u32 rc = a->decode(pcm, &samples, &finish);
  if (rc == 0 && out_addr) {
    u8* out = c.m.host_ptr(out_addr, samples * 4);
    if (out) std::memcpy(out, pcm, static_cast<size_t>(samples) * 4);
  }
  if (ARG(2)) c.m.wr32g(ARG(2), samples);
  if (ARG(3)) c.m.wr32g(ARG(3), finish);
  if (rc == 0 && ARG(4)) c.m.wr32g(ARG(4), kRemainAllInMemory);
  RETV(rc);
  if (rc == 0 || rc == kAtracErrApiFail) c.m.block(WaitKind::Delay, 0, kDecodeUs, false, Cont::Keep);
}

void AtracGetRemainFrame(Cpu& c) {
  if (!player(ARG(0))) { RETV(kAtracErrBadId); return; }
  if (!c.m.host_ptr(ARG(1), 4)) { RETV(kErrIllegalAddr); return; }
  c.m.wr32g(ARG(1), kRemainAllInMemory);
  RETV(0);
}

void AtracSetLoopNum(Cpu& c) {
  AtracPlayer* a = player(ARG(0));
  if (!a) { RETV(kAtracErrBadId); return; }
  RETV(a->set_loop_num(static_cast<s32>(ARG(1))));
}

void AtracGetInternalErrorInfo(Cpu& c) {
  if (!player(ARG(0))) { RETV(kAtracErrBadId); return; }
  if (ARG(1)) c.m.wr32g(ARG(1), 0);
  RETV(0);
}

// Everything is in memory: nothing is ever asked of the game's streaming code.
void AtracGetStreamDataInfo(Cpu& c) {
  if (!player(ARG(0))) { RETV(kAtracErrBadId); return; }
  Machine& m = c.m;
  if (ARG(1)) m.wr32g(ARG(1), 0);
  if (ARG(2)) m.wr32g(ARG(2), 0);
  if (ARG(3)) m.wr32g(ARG(3), 0);
  RETV(0);
}

void AtracAddStreamData(Cpu& c) {
  if (!player(ARG(0))) { RETV(kAtracErrBadId); return; }
  RETV(0);
}

// sceAtracGetSoundSample(id, &end, &loop_start, &loop_end): positions in the signal (the codec delay and the start offset are not counted).
void AtracGetSoundSample(Cpu& c) {
  const AtracPlayer* a = player(ARG(0));
  if (!a) { RETV(kAtracErrBadId); return; }
  const AtracTrack& t = a->track();
  const bool loop = t.loop_end != 0;
  if (ARG(1)) c.m.wr32g(ARG(1), t.end_sample + 1 - t.first_valid);
  if (ARG(2)) c.m.wr32g(ARG(2), loop ? t.loop_start - At3File::kCodecDelay : ~0u);
  if (ARG(3)) c.m.wr32g(ARG(3), loop ? t.loop_end - At3File::kCodecDelay : ~0u);
  RETV(0);
}

void AtracGetNextDecodePosition(Cpu& c) {
  const AtracPlayer* a = player(ARG(0));
  if (!a) { RETV(kAtracErrBadId); return; }
  if (a->position() > a->track().end_sample) { RETV(kAtracErrAllDataDecoded); return; }
  if (ARG(1)) c.m.wr32g(ARG(1), a->position() - a->track().first_valid);
  RETV(0);
}

void AtracGetSecondBufferInfo(Cpu& c) {
  if (!player(ARG(0))) { RETV(kAtracErrBadId); return; }
  if (ARG(1)) c.m.wr32g(ARG(1), 0);
  if (ARG(2)) c.m.wr32g(ARG(2), 0);
  RETV(kAtracErrSecondBufferNotNeeded);
}

// The whole file is resident, so a second buffer is never needed.
void AtracIsSecondBufferNeeded(Cpu& c) { RETV(player(ARG(0)) ? 0 : kAtracErrBadId); }

// sceAtracResetPlayPosition(id, sample, bytesWrittenFirstBuf, bytesWrittenSecondBuf): the data stays where it is, only the position moves.
void AtracResetPlayPosition(Cpu& c) {
  AtracPlayer* a = player(ARG(0));
  if (!a) { RETV(kAtracErrBadId); return; }
  RETV(a->reset_position(ARG(1)) ? 0 : kAtracErrBadSample);
}

// sceAtracGetBufferInfoForResetting(id, sample, &info): the game may rewrite the whole buffer; the frame holding `sample` has to be in it.
void AtracGetBufferInfoForResetting(Cpu& c) {
  AtracPlayer* a = player(ARG(0));
  if (!a) { RETV(kAtracErrBadId); return; }
  const AtracBuf& b = g_buf[ARG(0)];
  u8* info = c.m.host_ptr(ARG(2), sizeof(AtracBufferInfo));
  if (!info) { RETV(kErrIllegalAddr); return; }
  AtracBufferInfo bi;
  if (!atrac_buffer_info(a->track(), b.addr, b.size, b.data_offset, b.block_align, ARG(1), &bi)) { RETV(kAtracErrBadSample); return; }
  std::memcpy(info, &bi, sizeof bi);
  RETV(0);
}

void AtracReinit(Cpu& c) { RETV(0); }

void AtracSetSecondBuffer(Cpu& c) { RETV(player(ARG(0)) ? 0 : kAtracErrBadId); }

const HleEntry kTable[] = {
    {"sceAtrac3plus", "sceAtracSetDataAndGetID", AtracSetDataAndGetID},
    {"sceAtrac3plus", "sceAtracReleaseAtracID", AtracReleaseAtracID},
    {"sceAtrac3plus", "sceAtracDecodeData", AtracDecodeData},
    {"sceAtrac3plus", "sceAtracGetRemainFrame", AtracGetRemainFrame},
    {"sceAtrac3plus", "sceAtracSetLoopNum", AtracSetLoopNum},
    {"sceAtrac3plus", "sceAtracGetInternalErrorInfo", AtracGetInternalErrorInfo},
    {"sceAtrac3plus", "sceAtracGetStreamDataInfo", AtracGetStreamDataInfo},
    {"sceAtrac3plus", "sceAtracAddStreamData", AtracAddStreamData},
    {"sceAtrac3plus", "sceAtracGetSoundSample", AtracGetSoundSample},
    {"sceAtrac3plus", "sceAtracGetNextDecodePosition", AtracGetNextDecodePosition},
    {"sceAtrac3plus", "sceAtracGetSecondBufferInfo", AtracGetSecondBufferInfo},
    {"sceAtrac3plus", "sceAtracSetSecondBuffer", AtracSetSecondBuffer},
    {"sceAtrac3plus", "sceAtracIsSecondBufferNeeded", AtracIsSecondBufferNeeded},
    {"sceAtrac3plus", "sceAtracResetPlayPosition", AtracResetPlayPosition},
    {"sceAtrac3plus", "sceAtracGetBufferInfoForResetting", AtracGetBufferInfoForResetting},
    {"sceAtrac3plus", "sceAtracReinit", AtracReinit},
};

}  // namespace

void hle_init_atrac() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }


// ---- Save state ---------------------------------------------------------------------------------------------------------------------------
void hle_atrac_sync(Machine& m, Ar& ar) {
  for (u32 id = 0; id < kMaxIds; ++id) {
    u8 live = g_atrac[id] ? 1 : 0;
    ar(live);
    if (!live) {
      if (!ar.saving()) g_atrac[id].reset();
      continue;
    }
    u32 pos = 0;
    s32 loop = 0;
    if (ar.saving()) {
      pos = g_atrac[id]->position();
      loop = g_atrac[id]->loop_num();
    }
    ar(g_buf[id])(pos)(loop);
    if (ar.saving()) continue;
    // The player is made again from the file in guest memory (RAM is loaded before this runs), as sceAtracSetDataAndGetID made it.
    const AtracBuf& b = g_buf[id];
    const u8* buf = m.host_ptr(b.addr, b.size);
    At3File f;
    g_atrac[id].reset();
    if (!buf || !f.parse(buf, b.size) || f.frame_count == 0) continue;
    auto dec = std::make_unique<GuestFrames>(buf + f.data_offset, f.block_align, f.channels);
    if (!dec->ok()) continue;
    g_atrac[id] = std::make_unique<AtracPlayer>(AtracTrack::from_file(f), std::move(dec));
    g_atrac[id]->restore(pos, loop);
  }
}

}  // namespace psprt
