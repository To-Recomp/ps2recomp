// SPDX-License-Identifier: GPL-3.0-or-later
// The mixer behind sceAudio: buffers with their start time in, one 44.1 kHz stereo stream out (and a .wav writer for it).
#include <algorithm>
#include <cstring>

#include "psprt/audio.hpp"

namespace psprt {

void AudioMixer::queue(unsigned channel, u64 start, std::vector<s16>&& stereo, s32 vol_l, s32 vol_r) {
  Segment s{channel, start, std::move(stereo), vol_l, vol_r};
  end_ = std::max(end_, start + s.frames());
  segments_.push_back(std::move(s));
}

void AudioMixer::set_volume(unsigned channel, s32 vol_l, s32 vol_r) {
  for (Segment& s : segments_)
    if (s.channel == channel) {
      s.vol_l = vol_l;
      s.vol_r = vol_r;
    }
}

void AudioMixer::render_until(u64 frame, const AudioSink& sink) {
  constexpr u32 kChunk = 1024;
  s32 acc[kChunk * 2];
  s16 out[kChunk * 2];
  while (rendered_ < frame) {
    const u32 n = static_cast<u32>(std::min<u64>(kChunk, frame - rendered_));
    const u64 lo = rendered_, hi = rendered_ + n;
    std::memset(acc, 0, sizeof(s32) * n * 2);
    for (const Segment& s : segments_) {
      const u64 s_end = s.start + s.frames();
      if (s.start >= hi || s_end <= lo) continue;
      const u64 from = std::max(lo, s.start), to = std::min(hi, s_end);
      for (u64 f = from; f < to; ++f) {
        const s16* p = &s.pcm[(f - s.start) * 2];
        acc[(f - lo) * 2] += static_cast<s32>((static_cast<s64>(p[0]) * s.vol_l) >> 15);
        acc[(f - lo) * 2 + 1] += static_cast<s32>((static_cast<s64>(p[1]) * s.vol_r) >> 15);
      }
    }
    for (u32 i = 0; i < n * 2; ++i) out[i] = static_cast<s16>(std::min<s32>(std::max<s32>(acc[i], -32768), 32767));
    if (sink) sink(out, n);
    rendered_ = hi;
    segments_.erase(std::remove_if(segments_.begin(), segments_.end(), [&](const Segment& s) { return s.start + s.frames() <= rendered_; }),
                    segments_.end());
  }
}

// ---- AudioStream ----------------------------------------------------------------------------------------------------------------------
void AudioStream::push(int channel, const s16* stereo, u32 frames, s32 vol_l, s32 vol_r) {
  if (channel < 0 || static_cast<unsigned>(channel) >= AudioMixer::kChannels || !stereo || frames == 0) return;
  const u64 now = frame_now();
  mixer_.render_until(now, out_);  // everything before this buffer is settled
  u64& end = channel_end_[channel];
  const u64 start = std::max(now, end);
  mixer_.queue(static_cast<unsigned>(channel), start, std::vector<s16>(stereo, stereo + static_cast<size_t>(frames) * 2), vol_l, vol_r);
  end = start + frames;
}

std::function<void(int, const s16*, u32, s32, s32)> AudioStream::sink() {
  return [this](int ch, const s16* samples, u32 frames, s32 vl, s32 vr) { push(ch, samples, frames, vl, vr); };
}

// ---- WavWriter ------------------------------------------------------------------------------------------------------------------------
namespace {
void put32(u8* p, u32 v) {
  for (int i = 0; i < 4; ++i) p[i] = static_cast<u8>(v >> (8 * i));
}
void put16(u8* p, u32 v) {
  p[0] = static_cast<u8>(v);
  p[1] = static_cast<u8>(v >> 8);
}
}  // namespace

bool WavWriter::open(const std::string& path) {
  close();
  f_ = std::fopen(path.c_str(), "wb");
  if (!f_) return false;
  frames_ = patched_ = 0;
  patch_header();
  return true;
}

void WavWriter::patch_header() {
  u8 h[44];
  const u32 bytes = static_cast<u32>(std::min<u64>(frames_ * 4, 0xffffffffu - 36));
  std::memcpy(h, "RIFF", 4);
  put32(h + 4, 36 + bytes);
  std::memcpy(h + 8, "WAVEfmt ", 8);
  put32(h + 16, 16);
  put16(h + 20, 1);  // PCM
  put16(h + 22, 2);
  put32(h + 24, kAudioRate);
  put32(h + 28, kAudioRate * 4);
  put16(h + 32, 4);
  put16(h + 34, 16);
  std::memcpy(h + 36, "data", 4);
  put32(h + 40, bytes);
  std::fseek(f_, 0, SEEK_SET);
  std::fwrite(h, 1, sizeof h, f_);
  std::fseek(f_, 0, SEEK_END);
  std::fflush(f_);
  patched_ = frames_;
}

void WavWriter::write(const s16* stereo, u32 frames) {
  if (!f_) return;
  std::vector<u8> bytes(static_cast<size_t>(frames) * 4);
  for (size_t i = 0; i < static_cast<size_t>(frames) * 2; ++i) put16(&bytes[i * 2], static_cast<u16>(stereo[i]));  // little endian whatever the host
  std::fwrite(bytes.data(), 1, bytes.size(), f_);
  frames_ += frames;
  if (frames_ - patched_ >= kAudioRate) patch_header();
}

void WavWriter::close() {
  if (!f_) return;
  patch_header();
  std::fclose(f_);
  f_ = nullptr;
}

}  // namespace psprt
