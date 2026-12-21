// SPDX-License-Identifier: GPL-3.0-or-later
// sceAudio: the eight PCM channels, mixed at 44.1 kHz in virtual time into Machine::audio_sink.
#include <algorithm>
#include <cstring>

#include "kernel_internal.hpp"
#include "psprt/audio.hpp"
#include "psprt/dispatch.hpp"
#include "psprt/ops.hpp"

namespace psprt {

// ---- Mixer ----------------------------------------------------------------------------------------------------------------------------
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
    for (u32 i = 0; i < n * 2; ++i) out[i] = static_cast<s16>(std::clamp<s32>(acc[i], -32768, 32767));
    if (sink) sink(out, n);
    rendered_ = hi;
    segments_.erase(std::remove_if(segments_.begin(), segments_.end(), [&](const Segment& s) { return s.start + s.frames() <= rendered_; }),
                    segments_.end());
  }
}

// ---- Channels -------------------------------------------------------------------------------------------------------------------------
namespace {
constexpr u32 kSampleMax = 65536 - 64;
}

u32 AudioDevice::reserve(s32 channel, u32 sample_count, u32 format) {
  if (channel < 0) {
    for (int i = AudioMixer::kChannels - 1; i >= 0; --i)
      if (!chan[i].reserved) {
        channel = i;
        break;
      }
    if (channel < 0) return kAudioErrNoChannels;
  }
  if (static_cast<u32>(channel) >= AudioMixer::kChannels || chan[channel].reserved) return kAudioErrInvalidChannel;
  if ((sample_count & 63) != 0 || sample_count == 0 || sample_count > kSampleMax) return kAudioErrNotAligned;
  if (format != kAudioFormatMono && format != kAudioFormatStereo) return kAudioErrInvalidFormat;
  Channel& c = chan[channel];
  c.vol_l = c.vol_r = 0;
  c.reserved = true;
  c.sample_count = sample_count;
  c.format = format;
  return static_cast<u32>(channel);
}

u32 AudioDevice::release(u32 channel) {
  if (channel >= AudioMixer::kChannels) return kAudioErrInvalidChannel;
  Channel& c = chan[channel];
  if (!c.reserved) return kAudioErrNotReserved;
  c.reserved = false;  // a buffer already handed over plays to its end
  c.sample_count = 0;
  return 0;
}

u32 AudioDevice::set_sample_count(u32 channel, u32 count) {
  if (channel >= AudioMixer::kChannels) return kAudioErrInvalidChannel;
  if ((count & 63) != 0 || count == 0 || count > kSampleMax) return kAudioErrNotAligned;
  if (!chan[channel].reserved) return kAudioErrNotInit;
  chan[channel].sample_count = count;
  return 0;
}

u32 AudioDevice::change_format(u32 channel, u32 format, u64 now) {
  if (channel >= AudioMixer::kChannels) return kAudioErrInvalidChannel;
  Channel& c = chan[channel];
  if (now < c.play_end) return kAudioErrBusy;
  if (!c.reserved) return kAudioErrNotReserved;
  if (format != kAudioFormatMono && format != kAudioFormatStereo) return kAudioErrInvalidFormat;
  c.format = format;
  return 0;
}

u32 AudioDevice::change_volume(u32 channel, s32 vol_l, s32 vol_r) {
  if (vol_l > 0xffff || vol_r > 0xffff) return kAudioErrInvalidVolume;
  if (channel >= AudioMixer::kChannels) return kAudioErrInvalidChannel;
  Channel& c = chan[channel];
  if (vol_l >= 0) c.vol_l = vol_l;
  if (vol_r >= 0) c.vol_r = vol_r;
  mixer.set_volume(channel, c.vol_l, c.vol_r);
  return 0;
}

u32 AudioDevice::output(u32 channel, s32 vol_l, s32 vol_r, const u8* data, u64 now, bool blocking, u64* resume_at) {
  *resume_at = now;
  if (vol_l > 0xffff || vol_r > 0xffff) return kAudioErrInvalidVolume;
  if (channel >= AudioMixer::kChannels) return kAudioErrInvalidChannel;
  Channel& c = chan[channel];
  if (!c.reserved) return kAudioErrNotInit;
  u64 start = now;
  if (now < c.accept) return kAudioErrBusy;  // another caller is already parked on this channel
  if (now < c.play_end) {
    if (!blocking) return kAudioErrBusy;
    start = c.play_end;  // accepted when the previous buffer has been consumed
  }
  if (vol_l >= 0) c.vol_l = vol_l;
  if (vol_r >= 0) c.vol_r = vol_r;

  const u32 n = c.sample_count;
  std::vector<s16> pcm(static_cast<size_t>(n) * 2, 0);
  if (data) {
    if (c.format == kAudioFormatMono) {
      for (u32 i = 0; i < n; ++i) {
        s16 v;
        std::memcpy(&v, data + i * 2, 2);
        pcm[i * 2] = pcm[i * 2 + 1] = v;
      }
    } else {
      std::memcpy(pcm.data(), data, static_cast<size_t>(n) * 4);
    }
  }
  mixer.queue(channel, start, std::move(pcm), c.vol_l, c.vol_r);
  c.accept = start;
  c.play_end = start + n;
  *resume_at = start;
  return n;
}

u32 AudioDevice::rest_length(u32 channel, u64 now) const {
  const Channel& c = chan[channel];
  // a parked caller's buffer counts in full as well
  return now < c.play_end ? static_cast<u32>(c.play_end - now) : 0;
}

// ---- HLE ------------------------------------------------------------------------------------------------------------------------------
namespace {

AudioDevice g_device;

constexpr u64 kCyclesPerSecond = 222000000ull;

u64 now_frames() { return g_cycles * kAudioRate / kCyclesPerSecond; }

void flush(Cpu& c) { g_device.mixer.render_until(now_frames(), c.m->audio_sink); }

// The call returns when the buffer has been accepted: at once, or when the previous one has played.
void finish_output(Cpu& c, u32 result, u64 resume_at, bool blocking) {
  const u64 now = now_frames();
  if (blocking && result < kAudioErrNotInit && resume_at > now) {
    const u64 us = ((resume_at - now) * 1000000 + kAudioRate - 1) / kAudioRate;
    block_current(c, WaitType::Delay, 0, true, us);
  }
  ret(c, result);
}

void do_output(Cpu& c, u32 chan, s32 l, s32 r, u32 ptr, bool blocking) {
  flush(c);
  const AudioDevice::Channel* ch = chan < AudioMixer::kChannels ? &g_device.chan[chan] : nullptr;
  const u32 bytes = ch ? ch->sample_count * (ch->format == kAudioFormatMono ? 2 : 4) : 0;
  const u8* data = ptr ? guest_ptr(c, ptr, bytes) : nullptr;
  u64 resume = 0;
  const u32 rc = g_device.output(chan, l, r, data, now_frames(), blocking, &resume);
  finish_output(c, rc, resume, blocking);
}

void AudioChReserve(Cpu& c) { ret(c, g_device.reserve(static_cast<s32>(arg(c, 0)), arg(c, 1), arg(c, 2))); }
void AudioChRelease(Cpu& c) { ret(c, g_device.release(arg(c, 0))); }
void AudioOutputBlocking(Cpu& c) { do_output(c, arg(c, 0), static_cast<s32>(arg(c, 1)), static_cast<s32>(arg(c, 1)), arg(c, 2), true); }
void AudioOutput(Cpu& c) { do_output(c, arg(c, 0), static_cast<s32>(arg(c, 1)), static_cast<s32>(arg(c, 1)), arg(c, 2), false); }
void AudioOutputPannedBlocking(Cpu& c) {
  const s32 l = static_cast<s32>(arg(c, 1)), r = static_cast<s32>(arg(c, 2));
  if (static_cast<u32>(l | r) > 0xffff) return ret(c, kAudioErrInvalidVolume);  // unlike the others, a negative volume is an error here
  do_output(c, arg(c, 0), l, r, arg(c, 3), true);
}
void AudioOutputPanned(Cpu& c) { do_output(c, arg(c, 0), static_cast<s32>(arg(c, 1)), static_cast<s32>(arg(c, 2)), arg(c, 3), false); }
void AudioGetChannelRestLength(Cpu& c) {
  flush(c);
  if (arg(c, 0) >= AudioMixer::kChannels) return ret(c, kAudioErrInvalidChannel);
  ret(c, g_device.rest_length(arg(c, 0), now_frames()));
}
void AudioSetChannelDataLen(Cpu& c) { ret(c, g_device.set_sample_count(arg(c, 0), arg(c, 1))); }
void AudioChangeChannelConfig(Cpu& c) { ret(c, g_device.change_format(arg(c, 0), arg(c, 1), now_frames())); }
void AudioChangeChannelVolume(Cpu& c) {
  flush(c);
  ret(c, g_device.change_volume(arg(c, 0), static_cast<s32>(arg(c, 1)), static_cast<s32>(arg(c, 2))));
}

}  // namespace

AudioDevice& audio_device() { return g_device; }

void audio_update(Machine& m) { g_device.mixer.render_until(now_frames(), m.audio_sink); }

void audio_drain(Machine& m) { g_device.mixer.render_until(std::max(now_frames(), g_device.mixer.end_frame()), m.audio_sink); }

void register_hle_audio() {
  register_hle("sceAudioChReserve", AudioChReserve);
  register_hle("sceAudioChRelease", AudioChRelease);
  register_hle("sceAudioOutput", AudioOutput);
  register_hle("sceAudioOutputBlocking", AudioOutputBlocking);
  register_hle("sceAudioOutputPanned", AudioOutputPanned);
  register_hle("sceAudioOutputPannedBlocking", AudioOutputPannedBlocking);
  register_hle("sceAudioGetChannelRestLength", AudioGetChannelRestLength);
  register_hle("sceAudioGetChannelRestLen", AudioGetChannelRestLength);
  register_hle("sceAudioSetChannelDataLen", AudioSetChannelDataLen);
  register_hle("sceAudioChangeChannelConfig", AudioChangeChannelConfig);
  register_hle("sceAudioChangeChannelVolume", AudioChangeChannelVolume);
}

}  // namespace psprt
