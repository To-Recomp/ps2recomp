// SPDX-License-Identifier: GPL-3.0-or-later
// The synthesizer behind sceSasCore: VAG (PSX ADPCM), PCM and noise voices, ADSR envelopes, resampling, one grain per mix call.
#include <algorithm>
#include <cstring>

#include "psprt/audio.hpp"

namespace psprt {

// ---- Envelope -------------------------------------------------------------------------------------------------------------------------
namespace {
enum { kAttack = 0, kDecay = 1, kSustain = 2, kRelease = 3 };
}

SasEnvelope::SasEnvelope() {
  // Until the game says otherwise: instant attack, no decay, hold, release in about 10 ms.
  type_[kAttack] = SasCurve::LinearIncrease;
  type_[kDecay] = SasCurve::ExponentDecrease;
  type_[kSustain] = SasCurve::LinearIncrease;
  type_[kRelease] = SasCurve::LinearDecrease;
  rate_[kAttack] = kSasMaxHeight;
  rate_[kDecay] = kSasMaxHeight;
  rate_[kSustain] = 0;
  rate_[kRelease] = kSasMaxHeight / 512;
}

void SasEnvelope::set_rate(int flag, s32 a, s32 d, s32 s, s32 r) {
  if (flag & 1) rate_[kAttack] = a;
  if (flag & 2) rate_[kDecay] = d;
  if (flag & 4) rate_[kSustain] = s;
  if (flag & 8) rate_[kRelease] = r;
}

void SasEnvelope::set_curve(int flag, s32 a, s32 d, s32 s, s32 r) {
  if (flag & 1) type_[kAttack] = static_cast<SasCurve>(a);
  if (flag & 2) type_[kDecay] = static_cast<SasCurve>(d);
  if (flag & 4) type_[kSustain] = static_cast<SasCurve>(s);
  if (flag & 8) type_[kRelease] = static_cast<SasCurve>(r);
}

void SasEnvelope::set_sustain_level(s32 level) { sustain_level_ = ((level & 0xf) + 1) << 26; }

s32 SasEnvelope::simple_rate(int n) {
  n &= 0x7f;
  const s32 rate = ((7 - (n & 3)) << 26) >> (n >> 2);
  return rate ? rate : 1;
}

void SasEnvelope::set_simple(u32 env1, u32 env2) {
  // ADSR1: bit 15 attack mode (exponential = bent), bits 14-8 attack rate, bits 7-4 decay shift, bits 3-0 sustain level.
  type_[kAttack] = (env1 & 0x8000) ? SasCurve::LinearBent : SasCurve::LinearIncrease;
  rate_[kAttack] = simple_rate(static_cast<int>(env1 >> 8));
  type_[kDecay] = SasCurve::ExponentDecrease;
  rate_[kDecay] = kSasMaxHeight >> (((env1 >> 4) & 0xf) + 1);
  set_sustain_level(static_cast<s32>(env1 & 0xf));
  // ADSR2: bit 15 sustain mode (exponential), bit 14 direction (1 = decrease), bits 12-6 sustain rate, bit 5 release mode, bits 4-0 release shift.
  const bool exp = (env2 & 0x8000) != 0, down = (env2 & 0x4000) != 0;
  type_[kSustain] = down ? (exp ? SasCurve::ExponentDecrease : SasCurve::LinearDecrease) : (exp ? SasCurve::LinearBent : SasCurve::LinearIncrease);
  rate_[kSustain] = simple_rate(static_cast<int>(env2 >> 6));
  const unsigned shift = std::min<u32>((env2 & 0x1f) + 1, 30);
  type_[kRelease] = (env2 & 0x20) ? SasCurve::ExponentDecrease : SasCurve::LinearDecrease;
  rate_[kRelease] = kSasMaxHeight >> shift;
}

void SasEnvelope::key_on() {
  state_ = State::Attack;
  height_ = 0;
}

void SasEnvelope::key_off() {
  if (state_ != State::Off) state_ = State::Release;
}

void SasEnvelope::walk(SasCurve type, s32 rate) {
  const s64 h = height_;
  switch (type) {
    case SasCurve::LinearIncrease: height_ = static_cast<s32>(std::min<s64>(h + rate, 0x7fffffff)); break;
    case SasCurve::LinearDecrease: height_ = static_cast<s32>(std::max<s64>(h - rate, -1)); break;
    case SasCurve::LinearBent: height_ = static_cast<s32>(std::min<s64>(h + (h >= 0x60000000 ? rate / 4 : rate), 0x7fffffff)); break;
    case SasCurve::ExponentRev: height_ = static_cast<s32>(h + std::max<s64>(1, ((kSasMaxHeight - h) * rate) >> 30)); break;
    case SasCurve::ExponentDecrease: height_ = static_cast<s32>(h - std::max<s64>(1, (h * rate) >> 30)); break;
    case SasCurve::Direct: height_ = rate; break;
  }
}

void SasEnvelope::step() {
  switch (state_) {
    case State::Off: break;
    case State::Attack:
      walk(type_[kAttack], rate_[kAttack]);
      if (height_ >= kSasMaxHeight) {
        height_ = kSasMaxHeight;
        state_ = State::Decay;
      }
      break;
    case State::Decay:
      if (height_ > sustain_level_) walk(type_[kDecay], rate_[kDecay]);
      if (height_ <= sustain_level_) {
        height_ = sustain_level_;
        state_ = State::Sustain;
      }
      break;
    case State::Sustain:
      walk(type_[kSustain], rate_[kSustain]);
      if (height_ > kSasMaxHeight) height_ = kSasMaxHeight;
      if (height_ <= 0) {
        height_ = 0;
        state_ = State::Off;
      }
      break;
    case State::Release:
      walk(type_[kRelease], rate_[kRelease]);
      if (height_ > kSasMaxHeight) height_ = kSasMaxHeight;
      if (height_ <= 0) {
        height_ = 0;
        state_ = State::Off;
      }
      break;
  }
}

// ---- VAG ------------------------------------------------------------------------------------------------------------------------------
void VagDecoder::decode_block(const u8* b, s32& h1, s32& h2, s16* out) {
  static const s32 kF0[5] = {0, 60, 115, 98, 122}, kF1[5] = {0, 0, -52, -55, -60};
  unsigned pred = b[0] >> 4, shift = b[0] & 0xf;
  if (pred > 4) pred = 0;
  if (shift > 12) shift = 9;  // what the SPU does with an out-of-range shift
  for (unsigned i = 0; i < 28; ++i) {
    const unsigned nib = (b[2 + i / 2] >> ((i & 1) * 4)) & 0xf;
    s32 s = static_cast<s16>(nib << 12) >> shift;
    s += (kF0[pred] * h1 + kF1[pred] * h2 + 32) >> 6;
    s = std::clamp(s, -32768, 32767);
    h2 = h1;
    h1 = s;
    out[i] = static_cast<s16>(s);
  }
}

void VagDecoder::start(u32 addr, u32 size, bool loop) {
  addr_ = addr;
  blocks_ = size / 16;
  cur_ = 0;
  loop_block_ = 0;
  loop_ = loop;
  ended_ = blocks_ == 0;
  h1_ = h2_ = 0;
  idx_ = 28;
}

bool VagDecoder::next(const SasMemory& mem, s16* out) {
  while (idx_ >= 28) {
    if (ended_) return false;
    const u8* b = mem(addr_ + cur_ * 16, 16);
    if (!b) {
      ended_ = true;
      return false;
    }
    const unsigned flags = b[1];
    if (flags == 7) {  // end marker
      ended_ = true;
      return false;
    }
    if (flags & 4) loop_block_ = cur_;
    decode_block(b, h1_, h2_, buf_);
    idx_ = 0;
    ++cur_;
    if (flags & 1) {
      if (loop_) cur_ = loop_block_;
      else blocks_ = cur_;  // last block
    } else if (cur_ >= blocks_ && loop_) {
      cur_ = loop_block_;
    }
    if (cur_ >= blocks_) ended_ = true;  // the decoded block is still played
  }
  *out = buf_[idx_++];
  return true;
}

// ---- Voices ---------------------------------------------------------------------------------------------------------------------------
SasEngine::SasEngine() = default;

u32 SasEngine::init(u32 grain, u32 max_voices, u32 output_mode, u32 sample_rate) {
  if (max_voices == 0 || max_voices > kSasMaxVoices) return kSasErrMaxVoices;
  if (grain < 0x40 || grain > 0x800 || (grain & 0x1f) != 0) return kSasErrGrain;
  if (output_mode > 1) return kSasErrOutputMode;
  if (sample_rate != kAudioRate) return kSasErrSampleRate;
  grain_ = grain;
  output_mode_ = output_mode;
  voices_ = {};
  acc_.assign(static_cast<size_t>(grain) * 2, 0);
  return 0;
}

u32 SasEngine::end_flags() const {
  u32 flags = 0;
  for (u32 i = 0; i < kSasMaxVoices; ++i)
    if (!voices_[i].playing) flags |= 1u << i;
  return flags;
}

void SasEngine::restart(SasVoice& v) {
  v.primed = false;
  v.frac = 0;
  v.ended_reads = 0;
  v.pcm_pos = 0;
  if (v.type == SasVoiceType::Vag) v.vag.start(v.addr, v.size, v.loop);
}

u32 SasEngine::set_voice(u32 i, u32 addr, s32 size, s32 loop) {
  if (i >= kSasMaxVoices) return kSasErrVoice;
  if (size == 0 || (static_cast<u32>(size) & 0xf) != 0) return kSasErrParameter;
  if (loop != 0 && loop != 1) return kSasErrLoopPos;
  SasVoice& v = voices_[i];
  const u32 usize = size < 0 ? 0 : static_cast<u32>(size);
  const bool reset = v.type != SasVoiceType::Vag || v.addr != addr || v.size != usize || v.loop != (loop != 0);
  v.type = SasVoiceType::Vag;
  v.addr = addr;
  v.size = usize;
  v.loop = loop != 0;
  if (v.on) v.playing = true;
  if (reset) restart(v);
  return 0;
}

u32 SasEngine::set_voice_pcm(u32 i, u32 addr, s32 size, s32 loop_pos) {
  if (i >= kSasMaxVoices) return kSasErrVoice;
  if (size <= 0 || size > 0x10000) return kSasErrPcmSize;
  if (loop_pos >= size) return kSasErrLoopPos;
  SasVoice& v = voices_[i];
  v.type = SasVoiceType::Pcm;
  v.addr = addr;
  v.size = static_cast<u32>(size);
  v.pcm_loop = loop_pos >= 0 ? static_cast<u32>(loop_pos) : 0;
  v.loop = loop_pos >= 0;
  if (v.on) v.playing = true;
  restart(v);
  return 0;
}

void SasEngine::set_noise(u32 i, s32 freq) {
  SasVoice& v = voices_[i];
  v.type = SasVoiceType::Noise;
  v.noise_freq = freq;
}

u32 SasEngine::key_on(u32 i) {
  if (i >= kSasMaxVoices) return kSasErrVoice;
  SasVoice& v = voices_[i];
  if (v.on) return kSasErrVoicePaused;
  v.on = true;
  v.playing = true;
  v.env.key_on();
  restart(v);
  return 0;
}

u32 SasEngine::key_off(u32 i) {
  if (i >= kSasMaxVoices) return kSasErrVoice;
  SasVoice& v = voices_[i];
  if (!v.on) return kSasErrVoicePaused;
  v.on = false;
  v.env.key_off();
  return 0;
}

// Next source sample of a voice, at the source's own rate.
bool SasEngine::source_next(SasVoice& v, const SasMemory& mem, s32* out) {
  switch (v.type) {
    case SasVoiceType::Vag: {
      s16 s;
      if (!v.vag.next(mem, &s)) return false;
      *out = s;
      return true;
    }
    case SasVoiceType::Pcm: {
      if (v.pcm_pos >= v.size) {
        if (!v.loop) return false;
        v.pcm_pos = v.pcm_loop;
      }
      const u8* p = mem(v.addr + v.pcm_pos * 2, 2);
      if (!p) return false;
      s16 s;
      std::memcpy(&s, p, 2);
      ++v.pcm_pos;
      *out = s;
      return true;
    }
    case SasVoiceType::Noise: {
      // Noise freq 0..63: the register changes every (64 - freq) / 2 + 1 samples... a new random value each time.
      if (v.noise_hold-- <= 0) {
        v.noise_hold = (63 - v.noise_freq) / 4;
        const u32 bit = ((v.noise_lfsr >> 0) ^ (v.noise_lfsr >> 3)) & 1;
        v.noise_lfsr = (v.noise_lfsr >> 1) | (bit << 30);
        v.noise_val = static_cast<s16>((v.noise_lfsr >> 7) & 0xffff);
      }
      *out = v.noise_val;
      return true;
    }
    case SasVoiceType::Off: return false;
  }
  return false;
}

// One output sample: linear interpolation between two consecutive source samples at pitch/0x1000 source samples per output sample.
bool SasEngine::fetch(SasVoice& v, const SasMemory& mem, s32* out) {
  auto pull = [&]() -> s32 {
    s32 s = 0;
    if (!source_next(v, mem, &s)) {
      ++v.ended_reads;
      return 0;
    }
    return s;
  };
  if (!v.primed) {
    v.s0 = pull();
    v.s1 = pull();
    v.frac = 0;
    v.primed = true;
  }
  if (v.ended_reads >= 2) return false;  // s0 is already past the last sample
  *out = v.s0 + (((v.s1 - v.s0) * v.frac) >> 12);
  v.frac += v.pitch;
  while (v.frac >= 0x1000) {
    v.frac -= 0x1000;
    v.s0 = v.s1;
    v.s1 = pull();
  }
  return true;
}

void sas_mix_with_input(s16* io, const s16* voices, u32 frames, s32 vol_l, s32 vol_r) {
  const s64 vol[2] = {vol_l, vol_r};
  for (size_t i = 0; i < static_cast<size_t>(frames) * 2; ++i)
    io[i] = static_cast<s16>(std::clamp<s64>((static_cast<s64>(io[i]) + voices[i]) * vol[i & 1] / 0x1000, -32768, 32767));
}

void SasEngine::mix(s16* out, const SasMemory& mem) {
  std::fill(acc_.begin(), acc_.end(), 0);
  for (SasVoice& v : voices_) {
    if (!v.playing) continue;
    for (u32 i = 0; i < grain_; ++i) {
      s32 s;
      v.env.step();
      if (v.env.ended()) {  // released completely
        v.playing = false;
        v.on = false;
        break;
      }
      if (!fetch(v, mem, &s)) {
        v.playing = false;
        v.on = false;
        break;
      }
      const s32 e = static_cast<s32>((static_cast<s64>(s) * v.env.height()) >> 30);
      acc_[i * 2] += (e * v.vol_l) >> 12;
      acc_[i * 2 + 1] += (e * v.vol_r) >> 12;
    }
  }
  for (size_t i = 0; i < acc_.size(); ++i) out[i] = static_cast<s16>(std::clamp<s32>(acc_[i], -32768, 32767));
}

}  // namespace psprt
