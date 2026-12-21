// SPDX-License-Identifier: GPL-3.0-or-later
// sceSasCore: thin layer over SasEngine (sas_engine.cpp). The reverb functions are accepted and ignored.
#include <algorithm>
#include <cstdlib>
#include <cstring>

#include "kernel_internal.hpp"
#include "psprt/audio.hpp"
#include "psprt/dispatch.hpp"

namespace psprt {

namespace {

SasEngine g_sas;

constexpr s32 kVolMax = 0x1000;
constexpr s32 kPitchMin = 1, kPitchMax = 0x4000;
constexpr u64 kMixBaseUs = 60, kMixVoiceUs = 12;  // time the media engine takes for a grain

bool voice_ok(u32 v) { return v < kSasMaxVoices; }

void SasInit(Cpu& c) {
  const u32 core = arg(c, 0);
  if (!guest_ptr(c, core, 4) || (core & 0x3f) != 0) return ret(c, kSasErrBadAddress);
  ret(c, g_sas.init(arg(c, 1), arg(c, 2), arg(c, 3), arg(c, 4)));
}

void SasCore(Cpu& c) {
  const u32 grain = g_sas.grain();
  u8* out = guest_ptr(c, arg(c, 1), grain * 4);
  if (!out) return ret(c, kSasErrParameter);
  std::vector<s16> buf(static_cast<size_t>(grain) * 2);
  u32 playing = 0;
  for (u32 i = 0; i < kSasMaxVoices; ++i) playing += g_sas.voice(i).playing;
  g_sas.mix(buf.data(), [&](u32 addr, u32 len) -> const u8* { return guest_ptr(c, addr, len); });
  std::memcpy(out, buf.data(), buf.size() * 2);
  block_current(c, WaitType::Delay, 0, true, kMixBaseUs + kMixVoiceUs * playing);
  ret(c, 0);
}

void SasGetEndFlag(Cpu& c) { ret(c, g_sas.end_flags()); }

void SasSetVoice(Cpu& c) {
  const u32 v = arg(c, 1);
  if (!voice_ok(v)) return ret(c, kSasErrVoice);
  const u32 addr = arg(c, 2);
  if (!guest_ptr(c, addr, 1)) return ret(c, 0);
  ret(c, g_sas.set_voice(v, addr, static_cast<s32>(arg(c, 3)), static_cast<s32>(arg(c, 4))));
}

void SasSetVoicePCM(Cpu& c) {
  const u32 v = arg(c, 1);
  if (!voice_ok(v)) return ret(c, kSasErrVoice);
  ret(c, g_sas.set_voice_pcm(v, arg(c, 2), static_cast<s32>(arg(c, 3)), static_cast<s32>(arg(c, 4))));
}

void SasSetVolume(Cpu& c) {
  const u32 v = arg(c, 1);
  if (!voice_ok(v)) return ret(c, kSasErrVoice);
  s32 vol[4];
  for (int i = 0; i < 4; ++i) {
    vol[i] = static_cast<s32>(arg(c, 2 + i));
    if (std::abs(vol[i]) > kVolMax) return ret(c, kSasErrVolume);
  }
  SasVoice& sv = g_sas.voice(v);
  sv.vol_l = vol[0];
  sv.vol_r = vol[1];
  sv.eff_l = vol[2];
  sv.eff_r = vol[3];
  ret(c, 0);
}

void SasSetPitch(Cpu& c) {
  const u32 v = arg(c, 1);
  const s32 pitch = static_cast<s32>(arg(c, 2));
  if (!voice_ok(v)) return ret(c, kSasErrVoice);
  if (pitch < kPitchMin || pitch > kPitchMax) return ret(c, kSasErrPitch);
  g_sas.voice(v).pitch = pitch;
  ret(c, 0);
}

void SasSetKeyOn(Cpu& c) { ret(c, g_sas.key_on(arg(c, 1))); }
void SasSetKeyOff(Cpu& c) { ret(c, g_sas.key_off(arg(c, 1))); }

void SasSetNoise(Cpu& c) {
  const u32 v = arg(c, 1);
  const s32 freq = static_cast<s32>(arg(c, 2));
  if (!voice_ok(v)) return ret(c, kSasErrVoice);
  if (freq < 0 || freq >= 64) return ret(c, kSasErrNoiseFreq);
  g_sas.set_noise(v, freq);
  ret(c, 0);
}

void SasSetSL(Cpu& c) {
  if (!voice_ok(arg(c, 1))) return ret(c, kSasErrVoice);
  g_sas.voice(arg(c, 1)).env.set_sustain_level(static_cast<s32>(arg(c, 2)));
  ret(c, 0);
}

void SasSetADSR(Cpu& c) {
  const u32 v = arg(c, 1);
  if (!voice_ok(v)) return ret(c, kSasErrVoice);
  const s32 flag = static_cast<s32>(arg(c, 2)), a = static_cast<s32>(arg(c, 3)), d = static_cast<s32>(arg(c, 4)), s = static_cast<s32>(arg(c, 5)),
            r = static_cast<s32>(arg(c, 6));
  const int invalid = (a < 0 ? 1 : 0) | (d < 0 ? 2 : 0) | (s < 0 ? 4 : 0) | (r < 0 ? 8 : 0);
  if (invalid & flag) return ret(c, kSasErrAdsrRate);
  g_sas.voice(v).env.set_rate(flag, a, d, s, r);
  ret(c, 0);
}

void SasSetADSRmode(Cpu& c) {
  const u32 v = arg(c, 1);
  if (!voice_ok(v)) return ret(c, kSasErrVoice);
  const s32 flag = static_cast<s32>(arg(c, 2));
  const s32 a = static_cast<s32>(arg(c, 3) & 0x7fffffff), d = static_cast<s32>(arg(c, 4) & 0x7fffffff), s = static_cast<s32>(arg(c, 5) & 0x7fffffff),
            r = static_cast<s32>(arg(c, 6) & 0x7fffffff);
  int invalid = 0;
  if (a > 5 || (a & 1) != 0) invalid |= 1;
  if (d > 5 || (d & 1) != 1) invalid |= 2;
  if (s > 5) invalid |= 4;
  if (r > 5 || (r & 1) != 1) invalid |= 8;
  if (invalid & flag) return ret(c, kSasErrCurveMode);
  g_sas.voice(v).env.set_curve(flag, a, d, s, r);
  ret(c, 0);
}

void SasSetSimpleADSR(Cpu& c) {
  const u32 v = arg(c, 1);
  if (!voice_ok(v)) return ret(c, kSasErrVoice);
  if ((arg(c, 3) >> 13) & 1) return ret(c, kSasErrCurveMode);
  g_sas.voice(v).env.set_simple(arg(c, 2) & 0xffff, arg(c, 3) & 0xffff);
  ret(c, 0);
}

void SasGetEnvelopeHeight(Cpu& c) {
  if (!voice_ok(arg(c, 1))) return ret(c, kSasErrVoice);
  ret(c, static_cast<u32>(g_sas.voice(arg(c, 1)).env.height()));
}

void SasRevType(Cpu& c) {
  const s32 type = static_cast<s32>(arg(c, 1));
  ret(c, type < 0 || type > 6 ? kSasErrRevType : 0);
}
void SasRevParam(Cpu& c) {
  const s32 delay = static_cast<s32>(arg(c, 1)), feedback = static_cast<s32>(arg(c, 2));
  if (delay < 0 || delay >= 128) return ret(c, kSasErrRevDelay);
  if (feedback < 0 || feedback >= 128) return ret(c, kSasErrRevFeedback);
  ret(c, 0);
}
void SasRevEVOL(Cpu& c) { ret(c, arg(c, 1) > 0x1000 || arg(c, 2) > 0x1000 ? kSasErrRevVolume : 0); }
void Zero(Cpu& c) { ret(c, 0); }

}  // namespace

void register_hle_sas() {
  register_hle("__sceSasInit", SasInit);
  register_hle("__sceSasCore", SasCore);
  register_hle("__sceSasGetEndFlag", SasGetEndFlag);
  register_hle("__sceSasSetVoice", SasSetVoice);
  register_hle("__sceSasSetVoicePCM", SasSetVoicePCM);
  register_hle("__sceSasSetVolume", SasSetVolume);
  register_hle("__sceSasSetPitch", SasSetPitch);
  register_hle("__sceSasSetKeyOn", SasSetKeyOn);
  register_hle("__sceSasSetKeyOff", SasSetKeyOff);
  register_hle("__sceSasSetNoise", SasSetNoise);
  register_hle("__sceSasSetSL", SasSetSL);
  register_hle("__sceSasSetADSR", SasSetADSR);
  register_hle("__sceSasSetADSRmode", SasSetADSRmode);
  register_hle("__sceSasSetSimpleADSR", SasSetSimpleADSR);
  register_hle("__sceSasGetEnvelopeHeight", SasGetEnvelopeHeight);
  register_hle("__sceSasRevType", SasRevType);
  register_hle("__sceSasRevParam", SasRevParam);
  register_hle("__sceSasRevEVOL", SasRevEVOL);
  register_hle("__sceSasRevVON", Zero);
}

}  // namespace psprt
