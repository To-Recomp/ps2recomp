// SPDX-License-Identifier: GPL-3.0-or-later
// sceSasCore: thin layer over SasEngine (sas_engine.cpp). The reverb functions are accepted and ignored.
#include <algorithm>
#include <cstdlib>
#include <cstring>

#include "psprt/audio.hpp"
#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

SasEngine g_sas;

constexpr s32 kVolMax = 0x1000;
constexpr s32 kPitchMin = 1, kPitchMax = 0x4000;
constexpr u64 kMixBaseUs = 60, kMixVoiceUs = 12;  // time the media engine takes for a grain

bool voice_ok(u32 v) { return v < kSasMaxVoices; }

void SasInit(Cpu& c) {
  const u32 core = ARG(0);
  if (!c.m.host_ptr(core, 4) || (core & 0x3f) != 0) { RETV(kSasErrBadAddress); return; }
  RETV(g_sas.init(ARG(1), ARG(2), ARG(3), ARG(4)));
}

// __sceSasCore writes the mix of the voices to ARG(1); __sceSasCoreWithMix adds it to what the buffer already holds (the game puts the sound it
// decodes itself there, e.g. the audio of a movie) and scales the sum by the left and right volumes (ARG(2), ARG(3); 0x1000 = unity).
void SasCoreImpl(Cpu& c, bool with_mix) {
  const u32 grain = g_sas.grain();
  u8* out = c.m.host_ptr(ARG(1), grain * 4);
  if (!out) { RETV(kSasErrParameter); return; }
  std::vector<s16> buf(static_cast<size_t>(grain) * 2);
  u32 playing = 0;
  for (u32 i = 0; i < kSasMaxVoices; ++i) playing += g_sas.voice(i).playing;
  {
    prof::Scope stage(prof::kSas);
    g_sas.mix(buf.data(), [&](u32 addr, u32 len) -> const u8* { return c.m.host_ptr(addr, len); });
    if (with_mix) {
      std::vector<s16> in(buf.size());
      std::memcpy(in.data(), out, in.size() * 2);
      sas_mix_with_input(in.data(), buf.data(), grain, static_cast<s32>(ARG(2)), static_cast<s32>(ARG(3)));
      buf.swap(in);
    }
  }
  std::memcpy(out, buf.data(), buf.size() * 2);
  RETV(0);
  c.m.block(WaitKind::Delay, 0, static_cast<s64>(kMixBaseUs + kMixVoiceUs * playing), false, Cont::Keep);
}
void SasCore(Cpu& c) { SasCoreImpl(c, false); }
void SasCoreWithMix(Cpu& c) { SasCoreImpl(c, true); }

void SasGetEndFlag(Cpu& c) { RETV(g_sas.end_flags()); }

void SasSetVoice(Cpu& c) {
  const u32 v = ARG(1);
  if (!voice_ok(v)) { RETV(kSasErrVoice); return; }
  const u32 addr = ARG(2);
  if (!c.m.host_ptr(addr, 1)) { RETV(0); return; }
  RETV(g_sas.set_voice(v, addr, static_cast<s32>(ARG(3)), static_cast<s32>(ARG(4))));
}

void SasSetVoicePCM(Cpu& c) {
  const u32 v = ARG(1);
  if (!voice_ok(v)) { RETV(kSasErrVoice); return; }
  RETV(g_sas.set_voice_pcm(v, ARG(2), static_cast<s32>(ARG(3)), static_cast<s32>(ARG(4))));
}

void SasSetVolume(Cpu& c) {
  const u32 v = ARG(1);
  if (!voice_ok(v)) { RETV(kSasErrVoice); return; }
  s32 vol[4];
  for (int i = 0; i < 4; ++i) {
    vol[i] = static_cast<s32>(c.r[6 + i]);
    if (std::abs(vol[i]) > kVolMax) { RETV(kSasErrVolume); return; }
  }
  SasVoice& sv = g_sas.voice(v);
  sv.vol_l = vol[0];
  sv.vol_r = vol[1];
  sv.eff_l = vol[2];
  sv.eff_r = vol[3];
  RETV(0);
}

void SasSetPitch(Cpu& c) {
  const u32 v = ARG(1);
  const s32 pitch = static_cast<s32>(ARG(2));
  if (!voice_ok(v)) { RETV(kSasErrVoice); return; }
  if (pitch < kPitchMin || pitch > kPitchMax) { RETV(kSasErrPitch); return; }
  g_sas.voice(v).pitch = pitch;
  RETV(0);
}

void SasSetKeyOn(Cpu& c) { RETV(g_sas.key_on(ARG(1))); }
void SasSetKeyOff(Cpu& c) { RETV(g_sas.key_off(ARG(1))); }

void SasSetNoise(Cpu& c) {
  const u32 v = ARG(1);
  const s32 freq = static_cast<s32>(ARG(2));
  if (!voice_ok(v)) { RETV(kSasErrVoice); return; }
  if (freq < 0 || freq >= 64) { RETV(kSasErrNoiseFreq); return; }
  g_sas.set_noise(v, freq);
  RETV(0);
}

void SasSetSL(Cpu& c) {
  if (!voice_ok(ARG(1))) { RETV(kSasErrVoice); return; }
  g_sas.voice(ARG(1)).env.set_sustain_level(static_cast<s32>(ARG(2)));
  RETV(0);
}

void SasSetADSR(Cpu& c) {
  const u32 v = ARG(1);
  if (!voice_ok(v)) { RETV(kSasErrVoice); return; }
  const s32 flag = static_cast<s32>(ARG(2)), a = static_cast<s32>(ARG(3)), d = static_cast<s32>(ARG(4)), s = static_cast<s32>(ARG(5)),
            r = static_cast<s32>(ARG(6));
  const int invalid = (a < 0 ? 1 : 0) | (d < 0 ? 2 : 0) | (s < 0 ? 4 : 0) | (r < 0 ? 8 : 0);
  if (invalid & flag) { RETV(kSasErrAdsrRate); return; }
  g_sas.voice(v).env.set_rate(flag, a, d, s, r);
  RETV(0);
}

void SasSetADSRmode(Cpu& c) {
  const u32 v = ARG(1);
  if (!voice_ok(v)) { RETV(kSasErrVoice); return; }
  const s32 flag = static_cast<s32>(ARG(2));
  const s32 a = static_cast<s32>(ARG(3) & 0x7fffffff), d = static_cast<s32>(ARG(4) & 0x7fffffff), s = static_cast<s32>(ARG(5) & 0x7fffffff),
            r = static_cast<s32>(ARG(6) & 0x7fffffff);
  int invalid = 0;
  if (a > 5 || (a & 1) != 0) invalid |= 1;
  if (d > 5 || (d & 1) != 1) invalid |= 2;
  if (s > 5) invalid |= 4;
  if (r > 5 || (r & 1) != 1) invalid |= 8;
  if (invalid & flag) { RETV(kSasErrCurveMode); return; }
  g_sas.voice(v).env.set_curve(flag, a, d, s, r);
  RETV(0);
}

void SasSetSimpleADSR(Cpu& c) {
  const u32 v = ARG(1);
  if (!voice_ok(v)) { RETV(kSasErrVoice); return; }
  if ((ARG(3) >> 13) & 1) { RETV(kSasErrCurveMode); return; }
  g_sas.voice(v).env.set_simple(ARG(2) & 0xffff, ARG(3) & 0xffff);
  RETV(0);
}

void SasGetEnvelopeHeight(Cpu& c) {
  if (!voice_ok(ARG(1))) { RETV(kSasErrVoice); return; }
  RETV(static_cast<u32>(g_sas.voice(ARG(1)).env.height()));
}

// The heights of all voices in one call: kSasMaxVoices words at ARG(1).
void SasGetAllEnvelopeHeights(Cpu& c) {
  u8* out = c.m.host_ptr(ARG(1), kSasMaxVoices * 4);
  if (!out) { RETV(kSasErrParameter); return; }
  for (u32 i = 0; i < kSasMaxVoices; ++i) {
    const u32 h = static_cast<u32>(g_sas.voice(i).env.height());
    std::memcpy(out + i * 4, &h, 4);
  }
  RETV(0);
}

void SasGetOutputmode(Cpu& c) { RETV(g_sas.output_mode()); }

void SasRevType(Cpu& c) {
  const s32 type = static_cast<s32>(ARG(1));
  RETV(type < 0 || type > 6 ? kSasErrRevType : 0);
}
void SasRevParam(Cpu& c) {
  const s32 delay = static_cast<s32>(ARG(1)), feedback = static_cast<s32>(ARG(2));
  if (delay < 0 || delay >= 128) { RETV(kSasErrRevDelay); return; }
  if (feedback < 0 || feedback >= 128) { RETV(kSasErrRevFeedback); return; }
  RETV(0);
}
void SasRevEVOL(Cpu& c) { RETV(ARG(1) > 0x1000 || ARG(2) > 0x1000 ? kSasErrRevVolume : 0); }
void Zero(Cpu& c) { RETV(0); }

const HleEntry kTable[] = {
    {"sceSasCore", "__sceSasInit", SasInit},
    {"sceSasCore", "__sceSasCore", SasCore},
    {"sceSasCore", "__sceSasCoreWithMix", SasCoreWithMix},
    {"sceSasCore", "__sceSasGetEndFlag", SasGetEndFlag},
    {"sceSasCore", "__sceSasGetPauseFlag", Zero},
    {"sceSasCore", "__sceSasSetPause", Zero},
    {"sceSasCore", "__sceSasSetVoice", SasSetVoice},
    {"sceSasCore", "__sceSasSetVoicePCM", SasSetVoicePCM},
    {"sceSasCore", "__sceSasSetVolume", SasSetVolume},
    {"sceSasCore", "__sceSasSetPitch", SasSetPitch},
    {"sceSasCore", "__sceSasSetKeyOn", SasSetKeyOn},
    {"sceSasCore", "__sceSasSetKeyOff", SasSetKeyOff},
    {"sceSasCore", "__sceSasSetNoise", SasSetNoise},
    {"sceSasCore", "__sceSasSetSL", SasSetSL},
    {"sceSasCore", "__sceSasSetADSR", SasSetADSR},
    {"sceSasCore", "__sceSasSetADSRmode", SasSetADSRmode},
    {"sceSasCore", "__sceSasSetSimpleADSR", SasSetSimpleADSR},
    {"sceSasCore", "__sceSasGetEnvelopeHeight", SasGetEnvelopeHeight},
    {"sceSasCore", "__sceSasGetAllEnvelopeHeights", SasGetAllEnvelopeHeights},
    {"sceSasCore", "__sceSasGetOutputmode", SasGetOutputmode},
    {"sceSasCore", "__sceSasRevType", SasRevType},
    {"sceSasCore", "__sceSasRevParam", SasRevParam},
    {"sceSasCore", "__sceSasRevEVOL", SasRevEVOL},
    {"sceSasCore", "__sceSasRevVON", Zero},
};

}  // namespace

void hle_init_sas() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }


void hle_sas_sync(Ar& ar) { g_sas.sync(ar); }

}  // namespace psprt
