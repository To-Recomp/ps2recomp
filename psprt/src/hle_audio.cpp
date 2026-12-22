// SPDX-License-Identifier: GPL-3.0-or-later
// sceAudio entry points the basic table (hle_display.cpp) does not cover. The buffers themselves reach the host through Machine::audio_output
// and Options::audio_sink; AudioStream (audio_mixer.cpp) turns that into one stereo stream.
#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

Machine& M(Cpu& c) { return c.m; }

// sceAudioOutput(channel, volume, buf): like the blocking one, but it fails instead of waiting when the channel still plays.
void sceAudioOutput(Cpu& c) {
  Machine& m = M(c);
  if (ARG(0) >= 8) { RETV(kErrInvalidArg); return; }
  const Audio::Channel& ch = m.audio.ch[ARG(0)];
  if (ch.busy_until > m.clock + m.us_to_clock(static_cast<u64>(ch.samples) * 1000000ull / 44100ull)) { RETV(0x80260002u); return; }  // busy
  m.audio_output(c, static_cast<int>(ARG(0)), ARG(2), false, static_cast<s32>(ARG(1)), static_cast<s32>(ARG(1)));
  RETV(0);
}

const HleEntry kTable[] = {
    {"sceAudio", "sceAudioOutput", sceAudioOutput},
};

}  // namespace

void hle_init_audio() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }

}  // namespace psprt
