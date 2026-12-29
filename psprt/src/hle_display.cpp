// SPDX-License-Identifier: GPL-3.0-or-later
// sceDisplay, sceGe_user, sceCtrl, sceAudio.
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "psprt/ge.hpp"
#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

Machine& M(Cpu& c) { return c.m; }

// ---- sceDisplay ------------------------------------------------------------------------------------------------------------------
void sceDisplaySetMode(Cpu& c) {
  Machine& m = M(c);
  m.display.mode = ARG(0);
  m.display.width = ARG(1);
  m.display.height = ARG(2);
  RETV(0);
}
void sceDisplaySetFrameBuf(Cpu& c) {
  Machine& m = M(c);
  m.display.fb_addr = ARG(0);
  m.display.linesize = ARG(1);
  m.display.format = ARG(2);
  m.ge->note_display(ARG(0), ARG(1), ARG(2));
  RETV(0);
}
void sceDisplayGetFrameBuf(Cpu& c) {
  Machine& m = M(c);
  if (ARG(0)) m.wr32g(ARG(0), m.display.fb_addr);
  if (ARG(1)) m.wr32g(ARG(1), m.display.linesize);
  if (ARG(2)) m.wr32g(ARG(2), m.display.format);
  RETV(0);
}
void wait_vblank(Cpu& c, bool cb) {
  Machine& m = M(c);
  if (cb && !m.pending_callbacks.empty()) m.run_callbacks(m.cur);
  m.block(WaitKind::Vblank, 0, -1, cb, Cont::RetZero);
  RETV(0);
}
void sceDisplayWaitVblankStart(Cpu& c) { wait_vblank(c, false); }
void sceDisplayWaitVblankStartCB(Cpu& c) { wait_vblank(c, true); }
void sceDisplayGetVcount(Cpu& c) { RETV(static_cast<u32>(M(c).vcount)); }
void sceDisplayGetFramePerSec(Cpu& c) {
  const float f = 59.94005f;
  std::memcpy(&c.f[0], &f, 4);
  RETV(0);
}

// ---- sceGe_user ------------------------------------------------------------------------------------------------------------------
void sceGeEdramGetAddr(Cpu& c) { RETV(kVramBase); }
void sceGeListEnQueue(Cpu& c) { RETV(M(c).ge->enqueue(ARG(0), ARG(1), ARG(2), 0, false)); }
void sceGeListEnQueueHead(Cpu& c) { RETV(M(c).ge->enqueue(ARG(0), ARG(1), ARG(2), 0, true)); }
void sceGeListUpdateStallAddr(Cpu& c) { RETV(M(c).ge->update_stall(ARG(0), ARG(1))); }
void sceGeListSync(Cpu& c) { RETV(M(c).ge->list_status(ARG(0))); }
void sceGeDrawSync(Cpu& c) { RETV(0); }
void sceGeSetCallback(Cpu& c) {
  Machine& m = M(c);
  RETV(m.ge->set_callback(m.rd32g(ARG(0)), m.rd32g(ARG(0) + 4), m.rd32g(ARG(0) + 8), m.rd32g(ARG(0) + 12)));
}
// Lists run to completion or to their stall address when they are queued, so a break only drops the stalled ones; nothing is ever drawing.
void sceGeBreak(Cpu& c) {
  M(c).ge->cancel_all();
  RETV(0);
}
void sceGeContinue(Cpu& c) { RETV(0); }
void sceGeUnsetCallback(Cpu& c) { RETV(M(c).ge->unset_callback(ARG(0)) ? 0 : kErrInvalidArg); }

// ---- sceCtrl ---------------------------------------------------------------------------------------------------------------------
void ctrl_read(Cpu& c) {
  Machine& m = M(c);
  const u32 count = std::max<u32>(1, ARG(1));
  const u32 buttons = m.pad_buttons.load() | m.pad_script.load();
  for (u32 i = 0; i < count; ++i) {
    const u32 a = ARG(0) + 16 * i;
    m.wr32g(a, static_cast<u32>(m.now_us()));
    m.wr32g(a + 4, buttons);
    if (u8* p = m.host_ptr(a + 8, 8)) {
      p[0] = static_cast<u8>(m.pad_lx.load());
      p[1] = static_cast<u8>(m.pad_ly.load());
      std::memset(p + 2, 0, 6);
    }
  }
  RETV(count);
}
void sceCtrlSetSamplingMode(Cpu& c) { RETV(0); }

// ---- sceAudio --------------------------------------------------------------------------------------------------------------------
void sceAudioChReserve(Cpu& c) {
  Machine& m = M(c);
  int ch = static_cast<int>(ARG(0));
  if (ch < 0) {
    for (int i = 0; i < 8; ++i)
      if (!m.audio.ch[i].reserved) { ch = i; break; }
  }
  if (ch < 0 || ch >= 8 || m.audio.ch[ch].reserved) { RETV(kErrInvalidArg); return; }
  m.audio.ch[ch].reserved = true;
  m.audio.ch[ch].samples = ARG(1);
  m.audio.ch[ch].format = ARG(2);
  RETV(ch);
}
void sceAudioChRelease(Cpu& c) {
  Machine& m = M(c);
  if (ARG(0) < 8) m.audio.ch[ARG(0)] = Audio::Channel{};
  RETV(0);
}
void sceAudioChangeChannelConfig(Cpu& c) {
  Machine& m = M(c);
  if (ARG(0) < 8) m.audio.ch[ARG(0)].format = ARG(1);
  RETV(0);
}
void sceAudioSetChannelDataLen(Cpu& c) {
  Machine& m = M(c);
  if (ARG(0) < 8) m.audio.ch[ARG(0)].samples = ARG(1);
  RETV(0);
}
void sceAudioChangeChannelVolume(Cpu& c) {
  Machine& m = M(c);
  if (ARG(0) < 8) { m.audio.ch[ARG(0)].vol_l = static_cast<s32>(ARG(1)); m.audio.ch[ARG(0)].vol_r = static_cast<s32>(ARG(2)); }
  RETV(0);
}
void sceAudioGetChannelRestLength(Cpu& c) {
  Machine& m = M(c);
  if (ARG(0) >= 8) { RETV(kErrInvalidArg); return; }
  const auto& ch = m.audio.ch[ARG(0)];
  const u64 left = ch.busy_until > m.clock ? ch.busy_until - m.clock : 0;
  RETV(static_cast<u32>(left / m.opt.clock_per_us * 44100 / 1000000));
}

}  // namespace

void Machine::audio_output(Cpu& c, int chn, u32 buf, bool blocking, s32 vl, s32 vr) {
  Audio::Channel& ch = audio.ch[chn];
  const u64 dur = us_to_clock(static_cast<u64>(ch.samples) * 1000000ull / 44100ull);
  const bool stereo = (ch.format & 0x10) == 0;
  if (opt.audio_sink && buf) {
    prof::Scope stage(prof::kAudio);
    const u32 frames = ch.samples;
    if (const u8* p = host_ptr(buf, frames * (stereo ? 4 : 2))) {
      std::vector<s16> tmp(frames * 2);
      const s16* src = reinterpret_cast<const s16*>(p);
      for (u32 i = 0; i < frames; ++i) {
        tmp[2 * i] = src[stereo ? 2 * i : i];
        tmp[2 * i + 1] = src[stereo ? 2 * i + 1 : i];
      }
      opt.audio_sink(chn, tmp.data(), frames, vl, vr);
    }
  }
  if (blocking) {
    // one buffer may be queued while the previous plays: wait until at most one buffer's worth remains
    const u64 free_at = ch.busy_until > dur ? ch.busy_until - dur : 0;
    if (free_at > clock) block(WaitKind::Audio, static_cast<u32>(chn), static_cast<s64>((free_at - clock) / opt.clock_per_us) + 1, false, Cont::Audio, static_cast<u32>(chn), dur);
  }
  ch.busy_until = std::max(ch.busy_until, clock) + dur;
  (void)c;
}

namespace {

void sceAudioOutputBlocking(Cpu& c) {
  if (ARG(0) >= 8) { RETV(kErrInvalidArg); return; }
  M(c).audio_output(c, static_cast<int>(ARG(0)), ARG(2), true, static_cast<s32>(ARG(1)), static_cast<s32>(ARG(1)));
  RETV(0);
}
void sceAudioOutputPannedBlocking(Cpu& c) {
  if (ARG(0) >= 8) { RETV(kErrInvalidArg); return; }
  M(c).audio_output(c, static_cast<int>(ARG(0)), ARG(3), true, static_cast<s32>(ARG(1)), static_cast<s32>(ARG(2)));
  RETV(0);
}
void sceAudioOutputPanned(Cpu& c) {
  if (ARG(0) >= 8) { RETV(kErrInvalidArg); return; }
  M(c).audio_output(c, static_cast<int>(ARG(0)), ARG(3), false, static_cast<s32>(ARG(1)), static_cast<s32>(ARG(2)));
  RETV(0);
}

const HleEntry kTable[] = {
    {"sceDisplay", "sceDisplaySetMode", sceDisplaySetMode},
    {"sceDisplay", "sceDisplaySetFrameBuf", sceDisplaySetFrameBuf},
    {"sceDisplay", "sceDisplayGetFrameBuf", sceDisplayGetFrameBuf},
    {"sceDisplay", "sceDisplayWaitVblankStart", sceDisplayWaitVblankStart},
    {"sceDisplay", "sceDisplayWaitVblankStartCB", sceDisplayWaitVblankStartCB},
    {"sceDisplay", "sceDisplayGetVcount", sceDisplayGetVcount},
    {"sceDisplay", "sceDisplayGetFramePerSec", sceDisplayGetFramePerSec},
    {"sceGe_user", "sceGeEdramGetAddr", sceGeEdramGetAddr},
    {"sceGe_user", "sceGeListEnQueue", sceGeListEnQueue},
    {"sceGe_user", "sceGeListEnQueueHead", sceGeListEnQueueHead},
    {"sceGe_user", "sceGeListUpdateStallAddr", sceGeListUpdateStallAddr},
    {"sceGe_user", "sceGeListSync", sceGeListSync},
    {"sceGe_user", "sceGeDrawSync", sceGeDrawSync},
    {"sceGe_user", "sceGeSetCallback", sceGeSetCallback},
    {"sceGe_user", "sceGeUnsetCallback", sceGeUnsetCallback},
    {"sceGe_user", "sceGeBreak", sceGeBreak},
    {"sceGe_user", "sceGeContinue", sceGeContinue},
    {"sceCtrl", "sceCtrlSetSamplingMode", sceCtrlSetSamplingMode},
    {"sceCtrl", "sceCtrlReadBufferPositive", ctrl_read},
    {"sceCtrl", "sceCtrlPeekBufferPositive", ctrl_read},
    {"sceAudio", "sceAudioChReserve", sceAudioChReserve},
    {"sceAudio", "sceAudioChRelease", sceAudioChRelease},
    {"sceAudio", "sceAudioChangeChannelConfig", sceAudioChangeChannelConfig},
    {"sceAudio", "sceAudioSetChannelDataLen", sceAudioSetChannelDataLen},
    {"sceAudio", "sceAudioChangeChannelVolume", sceAudioChangeChannelVolume},
    {"sceAudio", "sceAudioGetChannelRestLength", sceAudioGetChannelRestLength},
    {"sceAudio", "sceAudioOutputBlocking", sceAudioOutputBlocking},
    {"sceAudio", "sceAudioOutputPannedBlocking", sceAudioOutputPannedBlocking},
    {"sceAudio", "sceAudioOutputPanned", sceAudioOutputPanned},
};

}  // namespace

void hle_init_display() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }

}  // namespace psprt
