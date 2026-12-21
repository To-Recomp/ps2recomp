// SPDX-License-Identifier: GPL-3.0-or-later
// HLE of sceDisplay, sceCtrl, sceAudio, sceGe_user (until the GE lands: lists complete at once, nothing is drawn), sceUtility, power, impose
// and the media libraries (sceAtrac3plus, sceMpeg, sceSasCore: not yet implemented, they answer with errors the game can live with).
#include <cstdio>
#include <cstdlib>

#include "kernel_internal.hpp"
#include "psprt/dispatch.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

void Zero(Cpu& c) { ret(c, 0); }

// ---- Display --------------------------------------------------------------------------------------------------------------------------
void DisplaySetMode(Cpu& c) {
  c.m->display_mode = static_cast<int>(arg(c, 0));
  c.m->display_w = static_cast<int>(arg(c, 1));
  c.m->display_h = static_cast<int>(arg(c, 2));
  ret(c, 0);
}
void DisplaySetFrameBuf(Cpu& c) {
  c.m->fb_addr = arg(c, 0);
  c.m->fb_stride = arg(c, 1);
  c.m->fb_format = arg(c, 2);
  ret(c, 0);
}
void DisplayGetFrameBuf(Cpu& c) {
  if (arg(c, 0)) wr32(c, arg(c, 0), c.m->fb_addr);
  if (arg(c, 1)) wr32(c, arg(c, 1), c.m->fb_stride);
  if (arg(c, 2)) wr32(c, arg(c, 2), c.m->fb_format);
  ret(c, 0);
}
void DisplayGetVcount(Cpu& c) { ret(c, static_cast<u32>(c.m->vcount)); }
void DisplayWaitVblankStartCB(Cpu& c) {
  wait_vblank(c);
  ret(c, 0);
}
void DisplayGetCurrentHcount(Cpu& c) { ret(c, static_cast<u32>((g_cycles / 222 * 10) % 100000)); }

// ---- Controller -----------------------------------------------------------------------------------------------------------------------
u64 g_last_ctrl_vcount = ~0ull;
void CtrlReadBufferPositive(Cpu& c) {
  if (g_last_ctrl_vcount == c.m->vcount) wait_vblank(c);  // one new sample per frame
  g_last_ctrl_vcount = c.m->vcount;
  const u32 buf = arg(c, 0), count = arg(c, 1);
  for (u32 i = 0; i < count && i < 1; ++i) {
    const u32 at = buf + 16 * i;
    wr32(c, at, static_cast<u32>(system_time_us()));
    wr32(c, at + 4, c.m->pad_buttons);
    wr8(c, at + 8, c.m->pad_lx);
    wr8(c, at + 9, c.m->pad_ly);
    for (u32 k = 10; k < 16; ++k) wr8(c, at + k, 0);
  }
  ret(c, count ? 1 : 0);
}

// ---- Audio ----------------------------------------------------------------------------------------------------------------------------
u32 g_audio_len[8] = {};
void AudioChReserve(Cpu& c) {
  int ch = static_cast<int>(arg(c, 0));
  if (ch < 0) ch = 0;
  g_audio_len[ch & 7] = arg(c, 1);
  ret(c, static_cast<u32>(ch));
}
void AudioOutput(Cpu& c) {  // the call takes as long as the samples take to play
  const u32 len = g_audio_len[arg(c, 0) & 7] ? g_audio_len[arg(c, 0) & 7] : 1024;
  block_current(c, WaitType::Delay, 0, true, static_cast<u64>(len) * 1000000 / 44100);
  ret(c, 0);
}
void AudioGetChannelRestLength(Cpu& c) { ret(c, 0); }
void AudioSetChannelDataLen(Cpu& c) {
  g_audio_len[arg(c, 0) & 7] = arg(c, 1);
  ret(c, 0);
}

// ---- Graphics engine ------------------------------------------------------------------------------------------------------------------
int g_list_id = 1;
void GeEdramGetAddr(Cpu& c) { ret(c, kVramBase); }
void GeListEnQueue(Cpu& c) { ret(c, static_cast<u32>(g_list_id++)); }
void GeSetCallback(Cpu& c) { ret(c, 1); }

// ---- Utility --------------------------------------------------------------------------------------------------------------------------
void UtilityGetSystemParamInt(Cpu& c) {
  // 1 nickname-less defaults: language English (1), button assignment: circle = enter (0)
  const u32 id = arg(c, 0);
  u32 v = 0;
  if (id == 8) v = 1;       // PSP_SYSTEMPARAM_ID_INT_LANGUAGE: English
  if (id == 9) v = 0;       // BUTTON_PREFERENCE: circle is the enter button (0 = circle, 1 = cross)
  if (arg(c, 1)) wr32(c, arg(c, 1), v);
  ret(c, 0);
}

// ---- Media libraries: not available yet ---------------------------------------------------------------------------------------------
void ErrorNotSupported(Cpu& c) { ret(c, 0x80630002); }

}  // namespace

void register_hle_system() {
  register_hle("sceDisplaySetMode", DisplaySetMode);
  register_hle("sceDisplaySetFrameBuf", DisplaySetFrameBuf);
  register_hle("sceDisplayGetFrameBuf", DisplayGetFrameBuf);
  register_hle("sceDisplayGetVcount", DisplayGetVcount);
  register_hle("sceDisplayWaitVblankStartCB", DisplayWaitVblankStartCB);
  register_hle("sceDisplayGetCurrentHcount", DisplayGetCurrentHcount);
  register_hle("sceCtrlSetSamplingMode", Zero);
  register_hle("sceCtrlReadBufferPositive", CtrlReadBufferPositive);
  register_hle("sceAudioChReserve", AudioChReserve);
  register_hle("sceAudioChRelease", Zero);
  register_hle("sceAudioOutputBlocking", AudioOutput);
  register_hle("sceAudioOutputPanned", Zero);
  register_hle("sceAudioOutputPannedBlocking", AudioOutput);
  register_hle("sceAudioGetChannelRestLength", AudioGetChannelRestLength);
  register_hle("sceAudioSetChannelDataLen", AudioSetChannelDataLen);
  register_hle("sceAudioChangeChannelConfig", Zero);
  register_hle("sceAudioChangeChannelVolume", Zero);
  register_hle("sceGeEdramGetAddr", GeEdramGetAddr);
  register_hle("sceGeListEnQueue", GeListEnQueue);
  register_hle("sceGeListEnQueueHead", GeListEnQueue);
  register_hle("sceGeListUpdateStallAddr", Zero);
  register_hle("sceGeListSync", Zero);
  register_hle("sceGeDrawSync", Zero);
  register_hle("sceGeBreak", Zero);
  register_hle("sceGeContinue", Zero);
  register_hle("sceGeSetCallback", GeSetCallback);
  register_hle("sceGeUnsetCallback", Zero);
  register_hle("sceUtilityGetSystemParamInt", UtilityGetSystemParamInt);
  register_hle("sceKernelPowerLock", Zero);
  register_hle("sceKernelPowerUnlock", Zero);
  register_hle("sceKernelPowerTick", Zero);
  register_hle("sceImposeGetBatteryIconStatus", Zero);
  (void)ErrorNotSupported;
}

}  // namespace psprt
