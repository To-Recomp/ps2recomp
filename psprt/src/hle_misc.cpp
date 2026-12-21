// SPDX-License-Identifier: GPL-3.0-or-later
// sceUtility (message dialog, save data), sceSasCore, sceAtrac3plus, sceMpeg.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>

#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

Machine& M(Cpu& c) { return c.m; }
namespace fs = std::filesystem;
void zero(Cpu& c) { RETV(0); }

// ---- sceUtility: dialogs are modal screens the game polls: INIT_START, then GetStatus / Update every frame until the status is QUIT (3), then
// ShutdownStart and GetStatus until NONE. Both kinds finish on their own (a message dialog answers "yes"; save data runs its operation at once).
struct Dialog {
  int status = 0;  // 0 none, 1 init, 2 visible, 3 quit, 4 finished
  int updates = 0;
  u32 params = 0;
};
Dialog g_msg, g_save;

int step_status(Dialog& d) {  // the value GetStatus reports; the dialog moves on by itself
  const int s = d.status;
  if (d.status == 1) d.status = 2;
  else if (d.status == 4) d.status = 0;
  return s;
}
void dialog_update(Dialog& d, Machine& m, void (*finish)(Machine&, u32)) {
  if (d.status == 2 && ++d.updates >= 2) {
    finish(m, d.params);
    d.status = 3;
  }
}
void msg_finish(Machine& m, u32 params) {
  m.wr32g(params + 0x1c, 0);        // result
  m.wr32g(params + 0x240, 1);       // buttonPressed: YES / OK
}
void sceUtilityMsgDialogInitStart(Cpu& c) { g_msg = Dialog{1, 0, ARG(0)}; RETV(0); }
void sceUtilityMsgDialogGetStatus(Cpu& c) { RETV(step_status(g_msg)); }
void sceUtilityMsgDialogUpdate(Cpu& c) { dialog_update(g_msg, M(c), msg_finish); RETV(0); }
void sceUtilityMsgDialogShutdownStart(Cpu& c) { g_msg.status = 4; RETV(0); }

constexpr u32 kSaveNoData = 0x80110306u;
std::string save_dir(Machine& m, u32 p) {
  std::string game = m.cstr(p + 0x3c, 13), name = m.cstr(p + 0x4c, 20);
  return m.opt.ms_root + "/PSP/SAVEDATA/" + game + name;
}
void save_finish(Machine& m, u32 p) {
  const u32 mode = m.rd32g(p + 0x30);
  u32 result = 0;
  const std::string file = m.cstr(p + 0x64, 13);
  const u32 buf = m.rd32g(p + 0x74), buf_size = m.rd32g(p + 0x78);
  if (m.opt.ms_root.empty()) {
    m.wr32g(p + 0x1c, static_cast<u32>(0x80110001));  // memory stick not inserted
    return;
  }
  const std::string dir = save_dir(m, p);
  switch (mode) {
    case 0: case 2: {  // AUTOLOAD, LOAD
      std::FILE* f = std::fopen((dir + "/" + file).c_str(), "rb");
      if (!f) { result = kSaveNoData; break; }
      u8* dst = m.host_ptr(buf, buf_size);
      size_t n = 0;
      if (dst) n = std::fread(dst, 1, buf_size, f);
      std::fclose(f);
      m.wr32g(p + 0x7c, static_cast<u32>(n));
      break;
    }
    case 1: case 3: {  // AUTOSAVE, SAVE
      std::error_code ec;
      fs::create_directories(dir, ec);
      std::FILE* f = std::fopen((dir + "/" + file).c_str(), "wb");
      if (!f) { result = 0x80110307u; break; }
      const u32 size = m.rd32g(p + 0x7c);
      if (const u8* src = m.host_ptr(buf, std::min(size, buf_size))) std::fwrite(src, 1, std::min(size, buf_size), f);
      std::fclose(f);
      break;
    }
    default:
      m.unimplemented("sceUtilitySavedata mode " + std::to_string(mode));
      break;
  }
  m.wr32g(p + 0x1c, result);
}
void sceUtilitySavedataInitStart(Cpu& c) { g_save = Dialog{1, 0, ARG(0)}; RETV(0); }
void sceUtilitySavedataGetStatus(Cpu& c) { RETV(step_status(g_save)); }
void sceUtilitySavedataUpdate(Cpu& c) { dialog_update(g_save, M(c), save_finish); RETV(0); }
void sceUtilitySavedataShutdownStart(Cpu& c) { g_save.status = 4; RETV(0); }

// ---- sceSasCore (sound effect engine): bookkeeping only for now; the mixed output is silence.
u32 g_sas_grain = 256;
void sas_init(Cpu& c) { g_sas_grain = ARG(1) ? ARG(1) : 256; RETV(0); }
void sas_core(Cpu& c) {
  Machine& m = M(c);
  if (u8* p = m.host_ptr(ARG(1), g_sas_grain * 4)) std::memset(p, 0, g_sas_grain * 4);
  RETV(0);
}
void sas_endflag(Cpu& c) { RETV(0xffffffffu); }

// ---- sceAtrac3plus: the container is parsed so that the decoder's counters are right; the decoded audio is silence.
struct Atrac {
  bool used = false;
  u32 buf = 0, size = 0, channels = 2, block_align = 0, data_off = 0, data_size = 0, total_samples = 0, decoded = 0, loops = 0;
  u32 loop_start = 0, loop_end = 0;
};
Atrac g_atrac[6];
void sceAtracSetDataAndGetID(Cpu& c) {
  Machine& m = M(c);
  const u8* p = m.host_ptr(ARG(0), std::min<u32>(ARG(1), 4096));
  if (!p || ARG(1) < 44 || std::memcmp(p, "RIFF", 4) != 0) { RETV(0x80630002u); return; }
  Atrac a;
  a.buf = ARG(0);
  a.size = ARG(1);
  u32 off = 12;
  const u32 lim = std::min<u32>(ARG(1), 4096);
  while (off + 8 <= lim) {
    u32 sz;
    std::memcpy(&sz, p + off + 4, 4);
    if (!std::memcmp(p + off, "fmt ", 4)) {
      u16 ch, ba;
      std::memcpy(&ch, p + off + 10, 2);
      std::memcpy(&ba, p + off + 20, 2);
      a.channels = ch;
      a.block_align = ba;
    } else if (!std::memcmp(p + off, "fact", 4)) {
      std::memcpy(&a.total_samples, p + off + 8, 4);
    } else if (!std::memcmp(p + off, "data", 4)) {
      a.data_off = off + 8;
      a.data_size = sz;
      break;
    }
    off += 8 + sz + (sz & 1);
  }
  if (!a.data_off) { RETV(0x80630002u); return; }
  for (int i = 0; i < 6; ++i) {
    if (!g_atrac[i].used) {
      a.used = true;
      g_atrac[i] = a;
      RETV(i);
      return;
    }
  }
  RETV(0x80630001u);
}
Atrac* atrac_of(Cpu& c, u32 id) { return id < 6 && g_atrac[id].used ? &g_atrac[id] : nullptr; }
void sceAtracReleaseAtracID(Cpu& c) { if (Atrac* a = atrac_of(c, ARG(0))) a->used = false; RETV(0); }
void sceAtracDecodeData(Cpu& c) {
  Machine& m = M(c);
  Atrac* a = atrac_of(c, ARG(0));
  if (!a) { RETV(0x80630005u); return; }
  const u32 per = 2048;
  const u32 n = std::min(per, a->total_samples > a->decoded ? a->total_samples - a->decoded : 0);
  if (ARG(1)) { if (u8* p = m.host_ptr(ARG(1), per * a->channels * 2)) std::memset(p, 0, per * a->channels * 2); }
  a->decoded += n;
  const bool end = a->decoded >= a->total_samples;
  if (ARG(2)) m.wr32g(ARG(2), n);
  if (ARG(3)) m.wr32g(ARG(3), end ? 1 : 0);
  if (ARG(4)) m.wr32g(ARG(4), static_cast<u32>(-1));  // all data is in memory
  RETV(0);
}
void sceAtracGetRemainFrame(Cpu& c) { if (ARG(1)) M(c).wr32g(ARG(1), static_cast<u32>(-1)); RETV(0); }
void sceAtracGetStreamDataInfo(Cpu& c) {
  Machine& m = M(c);
  Atrac* a = atrac_of(c, ARG(0));
  if (!a) { RETV(0x80630005u); return; }
  if (ARG(1)) m.wr32g(ARG(1), a->buf + a->size);
  if (ARG(2)) m.wr32g(ARG(2), 0);
  if (ARG(3)) m.wr32g(ARG(3), a->size);
  RETV(0);
}
void sceAtracGetSoundSample(Cpu& c) {
  Machine& m = M(c);
  Atrac* a = atrac_of(c, ARG(0));
  if (!a) { RETV(0x80630005u); return; }
  if (ARG(1)) m.wr32g(ARG(1), a->total_samples);
  if (ARG(2)) m.wr32g(ARG(2), a->loop_start);
  if (ARG(3)) m.wr32g(ARG(3), a->loop_end ? a->loop_end : a->total_samples);
  RETV(0);
}
void sceAtracGetNextDecodePosition(Cpu& c) {
  Atrac* a = atrac_of(c, ARG(0));
  if (!a) { RETV(0x80630005u); return; }
  if (ARG(1)) M(c).wr32g(ARG(1), a->decoded);
  RETV(0);
}
void sceAtracSetLoopNum(Cpu& c) { if (Atrac* a = atrac_of(c, ARG(0))) a->loops = ARG(1); RETV(0); }
void sceAtracGetInternalErrorInfo(Cpu& c) { if (ARG(1)) M(c).wr32g(ARG(1), 0); RETV(0); }
void sceAtracGetSecondBufferInfo(Cpu& c) {
  if (ARG(1)) M(c).wr32g(ARG(1), 0);
  if (ARG(2)) M(c).wr32g(ARG(2), 0);
  RETV(static_cast<u32>(0x80630022));  // no second buffer needed
}

const HleEntry kTable[] = {
    {"sceUtility", "sceUtilityMsgDialogInitStart", sceUtilityMsgDialogInitStart},
    {"sceUtility", "sceUtilityMsgDialogGetStatus", sceUtilityMsgDialogGetStatus},
    {"sceUtility", "sceUtilityMsgDialogUpdate", sceUtilityMsgDialogUpdate},
    {"sceUtility", "sceUtilityMsgDialogShutdownStart", sceUtilityMsgDialogShutdownStart},
    {"sceUtility", "sceUtilitySavedataInitStart", sceUtilitySavedataInitStart},
    {"sceUtility", "sceUtilitySavedataGetStatus", sceUtilitySavedataGetStatus},
    {"sceUtility", "sceUtilitySavedataUpdate", sceUtilitySavedataUpdate},
    {"sceUtility", "sceUtilitySavedataShutdownStart", sceUtilitySavedataShutdownStart},
    {"sceSasCore", "__sceSasInit", sas_init},
    {"sceSasCore", "__sceSasCore", sas_core},
    {"sceSasCore", "__sceSasCoreWithMix", sas_core},
    {"sceSasCore", "__sceSasGetEndFlag", sas_endflag},
    {"sceSasCore", "__sceSasGetPauseFlag", zero},
    {"sceSasCore", "__sceSasGetEnvelopeHeight", zero},
    {"sceSasCore", "__sceSasSetVoice", zero},
    {"sceSasCore", "__sceSasSetPitch", zero},
    {"sceSasCore", "__sceSasSetVolume", zero},
    {"sceSasCore", "__sceSasSetADSR", zero},
    {"sceSasCore", "__sceSasSetADSRmode", zero},
    {"sceSasCore", "__sceSasSetSimpleADSR", zero},
    {"sceSasCore", "__sceSasSetKeyOn", zero},
    {"sceSasCore", "__sceSasSetKeyOff", zero},
    {"sceSasCore", "__sceSasSetPause", zero},
    {"sceSasCore", "__sceSasSetNoise", zero},
    {"sceSasCore", "__sceSasSetSL", zero},
    {"sceSasCore", "__sceSasRevType", zero},
    {"sceSasCore", "__sceSasRevParam", zero},
    {"sceSasCore", "__sceSasRevEVOL", zero},
    {"sceSasCore", "__sceSasRevVON", zero},
    {"sceAtrac3plus", "sceAtracSetDataAndGetID", sceAtracSetDataAndGetID},
    {"sceAtrac3plus", "sceAtracReleaseAtracID", sceAtracReleaseAtracID},
    {"sceAtrac3plus", "sceAtracDecodeData", sceAtracDecodeData},
    {"sceAtrac3plus", "sceAtracGetRemainFrame", sceAtracGetRemainFrame},
    {"sceAtrac3plus", "sceAtracGetStreamDataInfo", sceAtracGetStreamDataInfo},
    {"sceAtrac3plus", "sceAtracAddStreamData", zero},
    {"sceAtrac3plus", "sceAtracGetSoundSample", sceAtracGetSoundSample},
    {"sceAtrac3plus", "sceAtracGetNextDecodePosition", sceAtracGetNextDecodePosition},
    {"sceAtrac3plus", "sceAtracSetLoopNum", sceAtracSetLoopNum},
    {"sceAtrac3plus", "sceAtracGetInternalErrorInfo", sceAtracGetInternalErrorInfo},
    {"sceAtrac3plus", "sceAtracGetSecondBufferInfo", sceAtracGetSecondBufferInfo},
    {"sceAtrac3plus", "sceAtracSetSecondBuffer", zero},
};

}  // namespace

void hle_init_misc() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }

}  // namespace psprt
