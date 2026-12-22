// SPDX-License-Identifier: GPL-3.0-or-later
// sceUtility (message dialog, save data).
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

const HleEntry kTable[] = {
    {"sceUtility", "sceUtilityMsgDialogInitStart", sceUtilityMsgDialogInitStart},
    {"sceUtility", "sceUtilityMsgDialogGetStatus", sceUtilityMsgDialogGetStatus},
    {"sceUtility", "sceUtilityMsgDialogUpdate", sceUtilityMsgDialogUpdate},
    {"sceUtility", "sceUtilityMsgDialogShutdownStart", sceUtilityMsgDialogShutdownStart},
    {"sceUtility", "sceUtilitySavedataInitStart", sceUtilitySavedataInitStart},
    {"sceUtility", "sceUtilitySavedataGetStatus", sceUtilitySavedataGetStatus},
    {"sceUtility", "sceUtilitySavedataUpdate", sceUtilitySavedataUpdate},
    {"sceUtility", "sceUtilitySavedataShutdownStart", sceUtilitySavedataShutdownStart},
};

}  // namespace

void hle_init_misc() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }

}  // namespace psprt
