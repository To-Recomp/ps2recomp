// SPDX-License-Identifier: GPL-3.0-or-later
// sceUtility (message dialog, save data).
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <vector>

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
// "?" in the game's pattern matches any character, "*" any suffix; used by the LIST mode.
bool name_matches(const std::string& pattern, const std::string& name) {
  for (size_t k = 0; k < pattern.size(); ++k) {
    if (pattern[k] == '*') return true;
    if (k >= name.size()) return false;
    if (pattern[k] != '?' && pattern[k] != name[k]) return false;
  }
  return pattern.size() == name.size();
}

std::vector<std::string> list_saves(Machine& m, u32 p, const std::string& pattern) {
  std::vector<std::string> out;
  const std::string game = m.cstr(p + 0x3c, 13);
  std::error_code ec;
  const fs::path root = fs::path(m.opt.ms_root) / "PSP" / "SAVEDATA";
  if (!fs::exists(root, ec)) return out;
  for (const auto& e : fs::directory_iterator(root, ec)) {
    const std::string n = e.path().filename().string();
    if (n.compare(0, game.size(), game) == 0 && name_matches(pattern, n.substr(game.size()))) out.push_back(n.substr(game.size()));
  }
  std::sort(out.begin(), out.end());
  return out;
}

// SceUtilitySavedataParam (0x600 bytes): mode 0x30, gameName 0x3c, saveName 0x4c (20), saveNameList 0x60, fileName 0x64, dataBuf 0x74, dataBufSize 0x78,
// dataSize 0x7c, sfoParam 0x80 (title 0x80, savedata title 0x80, detail 0x400), msFree 0x5d0, idList 0x5f4.
// Modes: 0 AUTOLOAD, 1 AUTOSAVE, 2 LOAD, 3 SAVE, 4 LISTLOAD, 5 LISTSAVE, 6 LISTDELETE, 7 DELETE, 8 SIZES, 9 AUTODELETE, 10 SINGLEDELETE, 11 LIST,
// 15/16 READ(SECURE), 17/18 WRITE(SECURE), 21 DELETEDATA, 22 GETSIZE.
void save_finish(Machine& m, u32 p) {
  const u32 mode = m.rd32g(p + 0x30);
  u32 result = 0;
  const std::string file = m.cstr(p + 0x64, 13);
  std::string name = m.cstr(p + 0x4c, 20);
  const u32 list = m.rd32g(p + 0x60);
  const u32 buf = m.rd32g(p + 0x74), buf_size = m.rd32g(p + 0x78);
  if (m.opt.ms_root.empty()) {
    m.wr32g(p + 0x1c, static_cast<u32>(0x80110001));  // memory stick not inserted
    return;
  }
  std::vector<std::string> candidates;  // the names the game offers in the list modes
  for (u32 k = 0; list && k < 99; ++k) {
    const std::string n = m.cstr(list + 20 * k, 20);
    if (n.empty()) break;
    candidates.push_back(n);
  }
  auto dir_of = [&](const std::string& n) { return m.opt.ms_root + "/PSP/SAVEDATA/" + m.cstr(p + 0x3c, 13) + n; };
  switch (mode) {
    case 0: case 2: case 4: case 15: case 16: {  // loads (LISTLOAD takes the first offered save that exists)
      if (mode == 4)
        for (const auto& n : candidates)
          if (fs::exists(dir_of(n) + "/" + file)) { name = n; break; }
      std::FILE* f = std::fopen((dir_of(name) + "/" + file).c_str(), "rb");
      if (!f) { result = kSaveNoData; break; }
      u8* dst = m.host_ptr(buf, buf_size);
      size_t n = 0;
      if (dst) n = std::fread(dst, 1, buf_size, f);
      std::fclose(f);
      m.wr32g(p + 0x7c, static_cast<u32>(n));
      break;
    }
    case 1: case 3: case 5: case 17: case 18: {  // saves (LISTSAVE: the first offered name)
      if (mode == 5 && !candidates.empty()) name = candidates[0];
      std::error_code ec;
      fs::create_directories(dir_of(name), ec);
      std::FILE* f = std::fopen((dir_of(name) + "/" + file).c_str(), "wb");
      if (!f) { result = 0x80110307u; break; }
      const u32 size = m.rd32g(p + 0x7c);
      if (const u8* src = m.host_ptr(buf, std::min(size, buf_size))) std::fwrite(src, 1, std::min(size, buf_size), f);
      std::fclose(f);
      // PARAM.SFO is a binary container: keep the three strings of sfoParam next to the data (the player's own listing of its saves).
      std::FILE* t = std::fopen((dir_of(name) + "/PARAM.TXT").c_str(), "wb");
      if (t) {
        std::fprintf(t, "%s\n%s\n%s\n", m.cstr(p + 0x80, 0x80).c_str(), m.cstr(p + 0x100, 0x80).c_str(), m.cstr(p + 0x180, 0x400).c_str());
        std::fclose(t);
      }
      break;
    }
    case 8: case 22: {  // sizes: report plenty of free space on the memory stick
      const u32 ms_free = m.rd32g(p + 0x5d0);
      if (ms_free) {
        m.wr32g(ms_free + 0, 32768);     // cluster size
        m.wr32g(ms_free + 4, 0x10000);   // free clusters
        m.wr32g(ms_free + 8, 0x200000);  // free KB
        if (u8* t = m.host_ptr(ms_free + 12, 8)) std::memcpy(t, "2 GB    ", 8);
      }
      break;
    }
    case 11: {  // LIST: SceUtilitySavedataIdListInfo {maxCount, resultCount, entries*}, entry = 72 bytes (mode, 3 dates, name at +52)
      const u32 info = m.rd32g(p + 0x5f4);
      if (!info) break;
      const auto names = list_saves(m, p, name);
      const u32 max = m.rd32g(info), entries = m.rd32g(info + 8);
      u32 count = 0;
      for (const auto& n : names) {
        if (count >= max) break;
        u8* e = m.host_ptr(entries + 72 * count, 72);
        if (!e) break;
        std::memset(e, 0, 72);
        const u32 st_mode = 0x21ff;
        std::memcpy(e, &st_mode, 4);
        std::memcpy(e + 52, n.c_str(), std::min<size_t>(n.size(), 19));
        ++count;
      }
      m.wr32g(info + 4, count);
      break;
    }
    case 6: case 7: case 9: case 10: case 21: {  // deletes
      std::error_code ec;
      fs::remove_all(dir_of(name), ec);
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


void hle_misc_sync(Ar& ar) { ar(g_msg)(g_save); }

}  // namespace psprt
