// SPDX-License-Identifier: GPL-3.0-or-later
// HLE of sceUtilitySavedata*: the player's saves live in <ms-dir>/PSP/SAVEDATA/<gameName><saveName>/<fileName> on the host. The dialog
// answers at once (no menu): a list mode uses the first entry of the game's saveNameList that matches.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "kernel_internal.hpp"
#include "psprt/dispatch.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

namespace fs = std::filesystem;

constexpr u32 kErrLoadNoData = 0x80110306, kErrNoMemstick = 0x80110301, kErrSaveNoMs = 0x80110381;

struct Dialog {
  int status = 0;
  int updates = 0;
  u32 param = 0;
};
Dialog g_save;

std::string fixed(Cpu& c, u32 addr, u32 max) {
  std::string s;
  for (u32 i = 0; i < max; ++i) {
    const u32 ch = rd8(c, addr + i);
    if (!ch) break;
    s.push_back(static_cast<char>(ch));
  }
  return s;
}

fs::path save_dir(Cpu& c, u32 p, const std::string& save_name) {
  fs::path d = c.m->ms_dir;
  return d / "PSP" / "SAVEDATA" / (fixed(c, p + 0x3c, 13) + save_name);
}

std::vector<u8> read_all(const fs::path& f) {
  std::ifstream in(f, std::ios::binary);
  return std::vector<u8>((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

// Matches a name against the game's pattern: '?' stands for any character, '*' for any suffix.
bool matches(const std::string& pattern, const std::string& name) {
  for (size_t i = 0; i < pattern.size(); ++i) {
    if (pattern[i] == '*') return true;
    if (i >= name.size()) return false;
    if (pattern[i] != '?' && pattern[i] != name[i]) return false;
  }
  return pattern.size() == name.size();
}

std::vector<std::string> list_saves(Cpu& c, u32 p, const std::string& pattern) {
  std::vector<std::string> out;
  const fs::path root = fs::path(c.m->ms_dir) / "PSP" / "SAVEDATA";
  const std::string game = fixed(c, p + 0x3c, 13);
  std::error_code ec;
  if (!fs::exists(root, ec)) return out;
  for (const auto& e : fs::directory_iterator(root, ec)) {
    const std::string n = e.path().filename().string();
    if (n.compare(0, game.size(), game) != 0) continue;
    const std::string rest = n.substr(game.size());
    if (matches(pattern, rest)) out.push_back(rest);
  }
  std::sort(out.begin(), out.end());
  return out;
}

u32 run_savedata(Cpu& c, u32 p) {
  const u32 mode = rd32(c, p + 0x30);
  std::string save_name = fixed(c, p + 0x4c, 20);
  const u32 name_list = rd32(c, p + 0x60);
  const std::string file_name = fixed(c, p + 0x64, 13);
  const u32 data_buf = rd32(c, p + 0x74), data_buf_size = rd32(c, p + 0x78);
  if (std::getenv("PSPRT_TRACE_IO"))
    std::fprintf(stderr, "[savedata] mode %u game '%s' save '%s' file '%s' buf %08x size %u\n", mode, fixed(c, p + 0x3c, 13).c_str(), save_name.c_str(), file_name.c_str(), data_buf, data_buf_size);
  if (c.m->ms_dir.empty()) return kErrNoMemstick;
  // List modes: the game offers the names in saveNameList; take the first that exists (load) or the first (save).
  std::vector<std::string> candidates;
  if (name_list) {
    for (u32 i = 0; i < 99; ++i) {
      const std::string n = fixed(c, name_list + 20 * i, 20);
      if (n.empty()) break;
      candidates.push_back(n);
    }
  }
  const auto exists = [&](const std::string& n) { return fs::exists(save_dir(c, p, n) / file_name); };
  switch (mode) {
    case 0: case 2: case 4: case 16: case 15: {  // load
      if (mode == 4 || mode == 2 || mode == 0) {
        if (mode == 4) {
          for (const auto& n : candidates)
            if (exists(n)) {
              save_name = n;
              break;
            }
        }
      }
      const fs::path f = save_dir(c, p, save_name) / file_name;
      if (!fs::exists(f)) return kErrLoadNoData;
      const std::vector<u8> d = read_all(f);
      const u32 n = static_cast<u32>(std::min<size_t>(d.size(), data_buf_size));
      if (u8* dst = guest_ptr(c, data_buf, n)) std::memcpy(dst, d.data(), n);
      wr32(c, p + 0x7c, n);  // dataSize
      return 0;
    }
    case 1: case 3: case 5: case 17: case 18: case 14: case 13: {  // save
      if (mode == 5 && !candidates.empty()) save_name = candidates[0];
      const fs::path dir = save_dir(c, p, save_name);
      std::error_code ec;
      fs::create_directories(dir, ec);
      u32 size = rd32(c, p + 0x7c);
      if (size > data_buf_size) size = data_buf_size;
      std::ofstream out(dir / file_name, std::ios::binary);
      if (const u8* src = guest_ptr(c, data_buf, size)) out.write(reinterpret_cast<const char*>(src), size);
      // PARAM.SFO is a binary container; the host side keeps just the three strings of the game's sfoParam.
      std::ofstream sfo(dir / "PARAM.TXT");
      sfo << fixed(c, p + 0x80, 0x80) << "\n" << fixed(c, p + 0x100, 0x80) << "\n" << fixed(c, p + 0x180, 0x400) << "\n";
      return out ? 0 : kErrSaveNoMs;
    }
    case 8: case 22: {  // sizes: report plenty of free space
      const u32 ms_free = rd32(c, p + 0x5d0);
      if (ms_free) {
        wr32(c, ms_free + 0, 32768);        // cluster size
        wr32(c, ms_free + 4, 0x10000);      // free clusters
        wr32(c, ms_free + 8, 0x200000);     // free KB
        std::memcpy(guest_ptr(c, ms_free + 12, 8), "2 GB    ", 8);
      }
      return 0;
    }
    case 11: {  // list of saves: SceUtilitySavedataIdListInfo {maxCount, resultCount, entries*}; entry = 4 + 3*16 + 20 bytes
      const u32 info = rd32(c, p + 0x5f4);
      if (!info) return 0;
      const auto names = list_saves(c, p, save_name);
      const u32 max = rd32(c, info), entries = rd32(c, info + 8);
      u32 n = 0;
      for (const auto& s : names) {
        if (n >= max) break;
        const u32 e = entries + 72 * n;
        if (!guest_ptr(c, e, 72)) break;
        std::memset(guest_ptr(c, e, 72), 0, 72);
        wr32(c, e, 0x21ff);
        std::memcpy(guest_ptr(c, e + 52, 20), s.c_str(), std::min<size_t>(s.size(), 19));
        ++n;
      }
      wr32(c, info + 4, n);
      return 0;
    }
    case 7: case 9: case 10: case 21: case 6: {  // delete
      std::error_code ec;
      fs::remove_all(save_dir(c, p, save_name), ec);
      return 0;
    }
    default:
      std::fprintf(stderr, "psprt: savedata mode %u is not supported, answering success\n", mode);
      return 0;
  }
}

void SavedataInitStart(Cpu& c) {
  g_save = Dialog{};
  g_save.status = 1;
  g_save.param = arg(c, 0);
  ret(c, 0);
}
void SavedataUpdate(Cpu& c) {
  if (g_save.status == 2 && ++g_save.updates >= 2) {
    const u32 r = run_savedata(c, g_save.param);
    wr32(c, g_save.param + 0x1c, r);
    g_save.status = 3;
  }
  ret(c, 0);
}
void SavedataGetStatus(Cpu& c) {
  const int s = g_save.status;
  if (s == 1) g_save.status = 2;
  else if (s == 4) g_save.status = 0;
  ret(c, static_cast<u32>(s));
}
void SavedataShutdownStart(Cpu& c) {
  if (g_save.status == 3) g_save.status = 4;
  ret(c, 0);
}

}  // namespace

void register_hle_savedata() {
  register_hle("sceUtilitySavedataInitStart", SavedataInitStart);
  register_hle("sceUtilitySavedataUpdate", SavedataUpdate);
  register_hle("sceUtilitySavedataGetStatus", SavedataGetStatus);
  register_hle("sceUtilitySavedataShutdownStart", SavedataShutdownStart);
}

}  // namespace psprt
