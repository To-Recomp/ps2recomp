// SPDX-License-Identifier: GPL-3.0-or-later
// sceUtilitySavedata on a host directory: the game's modes (save, load, list load, sizes, list, delete) driven through the dialog state machine.
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

#include "test_util.hpp"

using namespace psprt;
namespace fs = std::filesystem;

namespace {

constexpr u32 kParam = 0x08b00000, kData = 0x08b01000, kList = 0x08b02000, kIds = 0x08b03000, kIdEntries = 0x08b03100, kFree = 0x08b04000;

// Runs one savedata dialog the way a game does: InitStart, then GetStatus/Update until QUIT, then ShutdownStart.
u32 run(Env& e, u32 mode) {
  e.m.wr32g(kParam + 0x30, mode);
  e.hle("sceUtility", "sceUtilitySavedataInitStart", {kParam});
  for (int i = 0; i < 20; ++i) {
    const u32 s = e.hle("sceUtility", "sceUtilitySavedataGetStatus", {});
    if (s == 3) break;
    e.hle("sceUtility", "sceUtilitySavedataUpdate", {1});
  }
  e.hle("sceUtility", "sceUtilitySavedataShutdownStart", {});
  e.hle("sceUtility", "sceUtilitySavedataGetStatus", {});  // 4 -> none
  e.hle("sceUtility", "sceUtilitySavedataGetStatus", {});
  return e.m.rd32g(kParam + 0x1c);
}

void set_names(Env& e, const char* game, const char* save, const char* file) {
  std::memset(e.m.host_ptr(kParam, 0x600), 0, 0x600);
  e.put_string(kParam + 0x3c, game);
  e.put_string(kParam + 0x4c, save);
  e.put_string(kParam + 0x64, file);
  e.m.wr32g(kParam + 0x74, kData);
  e.m.wr32g(kParam + 0x78, 0x100);
}

}  // namespace

int main() {
  const fs::path root = fs::temp_directory_path() / "psprt_savedata_test";
  fs::remove_all(root);
  fs::create_directories(root);
  Options o;
  o.ms_root = root.string();
  Env e(o);

  // Nothing saved yet: LOAD finds no data.
  set_names(e, "ULES00176", "0000", "DATA.BIN");
  CHECK(run(e, 2) == 0x80110306u);

  // SAVE then LOAD round trips the bytes and reports dataSize.
  for (u32 k = 0; k < 40; ++k) *e.m.host_ptr(kData + k, 1) = static_cast<u8>(k * 3 + 1);
  e.m.wr32g(kParam + 0x7c, 40);
  CHECK(run(e, 3) == 0);
  CHECK(fs::exists(root / "PSP" / "SAVEDATA" / "ULES001760000" / "DATA.BIN"));
  std::memset(e.m.host_ptr(kData, 0x100), 0, 0x100);
  e.m.wr32g(kParam + 0x7c, 0);
  CHECK(run(e, 2) == 0);
  CHECK(e.m.rd32g(kParam + 0x7c) == 40 && *e.m.host_ptr(kData + 39, 1) == static_cast<u8>(39 * 3 + 1));

  // A second slot, then LISTLOAD with the game's name list ("0001" missing data, "0000" present): the first that exists is loaded.
  set_names(e, "ULES00176", "0001", "DATA.BIN");
  e.m.wr32g(kParam + 0x7c, 8);
  CHECK(run(e, 3) == 0);
  set_names(e, "ULES00176", "", "DATA.BIN");
  e.put_string(kList, "0005");
  e.put_string(kList + 20, "0001");
  e.m.wr32g(kParam + 0x60, kList);
  e.m.wr32g(kParam + 0x7c, 0);
  CHECK(run(e, 4) == 0);
  CHECK(e.m.rd32g(kParam + 0x7c) == 8);

  // LISTSAVE writes the first offered name.
  e.m.wr32g(kParam + 0x7c, 4);
  CHECK(run(e, 5) == 0);
  CHECK(fs::exists(root / "PSP" / "SAVEDATA" / "ULES001760005" / "DATA.BIN"));

  // LIST: names matching "000?" come back sorted.
  set_names(e, "ULES00176", "000?", "DATA.BIN");
  e.m.wr32g(kIds, 10);  // maxCount
  e.m.wr32g(kIds + 8, kIdEntries);
  e.m.wr32g(kParam + 0x5f4, kIds);
  CHECK(run(e, 11) == 0);
  CHECK(e.m.rd32g(kIds + 4) == 3);
  CHECK(std::strcmp(reinterpret_cast<const char*>(e.m.host_ptr(kIdEntries + 52, 8)), "0000") == 0);
  CHECK(std::strcmp(reinterpret_cast<const char*>(e.m.host_ptr(kIdEntries + 72 + 52, 8)), "0001") == 0);

  // SIZES fills the free space block.
  e.m.wr32g(kParam + 0x5d0, kFree);
  CHECK(run(e, 8) == 0);
  CHECK(e.m.rd32g(kFree + 4) != 0);

  // DELETE removes the slot.
  set_names(e, "ULES00176", "0000", "DATA.BIN");
  CHECK(run(e, 7) == 0);
  CHECK(!fs::exists(root / "PSP" / "SAVEDATA" / "ULES001760000"));

  fs::remove_all(root);
  return finish();
}
