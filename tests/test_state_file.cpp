// SPDX-License-Identifier: GPL-3.0-or-later
// Save state files: written whole, read back byte for byte, refused when they belong to another game, layout or console, or are cut or damaged.
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <vector>

#include "ps2rt/state_file.hpp"

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

int main() {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / "ps2rt-state-file-test";
  fs::remove_all(dir);
  using ps2rt::StateFiles;
  using ps2rt::StateRead;
  const StateFiles files(dir.string(), "ps1", 0x1234, 7);
  std::vector<std::uint8_t> data(100000), back;
  for (std::size_t i = 0; i < data.size(); ++i) data[i] = static_cast<std::uint8_t>(i * 31 + i / 251);
  std::string error;
  CHECK(!files.stat(2).used);
  CHECK(files.read(2, back) == StateRead::Missing);
  CHECK(files.write(2, data, error));
  CHECK(files.stat(2).used && files.stat(2).when > 1700000000);
  CHECK(files.read(2, back) == StateRead::Ok && back == data);
  CHECK(!files.stat(1).used);  // slots are separate files
  CHECK(!fs::exists(files.path(2) + ".tmp"));
  // Another game, another layout of the payload, another console (its own files): refused, with the reason.
  CHECK(StateFiles(dir.string(), "ps1", 0x9999, 7).read(2, back) == StateRead::OtherGame && back.empty());
  CHECK(StateFiles(dir.string(), "ps1", 0x1234, 8).read(2, back) == StateRead::OtherVersion);
  CHECK(StateFiles(dir.string(), "psp", 0x1234, 7).read(2, back) == StateRead::Missing);
  // Cut and damaged files.
  const std::string p = files.path(2);
  const auto size = fs::file_size(p);
  fs::resize_file(p, size - 10);
  CHECK(files.read(2, back) == StateRead::Corrupt);
  CHECK(files.write(2, data, error));
  {
    std::FILE* f = std::fopen(p.c_str(), "r+b");
    std::fseek(f, 5000, SEEK_SET);
    std::fputc(0x55 ^ 0xff, f);
    std::fclose(f);
  }
  CHECK(files.read(2, back) == StateRead::Corrupt);
  CHECK(!StateFiles("", "ps1", 1, 1).available());
  CHECK(!ps2rt::state_message_text(ps2rt::StateMessage::OtherGame, 1, true).empty() && ps2rt::state_message_text(ps2rt::StateMessage::Saved, 3, false).find('3') != std::string::npos);
  fs::remove_all(dir);
  if (g_failures) return 1;
  std::puts("state file tests passed");
  return 0;
}
