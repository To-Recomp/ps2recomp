// SPDX-License-Identifier: GPL-3.0-or-later
// The disc the game reads at run time: a plain ISO 9660 image of the player's own copy (2048-byte sectors, one track). Only what the
// IOP's CD services need: sector reads and path lookup.
#pragma once

#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace ps2rt {

class Disc {
public:
  // False when the file cannot be read or is not an ISO 9660 image.
  bool open(const std::string& path);
  bool is_open() const { return open_; }
  std::uint32_t sectors() const { return sectors_; }
  // Reads `count` sectors starting at `lsn`; sectors past the end read as zeros. Safe to call from several threads.
  void read(std::uint32_t lsn, std::uint32_t count, std::uint8_t* out);

  struct Entry {
    std::uint32_t lsn = 0;
    std::uint32_t size = 0;
    bool directory = false;
  };
  // Looks `path` up ("cdrom0:\\DIR\\FILE.EXT;1", "/DIR/FILE.EXT" ...): the device prefix and the version suffix are optional, the
  // comparison ignores case.
  bool find(const std::string& path, Entry& out);
  // The name of the volume (the label), for diagnostics.
  const std::string& label() const { return label_; }

private:
  bool list(const Entry& dir, std::vector<std::pair<std::string, Entry>>& out);
  std::ifstream file_;
  std::mutex mu_;
  bool open_ = false;
  std::uint32_t sectors_ = 0;
  Entry root_;
  std::string label_;
};

}  // namespace ps2rt
