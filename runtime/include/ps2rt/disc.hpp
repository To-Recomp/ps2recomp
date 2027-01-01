// SPDX-License-Identifier: GPL-3.0-or-later
// The disc the game reads at run time: an ISO 9660 image of the player's own copy, either 2048-byte sectors (.iso) or raw 2352-byte
// sectors (.bin, as PlayStation 1 discs are dumped; only the 2048 user bytes of a Mode 1 or Mode 2 Form 1 sector are read). A .cue
// stands for the first track it lists. Only what the CD services need: sector reads and path lookup.
#pragma once

#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace ps2rt {

class Disc {
public:
  // `path` is an .iso, a .bin or a .cue.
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
  // A path may continue inside an archive in CRI's CVM format with `|`: "cdrom0:\\TOSROOT.CVM|/R_RD_OV_BTL.BIN;1". The returned lsn is
  // absolute (readable with read()).
  bool find(const std::string& path, Entry& out);
  // The whole file at `path` (see find).
  bool read_file(const std::string& path, std::vector<std::uint8_t>& out);
  // `size` bytes of the file at `path` from byte `offset` (an archive of many files: the part is read, not the archive). False when
  // the file is missing or the range is not inside it.
  bool read_range(const std::string& path, std::uint64_t offset, std::uint32_t size, std::vector<std::uint8_t>& out);
  // Every file below the root as "NAME" / "DIR/NAME" paths with their entries, directories first-level only when `archive` is empty;
  // with a CVM archive path (see find) the files inside it.
  bool list_tree(const std::string& archive, std::vector<std::pair<std::string, Entry>>& out);
  // The name of the volume (the label), for diagnostics.
  const std::string& label() const { return label_; }

private:
  bool list(const Entry& dir, std::uint32_t base, std::vector<std::pair<std::string, Entry>>& out);
  bool cvm_root(const Entry& archive, std::uint32_t& base, Entry& root);
  bool find_below(Entry cur, std::uint32_t base, const std::string& path, Entry& out);
  void walk(const Entry& dir, std::uint32_t base, const std::string& prefix, std::vector<std::pair<std::string, Entry>>& out);
  std::ifstream file_;
  std::mutex mu_;
  bool open_ = false;
  std::uint32_t sectors_ = 0;
  std::uint32_t sector_size_ = 2048;  // bytes per sector in the file
  std::uint32_t skip_ = 0;            // bytes before the 2048 user bytes
  Entry root_;
  std::string label_;
};

}  // namespace ps2rt
