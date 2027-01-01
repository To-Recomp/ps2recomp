// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/disc.hpp"

#include <algorithm>
#include <cctype>
#include <utility>
#include <cstring>

namespace ps2rt {

namespace {
constexpr std::uint32_t kSector = 2048;

std::uint32_t le32(const std::uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | (static_cast<std::uint32_t>(p[3]) << 24); }

std::string upper(std::string s) {
  for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  return s;
}
}  // namespace

namespace {
// The data track a .cue names first: the text of its first FILE "name" line, next to the .cue.
std::string cue_first_file(const std::string& cue) {
  std::ifstream f(cue);
  std::string line;
  while (std::getline(f, line)) {
    const auto at = line.find("FILE");
    const auto q1 = line.find('"');
    const auto q2 = line.find('"', q1 == std::string::npos ? 0 : q1 + 1);
    if (at != std::string::npos && q1 != std::string::npos && q2 != std::string::npos) {
      const auto slash = cue.find_last_of("/\\");
      return (slash == std::string::npos ? std::string() : cue.substr(0, slash + 1)) + line.substr(q1 + 1, q2 - q1 - 1);
    }
  }
  return {};
}
}  // namespace

bool Disc::open(const std::string& image) {
  std::string path = image;
  if (path.size() > 4 && upper(path.substr(path.size() - 4)) == ".CUE") {
    path = cue_first_file(path);
    if (path.empty()) return false;
  }
  file_.open(path, std::ios::binary);
  if (!file_) return false;
  file_.seekg(0, std::ios::end);
  const auto size = static_cast<std::uint64_t>(file_.tellg());
  std::uint8_t pvd[kSector];
  bool found = false;
  // 2048-byte sectors; raw 2352 with a 24-byte header (Mode 2 Form 1) or a 16-byte one (Mode 1).
  for (const auto& [sector, skip] : {std::pair<std::uint32_t, std::uint32_t>{2048, 0}, {2352, 24}, {2352, 16}}) {
    file_.clear();
    file_.seekg(16 * static_cast<std::streamoff>(sector) + skip);
    file_.read(reinterpret_cast<char*>(pvd), kSector);
    if (file_ && pvd[0] == 1 && std::memcmp(pvd + 1, "CD001", 5) == 0) {
      sector_size_ = sector;
      skip_ = skip;
      found = true;
      break;
    }
  }
  if (!found) return false;
  sectors_ = static_cast<std::uint32_t>(size / sector_size_);
  label_.assign(reinterpret_cast<char*>(pvd + 40), 32);
  while (!label_.empty() && (label_.back() == ' ' || label_.back() == '\0')) label_.pop_back();
  root_.lsn = le32(pvd + 156 + 2);
  root_.size = le32(pvd + 156 + 10);
  root_.directory = true;
  open_ = true;
  return true;
}

void Disc::read(std::uint32_t lsn, std::uint32_t count, std::uint8_t* out) {
  std::lock_guard<std::mutex> g(mu_);
  std::memset(out, 0, static_cast<std::size_t>(count) * kSector);
  if (lsn >= sectors_) return;
  const std::uint32_t n = std::min(count, sectors_ - lsn);
  file_.clear();
  if (sector_size_ == kSector) {
    file_.seekg(static_cast<std::streamoff>(lsn) * kSector);
    file_.read(reinterpret_cast<char*>(out), static_cast<std::streamsize>(n) * kSector);
    return;
  }
  for (std::uint32_t k = 0; k < n; ++k) {
    file_.seekg(static_cast<std::streamoff>(lsn + k) * sector_size_ + skip_);
    file_.read(reinterpret_cast<char*>(out + static_cast<std::size_t>(k) * kSector), kSector);
  }
}

bool Disc::list(const Entry& dir, std::uint32_t base, std::vector<std::pair<std::string, Entry>>& out) {
  std::vector<std::uint8_t> data((dir.size + kSector - 1) / kSector * kSector);
  read(dir.lsn, static_cast<std::uint32_t>(data.size() / kSector), data.data());  // dir.lsn is absolute, the records' are relative to `base`
  std::size_t at = 0;
  while (at < dir.size) {
    const std::uint8_t len = data[at];
    if (len == 0) {  // records do not cross sectors: skip to the next one
      at = (at / kSector + 1) * kSector;
      continue;
    }
    const std::uint8_t* r = data.data() + at;
    const std::uint8_t nlen = r[32];
    Entry e;
    e.lsn = le32(r + 2) + base;
    e.size = le32(r + 10);
    e.directory = (r[25] & 2) != 0;
    std::string name(reinterpret_cast<const char*>(r + 33), nlen);
    if (!(nlen == 1 && (name[0] == 0 || name[0] == 1))) {
      const auto semi = name.find(';');
      if (semi != std::string::npos) name.resize(semi);
      if (!name.empty() && name.back() == '.') name.pop_back();
      out.emplace_back(upper(name), e);
    }
    at += len;
  }
  return true;
}

// A CVM archive is a short header ("CVMH") in front of an ISO 9660 volume of its own; the primary volume descriptor sits at the
// sector 16 of that volume, which tells where the volume starts.
bool Disc::cvm_root(const Entry& archive, std::uint32_t& base, Entry& root) {
  std::uint8_t head[kSector];
  read(archive.lsn, 1, head);
  if (std::memcmp(head, "CVMH", 4) != 0) return false;
  for (std::uint32_t k = 16; k < 40; ++k) {
    std::uint8_t pvd[kSector];
    read(archive.lsn + k, 1, pvd);
    if (pvd[0] == 1 && std::memcmp(pvd + 1, "CD001", 5) == 0) {
      base = archive.lsn + k - 16;
      root.lsn = le32(pvd + 156 + 2) + base;
      root.size = le32(pvd + 156 + 10);
      root.directory = true;
      return true;
    }
  }
  return false;
}

bool Disc::find_below(Entry cur, std::uint32_t base, const std::string& p, Entry& out) {
  std::size_t at = 0;
  while (at < p.size()) {
    if (p[at] == '/' || p[at] == '\\') {
      ++at;
      continue;
    }
    std::size_t end = at;
    while (end < p.size() && p[end] != '/' && p[end] != '\\') ++end;
    const std::string part = upper(p.substr(at, end - at));
    at = end;
    if (!cur.directory) return false;
    std::vector<std::pair<std::string, Entry>> entries;
    list(cur, base, entries);
    bool found = false;
    for (const auto& e : entries) {
      if (e.first == part) {
        cur = e.second;
        found = true;
        break;
      }
    }
    if (!found) return false;
  }
  out = cur;
  return true;
}

bool Disc::find(const std::string& path, Entry& out) {
  if (!open_) return false;
  std::string p = path;
  std::string inner;
  const auto bar = p.find('|');
  if (bar != std::string::npos) {
    inner = p.substr(bar + 1);
    p.resize(bar);
  }
  const auto colon = p.find(':');
  if (colon != std::string::npos) p.erase(0, colon + 1);
  const auto semi = p.find(';');
  if (semi != std::string::npos) p.resize(semi);
  Entry cur;
  if (!find_below(root_, 0, p, cur)) return false;
  if (bar == std::string::npos) {
    out = cur;
    return true;
  }
  std::uint32_t base = 0;
  Entry root;
  if (!cvm_root(cur, base, root)) return false;
  std::string q = inner;
  const auto semi2 = q.find(';');
  if (semi2 != std::string::npos) q.resize(semi2);
  return find_below(root, base, q, out);
}

bool Disc::read_file(const std::string& path, std::vector<std::uint8_t>& out) {
  Entry e;
  if (!find(path, e) || e.directory) return false;
  const std::uint32_t sectors = (e.size + kSector - 1) / kSector;
  out.assign(static_cast<std::size_t>(sectors) * kSector, 0);
  read(e.lsn, sectors, out.data());
  out.resize(e.size);
  return true;
}

bool Disc::read_range(const std::string& path, std::uint64_t offset, std::uint32_t size, std::vector<std::uint8_t>& out) {
  Entry e;
  if (!find(path, e) || e.directory || offset > e.size || size > e.size - offset) return false;
  const std::uint64_t first = offset / kSector, last = (offset + size + kSector - 1) / kSector;
  std::vector<std::uint8_t> sectors(static_cast<std::size_t>(last - first) * kSector);
  read(e.lsn + static_cast<std::uint32_t>(first), static_cast<std::uint32_t>(last - first), sectors.data());
  const auto begin = sectors.begin() + static_cast<std::ptrdiff_t>(offset - first * kSector);
  out.assign(begin, begin + size);
  return true;
}

void Disc::walk(const Entry& dir, std::uint32_t base, const std::string& prefix, std::vector<std::pair<std::string, Entry>>& out) {
  std::vector<std::pair<std::string, Entry>> entries;
  list(dir, base, entries);
  for (const auto& e : entries) {
    if (e.second.directory) walk(e.second, base, prefix + e.first + "/", out);
    else out.emplace_back(prefix + e.first, e.second);
  }
}

bool Disc::list_tree(const std::string& archive, std::vector<std::pair<std::string, Entry>>& out) {
  if (!open_) return false;
  if (archive.empty()) {
    walk(root_, 0, "", out);
    return true;
  }
  Entry a;
  if (!find(archive, a)) return false;
  std::uint32_t base = 0;
  Entry root;
  if (!cvm_root(a, base, root)) return false;
  walk(root, base, "", out);
  return true;
}

}  // namespace ps2rt
