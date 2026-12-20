// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/disc.hpp"

#include <algorithm>
#include <cctype>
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

bool Disc::open(const std::string& path) {
  file_.open(path, std::ios::binary);
  if (!file_) return false;
  file_.seekg(0, std::ios::end);
  const auto size = static_cast<std::uint64_t>(file_.tellg());
  sectors_ = static_cast<std::uint32_t>(size / kSector);
  std::uint8_t pvd[kSector];
  file_.seekg(16 * static_cast<std::streamoff>(kSector));
  file_.read(reinterpret_cast<char*>(pvd), kSector);
  if (!file_ || pvd[0] != 1 || std::memcmp(pvd + 1, "CD001", 5) != 0) return false;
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
  file_.seekg(static_cast<std::streamoff>(lsn) * kSector);
  file_.read(reinterpret_cast<char*>(out), static_cast<std::streamsize>(n) * kSector);
}

bool Disc::list(const Entry& dir, std::vector<std::pair<std::string, Entry>>& out) {
  std::vector<std::uint8_t> data((dir.size + kSector - 1) / kSector * kSector);
  read(dir.lsn, static_cast<std::uint32_t>(data.size() / kSector), data.data());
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
    e.lsn = le32(r + 2);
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

bool Disc::find(const std::string& path, Entry& out) {
  if (!open_) return false;
  std::string p = path;
  const auto colon = p.find(':');
  if (colon != std::string::npos) p.erase(0, colon + 1);
  const auto semi = p.find(';');
  if (semi != std::string::npos) p.resize(semi);
  Entry cur = root_;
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
    list(cur, entries);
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

}  // namespace ps2rt
