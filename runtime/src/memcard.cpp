// SPDX-License-Identifier: GPL-3.0-or-later
// The virtual memory card: image file, FAT, directories and the mcman-level operations. See memcard.hpp.
#include "ps2rt/memcard.hpp"

#include <algorithm>
#include <cstring>
#include <ctime>

namespace ps2rt {

namespace {

using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;

constexpr u32 kFreeEntry = 0x7FFFFFFFu;  // FAT entry of a free cluster
constexpr u32 kEnd = 0xFFFFFFFFu;        // end of a chain
constexpr u32 kLink = 0x80000000u;       // set in an entry that holds the next cluster of the chain
constexpr u32 kEntriesPerFatCluster = MemCard::kClusterSize / 4;
constexpr u32 kClustersPerBlock = MemCard::kPagesPerBlock / MemCard::kPagesPerCluster;
constexpr u32 kEntSize = 512;
constexpr u32 kReservedBlocks = 2;  // backup blocks at the end of the card, not allocatable
constexpr char kMagic[] = "Sony PS2 Memory Card Format ";  // 28 characters
constexpr char kVersion[] = "1.2.0.0";

u16 rd16(const u8* p) { return static_cast<u16>(p[0] | (p[1] << 8)); }
u32 rd32(const u8* p) { return static_cast<u32>(p[0]) | (static_cast<u32>(p[1]) << 8) | (static_cast<u32>(p[2]) << 16) | (static_cast<u32>(p[3]) << 24); }
void wr16(u8* p, u32 v) {
  p[0] = static_cast<u8>(v);
  p[1] = static_cast<u8>(v >> 8);
}
void wr32(u8* p, u32 v) {
  for (int i = 0; i < 4; ++i) p[i] = static_cast<u8>(v >> (8 * i));
}

MemCard::DateTime rd_time(const u8* p) {
  MemCard::DateTime t;
  t.resv = p[0];
  t.sec = p[1];
  t.min = p[2];
  t.hour = p[3];
  t.day = p[4];
  t.month = p[5];
  t.year = rd16(p + 6);
  return t;
}
void wr_time(u8* p, const MemCard::DateTime& t) {
  p[0] = t.resv;
  p[1] = t.sec;
  p[2] = t.min;
  p[3] = t.hour;
  p[4] = t.day;
  p[5] = t.month;
  wr16(p + 6, t.year);
}

// '?' matches one character, '*' any number.
bool wildcard_match(const char* pat, const char* s) {
  const char *star = nullptr, *mark = nullptr;
  while (*s) {
    if (*pat == '*') {
      star = pat++;
      mark = s;
    } else if (*pat == '?' || *pat == *s) {
      ++pat;
      ++s;
    } else if (star) {
      pat = star + 1;
      s = ++mark;
    } else {
      return false;
    }
  }
  while (*pat == '*') ++pat;
  return *pat == 0;
}

std::string entry_name(const char (&n)[32]) {
  std::size_t len = 0;
  while (len < 32 && n[len]) ++len;
  return std::string(n, len);
}

void set_name(char (&dst)[32], const std::string& s) {
  std::memset(dst, 0, sizeof dst);
  std::memcpy(dst, s.data(), std::min<std::size_t>(s.size(), 31));
}

std::vector<std::string> split_path(const std::string& p) {
  std::vector<std::string> out;
  std::size_t i = 0;
  while (i < p.size()) {
    const std::size_t j = p.find('/', i);
    const std::size_t end = j == std::string::npos ? p.size() : j;
    if (end > i) out.push_back(p.substr(i, end - i));
    i = end + 1;
  }
  return out;
}

}  // namespace

// ---- DirEntry ------------------------------------------------------------------------------------------------------------

void MemCard::DirEntry::to_bytes(std::uint8_t* out) const {
  std::memset(out, 0, kBytes);
  wr_time(out, created);
  wr_time(out + 8, modified);
  wr32(out + 16, size);
  wr16(out + 20, attr);
  wr16(out + 22, reserve1);
  wr32(out + 24, reserve2);
  wr32(out + 28, pda_apl_no);
  std::memcpy(out + 32, name, 32);
}

MemCard::DirEntry MemCard::DirEntry::from_bytes(const std::uint8_t* in) {
  DirEntry e;
  e.created = rd_time(in);
  e.modified = rd_time(in + 8);
  e.size = rd32(in + 16);
  e.attr = rd16(in + 20);
  e.reserve1 = rd16(in + 22);
  e.reserve2 = rd32(in + 24);
  e.pda_apl_no = rd32(in + 28);
  std::memcpy(e.name, in + 32, 32);
  e.name[31] = 0;
  return e;
}

// Writes what changed to the image file when the operation that made the changes ends, whichever way it ends.
class MemCard::Commit {
public:
  explicit Commit(MemCard& m) : m_(m) {}
  ~Commit() { m_.commit(); }
  Commit(const Commit&) = delete;
  Commit& operator=(const Commit&) = delete;

private:
  MemCard& m_;
};

// ---- image ---------------------------------------------------------------------------------------------------------------

MemCard::MemCard() = default;
MemCard::~MemCard() { detach(); }

bool MemCard::attach(const std::string& path, std::uint32_t size) {
  detach();
  error_.clear();
  const std::uint32_t block = kPagesPerBlock * kPageSize;
  if (size < 64 * block || size > (64u << 20) || size % block != 0) {
    error_ = "unsupported card size";
    return false;
  }
  std::FILE* f = std::fopen(path.c_str(), "r+b");
  if (!f) f = std::fopen(path.c_str(), "w+b");
  if (!f) {
    error_ = "cannot open " + path;
    return false;
  }
  std::fseek(f, 0, SEEK_END);
  const long len = std::ftell(f);
  std::fseek(f, 0, SEEK_SET);
  if (len < 0) {
    std::fclose(f);
    error_ = "cannot size " + path;
    return false;
  }
  if (len == 0) {
    img_.assign(size, 0xFF);
    if (std::fwrite(img_.data(), 1, img_.size(), f) != img_.size() || std::fflush(f) != 0) {
      std::fclose(f);
      img_.clear();
      error_ = "cannot write " + path;
      return false;
    }
  } else {
    if (static_cast<std::uint64_t>(len) < 64u * block || static_cast<std::uint64_t>(len) > (64u << 20) ||
        static_cast<std::uint64_t>(len) % block != 0) {
      std::fclose(f);
      error_ = path + " is not a memory card image (size " + std::to_string(len) + ")";
      return false;
    }
    img_.resize(static_cast<std::size_t>(len));
    if (std::fread(img_.data(), 1, img_.size(), f) != img_.size()) {
      std::fclose(f);
      img_.clear();
      error_ = "cannot read " + path;
      return false;
    }
  }
  file_ = f;
  path_ = path;
  dirty_.assign(img_.size() / kClusterSize, 0);
  attached_ = true;
  changed_ = true;
  cwd_ = Loc{};
  listing_ = Listing{};
  for (Handle& h : fds_) h = Handle{};
  probe();
  return true;
}

void MemCard::detach() {
  if (file_) {
    commit();
    std::fclose(file_);
    file_ = nullptr;
  }
  attached_ = false;
  formatted_ = false;
  img_.clear();
  img_.shrink_to_fit();
  dirty_.clear();
  for (Handle& h : fds_) h = Handle{};
}

void MemCard::reinsert() {
  if (!attached_) return;
  changed_ = true;
  invalidate_handles();
}

void MemCard::invalidate_handles() {
  for (Handle& h : fds_) h = Handle{};
  cwd_ = Loc{};
  listing_.active = false;
}

std::uint8_t* MemCard::wcl(std::uint32_t abs_cluster) {
  dirty_[abs_cluster] = 1;
  return &img_[static_cast<std::size_t>(abs_cluster) * kClusterSize];
}

void MemCard::commit() {
  if (!file_) return;
  bool any = false;
  const std::size_t n = dirty_.size();
  for (std::size_t i = 0; i < n;) {
    if (!dirty_[i]) {
      ++i;
      continue;
    }
    std::size_t j = i;
    while (j < n && dirty_[j]) dirty_[j++] = 0;
    std::fseek(file_, static_cast<long>(i * kClusterSize), SEEK_SET);
    std::fwrite(&img_[i * kClusterSize], 1, (j - i) * kClusterSize, file_);
    any = true;
    i = j;
  }
  if (any) std::fflush(file_);
}

MemCard::DateTime MemCard::now() const {
  if (clock_) return clock_();
  std::time_t t = std::time(nullptr) + 9 * 3600;  // the card keeps Japanese time
  std::tm tm_buf{};
#ifdef _WIN32
  gmtime_s(&tm_buf, &t);
#else
  gmtime_r(&t, &tm_buf);
#endif
  DateTime d;
  d.sec = static_cast<u8>(tm_buf.tm_sec);
  d.min = static_cast<u8>(tm_buf.tm_min);
  d.hour = static_cast<u8>(tm_buf.tm_hour);
  d.day = static_cast<u8>(tm_buf.tm_mday);
  d.month = static_cast<u8>(tm_buf.tm_mon + 1);
  d.year = static_cast<u16>(tm_buf.tm_year + 1900);
  return d;
}

// Reads the superblock; the card counts as formatted when it is consistent.
bool MemCard::probe() {
  formatted_ = false;
  const u8* s = img_.data();
  if (img_.size() < 64u * kPagesPerBlock * kPageSize) return false;
  if (std::memcmp(s, kMagic, 28) != 0 || std::memcmp(s + 28, kVersion, sizeof kVersion) != 0) return false;
  if (rd16(s + 40) != kPageSize || rd16(s + 42) != kPagesPerCluster || rd16(s + 44) != kPagesPerBlock) return false;
  const u32 cpc = rd32(s + 48), off = rd32(s + 52), cnt = rd32(s + 56);
  if (cpc != img_.size() / kClusterSize || off < kClustersPerBlock || off >= cpc || cnt == 0 || cnt > cpc - off) return false;
  if (rd32(s + 60) != 0) return false;
  const u32 fat_len = (cpc * 4 + kClusterSize - 1) / kClusterSize;
  const u32 ifc_len = (fat_len * 4 + kClusterSize - 1) / kClusterSize;
  if (ifc_len > 32 || cnt > fat_len * kEntriesPerFatCluster) return false;
  u32 ifc[32] = {};
  for (u32 i = 0; i < ifc_len; ++i) {
    ifc[i] = rd32(s + 80 + 4 * i);
    if (ifc[i] >= cpc) return false;
    for (u32 j = 0; j < kEntriesPerFatCluster && i * kEntriesPerFatCluster + j < fat_len; ++j) {
      if (rd32(&img_[static_cast<std::size_t>(ifc[i]) * kClusterSize + 4 * j]) >= cpc) return false;
    }
  }
  clusters_per_card_ = cpc;
  alloc_offset_ = off;
  alloc_count_ = cnt;
  std::memcpy(ifc_list_, ifc, sizeof ifc_list_);
  formatted_ = true;
  return true;
}

// ---- FAT -----------------------------------------------------------------------------------------------------------------

bool MemCard::fat_offset(std::uint32_t idx, std::size_t& off) const {
  if (idx >= alloc_count_) return false;
  const u32 indirect = idx / kEntriesPerFatCluster, in_fat = idx % kEntriesPerFatCluster;
  const u32 ifc_cluster = ifc_list_[indirect / kEntriesPerFatCluster];
  const u32 fat_cluster = rd32(rcl(ifc_cluster) + 4 * (indirect % kEntriesPerFatCluster));
  if (fat_cluster >= clusters_per_card_) return false;
  off = static_cast<std::size_t>(fat_cluster) * kClusterSize + 4 * in_fat;
  return true;
}

std::uint32_t MemCard::fat_get(std::uint32_t idx) const {
  std::size_t off;
  return fat_offset(idx, off) ? rd32(&img_[off]) : kEnd;
}

void MemCard::fat_set(std::uint32_t idx, std::uint32_t v) {
  std::size_t off;
  if (!fat_offset(idx, off)) return;
  wr32(&img_[off], v);
  dirty_[off / kClusterSize] = 1;
}

std::uint32_t MemCard::next_of(std::uint32_t idx) const {
  const u32 e = fat_get(idx);
  if (e == kEnd || !(e & kLink)) return kEnd;
  const u32 n = e & ~kLink;
  return n < alloc_count_ ? n : kEnd;
}

std::uint32_t MemCard::chain_walk(std::uint32_t first, std::uint32_t hops) const {
  u32 cur = first;
  for (u32 i = 0; i < hops && cur != kEnd; ++i) cur = next_of(cur);
  return cur;
}

bool MemCard::alloc_cluster(std::uint32_t& idx) {
  for (u32 pass = 0; pass < 2; ++pass) {
    const u32 lo = pass == 0 ? alloc_hint_ : 0, hi = pass == 0 ? alloc_count_ : std::min(alloc_hint_, alloc_count_);
    for (u32 i = lo; i < hi; ++i) {
      if (fat_get(i) & kLink) continue;  // in use (a free entry has bit 31 clear)
      fat_set(i, kEnd);
      std::memset(wcl(alloc_offset_ + i), 0, kClusterSize);
      alloc_hint_ = i + 1;
      idx = i;
      return true;
    }
  }
  return false;
}

void MemCard::free_chain(std::uint32_t first) {
  u32 cur = first;
  for (u32 n = 0; cur < alloc_count_ && n <= alloc_count_; ++n) {
    const u32 nxt = next_of(cur);
    fat_set(cur, kFreeEntry);
    alloc_hint_ = std::min(alloc_hint_, cur);
    cur = nxt;
  }
}

// ---- directory entries ---------------------------------------------------------------------------------------------------

bool MemCard::ent_offset(Loc l, std::size_t& off) const {
  const u32 fi = chain_walk(l.cluster, l.idx / 2);
  if (fi == kEnd || fi >= alloc_count_) return false;
  off = static_cast<std::size_t>(alloc_offset_ + fi) * kClusterSize + (l.idx & 1) * kEntSize;
  return true;
}

MemCard::Ent MemCard::load_ent(Loc l) const {
  Ent e;
  std::size_t off;
  if (!ent_offset(l, off)) return e;
  const u8* p = &img_[off];
  e.mode = rd16(p);
  e.unused = rd16(p + 2);
  e.length = rd32(p + 4);
  e.created = rd_time(p + 8);
  e.cluster = rd32(p + 16);
  e.dir_entry = rd32(p + 20);
  e.modified = rd_time(p + 24);
  e.attr = rd32(p + 32);
  std::memcpy(e.name, p + 64, 32);
  e.name[31] = 0;
  return e;
}

void MemCard::store_ent(Loc l, const Ent& e) {
  std::size_t off;
  if (!ent_offset(l, off)) return;
  u8* p = &img_[off];
  dirty_[off / kClusterSize] = 1;
  wr16(p, e.mode);
  wr16(p + 2, e.unused);
  wr32(p + 4, e.length);
  wr_time(p + 8, e.created);
  wr32(p + 16, e.cluster);
  wr32(p + 20, e.dir_entry);
  wr_time(p + 24, e.modified);
  wr32(p + 32, e.attr);
  std::memcpy(p + 64, e.name, 32);
}

// The entry of the directory that contains entry `l`: the "." entry of that directory points to it.
MemCard::Loc MemCard::dir_of(Loc l) const {
  const Ent dot = load_ent(Loc{l.cluster, 0});
  return Loc{dot.cluster, dot.dir_entry};
}

MemCard::Look MemCard::lookup(const std::string& path) const {
  Look r;
  Loc cur = (!path.empty() && path[0] == '/') ? Loc{} : cwd_;
  Ent ce = load_ent(cur);
  const std::vector<std::string> comps = split_path(path);
  r.loc = cur;
  r.ent = ce;
  for (std::size_t k = 0; k < comps.size(); ++k) {
    const std::string& comp = comps[k];
    const bool last = k + 1 == comps.size();
    r.last = comp;
    if (!(ce.mode & kExists) || !(ce.mode & kSubdir)) {
      r.status = 2;
      return r;
    }
    if ((ce.mode & (kReadable | kExecutable)) != (kReadable | kExecutable)) {
      r.status = kDeniedPermit;
      return r;
    }
    if (comp == ".") continue;
    if (comp == "..") {
      cur = dir_of(cur);
      ce = load_ent(cur);
      r.loc = cur;
      r.ent = ce;
      continue;
    }
    bool found = false;
    const u32 len = std::min<u32>(ce.length, alloc_count_ * 2);
    for (u32 i = 2; i < len; ++i) {
      const Ent e = load_ent(Loc{ce.cluster, i});
      if ((e.mode & kExists) && entry_name(e.name) == comp) {
        cur = Loc{ce.cluster, i};
        ce = e;
        found = true;
        break;
      }
    }
    if (!found) {
      r.status = last ? 1 : 2;
      r.loc = cur;  // the directory the entry would be created in
      r.ent = ce;
      return r;
    }
    r.loc = cur;
    r.ent = ce;
  }
  r.status = 0;
  return r;
}

// Adds an entry to directory `dir` (its own entry), in the first free slot or at the end.
int MemCard::add_entry(Loc dir, const std::string& name, std::uint16_t mode, std::uint32_t first, std::uint32_t length, Loc& out) {
  Ent pe = load_ent(dir);
  u32 slot = pe.length;
  const u32 len = std::min<u32>(pe.length, alloc_count_ * 2);
  for (u32 i = 2; i < len; ++i) {
    if (!(load_ent(Loc{pe.cluster, i}).mode & kExists)) {
      slot = i;
      break;
    }
  }
  if (slot == pe.length) {
    if (slot % 2 == 0) {  // the directory needs another cluster
      const u32 last = chain_walk(pe.cluster, slot / 2 - 1);
      u32 n;
      if (last == kEnd || !alloc_cluster(n)) return kFullDevice;
      fat_set(last, kLink | n);
    }
    ++pe.length;
  }
  const DateTime t = now();
  Ent e;
  e.mode = mode;
  e.length = length;
  e.created = e.modified = t;
  e.cluster = first;
  set_name(e.name, name);
  out = Loc{pe.cluster, slot};
  store_ent(out, e);
  pe.modified = t;
  store_ent(dir, pe);
  return kOk;
}

bool MemCard::name_exists(Loc dir, const std::string& name) const {
  const Ent pe = load_ent(dir);
  const u32 len = std::min<u32>(pe.length, alloc_count_ * 2);
  for (u32 i = 2; i < len; ++i) {
    const Ent e = load_ent(Loc{pe.cluster, i});
    if ((e.mode & kExists) && entry_name(e.name) == name) return true;
  }
  return false;
}

std::string MemCard::path_of(Loc dir) const {
  std::string path;
  for (int guard = 0; !(dir == Loc{}) && guard < 64; ++guard) {
    path = "/" + entry_name(load_ent(dir).name) + path;
    dir = dir_of(dir);
  }
  return path.empty() ? "/" : path;
}

// ---- card state ----------------------------------------------------------------------------------------------------------

int MemCard::detect(int port, int slot) {
  if (!slot_ok(port, slot)) return kFailDetect;
  const bool was_formatted = formatted_;
  probe();
  if (changed_) {
    changed_ = false;
    invalidate_handles();
    return kChangedCard;
  }
  if (was_formatted && !formatted_) invalidate_handles();
  return formatted_ ? kOk : kNoFormat;
}

int MemCard::card_type(int port, int slot) { return slot_ok(port, slot) ? 2 : 0; }

bool MemCard::formatted(int port, int slot) { return slot_ok(port, slot) && formatted_; }

int MemCard::free_clusters(int port, int slot) {
  if (!slot_ok(port, slot) || !formatted_) return 0;
  int n = 0;
  for (u32 i = 0; i < alloc_count_; ++i) n += (fat_get(i) & kLink) ? 0 : 1;
  return n;
}

int MemCard::format(int port, int slot) {
  Commit commit_guard(*this);
  if (slot_ok(port, slot)) invalidate_handles();
  const int r = detect(port, slot);
  if (r < kNoFormat) return r;
  const u32 cpc = static_cast<u32>(img_.size() / kClusterSize);
  const u32 fat_len = (cpc * 4 + kClusterSize - 1) / kClusterSize;
  const u32 ifc_len = (fat_len * 4 + kClusterSize - 1) / kClusterSize;
  const u32 fat_first = kClustersPerBlock + ifc_len;
  const u32 off = fat_first + fat_len;
  if (ifc_len > 32 || off + kReservedBlocks * kClustersPerBlock >= cpc) return kNoFormat;
  const u32 cnt = cpc - kReservedBlocks * kClustersPerBlock - off;

  std::fill(img_.begin(), img_.end(), static_cast<u8>(0xFF));
  std::fill(dirty_.begin(), dirty_.end(), static_cast<u8>(1));
  // superblock and the clusters before the FAT
  std::memset(&img_[0], 0, static_cast<std::size_t>(kClustersPerBlock + ifc_len) * kClusterSize);
  u8* s = &img_[0];
  std::memcpy(s, kMagic, 28);
  std::memcpy(s + 28, kVersion, sizeof kVersion);
  wr16(s + 40, kPageSize);
  wr16(s + 42, kPagesPerCluster);
  wr16(s + 44, kPagesPerBlock);
  wr16(s + 46, 0xFF00);
  wr32(s + 48, cpc);
  wr32(s + 52, off);
  wr32(s + 56, cnt);
  wr32(s + 60, 0);                                        // root directory: FAT index 0
  wr32(s + 64, cpc / kClustersPerBlock - 1);              // backup blocks
  wr32(s + 68, cpc / kClustersPerBlock - 2);
  for (u32 i = 0; i < 32; ++i) {
    wr32(s + 80 + 4 * i, i < ifc_len ? kClustersPerBlock + i : 0xFFFFFFFFu);  // indirect FAT clusters
    wr32(s + 208 + 4 * i, 0xFFFFFFFFu);                                       // bad blocks: none
  }
  s[336] = 2;     // PS2 card
  s[337] = 0x2A;  // flags: no ECC
  for (u32 j = 0; j < fat_len; ++j) {
    wr32(&img_[static_cast<std::size_t>(kClustersPerBlock + j / kEntriesPerFatCluster) * kClusterSize + 4 * (j % kEntriesPerFatCluster)], fat_first + j);
    u8* fc = &img_[static_cast<std::size_t>(fat_first + j) * kClusterSize];
    for (u32 k = 0; k < kEntriesPerFatCluster; ++k) wr32(fc + 4 * k, kFreeEntry);
  }
  probe();
  fat_set(0, kEnd);
  std::memset(wcl(alloc_offset_), 0, kClusterSize);

  const DateTime t = now();
  Ent dot;
  dot.mode = kReadable | kWriteable | kExecutable | kSubdir | 0x400 | kExists;  // 0x8427
  dot.length = 2;
  dot.created = dot.modified = t;
  dot.cluster = 0;
  dot.dir_entry = 0;
  set_name(dot.name, ".");
  Ent dotdot = dot;
  dotdot.length = 0;
  set_name(dotdot.name, "..");
  store_ent(Loc{0, 0}, dot);
  store_ent(Loc{0, 1}, dotdot);
  cwd_ = Loc{};
  listing_.active = false;
  alloc_hint_ = 0;
  return kOk;
}

int MemCard::unformat(int port, int slot) {
  Commit commit_guard(*this);
  if (slot_ok(port, slot)) invalidate_handles();
  const int r = detect(port, slot);
  if (r < kNoFormat) return r;
  std::fill(img_.begin(), img_.end(), static_cast<u8>(0xFF));
  std::fill(dirty_.begin(), dirty_.end(), static_cast<u8>(1));
  formatted_ = false;
  return kOk;
}

// ---- files ---------------------------------------------------------------------------------------------------------------

// The FAT index of cluster number `ci` of the file of `h`, allocating the clusters up to it when `alloc`.
bool MemCard::file_cluster(Handle& h, std::uint32_t ci, bool alloc, std::uint32_t& idx) {
  if (h.first == kEnd) {
    if (!alloc || !alloc_cluster(h.first)) return false;
    h.cache_ok = false;
  }
  u32 cur = h.first, at = 0;
  if (h.cache_ok && h.cache_ci <= ci) {
    cur = h.cache_idx;
    at = h.cache_ci;
  }
  while (at < ci) {
    u32 nxt = next_of(cur);
    if (nxt == kEnd) {
      if (!alloc || !alloc_cluster(nxt)) return false;
      fat_set(cur, kLink | nxt);
    }
    cur = nxt;
    ++at;
  }
  h.cache_ok = true;
  h.cache_ci = at;
  h.cache_idx = cur;
  idx = cur;
  return true;
}

// Stores size, first cluster and modification time of an open file in its directory entry (and the time in the directory).
void MemCard::sync_entry(const Handle& h, bool closed) {
  Ent e = load_ent(h.loc);
  e.cluster = h.first;
  e.length = h.size;
  e.modified = now();
  e.mode = closed ? static_cast<u16>(e.mode | kClosed) : static_cast<u16>(e.mode & ~kClosed);
  store_ent(h.loc, e);
  const Loc d = dir_of(h.loc);
  Ent pe = load_ent(d);
  pe.modified = e.modified;
  store_ent(d, pe);
}

int MemCard::open(int port, int slot, const std::string& name, int flags) {
  Commit commit_guard(*this);
  const int r = detect(port, slot);
  if (r != kOk) return r;
  if (flags & kCreateFile) flags |= kWriteable;
  if (name.empty()) return kNoEntry;
  int fd = 0;
  while (fd < kMaxHandles && fds_[fd].used) ++fd;
  if (fd == kMaxHandles) return kUpLimitHandle;

  const Look lk = lookup(name);
  if (lk.status < 0) return lk.status;
  if (lk.status == 2) return kNoEntry;
  const bool exists = lk.status == 0;
  if (exists && (flags & kCreateDir)) return kNoEntry;
  if (!exists && !(flags & (kCreateFile | kCreateDir))) return kNoEntry;

  Handle h;
  h.rd = (flags & kReadable) != 0;
  h.wr = (flags & kWriteable) != 0;
  h.first = kEnd;
  const std::uint16_t extra = static_cast<std::uint16_t>(flags & (kHidden | kPs1 | kPdaExec));
  const std::uint16_t new_file_mode = static_cast<std::uint16_t>(extra | kReadable | kWriteable | kExecutable | kFile | 0x400 | kExists);  // 0x8417

  if (exists) {
    Ent e = lk.ent;
    if (h.wr && !(e.mode & kWriteable)) return kDeniedPermit;
    if (e.mode & kSubdir) {
      if (!(e.mode & kReadable)) return kDeniedPermit;
      h.rd = h.wr = false;
      h.dir = true;
      h.loc = lk.loc;
      h.first = e.cluster;
      h.size = e.length;
      h.used = true;
      fds_[fd] = h;
      return fd;
    }
    if (h.wr) {
      for (const Handle& o : fds_) {
        if (o.used && !o.dir && o.wr && o.loc == lk.loc) return kDeniedPermit;
      }
    }
    h.loc = lk.loc;
    if ((flags & kCreateFile) || (h.wr && (flags & kTruncate))) {  // an existing file is emptied
      if (e.cluster != kEnd) free_chain(e.cluster);
      e.cluster = kEnd;
      e.length = 0;
      e.mode = new_file_mode;
      e.created = e.modified = now();
      store_ent(lk.loc, e);
      const Loc d = dir_of(lk.loc);
      Ent pe = load_ent(d);
      pe.modified = e.modified;
      store_ent(d, pe);
    } else {
      h.first = e.cluster;
      h.size = e.length;
      h.rd = h.rd && (e.mode & kReadable);
      h.wr = h.wr && (e.mode & kWriteable);
    }
    h.used = true;
    fds_[fd] = h;
    return fd;
  }

  // a new entry in directory lk.loc
  if (lk.last.empty() || lk.last.size() > 31 || lk.last == "." || lk.last == "..") return kNoEntry;
  if (flags & kCreateDir) {
    u32 cluster;
    if (!alloc_cluster(cluster)) return kFullDevice;
    Loc out;
    const std::uint16_t mode = static_cast<std::uint16_t>(extra | kReadable | kWriteable | kExecutable | kSubdir | 0x400 | kExists);  // 0x8427
    const int ar = add_entry(lk.loc, lk.last, mode, cluster, 2, out);
    if (ar != kOk) {
      free_chain(cluster);
      return ar;
    }
    const Ent parent = load_ent(lk.loc);
    const Ent pdot = load_ent(Loc{parent.cluster, 0});
    Ent dot = load_ent(out);
    dot.length = 0;
    dot.cluster = parent.cluster;  // "." leads to the entry of the directory itself
    dot.dir_entry = out.idx;
    set_name(dot.name, ".");
    Ent dotdot = dot;
    dotdot.cluster = pdot.cluster;
    dotdot.dir_entry = pdot.dir_entry;
    set_name(dotdot.name, "..");
    store_ent(Loc{cluster, 0}, dot);
    store_ent(Loc{cluster, 1}, dotdot);
    return kOk;
  }
  Loc out;
  const int ar = add_entry(lk.loc, lk.last, new_file_mode, kEnd, 0, out);
  if (ar != kOk) return ar;
  h.loc = out;
  h.used = true;
  fds_[fd] = h;
  return fd;
}

int MemCard::close(int fd) {
  Commit commit_guard(*this);
  if (fd < 0 || fd >= kMaxHandles || !fds_[fd].used) return kDeniedPermit;
  Handle& h = fds_[fd];
  h.used = false;
  const int r = detect(0, 0);
  if (r != kOk) return r;
  if (h.wrote) sync_entry(h, true);
  return kOk;
}

int MemCard::flush(int fd) {
  Commit commit_guard(*this);
  if (fd < 0 || fd >= kMaxHandles || !fds_[fd].used) return kDeniedPermit;
  const int r = detect(0, 0);
  if (r != kOk) return r;
  Handle& h = fds_[fd];
  if (h.wrote) {
    h.wrote = false;
    sync_entry(h, true);
  }
  return kOk;
}

int MemCard::seek(int fd, int offset, int origin) {
  if (fd < 0 || fd >= kMaxHandles || !fds_[fd].used) return kDeniedPermit;
  const int r = detect(0, 0);
  if (r != kOk) return r;
  Handle& h = fds_[fd];
  long long p;
  switch (origin) {
    case 0: p = offset; break;
    case 2: p = static_cast<long long>(h.size) + offset; break;
    default: p = static_cast<long long>(h.pos) + offset; break;
  }
  p = std::max<long long>(0, std::min<long long>(p, 0x7FFFFFFF));
  h.pos = static_cast<u32>(p);
  return static_cast<int>(p);
}

int MemCard::read(int fd, void* buf, int length) {
  if (fd < 0 || fd >= kMaxHandles || !fds_[fd].used || !fds_[fd].rd) return kDeniedPermit;
  const int r = detect(0, 0);
  if (r != kOk) return r;
  Handle& h = fds_[fd];
  if (length <= 0 || h.pos >= h.size) return 0;
  u32 n = std::min<u32>(static_cast<u32>(length), h.size - h.pos);
  u8* out = static_cast<u8*>(buf);
  u32 done = 0;
  while (n) {
    u32 idx;
    if (!file_cluster(h, h.pos / kClusterSize, false, idx)) {
      h.used = false;  // the chain is shorter than the size: damaged card
      return kDeniedPermit;
    }
    const u32 off = h.pos % kClusterSize, take = std::min(n, kClusterSize - off);
    std::memcpy(out + done, rcl(alloc_offset_ + idx) + off, take);
    h.pos += take;
    done += take;
    n -= take;
  }
  return static_cast<int>(done);
}

int MemCard::write(int fd, const void* buf, int length) {
  Commit commit_guard(*this);
  if (fd < 0 || fd >= kMaxHandles || !fds_[fd].used || !fds_[fd].wr) return kDeniedPermit;
  const int r = detect(0, 0);
  if (r != kOk) return r;
  Handle& h = fds_[fd];
  if (length <= 0) return 0;
  if (!h.wrote) {  // while a file is being written it does not carry the "closed" flag
    h.wrote = true;
    sync_entry(h, false);
  }
  const u8* in = static_cast<const u8*>(buf);
  u32 n = static_cast<u32>(length), done = 0;
  while (n) {
    u32 idx;
    if (!file_cluster(h, h.pos / kClusterSize, true, idx)) {
      sync_entry(h, false);
      h.used = false;
      return kFullDevice;
    }
    const u32 off = h.pos % kClusterSize, take = std::min(n, kClusterSize - off);
    std::memcpy(wcl(alloc_offset_ + idx) + off, in + done, take);
    h.pos += take;
    if (h.pos > h.size) h.size = h.pos;
    done += take;
    n -= take;
  }
  sync_entry(h, false);
  return length;
}

// ---- directories ---------------------------------------------------------------------------------------------------------

int MemCard::chdir(int port, int slot, const std::string& newdir, std::string& current) {
  const int r = detect(port, slot);
  if (r != kOk) {
    current = formatted_ ? path_of(cwd_) : std::string();
    return r;
  }
  const Look lk = lookup(newdir);
  int res = kOk;
  if (lk.status < 0) {
    res = lk.status;
  } else if (lk.status > 0 || !(lk.ent.mode & kSubdir)) {
    res = kNoEntry;
  } else {
    cwd_ = lk.loc;
  }
  current = path_of(cwd_);
  return res;
}

int MemCard::get_dir(int port, int slot, const std::string& name, int flags, int maxent, std::vector<DirEntry>& out) {
  out.clear();
  const int r = detect(port, slot);
  if (r != kOk) return r;
  if ((flags & 0xFFFF) == 0) {
    listing_.active = false;
    const std::size_t slash = name.rfind('/');
    std::string dir, pattern;
    if (slash == std::string::npos) {
      pattern = name;  // relative to the current directory
    } else {
      dir = slash == 0 ? "/" : name.substr(0, slash);
      pattern = name.substr(slash + 1);
    }
    const Look lk = lookup(dir);
    if (lk.status > 0) return kNoEntry;
    if (lk.status < 0) return lk.status;
    if (!(lk.ent.mode & kSubdir)) return kNoEntry;
    listing_.active = true;
    listing_.cluster = lk.ent.cluster;
    listing_.length = std::min<u32>(lk.ent.length, alloc_count_ * 2);
    listing_.self = lk.loc;
    listing_.next = lk.loc == Loc{} ? 2 : 0;  // the root has no "." and ".."
    listing_.pattern = pattern;
  } else if (!listing_.active) {
    return kNoEntry;
  }
  while (maxent > 0 && listing_.next < listing_.length) {
    const u32 idx = listing_.next++;
    const Ent e = load_ent(Loc{listing_.cluster, idx});
    if (!(e.mode & kExists)) continue;
    const std::string nm = entry_name(e.name);
    if (!wildcard_match(listing_.pattern.c_str(), nm.c_str())) continue;
    Ent shown = e;
    if (idx == 0) shown = load_ent(listing_.self);  // "." is the directory's own entry, ".." its parent's
    else if (idx == 1) shown = load_ent(dir_of(listing_.self));
    DirEntry d;
    d.created = shown.created;
    d.modified = shown.modified;
    d.size = (shown.mode & kSubdir) ? 0 : shown.length;
    d.attr = shown.mode;
    d.reserve1 = shown.unused;
    set_name(d.name, nm);
    out.push_back(d);
    --maxent;
  }
  return static_cast<int>(out.size());
}

int MemCard::ent_space(int port, int slot, const std::string& dir) {
  const int r = detect(port, slot);
  if (r != kOk) return r;
  const Look lk = lookup(dir);
  if (lk.status < 0) return lk.status;
  if (lk.status > 0 || !(lk.ent.mode & kSubdir)) return kNoEntry;
  int space = static_cast<int>(lk.ent.length & 1);
  const u32 len = std::min<u32>(lk.ent.length, alloc_count_ * 2);
  for (u32 i = 0; i < len; ++i) {
    if (!(load_ent(Loc{lk.ent.cluster, i}).mode & kExists)) ++space;
  }
  return space;
}

int MemCard::set_file_info(int port, int slot, const std::string& name, const DirEntry& info, int flags) {
  Commit commit_guard(*this);
  const int r = detect(port, slot);
  if (r != kOk) return r;
  const Look lk = lookup(name);
  if (lk.status < 0) return lk.status;
  if (lk.status > 0) return kNoEntry;
  const std::string new_name = entry_name(info.name);
  if (flags & kFile) {  // rename
    if (new_name.empty() || new_name == "." || new_name == ".." || new_name.find('/') != std::string::npos) return kNoEntry;
    if (lk.loc.idx < 2) return kNoEntry;
    if (name_exists(dir_of(lk.loc), new_name)) return kNoEntry;
  }
  Ent e = lk.ent;
  if (flags == 0xFEED) {  // the file managers' "write what mcGetDir reads"
    e.mode = info.attr;
    flags = kReadable | kWriteable;
  }
  if (flags & kDupProhibit) e.attr = info.reserve2;
  if (flags & kExecutable) {
    const u32 fmode = 0xFFFF7FCFu;
    e.mode = static_cast<u16>((e.mode & ~fmode) | (info.attr & fmode));
  }
  if (flags & kCreateFile) {
    const u32 fmode = 0x380Fu;
    e.mode = static_cast<u16>((e.mode & ~fmode) | (info.attr & fmode));
  }
  if (flags & kReadable) e.created = info.created;
  if (flags & kWriteable) e.modified = info.modified;
  if (flags & kFile) set_name(e.name, new_name);
  store_ent(lk.loc, e);
  return kOk;
}

int MemCard::remove(int port, int slot, const std::string& name) {
  Commit commit_guard(*this);
  const int r = detect(port, slot);
  if (r != kOk) return r;
  const Look lk = lookup(name);
  if (lk.status < 0) return lk.status;
  if (lk.status > 0) return kNoEntry;
  if (lk.last.empty() || lk.last == "." || lk.last == ".." || lk.loc == Loc{}) return kNoEntry;
  Ent e = lk.ent;
  if (e.mode & kSubdir) {
    const u32 len = std::min<u32>(e.length, alloc_count_ * 2);
    for (u32 i = 2; i < len; ++i) {
      if (load_ent(Loc{e.cluster, i}).mode & kExists) return kNotEmpty;
    }
  }
  if (e.cluster != kEnd) free_chain(e.cluster);
  e.mode = static_cast<u16>(e.mode & ~kExists);
  store_ent(lk.loc, e);
  for (Handle& h : fds_) {
    if (h.used && h.loc == lk.loc) h = Handle{};
  }
  if (cwd_ == lk.loc) cwd_ = Loc{};
  listing_.active = false;
  return kOk;
}

}  // namespace ps2rt
