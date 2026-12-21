// SPDX-License-Identifier: GPL-3.0-or-later
// A virtual PS2 memory card: the file system the EE's libmc sees behind the IOP's mcserv RPC server, kept in a host image file.
//
// The image is a raw card without ECC (default 8 MiB). Its logical layout is the one of a real PS2 card: 512-byte pages, two pages
// per 1 KiB cluster, 16 pages per erase block, a "Sony PS2 Memory Card Format 1.2.0.0" superblock in cluster 0, a FAT reached through
// indirect FAT clusters, 512-byte directory entries and an allocatable area that starts behind the FAT. Free space, entry modes, sizes,
// time stamps and the result codes therefore behave as the EE expects. The methods mirror the exports of the IOP's mcman module and
// return its result codes (>= 0 on success, see Result). Only port 0, slot 0 can hold a card.
//
// Every operation that changes the card writes the changed clusters to the image file before it returns. Not thread-safe: the IOP
// calls it with its own lock held.
#pragma once

#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace ps2rt {

class MemCard {
public:
  static constexpr std::uint32_t kPageSize = 512;
  static constexpr std::uint32_t kPagesPerCluster = 2;
  static constexpr std::uint32_t kPagesPerBlock = 16;
  static constexpr std::uint32_t kClusterSize = kPageSize * kPagesPerCluster;
  static constexpr std::uint32_t kDefaultImageSize = 8u << 20;
  static constexpr int kMaxHandles = 3;  // open files at once, as in mcman

  // Result codes of mcman (sceMcRes*).
  enum Result : int {
    kOk = 0,
    kChangedCard = -1,  // the card was (re)inserted since the last operation: nothing was done
    kNoFormat = -2,
    kFullDevice = -3,
    kNoEntry = -4,
    kDeniedPermit = -5,
    kNotEmpty = -6,
    kUpLimitHandle = -7,
    kFailDetect = -12,  // no card in this slot
  };

  // Bits of the open flags and of the entry modes (sceMcFileAttr*).
  enum : int {
    kReadable = 0x01,
    kWriteable = 0x02,
    kExecutable = 0x04,
    kDupProhibit = 0x08,
    kFile = 0x10,
    kSubdir = 0x20,
    kCreateDir = 0x40,
    kClosed = 0x80,
    kCreateFile = 0x200,
    kTruncate = 0x400,
    kPdaExec = 0x800,
    kPs1 = 0x1000,
    kHidden = 0x2000,
    kExists = 0x8000,
  };

  struct DateTime {  // sceMcStDateTime, the card keeps Japanese time
    std::uint8_t resv = 0, sec = 0, min = 0, hour = 0, day = 1, month = 1;
    std::uint16_t year = 2000;
  };

  // sceMcTblGetDir: 64 bytes in the EE's layout.
  struct DirEntry {
    DateTime created, modified;
    std::uint32_t size = 0;
    std::uint16_t attr = 0, reserve1 = 0;
    std::uint32_t reserve2 = 0, pda_apl_no = 0;
    char name[32] = {};
    static constexpr std::size_t kBytes = 64;
    void to_bytes(std::uint8_t* out) const;
    static DirEntry from_bytes(const std::uint8_t* in);
  };

  using Clock = std::function<DateTime()>;

  MemCard();
  ~MemCard();
  MemCard(const MemCard&) = delete;
  MemCard& operator=(const MemCard&) = delete;

  // Opens the image file `path`, creating it (erased, unformatted) when it does not exist or is empty. False when the file cannot be
  // used: `error()` says why. A new card reports "changed" on its first operation.
  bool attach(const std::string& path, std::uint32_t size = kDefaultImageSize);
  void detach();
  bool attached() const { return attached_; }
  const std::string& error() const { return error_; }
  // The card was taken out and put in again (the IOP was rebooted): open files are gone and the next operation reports kChangedCard.
  void reinsert();
  void set_clock(Clock c) { clock_ = std::move(c); }
  const std::vector<std::uint8_t>& image() const { return img_; }

  // ---- mcman ----
  int detect(int port, int slot);       // McDetectCard: 0, kChangedCard (once), kNoFormat, or kFailDetect without a card
  int card_type(int port, int slot);    // McGetMcType: 0 no card, 2 PS2 card
  bool formatted(int port, int slot);   // McGetFormat
  int free_clusters(int port, int slot);  // McGetFreeClusters (0 when unformatted)
  int open(int port, int slot, const std::string& name, int flags);  // McOpen; a flags value with kCreateDir makes a directory (returns 0)
  int close(int fd);
  int seek(int fd, int offset, int origin);
  int read(int fd, void* buf, int length);
  int write(int fd, const void* buf, int length);
  int flush(int fd);
  int chdir(int port, int slot, const std::string& newdir, std::string& current);
  // flags 0 starts a listing of the entries of `name` (directory and pattern), anything else continues the previous one.
  int get_dir(int port, int slot, const std::string& name, int flags, int maxent, std::vector<DirEntry>& out);
  int set_file_info(int port, int slot, const std::string& name, const DirEntry& info, int flags);
  int remove(int port, int slot, const std::string& name);  // McDelete (files and empty directories)
  int format(int port, int slot);
  int unformat(int port, int slot);
  int ent_space(int port, int slot, const std::string& dir);  // McGetEntSpace: free directory entries of `dir`

private:
  struct Loc {
    std::uint32_t cluster = 0, idx = 0;  // FAT index of the directory's first cluster, entry number in it
    bool operator==(const Loc& o) const { return cluster == o.cluster && idx == o.idx; }
  };
  struct Ent {  // McFsEntry
    std::uint16_t mode = 0, unused = 0;
    std::uint32_t length = 0;
    DateTime created, modified;
    std::uint32_t cluster = 0, dir_entry = 0, attr = 0;
    char name[32] = {};
  };
  struct Look {
    int status = 0;  // 0 found, 1 last component missing, 2 an inner one missing, < 0 error
    Loc loc;         // the entry found; for status 1 the directory the last component would go in
    Ent ent;
    std::string last;
  };
  struct Handle {
    bool used = false, rd = false, wr = false, dir = false, wrote = false;
    Loc loc;
    std::uint32_t first = 0, size = 0, pos = 0;
    std::uint32_t cache_ci = 0, cache_idx = 0;  // the FAT index of cluster number cache_ci of the file
    bool cache_ok = false;
  };
  struct Listing {
    bool active = false;
    std::uint32_t cluster = 0, length = 0, next = 0;
    Loc self;
    std::string pattern;
  };
  class Commit;

  bool slot_ok(int port, int slot) const { return attached_ && port == 0 && slot == 0; }
  bool probe();
  void invalidate_handles();
  DateTime now() const;
  void commit();

  std::uint8_t* wcl(std::uint32_t abs_cluster);  // a cluster for writing (marked dirty)
  const std::uint8_t* rcl(std::uint32_t abs_cluster) const { return &img_[static_cast<std::size_t>(abs_cluster) * kClusterSize]; }
  bool fat_offset(std::uint32_t idx, std::size_t& off) const;
  std::uint32_t fat_get(std::uint32_t idx) const;
  void fat_set(std::uint32_t idx, std::uint32_t v);
  std::uint32_t next_of(std::uint32_t idx) const;  // next cluster of a chain, or kEnd
  std::uint32_t chain_walk(std::uint32_t first, std::uint32_t hops) const;
  bool alloc_cluster(std::uint32_t& idx);
  void free_chain(std::uint32_t first);

  bool ent_offset(Loc l, std::size_t& off) const;
  Ent load_ent(Loc l) const;
  void store_ent(Loc l, const Ent& e);
  Loc dir_of(Loc entry) const;
  Look lookup(const std::string& path) const;
  int add_entry(Loc dir, const std::string& name, std::uint16_t mode, std::uint32_t first, std::uint32_t length, Loc& out);
  bool name_exists(Loc dir, const std::string& name) const;
  std::string path_of(Loc dir) const;
  bool file_cluster(Handle& h, std::uint32_t ci, bool alloc, std::uint32_t& idx);
  void sync_entry(const Handle& h, bool closed);

  bool attached_ = false;
  std::string path_, error_;
  std::FILE* file_ = nullptr;
  std::vector<std::uint8_t> img_;
  std::vector<std::uint8_t> dirty_;  // per cluster
  bool changed_ = false;
  Clock clock_;

  bool formatted_ = false;
  std::uint32_t clusters_per_card_ = 0, alloc_offset_ = 0, alloc_count_ = 0, ifc_list_[32] = {};
  std::uint32_t alloc_hint_ = 0;

  Handle fds_[kMaxHandles];
  Loc cwd_;
  Listing listing_;
};

}  // namespace ps2rt
