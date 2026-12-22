// SPDX-License-Identifier: GPL-3.0-or-later
// Tests of the virtual memory card: the file system itself (MemCard) and the mcserv RPC server in front of it, driven through SIF
// packets the way the EE's libmc does. Expected numbers are worked out by hand from the card geometry: an 8 MiB card has 8192
// clusters of 1 KiB; the superblock block, one indirect FAT cluster and 32 FAT clusters come first (allocation starts at cluster 41),
// the last two blocks (16 clusters) are reserved, so 8135 clusters can be allocated and the root directory takes one of them.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "ps2rt/iop.hpp"
#include "ps2rt/memcard.hpp"

using namespace ps2rt;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

namespace {

constexpr int kFreeAtFormat = 8134;  // 8135 allocatable clusters minus the root directory
const char* kImage = "ps2rt_test_card.bin";

std::vector<std::uint8_t> pattern(std::size_t n, unsigned mul = 7, unsigned add = 3) {
  std::vector<std::uint8_t> v(n);
  for (std::size_t i = 0; i < n; ++i) v[i] = static_cast<std::uint8_t>(i * mul + add);
  return v;
}

MemCard::DateTime fixed_time() {
  MemCard::DateTime t;
  t.sec = 5;
  t.min = 4;
  t.hour = 3;
  t.day = 2;
  t.month = 1;
  t.year = 2007;
  return t;
}

std::vector<std::string> names(const std::vector<MemCard::DirEntry>& v) {
  std::vector<std::string> out;
  for (const auto& e : v) out.push_back(e.name);
  return out;
}

// ---- the card itself -----------------------------------------------------------------------------------------------------

void test_card_states() {
  std::remove(kImage);
  MemCard mc;
  CHECK(mc.detect(0, 0) == MemCard::kFailDetect);  // nothing attached
  CHECK(mc.attach(kImage));
  CHECK(mc.image().size() == 8u << 20);
  CHECK(mc.detect(1, 0) == MemCard::kFailDetect && mc.detect(0, 1) == MemCard::kFailDetect);  // only port 0 slot 0 has a card
  CHECK(mc.card_type(1, 0) == 0 && mc.card_type(0, 0) == 2);
  CHECK(mc.detect(0, 0) == MemCard::kChangedCard);  // a card that was just put in
  CHECK(mc.detect(0, 0) == MemCard::kNoFormat);
  CHECK(!mc.formatted(0, 0) && mc.free_clusters(0, 0) == 0);
  CHECK(mc.open(0, 0, "/A", MemCard::kCreateFile | 3) == MemCard::kNoFormat);
  CHECK(mc.format(0, 0) == MemCard::kOk);
  CHECK(mc.detect(0, 0) == MemCard::kOk);
  CHECK(mc.formatted(0, 0));
  CHECK(mc.free_clusters(0, 0) == kFreeAtFormat);
  // the superblock is a real one
  const auto& img = mc.image();
  CHECK(std::memcmp(img.data(), "Sony PS2 Memory Card Format 1.2.0.0", 35) == 0);
  CHECK(img[40] == 0x00 && img[41] == 0x02 && img[42] == 2 && img[44] == 16);        // 512-byte pages, 2 per cluster, 16 per block
  CHECK(img[48] == 0x00 && img[49] == 0x20 && img[50] == 0);                          // 8192 clusters
  CHECK(img[52] == 41 && img[56] == (8135 & 0xFF) && img[57] == (8135 >> 8));         // allocation starts at 41, 8135 clusters
  CHECK(mc.unformat(0, 0) == MemCard::kOk);
  CHECK(mc.detect(0, 0) == MemCard::kNoFormat);
  CHECK(mc.format(0, 0) == MemCard::kOk);
  CHECK(mc.free_clusters(0, 0) == kFreeAtFormat);
  mc.detach();
  std::remove(kImage);

  MemCard small;  // sizes that are no card
  CHECK(!small.attach(kImage, 1000));
  CHECK(!small.attach(kImage, 4u << 10));
  std::remove(kImage);
  {
    std::FILE* f = std::fopen(kImage, "wb");
    std::fputs("not a card", f);
    std::fclose(f);
  }
  CHECK(!small.attach(kImage) && !small.error().empty());
  std::remove(kImage);
}

void test_files_and_dirs() {
  std::remove(kImage);
  MemCard mc;
  mc.set_clock(fixed_time);
  CHECK(mc.attach(kImage));
  mc.detect(0, 0);
  CHECK(mc.format(0, 0) == 0);

  // directories
  CHECK(mc.open(0, 0, "/SAVE", MemCard::kCreateDir) == 0);
  CHECK(mc.free_clusters(0, 0) == kFreeAtFormat - 2);                          // its cluster, and the root grows to a second one
  CHECK(mc.open(0, 0, "/SAVE", MemCard::kCreateDir) == MemCard::kNoEntry);     // exists
  CHECK(mc.open(0, 0, "/NOPE/SUB", MemCard::kCreateDir) == MemCard::kNoEntry);  // no parent
  CHECK(mc.open(0, 0, "/SAVE/SUB", MemCard::kCreateDir) == 0);

  // creating, writing, closing; a file that was written and closed carries the "closed" flag
  const int fd = mc.open(0, 0, "/SAVE/A.DAT", MemCard::kCreateFile | 3);
  CHECK(fd == 0);
  CHECK(mc.open(0, 0, "/SAVE/A.DAT", 2) == MemCard::kDeniedPermit);  // already open for writing
  const auto data = pattern(2500);
  CHECK(mc.write(fd, data.data(), 1000) == 1000);
  CHECK(mc.write(fd, data.data() + 1000, 1500) == 1500);
  CHECK(mc.seek(fd, 0, 1) == 2500);
  CHECK(mc.close(fd) == 0);
  CHECK(mc.close(fd) == MemCard::kDeniedPermit);

  std::vector<MemCard::DirEntry> list;
  CHECK(mc.get_dir(0, 0, "/SAVE/*", 0, 16, list) == 4);
  CHECK((names(list) == std::vector<std::string>{".", "..", "SUB", "A.DAT"}));
  CHECK(list[3].size == 2500 && list[3].attr == 0x8497 && list[2].size == 0 && list[2].attr == 0x8427);
  CHECK(list[3].created.year == 2007 && list[3].created.month == 1 && list[3].created.day == 2 && list[3].created.hour == 3);
  CHECK(list[3].modified.min == 4 && list[3].modified.sec == 5);
  CHECK(list[0].attr == 0x8427 && list[1].attr == 0x8427);

  // reading, seeking, permissions of the handle
  std::vector<std::uint8_t> back(4000);
  const int rd = mc.open(0, 0, "/SAVE/A.DAT", 1);
  CHECK(rd >= 0);
  CHECK(mc.write(rd, data.data(), 1) == MemCard::kDeniedPermit);  // not opened for writing
  const int rd2 = mc.open(0, 0, "/SAVE/A.DAT", 1);                // the same file read twice is fine
  CHECK(rd2 >= 0 && rd2 != rd);
  CHECK(mc.close(rd2) == 0);
  CHECK(mc.read(rd, back.data(), 3000) == 2500);
  CHECK(std::memcmp(back.data(), data.data(), 2500) == 0);
  CHECK(mc.read(rd, back.data(), 10) == 0);
  CHECK(mc.seek(rd, -5, 2) == 2495 && mc.read(rd, back.data(), 100) == 5 && std::memcmp(back.data(), data.data() + 2495, 5) == 0);
  CHECK(mc.seek(rd, -100, 0) == 0);  // negative positions clamp
  CHECK(mc.seek(rd, 1024, 0) == 1024 && mc.read(rd, back.data(), 4) == 4 && std::memcmp(back.data(), data.data() + 1024, 4) == 0);  // across a cluster edge
  CHECK(mc.close(rd) == 0);

  // a write after a seek past the end leaves a zero gap
  const int w = mc.open(0, 0, "/SAVE/GAP", MemCard::kCreateFile | 3);
  CHECK(w >= 0 && mc.seek(w, 3000, 0) == 3000 && mc.write(w, "xy", 2) == 2 && mc.seek(w, 0, 0) == 0);
  CHECK(mc.read(w, back.data(), 3002) == 3002);
  CHECK(back[0] == 0 && back[2999] == 0 && back[3000] == 'x' && back[3001] == 'y');
  CHECK(mc.close(w) == 0);

  // O_CREAT empties an existing file, O_TRUNC does so for a writer; reading never does
  const int t = mc.open(0, 0, "/SAVE/GAP", MemCard::kCreateFile | 3);
  CHECK(t >= 0 && mc.read(t, back.data(), 10) == 0);
  CHECK(mc.close(t) == 0);
  CHECK(mc.get_dir(0, 0, "/SAVE/GAP", 0, 4, list) == 1 && list[0].size == 0 && list[0].attr == 0x8417);  // never written: not "closed"
  const int w2 = mc.open(0, 0, "/SAVE/A.DAT", 2 | MemCard::kTruncate);
  CHECK(w2 >= 0 && mc.close(w2) == 0);
  CHECK(mc.get_dir(0, 0, "/SAVE/A.DAT", 0, 4, list) == 1 && list[0].size == 0);

  // open errors
  CHECK(mc.open(0, 0, "/SAVE/MISSING", 1) == MemCard::kNoEntry);
  CHECK(mc.open(0, 0, "", 1) == MemCard::kNoEntry);
  CHECK(mc.open(0, 0, "/SAVE/0123456789012345678901234567890123", MemCard::kCreateFile | 3) == MemCard::kNoEntry);  // name too long
  int fds[3];
  for (int i = 0; i < 3; ++i) fds[i] = mc.open(0, 0, "/SAVE/A.DAT", 1);
  CHECK(fds[0] >= 0 && fds[1] >= 0 && fds[2] >= 0);
  CHECK(mc.open(0, 0, "/SAVE/A.DAT", 1) == MemCard::kUpLimitHandle);  // three files at a time
  for (int i = 0; i < 3; ++i) CHECK(mc.close(fds[i]) == 0);

  // chdir, relative names, "." and ".."
  std::string cur;
  CHECK(mc.chdir(0, 0, "/SAVE", cur) == 0 && cur == "/SAVE");
  CHECK(mc.chdir(0, 0, "SUB", cur) == 0 && cur == "/SAVE/SUB");
  CHECK(mc.open(0, 0, "../A.DAT", 1) >= 0 && mc.close(0) == 0);
  CHECK(mc.chdir(0, 0, "..", cur) == 0 && cur == "/SAVE");
  CHECK(mc.chdir(0, 0, "./SUB/..", cur) == 0 && cur == "/SAVE");
  CHECK(mc.chdir(0, 0, "A.DAT", cur) == MemCard::kNoEntry && cur == "/SAVE");  // a file
  CHECK(mc.chdir(0, 0, "/", cur) == 0 && cur == "/");
  CHECK(mc.chdir(0, 0, "../../..", cur) == 0 && cur == "/");  // the root is its own parent

  // listings: patterns, the root has no "." and "..", continued listings
  CHECK(mc.get_dir(0, 0, "/*", 0, 16, list) == 1 && names(list)[0] == "SAVE");
  CHECK(mc.get_dir(0, 0, "*", 0, 16, list) == 1);  // relative to the current directory (the root)
  CHECK(mc.get_dir(0, 0, "/SAVE/?UB", 0, 16, list) == 1 && names(list)[0] == "SUB");
  CHECK(mc.get_dir(0, 0, "/SAVE/*.DAT", 0, 16, list) == 1 && names(list)[0] == "A.DAT");
  CHECK(mc.get_dir(0, 0, "/SAVE/*X*", 0, 16, list) == 0);
  CHECK(mc.get_dir(0, 0, "/NOPE/*", 0, 16, list) == MemCard::kNoEntry);
  CHECK(mc.get_dir(0, 0, "/SAVE/A.DAT/*", 0, 16, list) == MemCard::kNoEntry);
  CHECK(mc.get_dir(0, 0, "/SAVE/*", 0, 2, list) == 2 && names(list)[1] == "..");
  CHECK(mc.get_dir(0, 0, "/SAVE/*", 1, 1, list) == 1 && names(list)[0] == "SUB");  // continues where the last call stopped
  CHECK(mc.get_dir(0, 0, "/SAVE/*", 1, 8, list) == 2 && names(list)[0] == "A.DAT" && names(list)[1] == "GAP");
  CHECK(mc.get_dir(0, 0, "/SAVE/*", 1, 8, list) == 0);

  // delete, rename, entry space
  CHECK(mc.remove(0, 0, "/SAVE") == MemCard::kNotEmpty);
  CHECK(mc.remove(0, 0, "/SAVE/NOPE") == MemCard::kNoEntry);
  CHECK(mc.remove(0, 0, "/") == MemCard::kNoEntry);
  MemCard::DirEntry info;
  std::strcpy(info.name, "B.DAT");
  CHECK(mc.set_file_info(0, 0, "/SAVE/A.DAT", info, MemCard::kFile) == 0);
  CHECK(mc.open(0, 0, "/SAVE/A.DAT", 1) == MemCard::kNoEntry);
  CHECK(mc.open(0, 0, "/SAVE/B.DAT", 1) >= 0 && mc.close(0) == 0);
  std::strcpy(info.name, "GAP");
  CHECK(mc.set_file_info(0, 0, "/SAVE/B.DAT", info, MemCard::kFile) == MemCard::kNoEntry);  // the name is taken
  const int before = mc.free_clusters(0, 0);
  CHECK(mc.remove(0, 0, "/SAVE/GAP") == 0);
  CHECK(mc.remove(0, 0, "/SAVE/B.DAT") == 0);
  CHECK(mc.remove(0, 0, "/SAVE/SUB") == 0);
  CHECK(mc.free_clusters(0, 0) == before + 1);  // SUB's cluster; the other two files were empty
  CHECK(mc.ent_space(0, 0, "/SAVE") == 4);  // five slots, three of them deleted, and the odd count leaves room for one more
  mc.detach();
  std::remove(kImage);
}

void test_set_file_info_and_slots() {
  std::remove(kImage);
  MemCard mc;
  mc.set_clock(fixed_time);
  CHECK(mc.attach(kImage));
  mc.detect(0, 0);
  CHECK(mc.format(0, 0) == 0);
  CHECK(mc.open(0, 0, "/F", MemCard::kCreateFile | 3) == 0 && mc.close(0) == 0);

  MemCard::DirEntry info;
  info.attr = 0x0001;  // readable only
  CHECK(mc.set_file_info(0, 0, "/F", info, MemCard::kExecutable) == 0);  // sets the mode bits below the file/dir type
  std::vector<MemCard::DirEntry> list;
  CHECK(mc.get_dir(0, 0, "/F", 0, 1, list) == 1);
  CHECK(list[0].attr == (0x8010 | 0x0001));  // exists + file kept, the rest taken from `info`
  CHECK(mc.open(0, 0, "/F", 2) == MemCard::kDeniedPermit);  // no longer writable
  CHECK(mc.open(0, 0, "/F", 1) == 0 && mc.close(0) == 0);
  CHECK(mc.remove(0, 0, "/F") == 0);  // delete is not blocked by the mode here (as with PS1CardFlag set in mcman)

  CHECK(mc.open(0, 0, "/G", MemCard::kCreateFile | 3) == 0 && mc.close(0) == 0);
  MemCard::DirEntry t;
  t.created.year = 1999;
  t.created.month = 12;
  t.created.day = 31;
  t.modified.year = 2001;
  t.modified.month = 2;
  t.modified.day = 3;
  CHECK(mc.set_file_info(0, 0, "/G", t, MemCard::kReadable) == 0);  // creation time only
  CHECK(mc.get_dir(0, 0, "/G", 0, 1, list) == 1 && list[0].created.year == 1999 && list[0].created.day == 31 && list[0].modified.year == 2007);
  CHECK(mc.set_file_info(0, 0, "/G", t, MemCard::kWriteable) == 0);  // modification time only
  CHECK(mc.get_dir(0, 0, "/G", 0, 1, list) == 1 && list[0].created.year == 1999 && list[0].modified.year == 2001 && list[0].modified.month == 2);
  CHECK(mc.set_file_info(0, 0, "/NOPE", t, MemCard::kReadable) == MemCard::kNoEntry);
  CHECK(mc.set_file_info(0, 0, "/G", t, MemCard::kFile) == MemCard::kNoEntry);  // renaming to an empty name

  // persistence: everything is in the image file
  mc.detach();
  MemCard again;
  CHECK(again.attach(kImage));
  CHECK(again.detect(0, 0) == MemCard::kChangedCard);
  CHECK(again.detect(0, 0) == 0);
  CHECK(again.get_dir(0, 0, "/*", 0, 8, list) == 1 && names(list)[0] == "G" && list[0].created.year == 1999);
  CHECK(again.free_clusters(0, 0) == kFreeAtFormat - 1);  // the root grew a second cluster for its third entry

  // reinsert (the IOP was rebooted): handles are gone, the card is "changed" once
  const int fd = again.open(0, 0, "/G", 1);
  CHECK(fd == 0);
  again.reinsert();
  CHECK(again.read(fd, &t, 1) == MemCard::kDeniedPermit);
  CHECK(again.detect(0, 0) == MemCard::kChangedCard);
  CHECK(again.detect(0, 0) == 0);
  again.detach();
  std::remove(kImage);
}

void test_full_device_and_growth() {
  std::remove(kImage);
  MemCard mc;
  CHECK(mc.attach(kImage, 1u << 20));  // 1024 clusters: 8 + 1 + 4 before the FAT data, 16 reserved -> 995 allocatable
  mc.detect(0, 0);
  CHECK(mc.format(0, 0) == 0);
  CHECK(mc.free_clusters(0, 0) == 994);
  const int fd = mc.open(0, 0, "/BIG", MemCard::kCreateFile | 3);  // the root grows: 993 left
  CHECK(fd == 0 && mc.free_clusters(0, 0) == 993);
  const auto data = pattern(1024 * 993);
  CHECK(mc.write(fd, data.data(), static_cast<int>(data.size())) == static_cast<int>(data.size()));
  CHECK(mc.free_clusters(0, 0) == 0);
  CHECK(mc.write(fd, data.data(), 1) == MemCard::kFullDevice);
  CHECK(mc.write(fd, data.data(), 1) == MemCard::kDeniedPermit);  // the handle is gone after the failure
  CHECK(mc.open(0, 0, "/S", MemCard::kCreateDir) == MemCard::kFullDevice);
  CHECK(mc.open(0, 0, "/T", MemCard::kCreateFile | 3) == 0);  // a file entry fits in the root's free slot
  mc.close(0);
  std::vector<MemCard::DirEntry> list;
  CHECK(mc.get_dir(0, 0, "/BIG", 0, 1, list) == 1 && list[0].size == data.size());
  std::vector<std::uint8_t> back(data.size());
  const int rd = mc.open(0, 0, "/BIG", 1);
  CHECK(rd >= 0 && mc.read(rd, back.data(), static_cast<int>(back.size())) == static_cast<int>(back.size()) && back == data);
  mc.close(rd);
  CHECK(mc.remove(0, 0, "/BIG") == 0);
  CHECK(mc.free_clusters(0, 0) == 993);

  // many entries in one directory: every second entry needs a new cluster; deleted slots are reused first
  for (int i = 0; i < 40; ++i) {
    const std::string n = "/F" + std::to_string(i);
    CHECK(mc.open(0, 0, n, MemCard::kCreateFile | 3) >= 0);
    mc.close(0);
  }
  CHECK(mc.get_dir(0, 0, "/F*", 0, 100, list) == 40);
  const int free_before = mc.free_clusters(0, 0);
  CHECK(mc.remove(0, 0, "/F3") == 0 && mc.remove(0, 0, "/F7") == 0);
  CHECK(mc.open(0, 0, "/NEW", MemCard::kCreateFile | 3) >= 0);
  mc.close(0);
  CHECK(mc.free_clusters(0, 0) == free_before);  // no growth: it took a deleted slot
  CHECK(mc.get_dir(0, 0, "/*", 0, 100, list) == 40);
  CHECK(names(list)[4] == "NEW");  // in the slot of F3: slot 2 holds F0 (BIG's), 3 holds T, then F1, F2, F3

  mc.detach();
  std::remove(kImage);
}

// ---- through SIF RPC ------------------------------------------------------------------------------------------------------

constexpr u32 kPktBuf = 0x300000;
constexpr u32 kScratch = 0x310000;
constexpr u32 kPort0 = 0, kSlot0 = 0;

s32 g_main = 0;
std::vector<u32> g_cids;

s32 sys(Cpu& c, int nr, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0) {
  c.r[3].d[0] = static_cast<u64>(static_cast<s64>(nr));
  c.r[4].d[0] = a0;
  c.r[5].d[0] = a1;
  c.r[6].d[0] = a2;
  c.r[7].d[0] = a3;
  do_syscall(c, 0);
  return static_cast<s32>(c.r[2].d[0]);
}

void sif0_handler(Cpu& c) {
  Memory& m = *c.mem;
  if (m.rd<u8>(kPktBuf) == 0) return;
  g_cids.push_back(m.rd<u32>(kPktBuf + 8));
  std::memcpy(m.ptr(kScratch + 0x8000, 64), m.ptr(kPktBuf, 64), 64);
  m.wr<u8>(kPktBuf, 0);
  sys(c, -52, static_cast<u32>(g_main));
}
void alarm_handler(Cpu& c) { sys(c, -52, static_cast<u32>(g_main)); }

void send_cmd(Cpu& c, u32 cid, const std::vector<u32>& words, u32 payload_src = 0, u32 payload_dest = 0, u32 payload_size = 0, u32 opt = 0) {
  Memory& m = *c.mem;
  const u32 pkt = kScratch + 0x1000, list = kScratch + 0x2000;
  for (u32 i = 0; i < 16; ++i) m.wr<u32>(pkt + 4 * i, 0);
  m.wr<u32>(pkt, 16 + static_cast<u32>(words.size()) * 4);
  m.wr<u32>(pkt + 8, cid);
  m.wr<u32>(pkt + 12, opt);
  for (std::size_t i = 0; i < words.size(); ++i) m.wr<u32>(pkt + 16 + 4 * static_cast<u32>(i), words[i]);
  u32 n = 0;
  if (payload_size) {
    m.wr<u32>(list, payload_src);
    m.wr<u32>(list + 4, payload_dest);
    m.wr<u32>(list + 8, payload_size);
    m.wr<u32>(list + 12, 0);
    ++n;
  }
  m.wr<u32>(list + 16 * n, pkt);
  m.wr<u32>(list + 16 * n + 4, 0x1F000);
  m.wr<u32>(list + 16 * n + 8, 64);
  m.wr<u32>(list + 16 * n + 12, 0x44);
  ++n;
  CHECK(sys(c, 119, list, n) != 0);
}

// An EE program talking to mcserv: libmc's requests, the one-word result, buffers in EE memory.
struct Mc {
  Cpu& c;
  Memory& m;
  u32 sd = 0, buf = 0;
  static constexpr u32 kSend = kScratch + 0x3000, kRecv = kScratch + 0x4000;
  static constexpr u32 kEnd = 0x360000, kData = 0x370000, kTable = 0x380000, kInfo = 0x390000, kCur = 0x3A0000;

  void put(std::vector<u8>& v, u32 off, u32 x) { std::memcpy(v.data() + off, &x, 4); }

  void bind() {
    g_cids.clear();
    send_cmd(c, 0x80000009, {0x5, kScratch + 0x1000, 1, 0x330000, 0x80000400});
    wait(1);
    sd = m.rd<u32>(kScratch + 0x8000 + 36);
    buf = m.rd<u32>(kScratch + 0x8000 + 40);
  }
  // sleeps in short alarms until `n` command packets have arrived
  void wait(std::size_t n) {
    for (int i = 0; i < 400 && g_cids.size() < n; ++i) {
      sys(c, 24, 100, 0x100200, 0);
      sys(c, 50);
    }
    CHECK(g_cids.size() >= n);
  }
  s32 call(u32 fno, const std::vector<u8>& req, u32 rsize = 4) {
    m.wr<u32>(kRecv, 0xDEADBEEF);
    std::memcpy(m.ptr(kSend, req.size()), req.data(), req.size());
    g_cids.clear();
    send_cmd(c, 0x8000000A, {0x5, kScratch + 0x1000, 2, 0x330000, fno, static_cast<u32>(req.size()), kRecv, rsize, 1, sd}, kSend, buf,
             static_cast<u32>(req.size()));
    wait(1);
    return static_cast<s32>(m.rd<u32>(kRecv));
  }
  std::vector<u8> desc(s32 fd, s32 port, s32 slot, s32 size, s32 offset, s32 origin, u32 buffer, u32 param, const void* data = nullptr, std::size_t n = 0) {
    std::vector<u8> r(48, 0);
    put(r, 0, static_cast<u32>(fd));
    put(r, 4, static_cast<u32>(port));
    put(r, 8, static_cast<u32>(slot));
    put(r, 12, static_cast<u32>(size));
    put(r, 16, static_cast<u32>(offset));
    put(r, 20, static_cast<u32>(origin));
    put(r, 24, buffer);
    put(r, 28, param);
    if (data) std::memcpy(r.data() + 32, data, n);
    return r;
  }
  std::vector<u8> named(const std::string& name, s32 flags, s32 maxent = 0, u32 table = 0, s32 port = 0, s32 slot = 0) {
    std::vector<u8> r(20 + 1024, 0);
    put(r, 0, static_cast<u32>(port));
    put(r, 4, static_cast<u32>(slot));
    put(r, 8, static_cast<u32>(flags));
    put(r, 12, static_cast<u32>(maxent));
    put(r, 16, table);
    std::memcpy(r.data() + 20, name.c_str(), name.size());
    return r;
  }
  // mcGetInfo (XMCSERV numbering): returns the result; type, free and formatted come back through the end parameter
  s32 info(s32 port, s32 slot, s32& type, s32& fre, s32& fmt) {
    std::memset(m.ptr(kEnd, 192), 0x55, 192);
    const s32 r = call(1, desc(0, port, slot, 1, 1, 1, 0, kEnd));
    type = static_cast<s32>(m.rd<u32>(kEnd));
    fre = static_cast<s32>(m.rd<u32>(kEnd + 4));
    fmt = static_cast<s32>(m.rd<u32>(kEnd + 144));
    return r;
  }
  s32 open(const std::string& name, s32 flags) { return call(2, named(name, flags)); }
  s32 mkdir(const std::string& name) { return open(name, 0x40); }
  s32 close(s32 fd) { return call(3, desc(fd, 0, 0, 0, 0, 0, 0, 0)); }
  s32 seek(s32 fd, s32 off, s32 origin) { return call(4, desc(fd, 0, 0, 0, off, origin, 0, 0)); }
  s32 read(s32 fd, u32 dst, s32 n) { return call(5, desc(fd, 0, 0, n, 0, 0, dst, kEnd)); }
  s32 write(s32 fd, u32 src, s32 n, s32 head = 0, const void* head_bytes = nullptr) { return call(6, desc(fd, 0, 0, n, 0, head, src, 0, head_bytes, static_cast<std::size_t>(head))); }
  s32 getdir(const std::string& pattern, s32 mode, s32 maxent) { return call(0xD, named(pattern, mode, maxent, kTable)); }
  std::string entry_name_at(int i) { return std::string(reinterpret_cast<const char*>(m.ptr(kTable + 64u * static_cast<u32>(i) + 32, 32))); }
  u32 entry_attr_at(int i) { return m.rd<u16>(kTable + 64u * static_cast<u32>(i) + 20); }
  u32 entry_size_at(int i) { return m.rd<u32>(kTable + 64u * static_cast<u32>(i) + 16); }
};

// The sequence a game of the Tales series runs for one save slot (seen in Tales of the Abyss, US): make the save directory, then for each
// of its files create, write, flush, close; a second save into the same slot deletes the files and the directory and writes them again.
// The card keeps exactly the same clusters in use after the second save, and a new process (a new attach) reads the files back.
void test_save_slot_cycle() {
  std::remove(kImage);
  struct File { const char* name; std::size_t size; unsigned mul; };
  const File files[] = {{"SAVE_000", 49096, 7}, {"game.ico", 20304, 11}, {"icon.sys", 964, 13}};
  const auto save = [&](MemCard& mc, unsigned salt) {
    CHECK(mc.open(0, 0, "/BASLUS-21386_SLOT", MemCard::kCreateDir) == 0);
    for (const File& f : files) {
      const int fd = mc.open(0, 0, std::string("/BASLUS-21386_SLOT/") + f.name, MemCard::kCreateFile | MemCard::kWriteable | MemCard::kReadable);
      CHECK(fd >= 0);
      const auto data = pattern(f.size, f.mul + salt);
      CHECK(mc.write(fd, data.data(), static_cast<int>(data.size())) == static_cast<int>(data.size()));
      CHECK(mc.flush(fd) == 0);
      CHECK(mc.close(fd) == 0);
    }
  };
  const auto check_back = [&](MemCard& mc, unsigned salt) {
    for (const File& f : files) {
      const int fd = mc.open(0, 0, std::string("/BASLUS-21386_SLOT/") + f.name, MemCard::kReadable);
      CHECK(fd >= 0);
      std::vector<std::uint8_t> back(f.size);
      CHECK(mc.read(fd, back.data(), static_cast<int>(back.size())) == static_cast<int>(back.size()));
      CHECK(back == pattern(f.size, f.mul + salt));
      mc.close(fd);
    }
  };
  int free_after_first = 0;
  {
    MemCard mc;
    CHECK(mc.attach(kImage));
    mc.detect(0, 0);
    CHECK(mc.format(0, 0) == 0);
    save(mc, 0);
    free_after_first = mc.free_clusters(0, 0);
    // the root grows by a cluster for its third entry (1), the directory takes 3 (five entries), the files 48 + 20 + 1
    CHECK(free_after_first == kFreeAtFormat - (1 + 3 + 48 + 20 + 1));
  }
  {
    MemCard mc;  // a new process on the same image
    CHECK(mc.attach(kImage));
    CHECK(mc.detect(0, 0) == MemCard::kChangedCard);
    CHECK(mc.free_clusters(0, 0) == free_after_first);
    check_back(mc, 0);
    std::vector<MemCard::DirEntry> list;
    CHECK(mc.get_dir(0, 0, "/BASLUS-21386_SLOT/*", 0, 16, list) == 5);
    for (const File& f : files) CHECK(mc.remove(0, 0, std::string("/BASLUS-21386_SLOT/") + f.name) == 0);
    CHECK(mc.remove(0, 0, "/BASLUS-21386_SLOT") == 0);
    CHECK(mc.free_clusters(0, 0) == kFreeAtFormat - 1);  // the root directory keeps the cluster it grew by (as mcman does)
    save(mc, 1);
    CHECK(mc.free_clusters(0, 0) == free_after_first);
    check_back(mc, 1);
  }
  std::remove(kImage);
}

void test_rpc(bool first_run) {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  iop.attach(kernel);
  iop.set_memcard_path(kImage, false);  // a new card stays unformatted: the service must report that
  CHECK(iop.memcard() != nullptr);
  if (iop.memcard()) iop.memcard()->set_clock(fixed_time);
  FuncEntry t[] = {{0x100100, sif0_handler}, {0x100200, alarm_handler}};
  register_functions(t, 2);
  g_cids.clear();
  kernel.run([&](Cpu& c) {
    Memory& m = *c.mem;
    g_main = sys(c, 47);
    sys(c, 18, 5, 0x100100, 0, 0);
    sys(c, 22, 5);
    send_cmd(c, 0x80000002, {kPktBuf});
    send_cmd(c, 0x80000002, {}, 0, 0, 0, 1);
    sys(c, 50);
    Mc mc{c, m};
    mc.bind();
    CHECK(mc.sd != 0);
    m.wr<u32>(0x330000 + 36, mc.sd);
    m.wr<u32>(0x330000 + 20, mc.buf);

    // libmc's start: flush with an invalid descriptor tells the old numbering from the new, then init (result, versions)
    CHECK(mc.call(0x0A, mc.desc(-1, 0, 0, 0, 0, 0, 0, 0)) == -5);
    CHECK(mc.call(0x7A, mc.desc(-1, 0, 0, 0, 0, 0, 0, 0)) == -5);
    CHECK(mc.call(0xFE, mc.desc(-1, 0, 0, 0, 0, 0, 0, 0), 12) == 0);
    CHECK(m.rd<u32>(Mc::kRecv + 4) >= 0x205 && m.rd<u32>(Mc::kRecv + 8) >= 0x206);

    s32 type = -1, fre = -1, fmt = -1;
    if (first_run) {
      // a new card: "changed" once, then a present card whose `formatted` word is 0 (XMCSERV); the old numbering folds it into -2
      CHECK(mc.info(0, 0, type, fre, fmt) == -1 && type == 2 && fre == 0 && fmt == 0);
      CHECK(mc.info(0, 0, type, fre, fmt) == 0 && type == 2 && fre == 0 && fmt == 0);
      CHECK(mc.info(0, 0, type, fre, fmt) == 0 && type == 2 && fre == 0 && fmt == 0);  // and it stays so
      CHECK(mc.call(0x78, mc.desc(0, 0, 0, 1, 1, 0, 0, Mc::kEnd)) == -2);
      CHECK(mc.open("/X", 0x203) == -2);
      CHECK(mc.call(0x10, mc.desc(0, 0, 0, 0, 0, 0, 0, 0)) == 0);  // format
    } else {
      CHECK(mc.info(0, 0, type, fre, fmt) == -1 && type == 2 && fmt == 1);  // the card of the last run
    }
    // no card in the other slots
    CHECK(mc.info(1, 0, type, fre, fmt) == -12 && type == 0 && fre == 0 && fmt == 0);
    CHECK(mc.info(0, 1, type, fre, fmt) == -12 && type == 0);

    if (first_run) {
      CHECK(mc.info(0, 0, type, fre, fmt) == 0 && type == 2 && fre == kFreeAtFormat && fmt == 1);
      // the old numbering of mcGetInfo: type and free in a 64-byte block, no formatted word
      std::memset(m.ptr(Mc::kEnd, 192), 0x55, 192);
      CHECK(mc.call(0x78, mc.desc(0, 0, 0, 1, 1, 0, 0, Mc::kEnd)) == 0);
      CHECK(m.rd<u32>(Mc::kEnd) == 2 && m.rd<u32>(Mc::kEnd + 4) == static_cast<u32>(kFreeAtFormat) && m.rd<u32>(Mc::kEnd + 64) == 0x55555555);

      CHECK(mc.mkdir("/SAVE") == 0);
      CHECK(mc.info(0, 0, type, fre, fmt) == 0 && fre == kFreeAtFormat - 2);
      CHECK(mc.mkdir("/SAVE") == -4);
      const s32 fd = mc.open("/SAVE/DATA.BIN", 0x203);
      CHECK(fd == 0);
      CHECK(mc.info(0, 0, type, fre, fmt) == 0 && fre == kFreeAtFormat - 3);  // SAVE grew by a cluster
      const auto data = pattern(3000);
      std::memcpy(m.ptr(Mc::kData, 3000), data.data(), 3000);
      CHECK(mc.write(fd, Mc::kData, 3000) == 3000);
      const std::uint8_t tail[5] = {1, 2, 3, 4, 5};  // libmc sends the bytes before a 16-byte boundary in the request itself
      CHECK(mc.write(fd, 0, 0, 5, tail) == 5);
      CHECK(mc.info(0, 0, type, fre, fmt) == 0 && fre == kFreeAtFormat - 6);  // 3005 bytes: three clusters
      CHECK(mc.close(fd) == 0);
      CHECK(mc.write(fd, Mc::kData, 10) == -5);
    }

    if (first_run) {
      // directory listings with entry records
      s32 n = mc.getdir("/SAVE/*", 0, 16);
      CHECK(n == 3);
      CHECK(mc.entry_name_at(0) == "." && mc.entry_name_at(1) == ".." && mc.entry_name_at(2) == "DATA.BIN");
      CHECK(mc.entry_attr_at(0) == 0x8427 && mc.entry_attr_at(2) == 0x8497);
      CHECK(mc.entry_size_at(2) == 3005 && mc.entry_size_at(0) == 0);
      CHECK(m.rd<u8>(Mc::kTable + 128 + 0) == 0 && m.rd<u8>(Mc::kTable + 128 + 1) == 5 && m.rd<u8>(Mc::kTable + 128 + 2) == 4 &&
            m.rd<u8>(Mc::kTable + 128 + 3) == 3 && m.rd<u8>(Mc::kTable + 128 + 4) == 2 && m.rd<u8>(Mc::kTable + 128 + 5) == 1 &&
            m.rd<u16>(Mc::kTable + 128 + 6) == 2007);  // created: 2007-01-02 03:04:05
      CHECK(mc.getdir("/*", 0, 16) == 1 && mc.entry_name_at(0) == "SAVE" && mc.entry_attr_at(0) == 0x8427);
      CHECK(mc.getdir("/SAVE/D*.B?N", 0, 16) == 1);
      CHECK(mc.getdir("/SAVE/Z*", 0, 16) == 0);
      CHECK(mc.getdir("/NOPE/*", 0, 16) == -4);
      CHECK(mc.getdir("/SAVE/*", 0, 2) == 2 && mc.entry_name_at(1) == "..");
      CHECK(mc.getdir("/SAVE/*", 1, 2) == 1 && mc.entry_name_at(0) == "DATA.BIN");  // continued

      // read it back (new numbering of mcRead: end parameter filled with zeros, data straight into the buffer)
      const s32 rd = mc.open("/SAVE/DATA.BIN", 1);
      CHECK(rd == 0);
      std::memset(m.ptr(Mc::kData + 0x1000, 4096), 0xEE, 4096);
      std::memset(m.ptr(Mc::kEnd, 192), 0x55, 192);
      CHECK(mc.read(rd, Mc::kData + 0x1000, 4000) == 3005);
      const auto data = pattern(3000);
      CHECK(std::memcmp(m.ptr(Mc::kData + 0x1000, 3000), data.data(), 3000) == 0);
      CHECK(m.rd<u8>(Mc::kData + 0x1000 + 3000) == 1 && m.rd<u8>(Mc::kData + 0x1000 + 3004) == 5);
      CHECK(m.rd<u8>(Mc::kData + 0x1000 + 3005) == 0xEE);  // nothing past the end
      CHECK(m.rd<u32>(Mc::kEnd) == 0 && m.rd<u32>(Mc::kEnd + 4) == 0 && m.rd<u32>(Mc::kEnd + 8) == 0);  // size1, size2, dest1: no fix-up
      CHECK(mc.read(rd, Mc::kData + 0x1000, 100) == 0);
      CHECK(mc.seek(rd, -10, 2) == 2995);
      CHECK(mc.read(rd, Mc::kData + 0x1000, 100) == 10);
      CHECK(mc.seek(rd, 0, 0) == 0);
      CHECK(mc.close(rd) == 0);

      // chdir returns the new directory in the buffer given; relative names work afterwards
      {
        auto req = mc.named("/SAVE", 0, 0, Mc::kCur);
        CHECK(mc.call(0xC, req) == 0);
        CHECK(std::strcmp(reinterpret_cast<const char*>(m.ptr(Mc::kCur, 1024)), "/SAVE") == 0);
        const s32 r2 = mc.open("DATA.BIN", 1);
        CHECK(r2 == 0 && mc.close(r2) == 0);
        CHECK(mc.call(0xC, mc.named("..", 0, 0, Mc::kCur)) == 0);
        CHECK(std::strcmp(reinterpret_cast<const char*>(m.ptr(Mc::kCur, 1024)), "/") == 0);
      }

      // rename through mcSetFileInfo (flags 0x10, new name in the record), then entry space and delete
      {
        std::uint8_t rec[64] = {};
        std::memcpy(rec + 32, "NEW.BIN", 8);
        std::memcpy(m.ptr(Mc::kInfo, 64), rec, 64);
        CHECK(mc.call(0xE, mc.named("/SAVE/DATA.BIN", 0x10, 0, Mc::kInfo)) == 0);
        CHECK(mc.open("/SAVE/DATA.BIN", 1) == -4);
        CHECK(mc.call(0x12, mc.named("/SAVE", 0)) == 1);  // three entries (odd): one more fits in the cluster
        CHECK(mc.call(0xF, mc.named("/SAVE", 0)) == -6);
        CHECK(mc.call(0xF, mc.named("/SAVE/NEW.BIN", 0)) == 0);
        CHECK(mc.info(0, 0, type, fre, fmt) == 0 && fre == kFreeAtFormat - 3);  // its three clusters are free again

      }

      // a file that stays for the next run
      const s32 keep = mc.open("/SAVE/KEEP", 0x203);
      CHECK(keep >= 0);
      CHECK(mc.write(keep, Mc::kData, 1500) == 1500);
      CHECK(mc.close(keep) == 0);
      CHECK(mc.info(0, 0, type, fre, fmt) == 0 && fre == kFreeAtFormat - 5);
    }
    if (!first_run) {
      // from the second run on: the card of the first run, found again with its contents (the first run left /SAVE/KEEP of 1500 bytes)
      CHECK(mc.info(0, 0, type, fre, fmt) == 0 && type == 2 && fre == kFreeAtFormat - 5 && fmt == 1);
      CHECK(mc.getdir("/SAVE/KEEP", 0, 4) == 1 && mc.entry_size_at(0) == 1500);
      const s32 r = mc.open("/SAVE/KEEP", 1);
      CHECK(r == 0 && mc.read(r, Mc::kData, 4000) == 1500 && mc.close(r) == 0);
    }
    // the limit of open files
    s32 fds[3];
    for (int i = 0; i < 3; ++i) fds[i] = mc.open("/SAVE/KEEP", 1);
    CHECK(fds[0] == 0 && fds[1] == 1 && fds[2] == 2);
    CHECK(mc.open("/SAVE/KEEP", 1) == -7);
    for (int i = 0; i < 3; ++i) CHECK(mc.close(fds[i]) == 0);
    // erase/read/write page are not offered
    CHECK(mc.call(0x7D, mc.desc(0, 0, 0, 0, 0, 0, 0, 0)) == -5);
    // unformat at the end of the second run only; the first leaves its card for it
    if (!first_run) {
      CHECK(mc.call(0x11, mc.desc(0, 0, 0, 0, 0, 0, 0, 0)) == 0);
      CHECK(mc.info(0, 0, type, fre, fmt) == 0 && type == 2 && fmt == 0);
      CHECK(mc.open("/SAVE/KEEP", 1) == -2);
    }
  });
}

void test_rpc_no_card() {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  iop.attach(kernel);
  CHECK(iop.memcard() == nullptr);
  iop.set_memcard_path("");
  CHECK(iop.memcard() == nullptr);
  FuncEntry t[] = {{0x100100, sif0_handler}, {0x100200, alarm_handler}};
  register_functions(t, 2);
  g_cids.clear();
  kernel.run([&](Cpu& c) {
    Memory& m = *c.mem;
    g_main = sys(c, 47);
    sys(c, 18, 5, 0x100100, 0, 0);
    sys(c, 22, 5);
    send_cmd(c, 0x80000002, {kPktBuf});
    send_cmd(c, 0x80000002, {}, 0, 0, 0, 1);
    sys(c, 50);
    Mc mc{c, m};
    mc.bind();
    m.wr<u32>(0x330000 + 36, mc.sd);
    m.wr<u32>(0x330000 + 20, mc.buf);
    CHECK(mc.call(0xFE, mc.desc(-1, 0, 0, 0, 0, 0, 0, 0), 12) == 0);
    s32 type = -1, fre = -1, fmt = -1;
    CHECK(mc.info(0, 0, type, fre, fmt) == -12 && type == 0 && fre == 0 && fmt == 0);
    CHECK(mc.open("/X", 0x203) == -12);
    CHECK(mc.call(0x10, mc.desc(0, 0, 0, 0, 0, 0, 0, 0)) == -12);
    CHECK(mc.close(0) == -5);
  });
}

}  // namespace

int main() {
  test_card_states();
  test_files_and_dirs();
  test_set_file_info_and_slots();
  test_full_device_and_growth();
  test_save_slot_cycle();
  std::remove(kImage);
  test_rpc_no_card();
  test_rpc(true);   // formats and fills a card
  test_rpc(false);  // a second program run finds it again
  std::remove(kImage);
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("ok");
  return 0;
}
