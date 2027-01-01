// SPDX-License-Identifier: GPL-3.0-or-later
// Tests of the IOP layer: the SIF command protocol as the EE's libraries speak it (bind, call, answers through the SIF0 interrupt),
// and the ISO 9660 reader. Guest code is C++ functions registered like recompiled functions.
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "ps2rt/disc.hpp"
#include "ps2rt/iop.hpp"
#include "ps2rt/iop_runtime.hpp"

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

s32 sys(Cpu& c, int nr, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0) {
  c.r[3].d[0] = static_cast<u64>(static_cast<s64>(nr));
  c.r[4].d[0] = a0;
  c.r[5].d[0] = a1;
  c.r[6].d[0] = a2;
  c.r[7].d[0] = a3;
  do_syscall(c, 0);
  return static_cast<s32>(c.r[2].d[0]);
}

constexpr u32 kPktBuf = 0x300000;   // the EE's command receive buffer
constexpr u32 kScratch = 0x310000;  // packets and buffers of the test

s32 g_main = 0;
std::vector<u32> g_cids;  // command ids the SIF0 handler saw
std::vector<u32> g_opts;  // and their option words

// The EE side of _SifCmdIntHandler: copy the packet out of the buffer, free it, wake the main thread.
void sif0_handler(Cpu& c) {
  Memory& m = *c.mem;
  if (m.rd<u8>(kPktBuf) == 0) return;
  g_cids.push_back(m.rd<u32>(kPktBuf + 8));
  g_opts.push_back(m.rd<u32>(kPktBuf + 12));
  std::memcpy(m.ptr(kScratch + 0x8000, 64), m.ptr(kPktBuf, 64), 64);  // keep it for the checks
  m.wr<u8>(kPktBuf, 0);
  sys(c, -52, static_cast<u32>(g_main));
}

void alarm_handler(Cpu& c) { sys(c, -52, static_cast<u32>(g_main)); }

// Sends one command packet (and an optional payload DMA'd first) the way _SifSendCmd does.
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

// An RPC server of the test: every word of the request comes back plus one; the second word of the reply tells the call number.
void echo_plus_one(Iop&, RpcCall& c) {
  c.recv.assign(c.recv.size(), 0);
  for (std::size_t i = 0; i + 4 <= c.send.size() && i + 4 <= c.recv.size(); i += 4) {
    u32 w;
    std::memcpy(&w, c.send.data() + i, 4);
    w += 1 + c.fno;
    std::memcpy(c.recv.data() + i, &w, 4);
  }
}

struct Env {
  std::unique_ptr<Memory> mem = std::make_unique<Memory>();
  VirtualClock clock;
  std::unique_ptr<Kernel> kernel;
  std::unique_ptr<Iop> iop;
  Env() {
    KernelConfig cfg;
    cfg.clock = &clock;
    kernel = std::make_unique<Kernel>(*mem, cfg);
    iop = std::make_unique<Iop>(*mem, nullptr);
    iop->add_service(0x80001234, echo_plus_one);
    iop->attach(*kernel);
    FuncEntry t[] = {{0x100100, sif0_handler}, {0x100200, alarm_handler}};
    register_functions(t, 2);
    g_cids.clear();
  }
};

void wait_for_packet(Cpu& c) { sys(c, 50); }  // SleepThread: the SIF0 handler wakes us

void test_sif_protocol() {
  Env e;
  e.kernel->run([&e](Cpu& c) {
    Memory& m = *c.mem;
    g_main = sys(c, 47);
    sys(c, 18, 5, 0x100100, 0, 0);  // AddDmacHandler(SIF0)
    sys(c, 22, 5);                  // EnableDmac(SIF0)
    // sceSifInitCmd's last step: tell the IOP where the receive buffer is.
    send_cmd(c, 0x80000002, {kPktBuf});
    // The RPC layer's start: the IOP answers with software register 0.
    send_cmd(c, 0x80000002, {}, 0, 0, 0, 1);  // opt = 1 selects the RPC initialisation
    wait_for_packet(c);
    CHECK(g_cids.size() == 1 && g_cids[0] == 0x80000001);
    CHECK(m.rd<u32>(kScratch + 0x8000 + 16) == 0 && m.rd<u32>(kScratch + 0x8000 + 20) == 1);

    // Bind to a server that exists, and to one that does not.
    for (u32 sid : {0x80001234u, 0x80009999u}) {
      g_cids.clear();
      send_cmd(c, 0x80000009, {0x5, kScratch + 0x1000, 1, 0x330000, sid});
      wait_for_packet(c);
      CHECK(g_cids.size() == 1 && g_cids[0] == 0x80000008);
      const u32 end = kScratch + 0x8000;
      CHECK(m.rd<u32>(end + 28) == 0x330000);          // the client it answers
      CHECK(m.rd<u32>(end + 32) == 0x80000009);        // to a bind request
      if (sid == 0x80001234u) {
        CHECK(m.rd<u32>(end + 36) != 0 && m.rd<u32>(end + 40) != 0);  // server and its buffer
      } else {
        CHECK(m.rd<u32>(end + 36) == 0);                // no such server: the client sees NULL
        CHECK(e.iop->bind_unanswered(sid));             // remembered: the program asks again until a module registers it
      }
      if (sid == 0x80001234u) {
        m.wr<u32>(0x330000 + 36, m.rd<u32>(end + 36));  // cd->server
        m.wr<u32>(0x330000 + 20, m.rd<u32>(end + 40));  // cd->buf
      }
    }

    e.iop->add_service(0x80009999, echo_plus_one);  // the server registers later: the bind is no longer unanswered
    CHECK(!e.iop->bind_unanswered(0x80009999));

    // A call with a request sent to the server's buffer beforehand; the reply data lands in the recv buffer before the end packet.
    const u32 sd = m.rd<u32>(0x330000 + 36), buf = m.rd<u32>(0x330000 + 20), recv = kScratch + 0x4000, send = kScratch + 0x3000;
    for (u32 i = 0; i < 4; ++i) m.wr<u32>(send + 4 * i, 100 * (i + 1));
    for (u32 i = 0; i < 4; ++i) m.wr<u32>(recv + 4 * i, 0xDEADBEEF);
    g_cids.clear();
    send_cmd(c, 0x8000000A, {0x5, kScratch + 0x1000, 2, 0x330000, 7, 16, recv, 16, 1, sd}, send, buf, 16);
    wait_for_packet(c);
    CHECK(g_cids.size() == 1 && g_cids[0] == 0x80000008);
    CHECK(m.rd<u32>(kScratch + 0x8000 + 32) == 0x8000000A);  // the answer to a call
    for (u32 i = 0; i < 4; ++i) CHECK(m.rd<u32>(recv + 4 * i) == 100 * (i + 1) + 8);  // +1 +fno(7)

    // A call without completion callback (rmode 0): no packet, the EE's own request packet is overwritten with a free one.
    const u32 mine = kScratch + 0x5000;
    m.wr<u32>(mine + 16, 0x1234);  // rec_id
    m.wr<u32>(mine + 24, 0x77);    // rpc_id
    g_cids.clear();
    send_cmd(c, 0x8000000A, {0x5, mine, 2, 0x330000, 3, 16, recv, 16, 0, sd}, send, buf, 16);
    sys(c, 24, 100, 0x100200, 0);  // an alarm a little later
    sys(c, 50);
    CHECK(g_cids.empty());
    CHECK(m.rd<u32>(mine + 16) == 0 && m.rd<u32>(mine + 24) == 0);
    CHECK(m.rd<u32>(recv) == 100 + 4);
  });
}

// ---- the disc -------------------------------------------------------------------------------------------------------------

void put_le32(std::vector<unsigned char>& v, std::size_t at, u32 x) {
  for (int i = 0; i < 4; ++i) v[at + i] = static_cast<unsigned char>(x >> (8 * i));
}

// Directory record: length, ext attr, lsn (both endian), size (both endian), date, flags, ..., name.
void dir_record(std::vector<unsigned char>& sec, std::size_t& at, u32 lsn, u32 size, bool dir, const std::string& name) {
  const std::size_t len = 33 + name.size() + ((33 + name.size()) & 1);
  sec[at] = static_cast<unsigned char>(len);
  put_le32(sec, at + 2, lsn);
  put_le32(sec, at + 10, size);
  sec[at + 25] = dir ? 2 : 0;
  sec[at + 32] = static_cast<unsigned char>(name.size());
  std::memcpy(&sec[at + 33], name.data(), name.size());
  at += len;
}

// A small disc: README.TXT ("hello", 5000 bytes) at sector 22 and DATA/A.BIN ("0123456789") at sector 24.
std::vector<unsigned char> make_test_disc() {
  // Sector 16: volume descriptor with a root at sector 20; the root holds DATA (directory at 21) and README.TXT (sector 22).
  std::vector<unsigned char> img(30 * 2048, 0);
  unsigned char* pvd = &img[16 * 2048];
  pvd[0] = 1;
  std::memcpy(pvd + 1, "CD001", 5);
  std::memcpy(pvd + 40, "TESTDISC", 8);
  std::vector<unsigned char> sec(2048, 0);
  std::size_t at = 0;
  dir_record(sec, at, 20, 2048, true, std::string(1, '\0'));
  dir_record(sec, at, 20, 2048, true, std::string(1, '\1'));
  dir_record(sec, at, 21, 2048, true, "DATA");
  dir_record(sec, at, 22, 5000, false, "README.TXT;1");
  std::memcpy(&img[20 * 2048], sec.data(), 2048);
  std::memcpy(pvd + 156, sec.data(), 34);  // the root record inside the descriptor
  std::vector<unsigned char> sub(2048, 0);
  at = 0;
  dir_record(sub, at, 21, 2048, true, std::string(1, '\0'));
  dir_record(sub, at, 20, 2048, true, std::string(1, '\1'));
  dir_record(sub, at, 24, 10, false, "A.BIN;1");
  std::memcpy(&img[21 * 2048], sub.data(), 2048);
  std::memcpy(&img[22 * 2048], "hello", 5);
  std::memcpy(&img[24 * 2048], "0123456789", 10);

  return img;
}

void test_disc() {
  const std::vector<unsigned char> img = make_test_disc();
  const char* path = "ps2rt_test_disc.iso";
  {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(img.data()), static_cast<std::streamsize>(img.size()));
  }
  Disc d;
  CHECK(d.open(path));
  CHECK(d.label() == "TESTDISC");
  Disc::Entry e;
  CHECK(d.find("cdrom0:\\readme.txt;1", e) && e.lsn == 22 && e.size == 5000 && !e.directory);  // device, case and version are ignored
  CHECK(d.find("/DATA/A.BIN", e) && e.lsn == 24 && e.size == 10);
  CHECK(d.find("DATA", e) && e.directory && e.lsn == 21);
  CHECK(!d.find("DATA/NOPE", e));
  CHECK(!d.find("README.TXT/A", e));  // a file is not a directory
  unsigned char out[4096];
  d.read(22, 2, out);
  CHECK(std::memcmp(out, "hello", 5) == 0 && out[5] == 0);
  d.read(29, 2, out);  // the last sector, then past the end: zeros
  CHECK(out[2048] == 0 && out[4095] == 0);
  std::remove(path);
  Disc bad;
  CHECK(!bad.open("this-file-does-not-exist.iso"));
}

// A PlayStation 1 dump: the same volume in raw 2352-byte Mode 2 sectors (24-byte header, 2048 user bytes, 280 of EDC/ECC), named by a .cue.
void test_disc_raw_cue() {
  const std::vector<unsigned char> iso = make_test_disc();
  std::vector<unsigned char> raw(iso.size() / 2048 * 2352, 0xEE);
  for (std::size_t s = 0; s < iso.size() / 2048; ++s) std::memcpy(&raw[s * 2352 + 24], &iso[s * 2048], 2048);
  {
    std::ofstream f("ps2rt_test_disc (Track 1).bin", std::ios::binary);
    f.write(reinterpret_cast<const char*>(raw.data()), static_cast<std::streamsize>(raw.size()));
    std::ofstream c("ps2rt_test_disc.cue");
    c << "FILE \"ps2rt_test_disc (Track 1).bin\" BINARY\n  TRACK 01 MODE2/2352\n    INDEX 01 00:00:00\n"
         "FILE \"ps2rt_test_disc (Track 2).bin\" BINARY\n  TRACK 02 AUDIO\n    INDEX 01 00:00:00\n";
  }
  for (const char* path : {"ps2rt_test_disc.cue", "ps2rt_test_disc (Track 1).bin"}) {
    Disc d;
    CHECK(d.open(path));
    CHECK(d.label() == "TESTDISC" && d.sectors() == 30);
    Disc::Entry e;
    CHECK(d.find("/DATA/A.BIN", e) && e.lsn == 24 && e.size == 10);
    std::vector<std::uint8_t> file;
    CHECK(d.read_file("README.TXT", file) && file.size() == 5000 && std::memcmp(file.data(), "hello", 5) == 0 && file[5] == 0 && file[4999] == 0);
    std::vector<std::uint8_t> part;
    CHECK(d.read_range("README.TXT", 3, 4, part) && part.size() == 4 && part[0] == 'l' && part[1] == 'o' && part[2] == 0 && part[3] == 0);
    CHECK(d.read_range("README.TXT", 2040, 16, part) && part.size() == 16 && std::memcmp(part.data(), file.data() + 2040, 16) == 0);  // across a sector
    CHECK(d.read_range("README.TXT", 4996, 4, part) && part.size() == 4);
    CHECK(!d.read_range("README.TXT", 4997, 4, part));  // past the end of the file
    CHECK(!d.read_range("NOPE.TXT", 0, 1, part));
  }
  std::remove("ps2rt_test_disc (Track 1).bin");
  std::remove("ps2rt_test_disc.cue");
  Disc missing_track;
  {
    std::ofstream c("ps2rt_test_missing.cue");
    c << "FILE \"nowhere.bin\" BINARY\n";
  }
  CHECK(!missing_track.open("ps2rt_test_missing.cue"));
  std::remove("ps2rt_test_missing.cue");
}

// CRI's CVM archives: a 3-sector header, then an ISO 9660 volume whose sector numbers count from its own start.
void test_disc_cvm() {
  std::vector<unsigned char> img(70 * 2048, 0);
  unsigned char* pvd = &img[16 * 2048];
  pvd[0] = 1;
  std::memcpy(pvd + 1, "CD001", 5);
  std::vector<unsigned char> root(2048, 0);
  std::size_t at = 0;
  dir_record(root, at, 20, 2048, true, std::string(1, '\0'));
  dir_record(root, at, 20, 2048, true, std::string(1, '\1'));
  dir_record(root, at, 30, 40 * 2048, false, "ARC.CVM;1");
  std::memcpy(&img[20 * 2048], root.data(), 2048);
  std::memcpy(pvd + 156, root.data(), 34);
  // the archive at sector 30: header sectors 30..32, volume from 33 (its sector 16 is 49)
  std::memcpy(&img[30 * 2048], "CVMH", 4);
  unsigned char* ipvd = &img[49 * 2048];
  ipvd[0] = 1;
  std::memcpy(ipvd + 1, "CD001", 5);
  std::vector<unsigned char> iroot(2048, 0);
  at = 0;
  dir_record(iroot, at, 20, 2048, true, std::string(1, '\0'));
  dir_record(iroot, at, 20, 2048, true, std::string(1, '\1'));
  dir_record(iroot, at, 21, 2048, true, "SUB");
  dir_record(iroot, at, 22, 6, false, "FILE.BIN;1");
  std::memcpy(&img[53 * 2048], iroot.data(), 2048);  // inner sector 20
  std::memcpy(ipvd + 156, iroot.data(), 34);
  std::vector<unsigned char> isub(2048, 0);
  at = 0;
  dir_record(isub, at, 21, 2048, true, std::string(1, '\0'));
  dir_record(isub, at, 20, 2048, true, std::string(1, '\1'));
  dir_record(isub, at, 23, 3, false, "X.BIN;1");
  std::memcpy(&img[54 * 2048], isub.data(), 2048);  // inner sector 21
  std::memcpy(&img[55 * 2048], "inner!", 6);          // inner sector 22
  std::memcpy(&img[56 * 2048], "abc", 3);             // inner sector 23
  const char* path = "ps2rt_test_cvm.iso";
  {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(img.data()), static_cast<std::streamsize>(img.size()));
  }
  Disc d;
  CHECK(d.open(path));
  Disc::Entry e;
  CHECK(d.find("cdrom0:\\ARC.CVM;1|/FILE.BIN;1", e) && e.lsn == 55 && e.size == 6);  // absolute sector of the inner file
  CHECK(d.find("ARC.CVM|SUB/X.BIN", e) && e.lsn == 56 && e.size == 3);
  CHECK(!d.find("ARC.CVM|SUB/NOPE", e));
  CHECK(!d.find("README.TXT|X", e));
  std::vector<unsigned char> bytes;
  CHECK(d.read_file("ARC.CVM|FILE.BIN", bytes) && bytes.size() == 6 && std::memcmp(bytes.data(), "inner!", 6) == 0);
  CHECK(d.read_file("ARC.CVM|SUB/X.BIN", bytes) && bytes.size() == 3 && std::memcmp(bytes.data(), "abc", 3) == 0);
  std::vector<std::pair<std::string, Disc::Entry>> tree;
  CHECK(d.list_tree("ARC.CVM", tree) && tree.size() == 2);
  std::remove(path);
}


// The file service of this SDK's libc: requests start with a completion semaphore and the address of a result word and end
// with a slot index; the answer is the result stored in EE memory, a record in the slot table and command 0x80000011.
void test_fileio() {
  const std::vector<unsigned char> img = make_test_disc();
  const char* path = "ps2rt_test_fileio.iso";
  {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(img.data()), static_cast<std::streamsize>(img.size()));
  }
  Disc disc;
  CHECK(disc.open(path));
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, &disc);
  iop.attach(kernel);
  FuncEntry t[] = {{0x100100, sif0_handler}, {0x100200, alarm_handler}};
  register_functions(t, 2);
  g_cids.clear();
  g_opts.clear();
  kernel.run([&](Cpu& c) {
    Memory& m = *c.mem;
    g_main = sys(c, 47);
    sys(c, 18, 5, 0x100100, 0, 0);
    sys(c, 22, 5);
    send_cmd(c, 0x80000002, {kPktBuf});
    send_cmd(c, 0x80000002, {}, 0, 0, 0, 1);
    wait_for_packet(c);
    g_cids.clear();
    send_cmd(c, 0x80000009, {0x5, kScratch + 0x1000, 1, 0x330000, 0x80000001});
    wait_for_packet(c);
    const u32 sd = m.rd<u32>(kScratch + 0x8000 + 36), buf = m.rd<u32>(kScratch + 0x8000 + 40);
    CHECK(sd != 0);
    m.wr<u32>(0x330000 + 36, sd);
    m.wr<u32>(0x330000 + 20, buf);
    const u32 send = kScratch + 0x3000, recv = kScratch + 0x4000, table = 0x340000, result = kScratch + 0x6000, data = 0x350000;
    auto call = [&](u32 fno, u32 size, u32 expect_commands) {
      g_cids.clear();
      g_opts.clear();
      send_cmd(c, 0x8000000A, {0x5, kScratch + 0x1000, 2, 0x330000, fno, size, recv, 8, 1, sd}, send, buf, size);
      for (int i = 0; i < 20 && g_cids.size() < expect_commands; ++i) {
        sys(c, 24, 100, 0x100200, 0);
        sys(c, 50);
      }
      CHECK(g_cids.size() == expect_commands);
    };
    // initialisation: the table that receives the completion records; the reply is the version
    m.wr<u32>(send, table);
    m.wr<u32>(send + 4, table + 0x440);
    call(255, 8, 1);
    CHECK(m.rd<u32>(recv) == 0x30303033);
    // open README.TXT: request = semaphore, result address, 4, flags, 0, path at 20, slot index in the last word
    std::vector<u8> req(1048, 0);
    auto put = [&](u32 off, u32 v) { std::memcpy(req.data() + off, &v, 4); };
    put(0, 23);
    put(4, result);
    put(8, 4);
    put(12, 1);
    std::memcpy(req.data() + 20, "cdrom0:\\README.TXT;1", 20);
    put(1044, 3);
    std::memcpy(m.ptr(send, 1048), req.data(), 1048);
    m.wr<u32>(result, 0xDEAD);
    call(0, 1048, 2);
    const s32 fd = static_cast<s32>(m.rd<u32>(result));
    CHECK(fd >= 0);
    bool saw_completion = false;
    for (std::size_t i = 0; i < g_cids.size(); ++i) {
      if (g_cids[i] == 0x80000011) {
        saw_completion = true;
        CHECK(g_opts[i] == 3);  // the slot index of the request
      }
    }
    CHECK(saw_completion);
    const u32 slot = table + 1088 * 3;
    CHECK(m.rd<u32>(slot) == 23);  // the semaphore to signal
    CHECK(m.rd<u32>(slot + 12) == 0);  // nothing to copy
    // read 6 bytes: descriptor at 12, buffer at 16, size at 20, slot index at 28
    std::vector<u8> rd(32, 0);
    std::memcpy(rd.data() + 4, &result, 4);
    std::memcpy(rd.data() + 12, &fd, 4);
    const u32 dst = data, n = 6, idx = 5;
    std::memcpy(rd.data() + 16, &dst, 4);
    std::memcpy(rd.data() + 20, &n, 4);
    std::memcpy(rd.data() + 28, &idx, 4);
    std::memcpy(m.ptr(send, 32), rd.data(), 32);
    call(2, 32, 2);
    CHECK(m.rd<u32>(result) == 6);
    CHECK(std::memcmp(m.ptr(data, 6), "hello\0", 6) == 0);
    // seek to the end (whence 2), then a read finds nothing
    std::vector<u8> sk(28, 0);
    const u32 off = 0, whence = 2, idx2 = 6;
    std::memcpy(sk.data() + 4, &result, 4);
    std::memcpy(sk.data() + 12, &fd, 4);
    std::memcpy(sk.data() + 16, &off, 4);
    std::memcpy(sk.data() + 20, &whence, 4);
    std::memcpy(sk.data() + 24, &idx2, 4);
    std::memcpy(m.ptr(send, 28), sk.data(), 28);
    call(4, 28, 2);
    CHECK(m.rd<u32>(result) == 5000);
    std::memcpy(m.ptr(send, 32), rd.data(), 32);
    call(2, 32, 2);
    CHECK(m.rd<u32>(result) == 0);
  });
  std::remove(path);
}


// The drive's N-command read (cdvd 0x80000595, function 1): the data reaches the buffer when the read completes, not when it is
// requested, and a read far from the last one takes a seek that the next sectors of the same file do not.
void test_cd_read() {
  const std::vector<unsigned char> img = make_test_disc();
  const char* path = "ps2rt_test_cdread.iso";
  {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(img.data()), static_cast<std::streamsize>(img.size()));
  }
  Disc disc;
  CHECK(disc.open(path));
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, &disc);
  iop.attach(kernel);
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
    wait_for_packet(c);
    g_cids.clear();
    send_cmd(c, 0x80000009, {0x5, kScratch + 0x1000, 1, 0x330000, 0x80000595});
    wait_for_packet(c);
    const u32 sd = m.rd<u32>(kScratch + 0x8000 + 36), buf = m.rd<u32>(kScratch + 0x8000 + 40);
    CHECK(sd != 0);
    m.wr<u32>(0x330000 + 36, sd);
    m.wr<u32>(0x330000 + 20, buf);
    const u32 send = kScratch + 0x3000, recv = kScratch + 0x4000, data = 0x350000, pos = kScratch + 0x6000;
    // A read of `n` sectors at `lbn`: returns the time the completion took, the buffer checked before and after.
    auto read = [&](u32 lbn, u32 n, bool* before_untouched, bool* pos_at_call) {
      std::memset(m.ptr(data, 2048), 0xAA, 2048);
      m.wr<u32>(pos, 0);
      const u32 w[8] = {lbn, n, data, 0, 0, pos, 0, 0};
      std::memcpy(m.ptr(send, 32), w, 32);
      g_cids.clear();
      const u64 t0 = iop.now_ns();
      send_cmd(c, 0x8000000A, {0x5, kScratch + 0x1000, 2, 0x330000, 1, 32, recv, 4, 1, sd}, send, buf, 32);
      *before_untouched = m.rd<u8>(data) == 0xAA;
      *pos_at_call = m.rd<u32>(pos) == n;  // the read position word is the request's, as the programs of this SDK expect
      for (int i = 0; i < 100 && g_cids.empty(); ++i) {
        sys(c, 24, 100, 0x100200, 0);
        sys(c, 50);
      }
      CHECK(g_cids.size() == 1);
      return iop.now_ns() - t0;
    };
    bool untouched = false, pos_at_call = false;
    // the file README.TXT at sector 22, from the start of the disc: close enough for no seek
    const u64 first = read(22, 1, &untouched, &pos_at_call);
    CHECK(untouched && pos_at_call);                       // no data has arrived when the call returns
    CHECK(std::memcmp(m.ptr(data, 5), "hello", 5) == 0);  // everything has when it completes
    CHECK(m.rd<u32>(pos) == 1);
    CHECK(first < 30000000);
    // the next sector of the same file: sequential
    CHECK(read(23, 1, &untouched, &pos_at_call) < 30000000);
    // across the disc: a seek of the order of 100 ms
    const u64 far = read(5000, 1, &untouched, &pos_at_call);
    CHECK(untouched);
    CHECK(far > 100000000);
    CHECK(m.rd<u8>(data) == 0);  // past the end of the image reads as zeros
  });
  std::remove(path);
}

}  // namespace

// Games size their IOP loads against the free IOP memory (a sound engine that wants 512 KiB left after the modules it brought).
void test_iop_heap() {
  Memory m;
  Iop iop(m, nullptr);
  const u32 total = iop.free_memory();
  CHECK(total >= 0x160000);
  const u32 a = iop.alloc(0x1000);
  CHECK(a != 0 && iop.free_memory() == total - 0x1000);
  CHECK(iop.alloc(total) == 0);  // more than what is left
}

// The IOP's library version (the answer of the loadfile/iopheap/fileio initialisation calls) follows the image the program reboots it with.
void test_library_version() {
  Env e;
  CHECK(e.iop->library_version() == 0x30303033);  // "3000" before any reboot
  e.kernel->run([&e](Cpu& c) {
    g_main = sys(c, 47);
    sys(c, 18, 5, 0x100100, 0, 0);
    sys(c, 22, 5);
    send_cmd(c, 0x80000002, {kPktBuf});
    send_cmd(c, 0x80000002, {}, 0, 0, 0, 1);
    wait_for_packet(c);
    auto reboot = [&](const std::string& arg) {
      std::vector<u32> words = {static_cast<u32>(arg.size()), 0};
      std::string padded = arg;
      padded.resize((arg.size() + 4) & ~3u);
      for (std::size_t i = 0; i < padded.size(); i += 4) {
        u32 w;
        std::memcpy(&w, padded.data() + i, 4);
        words.push_back(w);
      }
      send_cmd(c, 0x80000003, words);
    };
    reboot("rom0:UDNL cdrom0:\\VIRX\\IOPRP255.IMG;1");
    CHECK(e.iop->library_version() == 0x30353532);  // "2550"
    reboot("rom0:UDNL cdrom0:\\IOPRP300.IMG;1");
    CHECK(e.iop->library_version() == 0x30303033);  // "3000"
    reboot("rom0:UDNL cdrom0:\\IOPRP243.IMG;1");
    reboot("rom0:UDNL rom0:EELOADCNF");
    CHECK(e.iop->library_version() == 0x30303033);  // no image: back to the default
  });
}

// The drive's functions as an IOP module's own file system calls them (cdvdman): a file looked up by path, sectors read into IOP memory.
void test_cdvdman_hle() {
  const std::vector<unsigned char> img = make_test_disc();
  const char* path = "ps2rt_test_cdvdman.iso";
  {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(img.data()), static_cast<std::streamsize>(img.size()));
  }
  Disc d;
  CHECK(d.open(path));
  Memory m;
  Iop iop(m, &d);
  IopRuntime rt(iop);
  auto call = [&](const char* lib, u32 ordinal, u32 a0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0) {
    const HleEntry* e = hle_find(lib, ordinal);
    CHECK(e != nullptr);
    if (!e) return 0u;
    rt.cpu().r[4] = a0;
    rt.cpu().r[5] = a1;
    rt.cpu().r[6] = a2;
    rt.cpu().r[7] = a3;
    HleCall c{rt, rt.cpu()};
    e->fn(c);
    return c.ret;
  };
  const u32 name = 0x1000, file = 0x1100, buf = 0x4000;
  std::memcpy(rt.mem(name, 16), "\\DATA\\A.BIN;1", 14);
  CHECK(call("cdvdman", 10, file, name) == 1);                    // sceCdSearchFile
  CHECK(rt.cpu().load32(file) == 24 && rt.cpu().load32(file + 4) == 10);
  CHECK(std::memcmp(rt.mem(file + 8, 8), "A.BIN;1", 8) == 0);  // the name as the disc has it, version included
  std::memcpy(rt.mem(name, 16), "\\NOPE.BIN;1", 12);
  CHECK(call("cdvdman", 10, file, name) == 0);
  CHECK(call("cdvdman", 6, 22, 2, buf, 0) == 1);                  // sceCdRead: two sectors of README.TXT
  CHECK(std::memcmp(rt.mem(buf, 5), "hello", 5) == 0);
  CHECK(call("cdvdman", 11, 0) == 0);                             // sceCdSync: nothing running
  CHECK(call("cdvdman", 13, 0) == 2);                             // sceCdDiskReady: SCECdComplete
  CHECK(call("cdvdman", 6, 22, 0, buf, 0) == 0);                  // no sectors: refused
  std::remove(path);
}

// padman (0x80000100): libpad reads the buffer the server keeps up to date. A DualShock must report modeConfig >= 2: scePadInfoAct
// answers 0 below that, and a game whose pad setup asks for the actuators (Tales of Destiny 2) then never leaves its setup state.
void test_pad_record() {
  Env e;
  install_pad_services(*e.iop);
  e.kernel->run([&e](Cpu& c) {
    Memory& m = *c.mem;
    g_main = sys(c, 47);
    sys(c, 18, 5, 0x100100, 0, 0);
    sys(c, 22, 5);
    send_cmd(c, 0x80000002, {kPktBuf});
    send_cmd(c, 0x80000002, {}, 0, 0, 0, 1);
    wait_for_packet(c);
    g_cids.clear();
    send_cmd(c, 0x80000009, {0x5, kScratch + 0x1000, 1, 0x330000, 0x80000100});
    wait_for_packet(c);
    const u32 sd = m.rd<u32>(kScratch + 0x8000 + 36), buf = m.rd<u32>(kScratch + 0x8000 + 40);
    CHECK(sd != 0);
    m.wr<u32>(0x330000 + 36, sd);
    m.wr<u32>(0x330000 + 20, buf);
    const u32 send = kScratch + 0x3000, recv = kScratch + 0x4000, area = 0x360000;
    std::memset(m.ptr(send, 128), 0, 128);
    m.wr<u32>(send, 0x01);  // open(port 0, slot 0, area)
    m.wr<u32>(send + 16, area);
    g_cids.clear();
    send_cmd(c, 0x8000000A, {0x5, kScratch + 0x1000, 2, 0x330000, 1, 128, recv, 128, 1, sd}, send, buf, 128);
    for (int i = 0; i < 20 && g_cids.empty(); ++i) {
      sys(c, 24, 100, 0x100200, 0);
      sys(c, 50);
    }
    CHECK(!g_cids.empty());
    auto wait_frames = [&](u32 frames) {
      const u32 start = m.rd<u32>(area + 88);
      for (int i = 0; i < 2000 && m.rd<u32>(area + 88) < start + frames; ++i) {
        sys(c, 24, 100, 0x100200, 0);
        sys(c, 50);
      }
      CHECK(m.rd<u32>(area + 88) >= start + frames);
    };
    wait_frames(2);
    CHECK(m.rd<u8>(area + 100) >= 2);  // modeConfig
    CHECK(m.rd<u8>(area + 112) == 6);  // stable
    CHECK(m.rd<u16>(area + 2) == 0xFFFF);
    e.iop->pad_input().buttons = static_cast<u16>(~0x4000);  // cross
    wait_frames(2);
    CHECK(m.rd<u16>(area + 2) == 0xBFFF);
    CHECK(m.rd<u16>(area + 128 + 2) == 0xBFFF);  // both records of the double buffer
  });
}

int main() {
  test_iop_heap();
  test_sif_protocol();
  test_disc();
  test_disc_raw_cue();
  test_disc_cvm();
  test_fileio();
  test_cd_read();
  test_library_version();
  test_cdvdman_hle();
  test_pad_record();
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("ok");
  return 0;
}
