// SPDX-License-Identifier: GPL-3.0-or-later
// CD-ROM controller test on a synthetic disc: a Mode 2 data track (with a licence sector and four XA-ADPCM sectors) and an audio track
// with a two-second INDEX 00 pregap. The device is driven like the CPU does: register writes/reads through the bus and a cycle counter.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "../src/cdrom_xa.hpp"
#include "ps1rt/machine.hpp"

using namespace ps1rt;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

namespace {

constexpr u32 kBase = 0x1f801800;
u64 g_cyc = 0;
Machine* g_m = nullptr;

void sync() { g_m->cpu.cycles = g_cyc; }
void wr(unsigned reg, unsigned idx, u8 v) {
  sync();
  g_m->io_write(kBase, 1, idx);
  g_m->io_write(kBase + reg, 1, v);
}
u8 rd(unsigned reg, unsigned idx) {
  sync();
  g_m->io_write(kBase, 1, idx);
  return static_cast<u8>(g_m->io_read(kBase + reg, 1));
}
u8 status() { return static_cast<u8>(g_m->io_read(kBase, 1)); }
void advance(u64 n, u64 step = 256) {
  const u64 end = g_cyc + n;
  while (g_cyc < end) {
    g_cyc = std::min(end, g_cyc + step);
    sync();
    g_m->cdrom.tick(g_cyc);
  }
}
unsigned int_flag() { return rd(3, 1) & 7; }
void ack() { wr(3, 1, 0x1f); }
void command(u8 c, std::initializer_list<u8> params = {}) {
  for (u8 p : params) wr(2, 0, p);
  wr(1, 0, c);
}
std::vector<u8> resp() {
  std::vector<u8> r;
  while (status() & 0x20) r.push_back(static_cast<u8>(g_m->io_read(kBase + 1, 1)));
  return r;
}
// Runs until an interrupt is pending (or `limit` cycles pass); returns the cycles it took, ~0 on timeout.
u64 wait_int(u64 limit, u64 step = 64) {
  const u64 start = g_cyc;
  while (g_cyc - start < limit) {
    if (int_flag()) return g_cyc - start;
    advance(step, step);
  }
  return ~0ull;
}
// Takes the pending interrupt: returns {int, response bytes} and acknowledges it.
struct Got {
  unsigned irq;
  std::vector<u8> r;
};
Got take() {
  Got g;
  g.irq = int_flag();
  g.r = resp();
  ack();
  advance(2000);
  return g;
}

std::string g_dir;
constexpr u32 kDataSectors = 100, kTotal = 400;

void put_msf(u8* p, u32 abs) {
  auto bcd = [](u32 v) { return static_cast<u8>(((v / 10) << 4) | (v % 10)); };
  p[0] = bcd(abs / 75 / 60);
  p[1] = bcd(abs / 75 % 60);
  p[2] = bcd(abs % 75);
}

void build_disc() {
  std::vector<u8> bin(kTotal * 2352, 0);
  for (u32 i = 0; i < kTotal; ++i) {
    u8* s = &bin[i * 2352];
    if (i < kDataSectors) {
      s[0] = 0;
      std::memset(s + 1, 0xff, 10);
      s[11] = 0;
      put_msf(s + 12, i + 150);
      s[15] = 2;
      if (i >= 50 && i <= 53) {  // XA audio: file 1, channel 2 (3 for sector 51), audio+real-time+form2, stereo 4-bit 37800 Hz
        const u8 sub[4] = {1, static_cast<u8>(i == 51 ? 3 : 2), 0x64, 0x01};
        std::memcpy(s + 16, sub, 4);
        std::memcpy(s + 20, sub, 4);
        for (int g = 0; g < 18; ++g) std::memset(s + 24 + 128 * g + 16, 0x42, 112);  // left nibble 2, right nibble 4, range 0
      } else {
        s[18] = s[22] = 0x08;
        for (u32 k = 0; k < 2048; ++k) s[24 + k] = static_cast<u8>(i * 7 + k);
        if (i == 4) std::strcpy(reinterpret_cast<char*>(s + 24), "          Licensed  by          Sony Computer Entertainment Inc.");
      }
    } else if (i >= 250) {
      for (u32 f = 0; f < 588; ++f) {
        const s16 l = static_cast<s16>((i - 250) * 588 + f), r = static_cast<s16>(-l);
        std::memcpy(s + f * 4, &l, 2);
        std::memcpy(s + f * 4 + 2, &r, 2);
      }
    }
  }
  std::ofstream(g_dir + "/t.bin", std::ios::binary).write(reinterpret_cast<const char*>(bin.data()), static_cast<std::streamsize>(bin.size()));
  std::ofstream(g_dir + "/t.cue") << "FILE \"t.bin\" BINARY\n  TRACK 01 MODE2/2352\n    INDEX 01 00:00:00\n  TRACK 02 AUDIO\n    INDEX 00 00:01:25\n"
                                     "    INDEX 01 00:03:25\n";
}

void test_decoder() {
  // Hand computed: range 8, filter 1 (f0=60), every nibble 1 -> input 1<<12>>8 = 16.
  //   s0 = 16 + (0*60+32)/64 = 16;  s1 = 16 + (16*60+32)/64 = 16+15 = 31;  s2 = 16 + (31*60+32)/64 = 16+29 = 45
  std::vector<u8> pl(2304, 0);
  for (int g = 0; g < 18; ++g) {
    std::memset(&pl[128 * g], 0x18, 16);
    std::memset(&pl[128 * g + 16], 0x11, 112);
  }
  xa::Decoder d;
  std::vector<s16> l, r;
  d.decode(pl.data(), 0x00, l, r);  // mono, 4-bit
  CHECK(l.size() == 4032 && r.empty());
  CHECK(l[0] == 16 && l[1] == 31 && l[2] == 45);
  // 8-bit mono: range 4, filter 0, byte 0x10 -> 16<<8>>4 = 256 for every sample
  std::vector<u8> p8(2304, 0);
  for (int g = 0; g < 18; ++g) {
    std::memset(&p8[128 * g], 0x04, 16);
    std::memset(&p8[128 * g + 16], 0x10, 112);
  }
  xa::Decoder d8;
  l.clear();
  d8.decode(p8.data(), 0x10, l, r);
  CHECK(l.size() == 2016 && l[0] == 256 && l[2015] == 256);
  // stereo: left from the low nibbles, right from the high ones
  std::vector<u8> st(2304, 0);
  for (int g = 0; g < 18; ++g) std::memset(&st[128 * g + 16], 0x42, 112);
  xa::Decoder ds;
  l.clear();
  ds.decode(st.data(), 0x01, l, r);
  CHECK(l.size() == 2016 && r.size() == 2016 && l[0] == 8192 && r[0] == 16384);
}

void test_registers_and_commands() {
  Machine m;
  g_m = &m;
  g_cyc = 100000;
  std::string err;
  CHECK(!m.cdrom.open(g_dir + "/missing.cue", &err) && !err.empty());
  CHECK(m.cdrom.open(g_dir + "/t.cue", &err));
  CHECK(m.cdrom.has_disc());
  CHECK(m.cdrom.disc_region() == 'I');
  u8 sec[2048];
  CHECK(m.cdrom.read_user_sectors(7, 1, sec) && sec[0] == static_cast<u8>(49) && sec[5] == static_cast<u8>(54));
  CHECK(!m.cdrom.read_user_sectors(260, 1, sec));  // audio track
  CHECK(!m.cdrom.read_user_sectors(1000, 1, sec));  // past the lead-out

  // status register idle: parameter FIFO empty and ready, nothing in the response FIFO
  CHECK((status() & 0xf8) == 0x18);
  wr(2, 0, 0x55);
  CHECK((status() & 0x18) == 0x10);  // param FIFO no longer empty, still writable
  ack();                             // does nothing to the FIFO ...
  wr(3, 1, 0x40);                    // ... CLRPRM does
  CHECK((status() & 0x18) == 0x18);

  // Getstat: busy right away, first response ~0xc4e1 cycles after the write as INT3 with stat 0x02 (motor on)
  const u64 t0 = g_cyc;
  command(0x01);
  CHECK(status() & 0x80);
  advance(4000);
  CHECK(!(status() & 0x80));
  CHECK(int_flag() == 0 && !(m.i_stat & (1u << 2)));
  const u64 took = wait_int(0x20000) + 4000;
  CHECK(took >= 0xc4e1 && took < 0xc4e1 + 200);
  CHECK((m.i_stat & (1u << 2)) != 0);
  CHECK(g_cyc - t0 == took);
  CHECK((rd(3, 0) & 0x1f) == 0x1f);  // enable register
  CHECK(status() & 0x20);
  Got g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x02}));
  CHECK(!(status() & 0x20));

  // GetTN / GetTD (BCD, absolute MSF rounded to seconds: track 1 at 00:02, track 2 index 1 at abs 400 = 00:05, lead-out 550 = 00:07)
  command(0x13);
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x02, 0x01, 0x02}));
  command(0x14, {0x02});
  wait_int(0x20000);
  g = take();
  CHECK(g.r == std::vector<u8>({0x02, 0x00, 0x05}));
  command(0x14, {0x01});
  wait_int(0x20000);
  CHECK(take().r == std::vector<u8>({0x02, 0x00, 0x02}));
  command(0x14, {0x00});
  wait_int(0x20000);
  CHECK(take().r == std::vector<u8>({0x02, 0x00, 0x07}));
  command(0x14, {0x03});  // no such track
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 5 && g.r == std::vector<u8>({0x03, 0x10}));

  // errors: wrong parameter count, invalid command, invalid Setloc
  command(0x02, {0x00});
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 5 && g.r == std::vector<u8>({0x03, 0x20}));
  command(0x58);
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 5 && g.r == std::vector<u8>({0x03, 0x40}));
  command(0x02, {0x00, 0x75, 0x00});
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 5 && g.r[1] == 0x10);

  // Test 20h: controller version; Getparam
  command(0x19, {0x20});
  wait_int(0x20000);
  CHECK(take().r == std::vector<u8>({0x98, 0x06, 0x10, 0xc3}));
  command(0x0e, {0x00});  // single speed, 800h-byte sectors
  wait_int(0x20000);
  CHECK(take().irq == 3);
  command(0x0d, {0x01, 0x02});
  wait_int(0x20000);
  take();
  command(0x0f);
  wait_int(0x20000);
  CHECK(take().r == std::vector<u8>({0x02, 0x00, 0x00, 0x01, 0x02}));

  // GetID: licensed Mode 2 disc -> INT3, then INT2 (stat,flags,type,atip,"SCEI")
  command(0x1a);
  wait_int(0x20000);
  CHECK(take().irq == 3);
  const u64 id_gap = wait_int(0x20000);
  CHECK(id_gap != ~0ull);
  g = take();
  CHECK(g.irq == 2 && g.r == std::vector<u8>({0x02, 0x00, 0x20, 0x00, 'S', 'C', 'E', 'I'}));
  command(0x19, {0x22});
  wait_int(0x20000);
  g = take();
  CHECK(std::string(g.r.begin(), g.r.end()) == "for Japan");
}

void test_seek_read_dma() {
  Machine m;
  g_m = &m;
  g_cyc = 1000;
  CHECK(m.cdrom.open(g_dir + "/t.cue"));
  command(0x0e, {0x00});
  wait_int(0x20000);
  take();

  // Setloc 00:02:10 + SeekL: INT3 then INT2 after the seek; GetlocL then reads the header (00:02:10, mode 2) and subheader
  command(0x02, {0x00, 0x02, 0x10});
  wait_int(0x20000);
  CHECK(take().r == std::vector<u8>({0x02}));
  command(0x15);
  wait_int(0x20000);
  Got g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x02}));
  const u64 seek_wait = wait_int(0x400000);
  CHECK(seek_wait != ~0ull);
  g = take();
  CHECK(g.irq == 2 && g.r == std::vector<u8>({0x02}));
  command(0x10);
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x00, 0x02, 0x10, 0x02, 0x00, 0x00, 0x08, 0x00}));
  // GetlocP: track 1 index 1, 10 frames into the track (00:00:10), absolute 00:02:10
  command(0x11);
  wait_int(0x20000);
  g = take();
  CHECK(g.r == std::vector<u8>({0x01, 0x01, 0x00, 0x00, 0x10, 0x00, 0x02, 0x10}));

  // ReadN straight after the SeekL, without a new Setloc, starts AT the sector it sought (libcd relies on it for random access).
  command(0x06);
  wait_int(0x20000);
  take();  // INT3
  CHECK(wait_int(0x2000000, 256) != ~0ull);
  CHECK(take().irq == 1);
  command(0x10);
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 3 && g.r[0] == 0x00 && g.r[1] == 0x02 && g.r[2] == 0x10);
  command(0x09);  // Pause, to leave the drive idle for what follows
  wait_int(0x20000);
  take();
  CHECK(wait_int(0x400000, 512) != ~0ull);
  take();

  // ReadN from 00:02:05 (logical block 5): INT3, then INT1 per sector at 75 sectors per second
  command(0x02, {0x00, 0x02, 0x05});
  wait_int(0x20000);
  take();
  command(0x06);
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x02}));
  CHECK(wait_int(0x2000000, 256) != ~0ull);
  g = take();
  CHECK(g.irq == 1 && g.r == std::vector<u8>({0x22}));  // stat: motor + reading
  // the data FIFO: nothing until BFRD is set, then 800h bytes of the sector, then the last 8 bytes repeat
  CHECK(!(status() & 0x40));
  wr(3, 0, 0x80);
  CHECK(status() & 0x40);
  bool ok = true;
  for (u32 k = 0; k < 2048; ++k) ok &= static_cast<u8>(g_m->io_read(kBase + 2, 1)) == static_cast<u8>(5 * 7 + k);
  CHECK(ok);
  CHECK(!(status() & 0x40));
  CHECK(static_cast<u8>(g_m->io_read(kBase + 2, 1)) == static_cast<u8>(5 * 7 + 2040));
  // The next INT1 arrives one sector time (451584 cycles) after the first
  const u64 t_first = g_cyc;
  u64 gap = 0;
  {
    // the interrupt was acknowledged inside take(); sector 6 was due one period after sector 5
    const u64 w = wait_int(2 * 451584, 128);
    CHECK(w != ~0ull);
    gap = g_cyc - t_first;
  }
  CHECK(gap < 451584 + 128);
  g = take();
  CHECK(g.irq == 1);
  // sector 6 by DMA: 512 words, little endian
  wr(3, 0, 0x00);
  wr(3, 0, 0x80);
  std::vector<u32> words(512);
  m.cdrom.dma_read(words.data(), 512);
  ok = true;
  for (u32 k = 0; k < 2048; ++k) ok &= static_cast<u8>(words[k / 4] >> (8 * (k % 4))) == static_cast<u8>(6 * 7 + k);
  CHECK(ok);
  CHECK(m.cdrom.last_dma().lba == 6 && m.cdrom.last_dma().count == 1);
  // libcd's two-step transfer: Want-data, DMA 3 words, Want-data again WITHOUT clearing, DMA the rest. The second request must not
  // restart the FIFO (the buffer holds data, so it is ignored).
  wr(3, 0, 0x00);
  wr(3, 0, 0x80);
  u32 head[3];
  m.cdrom.dma_read(head, 3);
  wr(3, 0, 0x80);
  u32 rest[4];
  m.cdrom.dma_read(rest, 4);
  ok = true;
  for (u32 k = 0; k < 16; ++k) ok &= static_cast<u8>(rest[k / 4] >> (8 * (k % 4))) == static_cast<u8>(6 * 7 + 12 + k);
  CHECK(ok);
  // a game reading the sector twice as large (924h bytes, from +12): Setmode 20h
  // Pause: first response still shows reading (0x22), the second one (stopped) 0x02 about 0x21181c cycles later
  command(0x09);
  CHECK(wait_int(0x20000) != ~0ull);
  g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x22}));
  const u64 t_p = g_cyc;
  CHECK(wait_int(0x400000, 512) != ~0ull);
  CHECK(g_cyc - t_p > 0x200000);
  g = take();
  CHECK(g.irq == 2 && g.r == std::vector<u8>({0x02}));
  advance(3 * 451584);
  CHECK(int_flag() == 0);  // no more sectors after Pause

  // double speed: INT1 every 225792 cycles
  command(0x0e, {0x80});
  wait_int(0x20000);
  take();
  command(0x02, {0x00, 0x02, 0x20});
  wait_int(0x20000);
  take();
  command(0x06);
  wait_int(0x20000);
  take();
  CHECK(wait_int(0x2000000, 256) != ~0ull);
  take();
  const u64 t1 = g_cyc;
  CHECK(wait_int(0x200000, 64) != ~0ull);
  CHECK(g_cyc - t1 < 225792 + 64 && g_cyc - t1 > 225792 - 2400);
  take();
  command(0x09);
  wait_int(0x20000);
  take();
  wait_int(0x400000, 512);
  g = take();
  CHECK(g.irq == 2);
}

void drain_audio() {
  s16 l, r;
  while (g_m->cdrom.audio_frame(l, r)) {}
}

void test_xa() {
  Machine m;
  g_m = &m;
  g_cyc = 1000;
  CHECK(m.cdrom.open(g_dir + "/t.cue"));
  // XA on (bit 6) + filter (bit 3): only file 1 channel 2 is played; sector 51 (channel 3) is neither played nor delivered
  command(0x0e, {0x48});
  wait_int(0x20000);
  take();
  command(0x0d, {0x01, 0x02});
  wait_int(0x20000);
  take();
  // XA sectors sit at logical blocks 50..53: 00:02:50 = 0x00,0x02,0x50 -> frame 50 -> BCD 0x50
  command(0x02, {0x00, 0x02, 0x50});
  wait_int(0x20000);
  take();
  drain_audio();
  command(0x1b);
  wait_int(0x20000);
  CHECK(take().irq == 3);
  bool saw_int1 = false;
  bool busy = false;
  // sectors 50..53 stream at 75/s, then sector 54.. (data) arrive as INT1 once the XA ones are over
  for (int i = 0; i < 120; ++i) {
    advance(451584 / 20, 2048);
    busy |= (status() & 0x04) != 0;
    if (int_flag()) {
      const Got g = take();
      saw_int1 = g.irq == 1;
      break;
    }
  }
  CHECK(busy);       // ADPBUSY while the decoded audio is queued
  CHECK(saw_int1);   // the first data sector after the XA run
  command(0x09);
  wait_int(0x20000);
  take();
  wait_int(0x400000, 512);
  take();
  // sectors 50, 52, 53 matched: 3 * 2016 samples * 7/6 = 7056 frames at 44100 Hz
  u32 frames = 0, in_band = 0;
  s16 l, r;
  while (m.cdrom.audio_frame(l, r)) {
    ++frames;
    if (frames > 200 && frames < 6000 && l >= 7380 && l <= 7480 && std::abs(r - 2 * l) <= 2) ++in_band;
  }
  CHECK(frames == 7056);
  CHECK(in_band > 5600);  
}

void test_cdda() {
  Machine m;
  g_m = &m;
  g_cyc = 1000;
  CHECK(m.cdrom.open(g_dir + "/t.cue"));
  // Report mode: Play track 2 -> INT3, then reports INT1(stat,track,index,mm,ss,ff,peaklo,peakhi)
  command(0x0e, {0x04});
  wait_int(0x20000);
  take();
  command(0x03, {0x02});
  wait_int(0x20000);
  Got g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x02}));
  bool got = false;
  for (int i = 0; i < 400 && !got; ++i) {
    advance(451584 / 4, 2048);
    if (int_flag()) {
      g = take();
      CHECK(g.irq == 1 && g.r.size() == 8);
      got = true;
    }
  }
  CHECK(got);
  // first report: abs frame 405 = 30 mod 75 -> the time inside the track (ss|80h) = 00:00:05; peak = largest sample of that sector (5*588+587)
  CHECK(g.r[0] == 0x82 && g.r[1] == 0x02 && g.r[2] == 0x01 && g.r[3] == 0x00 && g.r[4] == 0x80 && g.r[5] == 0x05 && g.r[6] == 0xc7 && g.r[7] == 0x0d);
  // audio frames of the track: left = n, right = -n starting at the first frame of track 2
  s16 l, r;
  bool ok = true;
  u32 n = 0;
  while (m.cdrom.audio_frame(l, r)) {
    ok &= l == static_cast<s16>(n) && r == static_cast<s16>(-static_cast<s32>(n));
    ++n;
  }
  CHECK(ok);
  CHECK(n >= 588 * 2);
  // Mute stops the output but the drive keeps playing; ATV scales it (left to left 0x40 = half)
  command(0x0b);
  wait_int(0x20000);
  take();
  advance(451584 * 2, 4096);
  CHECK(!m.cdrom.audio_frame(l, r));
  command(0x0c);
  wait_int(0x20000);
  take();
  wr(2, 2, 0x40);
  wr(3, 2, 0x00);
  wr(1, 3, 0x40);
  wr(2, 3, 0x00);
  wr(3, 3, 0x20);
  drain_audio();
  advance(451584, 4096);
  bool half = false;
  u32 k = 0;
  while (m.cdrom.audio_frame(l, r)) {
    if (k == 300) half = r != 0 && l != 0 && std::abs(l * 2 - (-r * 2)) <= 2 && l > 0;
    ++k;
  }
  CHECK(k > 0 && half);
  // Play runs into the lead-out: INT4, motor off (stat 0x00)
  command(0x0e, {0x00});
  wait_int(0x20000);
  take();
  bool int4 = false;
  for (int i = 0; i < 1000 && !int4; ++i) {
    advance(451584 / 2, 4096);
    if (int_flag()) {
      g = take();
      int4 = g.irq == 4;
      if (int4) CHECK(g.r == std::vector<u8>({0x00}));
    }
  }
  CHECK(int4);
}

void test_iso() {
  // a bare 2048-byte-per-sector .iso: sectors get synthesized Mode 2 Form 1 framing
  std::vector<u8> iso(4 * 2048);
  for (size_t i = 0; i < iso.size(); ++i) iso[i] = static_cast<u8>(i * 3);
  std::ofstream(g_dir + "/x.iso", std::ios::binary).write(reinterpret_cast<const char*>(iso.data()), static_cast<std::streamsize>(iso.size()));
  Machine m;
  g_m = &m;
  g_cyc = 1000;
  CHECK(m.cdrom.open(g_dir + "/x.iso"));
  u8 out[2048 * 2];
  CHECK(m.cdrom.read_user_sectors(1, 2, out));
  CHECK(std::memcmp(out, iso.data() + 2048, 4096) == 0);
  CHECK(!m.cdrom.read_user_sectors(3, 2, out));
  CHECK(m.cdrom.disc_region() == 0);
  command(0x1a);  // unlicensed Mode 2: INT3, then INT5(stat|8, 0x80, 0x20, ...)
  wait_int(0x20000);
  take();
  wait_int(0x20000);
  Got g = take();
  CHECK(g.irq == 5 && g.r == std::vector<u8>({0x0a, 0x80, 0x20, 0, 0, 0, 0, 0}));
}

}  // namespace

// A disc change: with the lid open commands that need a disc fail and Getstat reports the shell bit; closing it with an image reads that
// image and reports the shell bit once (the bit the games test to notice a swap).
void test_disc_swap() {
  Machine m;
  g_m = &m;
  g_cyc = 100000;
  CHECK(m.cdrom.open(g_dir + "/t.cue"));
  u8 sec[2048];
  CHECK(m.cdrom.read_user_sectors(7, 1, sec) && sec[0] == static_cast<u8>(49));

  m.cdrom.open_lid();
  CHECK(!m.cdrom.has_disc());
  command(0x01);  // Getstat with the lid open: shell bit, motor stopped
  wait_int(0x20000);
  Got g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x10}));
  command(0x01);  // still open: the bit stays
  wait_int(0x20000);
  CHECK(take().r == std::vector<u8>({0x10}));
  command(0x13);  // GetTN needs a disc
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 5 && g.r.size() == 2 && (g.r[0] & 0x01) && g.r[1] == 0x80);

  CHECK(!m.cdrom.close_lid(g_dir + "/missing.cue"));
  CHECK(m.cdrom.close_lid(g_dir + "/t.cue"));
  CHECK(m.cdrom.has_disc() && m.cdrom.disc_region() == 'I');
  command(0x01);
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x10}));  // spinning up: no motor bit yet, shell opened since the last Getstat
  command(0x01);
  wait_int(0x20000);
  CHECK(take().r == std::vector<u8>({0x00}));  // reported once
  command(0x13);  // not ready while the disc spins up
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 5 && g.r.size() == 2 && g.r[1] == 0x80);
  advance(70000000, 100000);
  command(0x01);
  wait_int(0x20000);
  CHECK(take().r == std::vector<u8>({0x02}));
  command(0x13);
  wait_int(0x20000);
  g = take();
  CHECK(g.irq == 3 && g.r == std::vector<u8>({0x02, 0x01, 0x02}));
  CHECK(m.cdrom.read_user_sectors(7, 1, sec) && sec[5] == static_cast<u8>(54));
}

int main() {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / ("ps1rt_cdrom_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::error_code ec;
  if (!fs::create_directories(dir, ec)) return 2;
  g_dir = dir.generic_string();
  build_disc();
  test_decoder();
  test_registers_and_commands();
  test_seek_read_dma();
  test_xa();
  test_cdda();
  test_iso();
  test_disc_swap();
  fs::remove_all(dir, ec);
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("ps1rt_test_cdrom: ok");
  return 0;
}
