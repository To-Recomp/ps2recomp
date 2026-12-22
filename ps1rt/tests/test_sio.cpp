// SPDX-License-Identifier: GPL-3.0-or-later
// SIO0 driven the way the CPU does it: JOY_CTRL / JOY_TX writes, time advancing through tick(), JOY_RX / JOY_STAT reads, Irq::Pad in i_stat.
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>
#include <vector>

#include "ps1rt/machine.hpp"

using namespace ps1rt;

static int g_failures = 0;
#define CHECK(cond)                                                                    \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);    \
      g_failures++;                                                                    \
    }                                                                                  \
  } while (0)

namespace {

constexpr u32 kData = 0, kStat = 4, kMode = 8, kCtrl = 0xA, kBaud = 0xE;
constexpr u32 kIrqPad = 1u << 7;

struct Port {
  Machine& m;
  unsigned slot;
  bool last_ack = false;
  u16 ctrl_bits;
  Port(Machine& mm, unsigned s) : m(mm), slot(s) {
    m.sio.write(kMode, 2, 0xD);
    m.sio.write(kBaud, 2, 0x88);
    ctrl_bits = u16(0x1003 | (s ? 0x2000 : 0));
    m.sio.write(kCtrl, 2, ctrl_bits);
  }
  void select() { m.sio.write(kCtrl, 2, ctrl_bits); }
  void deselect() { m.sio.write(kCtrl, 2, ctrl_bits & ~2u); }
  // One byte exchange, then what the BIOS does: acknowledge the interrupt.
  u8 xfer(u8 tx, u64 wait = 2000) {
    m.i_stat = 0;
    m.sio.write(kData, 1, tx);
    m.cpu.cycles += wait;
    m.sio.tick(m.cpu.cycles);
    last_ack = (m.i_stat & kIrqPad) != 0;
    u32 st = m.sio.read(kStat, 4);
    CHECK(st & 2);
    u8 rx = u8(m.sio.read(kData, 1));
    CHECK(!(m.sio.read(kStat, 4) & 2));
    m.sio.write(kCtrl, 2, ctrl_bits | 0x10);
    CHECK(!(m.sio.read(kStat, 4) & 0x200));
    return rx;
  }
};

// Runs a whole transaction, returns the received bytes; `acks` gets one flag per byte.
std::vector<u8> run(Port& p, const std::vector<u8>& tx, std::vector<bool>* acks = nullptr, u64 wait = 2000) {
  std::vector<u8> rx;
  if (acks) acks->clear();
  p.select();
  for (u8 b : tx) {
    rx.push_back(p.xfer(b, wait));
    if (acks) acks->push_back(p.last_ack);
  }
  p.deselect();
  return rx;
}

std::string tmp_path(const char* name) {
  auto p = std::filesystem::temp_directory_path() / (std::string("ps1rt_test_sio_") + name + ".mcr");
  std::filesystem::remove(p);
  return p.string();
}

u8 xor_all(const u8* d, size_t n) {
  u8 x = 0;
  for (size_t i = 0; i < n; i++) x ^= d[i];
  return x;
}

void test_registers_and_timing() {
  Machine m;
  m.sio.set_pad(0, 0xFFFF);
  CHECK((m.sio.read(kStat, 4) & 7) == 5);  // TX ready 1+2, RX empty
  m.sio.write(kMode, 2, 0xD);
  m.sio.write(kBaud, 2, 0x88);
  CHECK(m.sio.read(kMode, 2) == 0xD);
  CHECK(m.sio.read(kBaud, 2) == 0x88);
  m.sio.write(kCtrl, 2, 0x1003);
  CHECK(m.sio.read(kCtrl, 2) == 0x1003);
  CHECK(m.sio.read(8, 4) == (0xDu | (0x1003u << 16)));
  m.i_stat = 0;
  u64 t0 = m.cpu.cycles;
  m.sio.write(kData, 1, 0x01);
  CHECK((m.sio.read(kStat, 4) & 4) == 0);  // transmitting (TX idle clear)
  m.cpu.cycles = t0 + 8 * 0x88 - 1;
  m.sio.tick(m.cpu.cycles);
  CHECK(!(m.sio.read(kStat, 4) & 2));      // still shifting
  m.cpu.cycles = t0 + 8 * 0x88 + 1;
  m.sio.tick(m.cpu.cycles);
  CHECK(m.sio.read(kStat, 4) & 2);         // byte received
  CHECK(!(m.i_stat & kIrqPad));            // /ACK comes a little later
  m.cpu.cycles += 2000;
  m.sio.tick(m.cpu.cycles);
  CHECK(m.i_stat & kIrqPad);
  CHECK(m.sio.read(kStat, 4) & 0x200);
  CHECK(m.sio.read(kData, 1) == 0xFF);
  // Clearing the interrupt then reset.
  m.sio.write(kCtrl, 2, 0x1013);
  CHECK(!(m.sio.read(kStat, 4) & 0x200));
  m.sio.write(kCtrl, 2, 0x40);
  CHECK(m.sio.read(kCtrl, 2) == 0);
  CHECK((m.sio.read(kStat, 4) & 7) == 5);

  // Without the ACK interrupt enable no IRQ is raised.
  Machine m2;
  m2.sio.set_pad(0, 0xFFFF);
  m2.sio.write(kMode, 2, 0xD);
  m2.sio.write(kBaud, 2, 0x88);
  m2.sio.write(kCtrl, 2, 0x0003);
  m2.sio.write(kData, 1, 0x01);
  m2.cpu.cycles += 5000;
  m2.sio.tick(m2.cpu.cycles);
  CHECK(!(m2.i_stat & kIrqPad));

  // A second byte written while the first shifts is sent right after it.
  Machine m3;
  m3.sio.set_pad(0, 0xFFFF);
  m3.sio.write(kMode, 2, 0xD);
  m3.sio.write(kBaud, 2, 0x88);
  m3.sio.write(kCtrl, 2, 0x1003);
  m3.sio.write(kData, 1, 0x01);
  m3.sio.write(kData, 1, 0x42);
  CHECK(!(m3.sio.read(kStat, 4) & 1));
  m3.cpu.cycles += 20000;
  m3.sio.tick(m3.cpu.cycles);
  CHECK(m3.sio.read(kData, 1) == 0xFF);
  CHECK(m3.sio.read(kData, 1) == 0x41);

  // A byte written with TXEN clear waits for TXEN.
  Machine m4;
  m4.sio.set_pad(0, 0xFFFF);
  m4.sio.write(kMode, 2, 0xD);
  m4.sio.write(kBaud, 2, 0x88);
  m4.sio.write(kCtrl, 2, 0x1002);
  m4.sio.write(kData, 1, 0x01);
  m4.cpu.cycles += 5000;
  m4.sio.tick(m4.cpu.cycles);
  CHECK(!(m4.sio.read(kStat, 4) & 2));
  m4.sio.write(kCtrl, 2, 0x1003);
  m4.cpu.cycles += 5000;
  m4.sio.tick(m4.cpu.cycles);
  CHECK(m4.sio.read(kStat, 4) & 2);
}

void test_digital() {
  Machine m;
  Port p(m, 0);
  std::vector<u16> patterns = {0xFFFF, 0x0000, 0x5AA5, 0xA55A};
  for (int b = 0; b < 16; b++) patterns.push_back(u16(~(1u << b)));
  for (u16 pat : patterns) {
    m.sio.set_pad(0, pat);
    std::vector<bool> acks;
    auto rx = run(p, {0x01, 0x42, 0x00, 0x00, 0x00}, &acks);
    CHECK((rx == std::vector<u8>{0xFF, 0x41, 0x5A, u8(pat), u8(pat >> 8)}));
    CHECK((acks == std::vector<bool>{true, true, true, true, false}));  // the last byte is not acknowledged
  }
  // Further bytes after the end of the transaction: nothing answers.
  m.sio.set_pad(0, 0xFFFF);
  p.select();
  for (u8 b : {0x01, 0x42, 0x00, 0x00, 0x00}) p.xfer(b);
  CHECK(p.xfer(0x00) == 0xFF);
  CHECK(!p.last_ack);
  p.deselect();
  // A digital pad answers any command with the poll layout.
  auto rx = run(p, {0x01, 0x43, 0x00, 0x01, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0x41, 0x5A, 0xFF, 0xFF}));
  // Wrong address byte: no ack.
  std::vector<bool> acks;
  rx = run(p, {0x02, 0x42, 0x00}, &acks);
  CHECK((rx == std::vector<u8>{0xFF, 0xFF, 0xFF}));
  CHECK((acks == std::vector<bool>{false, false, false}));
  // Rumble data is not accepted on a digital pad.
  u8 a = 1, b = 1;
  CHECK(!m.sio.pad_rumble(0, a, b));
}

void test_analog() {
  Machine m;
  Port p(m, 0);
  // A DualShock powers up in digital mode: an old library that only knows id 0x41 must see its buttons.
  m.sio.set_pad(0, 0xFFF7, 0x11, 0x22, 0x33, 0x44, true);
  auto first = run(p, {0x01, 0x42, 0x00, 0x00, 0x00});
  CHECK((first == std::vector<u8>{0xFF, 0x41, 0x5A, 0xF7, 0xFF}));
  // The game switches it to analog with the configuration commands.
  run(p, {0x01, 0x43, 0x00, 0x01, 0x00});
  run(p, {0x01, 0x44, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00});
  run(p, {0x01, 0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  for (int b = 0; b < 16; b++) {
    u16 pat = u16(~(1u << b));
    m.sio.set_pad(0, pat, 0x11, 0x22, 0x33, 0x44, true);
    std::vector<bool> acks;
    auto rx = run(p, {0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, &acks);
    CHECK((rx == std::vector<u8>{0xFF, 0x73, 0x5A, u8(pat), u8(pat >> 8), 0x11, 0x22, 0x33, 0x44}));
    CHECK(acks.size() == 9 && acks[7] && !acks[8]);
  }
  // Rumble bytes after the poll command.
  run(p, {0x01, 0x42, 0x00, 0x01, 0x80, 0, 0, 0, 0});
  u8 sm = 0, lg = 0;
  CHECK(m.sio.pad_rumble(0, sm, lg));
  CHECK(sm == 1 && lg == 0x80);

  // Configuration: enter, query, switch to digital, exit.
  m.sio.set_pad(0, 0xFFFF, 128, 128, 128, 128, true);
  auto rx = run(p, {0x01, 0x43, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0x73, 0x5A, 0xFF, 0xFF, 0x80, 0x80, 0x80, 0x80}));  // answered as a poll
  rx = run(p, {0x01, 0x45, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0xF3, 0x5A, 0x01, 0x02, 0x01, 0x02, 0x01, 0x00}));  // config mode, analog LED on
  rx = run(p, {0x01, 0x46, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x01, 0x02, 0x00, 0x0A}));
  rx = run(p, {0x01, 0x46, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x01, 0x01, 0x01, 0x14}));
  rx = run(p, {0x01, 0x47, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x02, 0x00, 0x01, 0x00}));
  rx = run(p, {0x01, 0x4C, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0xF3, 0x5A, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00}));
  rx = run(p, {0x01, 0x4D, 0x00, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF});
  CHECK((rx == std::vector<u8>{0xFF, 0xF3, 0x5A, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF}));  // previous mapping
  rx = run(p, {0x01, 0x4D, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0xF3, 0x5A, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF}));
  rx = run(p, {0x01, 0x44, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00});  // digital, locked
  CHECK((rx == std::vector<u8>{0xFF, 0xF3, 0x5A, 0, 0, 0, 0, 0, 0}));
  rx = run(p, {0x01, 0x45, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  CHECK(rx[5] == 0x00);  // LED off
  rx = run(p, {0x01, 0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});  // exit config
  CHECK((rx == std::vector<u8>{0xFF, 0xF3, 0x5A, 0, 0, 0, 0, 0, 0}));
  rx = run(p, {0x01, 0x42, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0x41, 0x5A, 0xFF, 0xFF}));  // now a digital poll
  // Back to analog through the same commands.
  run(p, {0x01, 0x43, 0x00, 0x01, 0x00});
  run(p, {0x01, 0x44, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00});
  run(p, {0x01, 0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  rx = run(p, {0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  CHECK(rx[1] == 0x73 && rx.size() == 9);
}

void test_empty_and_two_ports() {
  Machine m;
  Port p0(m, 0);
  Port p1(m, 1);
  // Nothing plugged in anywhere.
  std::vector<bool> acks;
  auto rx = run(p0, {0x01, 0x42, 0x00, 0x00, 0x00}, &acks);
  CHECK((rx == std::vector<u8>{0xFF, 0xFF, 0xFF, 0xFF, 0xFF}));
  for (bool a : acks) CHECK(!a);
  rx = run(p1, {0x81, 0x52, 0x00}, &acks);
  CHECK((rx == std::vector<u8>{0xFF, 0xFF, 0xFF}));

  // A pad in port 0 and a card in port 1 do not answer each other's addresses.
  m.sio.set_pad(0, 0x1234);
  std::string path = tmp_path("two");
  CHECK(m.sio.set_memcard(1, path));
  rx = run(p1, {0x01, 0x42, 0x00, 0x00, 0x00}, &acks);
  CHECK((rx == std::vector<u8>{0xFF, 0xFF, 0xFF, 0xFF, 0xFF}));
  rx = run(p0, {0x81, 0x53, 0x00}, &acks);
  CHECK((rx == std::vector<u8>{0xFF, 0xFF, 0xFF}));
  rx = run(p0, {0x01, 0x42, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0x41, 0x5A, 0x34, 0x12}));
  rx = run(p1, {0x81, 0x53, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0x08, 0x5A, 0x5D}));

  // Interleaved: a transaction on port 0 is cut by /DTR going up, port 1 starts fresh.
  p0.select();
  CHECK(p0.xfer(0x01) == 0xFF);
  CHECK(p0.xfer(0x42) == 0x41);
  p0.deselect();
  rx = run(p1, {0x81, 0x53, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0x08, 0x5A}));
  rx = run(p0, {0x01, 0x42, 0x00, 0x00, 0x00});
  CHECK((rx == std::vector<u8>{0xFF, 0x41, 0x5A, 0x34, 0x12}));
  std::filesystem::remove(path);
}

// Memory card helpers following the documented byte sequences.
constexpr u64 kSlow = 40000;  // the 7th byte of a read is acked ~31000 cycles late on Sony cards

std::vector<u8> card_read(Port& p, unsigned sector, std::vector<bool>* acks = nullptr) {
  std::vector<u8> tx = {0x81, 0x52, 0x00, 0x00, u8(sector >> 8), u8(sector)};
  tx.insert(tx.end(), 4 + 128 + 2, 0x00);
  return run(p, tx, acks, kSlow);
}

std::vector<u8> card_write(Port& p, unsigned sector, const u8* data, int chk_xor = 0) {
  std::vector<u8> tx = {0x81, 0x57, 0x00, 0x00, u8(sector >> 8), u8(sector)};
  for (int i = 0; i < 128; i++) tx.push_back(data[i]);
  tx.push_back(u8(u8(sector >> 8) ^ u8(sector) ^ xor_all(data, 128) ^ chk_xor));
  tx.push_back(0);
  tx.push_back(0);
  tx.push_back(0);
  return run(p, tx);
}

void test_memcard() {
  std::string path = tmp_path("card");
  {
    Machine m;
    Port p(m, 0);
    CHECK(m.sio.memcard_image(0) == nullptr);
    CHECK(m.sio.set_memcard(0, path));
    CHECK(std::filesystem::exists(path));  // created formatted
    CHECK(std::filesystem::file_size(path) == 128 * 1024);
    u8* img = m.sio.memcard_image(0);
    CHECK(img != nullptr);
    CHECK(img[0] == 'M' && img[1] == 'C' && img[127] == 0x0E);
    CHECK(xor_all(img, 127) == img[127]);
    for (int f = 1; f <= 15; f++) {
      CHECK(img[f * 128] == 0xA0 && img[f * 128 + 1] == 0 && img[f * 128 + 8] == 0xFF && img[f * 128 + 9] == 0xFF);
      CHECK(xor_all(img + f * 128, 127) == img[f * 128 + 127]);
    }
    for (int f = 16; f <= 35; f++) {
      CHECK(img[f * 128] == 0xFF && img[f * 128 + 3] == 0xFF);
      CHECK(xor_all(img + f * 128, 127) == img[f * 128 + 127]);
    }
    CHECK(img[63 * 128] == 'M' && img[63 * 128 + 127] == 0x0E);

    // Get ID.
    std::vector<bool> acks;
    auto rx = run(p, {0x81, 0x53, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, &acks);
    CHECK((rx == std::vector<u8>{0xFF, 0x08, 0x5A, 0x5D, 0x5C, 0x5D, 0x04, 0x00, 0x00, 0x80}));
    CHECK(acks.size() == 10 && acks[8] && !acks[9]);

    // Invalid command aborts after the flag byte.
    rx = run(p, {0x81, 0x99, 0x00, 0x00}, &acks);
    CHECK((rx == std::vector<u8>{0xFF, 0x08, 0xFF, 0xFF}));
    CHECK(!acks[1] && !acks[2]);

    // Read the header frame and a directory frame.
    for (unsigned sector : {0u, 1u, 15u, 63u, 0x3FFu}) {
      rx = card_read(p, sector, &acks);
      CHECK(rx.size() == 140);
      CHECK((rx[0] == 0xFF && rx[1] == 0x08 && rx[2] == 0x5A && rx[3] == 0x5D));
      CHECK((rx[4] == 0x00 && rx[5] == u8(sector >> 8) && rx[6] == 0x5C && rx[7] == 0x5D));
      CHECK((rx[8] == u8(sector >> 8) && rx[9] == u8(sector)));
      CHECK(std::equal(rx.begin() + 10, rx.begin() + 138, img + sector * 128));
      CHECK(rx[138] == u8(u8(sector >> 8) ^ u8(sector) ^ xor_all(img + sector * 128, 128)));
      CHECK(rx[139] == 0x47);
      CHECK(acks.size() == 140 && acks[138] && !acks[139]);
    }
    // Invalid sector: confirmed address FFFF and the transfer ends there.
    rx = card_read(p, 0x400, &acks);
    CHECK(rx[8] == 0xFF && rx[9] == 0xFF);
    CHECK(!acks[9]);
    CHECK(rx[10] == 0xFF && !acks[10]);

    // Write sector 0x3F (the "new card" dummy write): the flag byte of this very command is still 08, then cleared.
    u8 data[128];
    for (int i = 0; i < 128; i++) data[i] = u8(i * 7 + 1);
    rx = card_write(p, 0x3F, data);
    CHECK(rx.size() == 138);
    CHECK((rx[0] == 0xFF && rx[1] == 0x08 && rx[2] == 0x5A && rx[3] == 0x5D && rx[4] == 0x00));
    CHECK(rx[5] == 0x00 && rx[6] == 0x3F);  // each reply echoes the previous byte
    CHECK(rx[7] == data[0] && rx[6 + 127] == data[126]);
    CHECK(rx[134] == data[127]);
    CHECK(rx[135] == 0x5C && rx[136] == 0x5D && rx[137] == 0x47);
    CHECK(std::equal(data, data + 128, img + 0x3F * 128));
    rx = run(p, {0x81, 0x53, 0x00});
    CHECK(rx[1] == 0x00);  // directory-unread flag cleared by the first write
    rx = card_read(p, 0x3F);
    CHECK(rx[1] == 0x00 && std::equal(data, data + 128, rx.begin() + 10));

    // Bad checksum: reported 4E, image untouched, error flag set.
    u8 data2[128];
    for (int i = 0; i < 128; i++) data2[i] = u8(0xA5 ^ i);
    rx = card_write(p, 0x10, data2, 0x01);
    CHECK(rx[137] == 0x4E);
    rx = card_read(p, 0x10);
    CHECK(rx[1] == 0x04);
    CHECK(std::equal(rx.begin() + 10, rx.begin() + 138, img + 0x10 * 128));
    CHECK(!std::equal(data2, data2 + 128, img + 0x10 * 128));
    // Bad sector: FF.
    rx = card_write(p, 0x400, data2);
    CHECK(rx[137] == 0xFF);
    // Good write clears the error flag.
    rx = card_write(p, 0x10, data2);
    CHECK(rx[137] == 0x47);
    CHECK(std::equal(data2, data2 + 128, img + 0x10 * 128));
    rx = run(p, {0x81, 0x53, 0x00});
    CHECK(rx[1] == 0x00);

    // flush writes the dirty image; the file matches.
    m.sio.flush();
    std::ifstream f(path, std::ios::binary);
    std::vector<char> disk((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    CHECK(disk.size() == 128 * 1024);
    CHECK(std::equal(data2, data2 + 128, reinterpret_cast<u8*>(disk.data()) + 0x10 * 128));

    // Direct (BIOS-side) modification plus memcard_dirty is flushed too.
    img[0x20000 - 1] = 0x99;
    m.sio.memcard_dirty(0);
  }
  {
    // The destructor flushed; a new machine loads the same image, flag back to 08 on power-up.
    Machine m;
    Port p(m, 0);
    CHECK(m.sio.set_memcard(0, path));
    u8* img = m.sio.memcard_image(0);
    CHECK(img[0x20000 - 1] == 0x99);
    CHECK(img[0x3F * 128] == 1);
    auto rx = card_read(p, 0x10);
    CHECK(rx[1] == 0x08);
    CHECK(rx[10] == 0xA5);
    // Removing the card.
    CHECK(m.sio.set_memcard(0, ""));
    CHECK(m.sio.memcard_image(0) == nullptr);
    rx = run(p, {0x81, 0x53, 0x00});
    CHECK((rx == std::vector<u8>{0xFF, 0xFF, 0xFF}));
  }
  {
    // A file of the wrong size is refused.
    std::ofstream(path, std::ios::binary | std::ios::trunc) << "short";
    Machine m;
    CHECK(!m.sio.set_memcard(0, path));
    CHECK(m.sio.memcard_image(0) == nullptr);
  }
  std::filesystem::remove(path);
}

void test_read_ack_delay() {
  Machine m;
  Port p(m, 0);
  std::string path = tmp_path("delay");
  CHECK(m.sio.set_memcard(0, path));
  p.select();
  // 7th byte of a read command (reply 5Ch): /ACK only after ~31000 extra cycles.
  for (u8 b : {0x81, 0x52, 0x00, 0x00, 0x00, 0x00}) p.xfer(b);
  m.i_stat = 0;
  m.sio.write(kData, 1, 0x00);
  m.cpu.cycles += 5000;
  m.sio.tick(m.cpu.cycles);
  CHECK(!(m.i_stat & kIrqPad));
  m.cpu.cycles += 30000;
  m.sio.tick(m.cpu.cycles);
  CHECK(m.i_stat & kIrqPad);
  std::filesystem::remove(path);
}

void test_set_pad_threads() {
  // set_pad from another thread while the CPU side polls must not tear a frame: buttons and sticks come from one snapshot.
  Machine m;
  Port p(m, 0);
  m.sio.set_pad(0, 0x0000, 0, 0, 0, 0, true);
  run(p, {0x01, 0x43, 0x00, 0x01, 0x00});  // a DualShock starts digital: the game switches it to analog
  run(p, {0x01, 0x44, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00});
  run(p, {0x01, 0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  std::atomic<bool> stop{false};
  std::thread t([&] {
    bool flip = false;
    while (!stop) {
      flip = !flip;
      m.sio.set_pad(0, flip ? 0xFFFF : 0x0000, flip ? 0xFF : 0, flip ? 0xFF : 0, flip ? 0xFF : 0, flip ? 0xFF : 0, true);
    }
  });
  for (int i = 0; i < 300; i++) {
    auto rx = run(p, {0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    bool all_set = rx[3] == 0xFF && rx[4] == 0xFF && rx[5] == 0xFF && rx[8] == 0xFF;
    bool all_clear = rx[3] == 0 && rx[4] == 0 && rx[5] == 0 && rx[8] == 0;
    CHECK(all_set || all_clear);
  }
  stop = true;
  t.join();
}

}  // namespace

int main() {
  test_registers_and_timing();
  test_digital();
  test_analog();
  test_empty_and_two_ports();
  test_memcard();
  test_read_ack_delay();
  test_set_pad_threads();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("sio tests passed\n");
  return 0;
}
