// SPDX-License-Identifier: GPL-3.0-or-later
// Memory watchpoints: reads and writes of main RAM reported with their old and new values and (interpreter) the pc; ranges, modes,
// changes-only, partial and unaligned accesses, device writes, and no report when disabled or outside the ranges.
#include <cstdio>
#include <cstring>
#include <vector>

#include "../../tests/e2e_ps1_asm.hpp"
#include "ps1rt/dispatch.hpp"
#include "ps1rt/machine.hpp"
#include "ps1rt/ops.hpp"
#include "ps1rt/watch.hpp"

using namespace ps1rt;
using namespace ps1asm;

static int g_failures = 0;
#define CHECK_EQ(a, b)                                                                                                           \
  do {                                                                                                                           \
    const unsigned long long x_ = static_cast<unsigned long long>(a), y_ = static_cast<unsigned long long>(b);                  \
    if (x_ != y_) {                                                                                                              \
      std::fprintf(stderr, "%s:%d: CHECK_EQ failed: %s = 0x%llx, expected %s = 0x%llx\n", __FILE__, __LINE__, #a, x_, #b, y_);   \
      ++g_failures;                                                                                                              \
    }                                                                                                                            \
  } while (0)

namespace {

constexpr u32 kCode = 0x80010000u;
constexpr u32 kRet = 0x80001000u;
constexpr u32 kData = 0x80020000u;

Machine* M;
Cpu& cpu() { return M->cpu; }
void set_mem32(u32 a, u32 v) { std::memcpy(M->ram.data() + (a & 0x1fffff), &v, 4); }

std::vector<WatchHit> hits;

// Installs `w` with a hit recorder for the scope of one test.
struct Scope {
  Watch& w;
  explicit Scope(Watch& watch) : w(watch) {
    hits.clear();
    w.on_hit = [](Cpu&, const WatchHit& h) { hits.push_back(h); };
    g_watch = &w;
    std::memset(cpu().cop0, 0, sizeof cpu().cop0);
    std::memset(cpu().r, 0, sizeof cpu().r);
    set_mem32(kData, 0x44332211u);
    set_mem32(kData + 4, 0x88776655u);
    cpu().r[31] = kRet;
  }
  ~Scope() { g_watch = nullptr; }
};

void run(Asm& a) {
  a.jr(ra);
  a.nop();
  const std::vector<u32> w = a.finish();
  std::memcpy(M->ram.data() + (kCode & 0x1fffff), w.data(), w.size() * 4);
  M->cpu.ovl_dirty = true;
  interpret(cpu(), kCode);
}

void test_interpreted_writes_and_reads() {
  Watch w;
  w.add(kData, 4, true, true);  // the first word, both ways
  Scope s(w);
  Asm p(kCode);
  p.li(t0, kData);
  p.li(t1, 0xaabbccddu);
  p.sw(t1, t0, 0);    // pc = kCode + 16: a write of the whole word
  p.sb(t1, t0, 2);    // a byte inside it
  p.sw(t1, t0, 4);    // the next word: not watched
  p.lw(t2, t0, 4);    // not watched
  p.lw(t2, t0, 0);    // a read of the watched word
  p.lbu(t3, t0, 3);   // a byte read inside it
  run(p);
  CHECK_EQ(hits.size(), 4);
  if (hits.size() != 4) return;
  CHECK_EQ(hits[0].write, true);
  CHECK_EQ(hits[0].size, 4);
  CHECK_EQ(hits[0].addr, kData);
  CHECK_EQ(hits[0].old_value, 0x44332211u);
  CHECK_EQ(hits[0].value, 0xaabbccddu);
  CHECK_EQ(hits[0].pc, kCode + 16);
  CHECK_EQ(hits[0].ra, kRet);
  CHECK_EQ(hits[1].size, 1);
  CHECK_EQ(hits[1].addr, kData + 2);
  CHECK_EQ(hits[1].old_value, 0xbb);
  CHECK_EQ(hits[1].value, 0xdd);
  CHECK_EQ(hits[1].pc, kCode + 20);
  CHECK_EQ(hits[2].write, false);
  CHECK_EQ(hits[2].value, 0xaaddccddu);  // after the byte store
  CHECK_EQ(hits[2].pc, kCode + 32);
  CHECK_EQ(hits[3].write, false);
  CHECK_EQ(hits[3].size, 1);
  CHECK_EQ(hits[3].value, 0xaa);
}

void test_modes() {
  Watch w;
  w.add(kData, 4, false, true, true);       // writes that change the word
  w.add(kData + 4, 4, true, false);          // reads only
  Scope s(w);
  Asm p(kCode);
  p.li(t0, kData);
  p.li(t1, 0x44332211u);
  p.sw(t1, t0, 0);   // the same bytes: silent
  p.li(t1, 7);
  p.sw(t1, t0, 0);   // a change
  p.sw(t1, t0, 4);   // a write into the read-only range: silent
  p.lw(t2, t0, 4);   // a read: reported
  p.lw(t2, t0, 0);   // a read of the write-only range: silent
  run(p);
  CHECK_EQ(hits.size(), 2);
  if (hits.size() != 2) return;
  CHECK_EQ(hits[0].write, true);
  CHECK_EQ(hits[0].old_value, 0x44332211u);
  CHECK_EQ(hits[0].value, 7);
  CHECK_EQ(hits[1].write, false);
  CHECK_EQ(hits[1].addr, kData + 4);
  CHECK_EQ(hits[1].value, 7);
}

void test_partial_and_unaligned() {
  Watch w;
  w.add(kData + 1, 1, true, true);  // one byte in the middle of a word
  Scope s(w);
  Asm p(kCode);
  p.li(t0, kData);
  p.li(t1, 0xaabbccddu);
  p.swr(t1, t0, 2);   // bytes 2 and 3: misses the watched byte 1
  p.swl(t1, t0, 1);   // bytes 0 and 1: hits it
  p.lwl(t2, t0, 3);   // the whole aligned word: hits
  run(p);
  CHECK_EQ(hits.size(), 2);
  if (hits.size() != 2) return;
  CHECK_EQ(hits[0].write, true);
  CHECK_EQ(hits[0].size, 2);
  CHECK_EQ(hits[0].addr, kData);
  CHECK_EQ(hits[0].old_value, 0x2211u);
  CHECK_EQ(hits[0].value, 0xaabbu);
  CHECK_EQ(hits[1].write, false);
  CHECK_EQ(hits[1].size, 4);
}

// Generated code calls the same ops; it has no pc to report. A mirror of RAM is the same memory.
void test_generated_path_and_mirror() {
  Watch w;
  w.add(kData, 4, true, true);
  Scope s(w);
  ops::sw(cpu(), 0xa0020000u, 5);  // KSEG1 alias
  CHECK_EQ(ops::lhu(cpu(), 0x00020002u), 0);
  CHECK_EQ(hits.size(), 2);
  if (hits.size() != 2) return;
  CHECK_EQ(hits[0].pc, 0);
  CHECK_EQ(hits[0].value, 5);
  CHECK_EQ(hits[1].write, false);
  CHECK_EQ(hits[1].size, 2);
  w.enabled = false;
  ops::sw(cpu(), kData, 6);
  CHECK_EQ(hits.size(), 2);
  w.enabled = true;
  cpu().cop0[12] |= Cpu::kSrIsolateCache;  // an isolated cache store never reaches memory
  ops::sw(cpu(), kData, 9);
  CHECK_EQ(hits.size(), 2);
}

void test_external_write() {
  Watch w;
  w.add(kData + 8, 8, false, true);
  Scope s(w);
  set_mem32(kData + 12, 0xcafef00du);
  M->ram_written(kData + 4, 12);  // a DMA of [+4, +16): overlaps [+8, +16)
  M->ram_written(kData + 16, 4);  // beyond
  CHECK_EQ(hits.size(), 1);
  if (hits.size() != 1) return;
  CHECK_EQ(hits[0].external, true);
  CHECK_EQ(hits[0].addr, kData + 8);
  CHECK_EQ(hits[0].size, 8);
}

}  // namespace

int main() {
  Machine machine;
  M = &machine;
  test_interpreted_writes_and_reads();
  test_modes();
  test_partial_and_unaligned();
  test_generated_path_and_mirror();
  test_external_write();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("watch tests passed");
  return 0;
}
