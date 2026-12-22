// SPDX-License-Identifier: GPL-3.0-or-later
// The BIOS high-level emulation, driven the way recompiled code drives it: argument registers set, bios_call() / call() into the A0/B0/C0
// entry points, game code as registered functions. Synthetic data only.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#ifndef _WIN32
#include <unistd.h>
#endif

#include "ps1rt/dispatch.hpp"
#include "ps1rt/machine.hpp"

using namespace ps1rt;

static int g_failures = 0, g_checks = 0;
#define CHECK(cond)                                                                    \
  do {                                                                                 \
    ++g_checks;                                                                        \
    if (!(cond)) {                                                                     \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);    \
      g_failures++;                                                                    \
    }                                                                                  \
  } while (0)

namespace {

constexpr u32 A = 0xa0, B = 0xb0, C = 0xc0;
constexpr u32 kData = 0x80100000, kBuf = 0x80110000, kBuf2 = 0x80111000, kElem = 0x80120000;

// ---- "game code": functions that the kernel calls back --------------------------------------------------------------------------
std::vector<int> g_trace;
u32 g_sr_in_handler = 0, g_a0_in_handler = 0, g_hook_sp = 0, g_hook_v0 = 0;
int g_after_rfe = 0, g_cb_count = 0, g_orig_hook_calls = 0;
u32 g_orig_firstfile = 0;

void h_first_yes(Cpu& c) {
  g_trace.push_back(1);
  g_sr_in_handler = c.sr();
  g_a0_in_handler = c.r[4];
  for (unsigned i = 1; i < 26; ++i) c.r[i] = 0xdead0000u + i;  // clobber what the BIOS lets handlers clobber
  c.hi = c.lo = 0x1234;
  c.r[2] = 1;
}
void h_first_no(Cpu& c) {
  g_trace.push_back(3);
  c.r[2] = 0;
}
void h_second_ack(Cpu& c) {
  g_trace.push_back(2);
  wr32(c, 0x1f801070, ~1u);  // the handler acknowledges the vertical blank itself
}
void h_prio0_first(Cpu& c) {
  g_trace.push_back(10);
  c.r[2] = 1;
}
void h_prio3_first(Cpu& c) {
  g_trace.push_back(13);
  c.r[2] = 1;
}
void h_hook(Cpu& c) {
  g_trace.push_back(20);
  g_hook_sp = c.r[29];
  g_hook_v0 = c.r[2];
  c.r[9] = 0x17;  // ReturnFromException(), B0 table
  call(c, 0xb0);
  g_after_rfe++;  // must never run: the real function does not return
}
void h_callback(Cpu&) { ++g_cb_count; }
void h_compare(Cpu& c) {
  const s32 a = static_cast<s32>(rd32(c, c.r[4])), b = static_cast<s32>(rd32(c, c.r[5]));
  c.r[2] = a < b ? 0xffffffffu : a > b ? 1 : 0;
}
void h_firstfile_hook(Cpu& c) {
  ++g_orig_hook_calls;
  call(c, g_orig_firstfile);  // the game's wrapper calls the original DCB function
}

constexpr u32 kFnFirstYes = 0x80040000, kFnFirstNo = 0x80040100, kFnSecondAck = 0x80040200, kFnPrio0 = 0x80040300, kFnPrio3 = 0x80040400,
              kFnHook = 0x80040500, kFnCallback = 0x80040600, kFnCompare = 0x80040700, kFnFirstfileHook = 0x80040800;

void register_game() {
  static const FuncEntry entries[] = {{kFnFirstYes, h_first_yes},     {kFnFirstNo, h_first_no},       {kFnSecondAck, h_second_ack},
                                      {kFnPrio0, h_prio0_first},      {kFnPrio3, h_prio3_first},      {kFnHook, h_hook},
                                      {kFnCallback, h_callback},      {kFnCompare, h_compare},        {kFnFirstfileHook, h_firstfile_hook}};
  register_functions(entries, sizeof entries / sizeof entries[0]);
}

// ---- harness -------------------------------------------------------------------------------------------------------------------------
struct Env {
  Machine m;
  Cpu& c;
  Env() : c(m.cpu) { m.kernel.boot(0x801fff00, 0x80100000); }

  u32 bios(u32 table, u32 fn, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0) {
    c.r[4] = a0;
    c.r[5] = a1;
    c.r[6] = a2;
    c.r[7] = a3;
    m.kernel.bios_call(c, table, fn);
    return c.r[2];
  }
  u32 str(u32 addr, const char* s) {
    for (u32 i = 0;; ++i) {
      wr8(c, addr + i, static_cast<u8>(s[i]));
      if (!s[i]) break;
    }
    return addr;
  }
  std::string get(u32 addr) {
    std::string s;
    for (u8 b; (b = rd8(c, addr++)) != 0;) s.push_back(static_cast<char>(b));
    return s;
  }
  u32 sys(u32 code) {
    c.r[4] = code;
    m.kernel.syscall(c, 0);
    return c.r[2];
  }
};

#ifndef _WIN32
std::string capture_stderr(void (*body)(void*), void* arg) {
  std::fflush(stderr);
  const int saved = dup(2);
  std::FILE* tmp = std::tmpfile();
  dup2(fileno(tmp), 2);
  body(arg);
  std::fflush(stderr);
  dup2(saved, 2);
  close(saved);
  std::rewind(tmp);
  std::string out;
  char buf[256];
  std::size_t n;
  while ((n = std::fread(buf, 1, sizeof buf, tmp)) > 0) out.append(buf, n);
  std::fclose(tmp);
  return out;
}
#endif

// ---- tests ---------------------------------------------------------------------------------------------------------------------------
void test_boot_state() {
  Env e;
  // Table of tables and jump tables hold plausible addresses.
  CHECK(rd32(e.c, 0x100) != 0 && rd32(e.c, 0x104) == 0x20);
  CHECK(rd32(e.c, 0x140) == 0x80005000 && rd32(e.c, 0x144) == 16 * 0x2c);
  CHECK(rd32(e.c, 0x150) == 0x80005400 && rd32(e.c, 0x154) == 10 * 0x50);
  CHECK(rd32(e.c, 0x80) == 0x3c1a0000 && rd32(e.c, 0x84) == 0x275a0c80);
  CHECK(rd32(e.c, 0x60) == 2);
  CHECK(e.bios(B, 0x57) == 0x80000874 && e.bios(B, 0x56) == 0x80000674);
  CHECK(rd32(e.c, 0x200 + 4 * 0x1b) != 0 && (rd32(e.c, 0x874 + 4 * 0x17) & 0xe0000000u) == 0x80000000u);
  // Version string and date in the ROM window.
  CHECK(std::strncmp(reinterpret_cast<const char*>(e.m.rom.data() + 0x7ff32), "System ROM Version", 18) == 0);
  CHECK(rd32(e.c, 0xbfc00100) == 0x19951204);
  e.m.kernel.set_rom_region('J');
  CHECK(e.m.rom[0x7ff32 + 32] == 'J');
  CHECK(e.bios(A, 0xb4, 5) == 2048);
  CHECK((e.c.sr() & 0x401) == 0x401 && !(e.c.sr() & (1u << 22)));
  CHECK(e.m.i_mask == 0 && e.m.i_stat == 0);
  CHECK(e.c.r[29] == 0x801fff00 && e.c.r[28] == 0x80100000);
  // The table entries are callable code addresses: strlen through the A table, the way a game copies BIOS pointers.
  e.str(kData, "hello");
  const u32 strlen_fn = rd32(e.c, 0x200 + 4 * 0x1b);
  e.c.r[4] = kData;
  call(e.c, strlen_fn);
  CHECK(e.c.r[2] == 5);
  // Through the 0xA0 entry point with the function number in t1, as the game's own stubs do.
  e.c.r[9] = 0x1b;
  e.c.r[4] = kData;
  call(e.c, 0xa0);
  CHECK(e.c.r[2] == 5);
}

void test_heap() {
  Env e;
  e.bios(A, 0x39, 0x80100000, 0x1000);
  const u32 p1 = e.bios(A, 0x33, 100), p2 = e.bios(A, 0x33, 100), p3 = e.bios(A, 0x33, 7);
  CHECK(p1 && p2 && p3 && (p1 & 3) == 0 && (p3 & 3) == 0);
  CHECK(p2 >= p1 + 100 && p3 >= p2 + 100);  // distinct, non overlapping, in the heap
  CHECK(p1 >= 0x80100000 && p3 + 8 <= 0x80101000);
  e.bios(A, 0x34, p2);
  const u32 p4 = e.bios(A, 0x33, 90);  // fits the freed block
  CHECK(p4 == p2);
  e.bios(A, 0x34, p4);
  e.bios(A, 0x34, p1);
  const u32 p5 = e.bios(A, 0x33, 200);  // the two freed neighbours merged
  CHECK(p5 == p1);
  // calloc zeroes, realloc keeps the data and frees the old block.
  for (u32 i = 0; i < 64; ++i) wr8(e.c, p5 + i, 0xff);
  e.bios(A, 0x34, p5);
  const u32 z = e.bios(A, 0x37, 16, 4);
  CHECK(z != 0);
  bool zero = true;
  for (u32 i = 0; i < 64; ++i) zero &= rd8(e.c, z + i) == 0;
  CHECK(zero);
  for (u32 i = 0; i < 64; ++i) wr8(e.c, z + i, static_cast<u8>(i));
  const u32 r = e.bios(A, 0x38, z, 128);
  CHECK(r != 0);
  bool kept = true;
  for (u32 i = 0; i < 64; ++i) kept &= rd8(e.c, r + i) == i;
  CHECK(kept);
  CHECK(e.bios(A, 0x38, 0, 32) != 0);  // realloc(NULL, n) = malloc
  // Exhaustion returns 0; free everything and the whole heap is available again.
  CHECK(e.bios(A, 0x33, 0x2000) == 0);
  e.bios(A, 0x39, 0x80100000, 0x1000);
  CHECK(e.bios(A, 0x33, 0xff0) != 0);
  CHECK(e.bios(A, 0x33, 16) == 0);
  // An uninitialised heap allocates nothing.
  Env f;
  CHECK(f.bios(A, 0x33, 16) == 0);
  // The kernel heap hands out the control block memory.
  const u32 k = f.bios(B, 0x00, 64);
  CHECK(k >= 0xa000e000 && k < 0xa0010000);
  f.bios(B, 0x01, k);
}

void test_strings() {
  Env e;
  const u32 s1 = e.str(kData, "Hello"), s2 = e.str(kData + 0x40, " World");
  CHECK(e.bios(A, 0x1b, s1) == 5 && e.bios(A, 0x1b, 0) == 0);
  CHECK(e.bios(A, 0x15, s1, s2) == s1 && e.get(s1) == "Hello World");
  CHECK(e.bios(A, 0x19, kBuf, s1) == kBuf && e.get(kBuf) == "Hello World");
  CHECK(e.bios(A, 0x19, 0, s1) == 0);
  // strncpy pads with zeros and does not terminate a clipped copy.
  for (u32 i = 0; i < 16; ++i) wr8(e.c, kBuf2 + i, 0x55);
  e.bios(A, 0x1a, kBuf2, e.str(kData + 0x80, "ab"), 5);
  CHECK(rd8(e.c, kBuf2) == 'a' && rd8(e.c, kBuf2 + 1) == 'b' && rd8(e.c, kBuf2 + 4) == 0 && rd8(e.c, kBuf2 + 5) == 0x55);
  e.bios(A, 0x1a, kBuf2, e.str(kData + 0x80, "abcdefgh"), 3);
  CHECK(rd8(e.c, kBuf2 + 2) == 'c' && rd8(e.c, kBuf2 + 3) == 0);
  // strncat appends at most maxlen characters and terminates.
  e.str(kBuf, "ab");
  e.bios(A, 0x16, kBuf, e.str(kData + 0x80, "cdef"), 2);
  CHECK(e.get(kBuf) == "abcd");
  // strcmp: difference of the signed bytes; NULL handling.
  CHECK(static_cast<s32>(e.bios(A, 0x17, e.str(kData + 0x100, "abc"), e.str(kData + 0x120, "abd"))) == -1);
  CHECK(e.bios(A, 0x17, kData + 0x100, kData + 0x100) == 0);
  CHECK(static_cast<s32>(e.bios(A, 0x17, e.str(kData + 0x140, "z"), e.str(kData + 0x160, "a"))) == 25);
  CHECK(static_cast<s32>(e.bios(A, 0x17, 0, kData)) == -1 && e.bios(A, 0x17, kData, 0) == 1 && e.bios(A, 0x17, 0, 0) == 0);
  CHECK(e.bios(A, 0x18, kData + 0x100, e.str(kData + 0x180, "abx"), 2) == 0);
  CHECK(e.bios(A, 0x18, kData + 0x100, kData + 0x180, 3) != 0);
  // index / rindex / strchr / strrchr.
  const u32 t = e.str(kData + 0x200, "a/b/c");
  CHECK(e.bios(A, 0x1c, t, '/') == t + 1 && e.bios(A, 0x1d, t, '/') == t + 3);
  CHECK(e.bios(A, 0x1e, t, 'c') == t + 4 && e.bios(A, 0x1f, t, 'a') == t);
  CHECK(e.bios(A, 0x1c, t, 'z') == 0 && e.bios(A, 0x1c, t, 0) == t + 5);
  // strpbrk (with its miss-returns-src quirk), spans as documented.
  CHECK(e.bios(A, 0x20, t, e.str(kData + 0x240, "bc")) == t + 2);
  CHECK(e.bios(A, 0x20, t, e.str(kData + 0x240, "xyz")) == t);
  CHECK(e.bios(A, 0x21, e.str(kData + 0x260, "abc123"), e.str(kData + 0x280, "1")) == 3);
  CHECK(e.bios(A, 0x22, kData + 0x260, e.str(kData + 0x280, "abc")) == 3);
  // strstr (a miss, a hit, and the documented partial-match bug).
  const u32 hay = e.str(kData + 0x300, "needle in a haystack");
  CHECK(e.bios(A, 0x24, hay, e.str(kData + 0x340, "hay")) == hay + 12);
  CHECK(e.bios(A, 0x24, hay, kData + 0x340 + 0) != 0);
  CHECK(e.bios(A, 0x24, hay, e.str(kData + 0x360, "zzz")) == 0);
  CHECK(e.bios(A, 0x24, e.str(kData + 0x380, "aaab"), e.str(kData + 0x3a0, "aab")) == 0);
  // strtok with a single separator character collapses runs.
  const u32 tok = e.str(kData + 0x400, ",,TEXT,,,END");
  const u32 sep = e.str(kData + 0x420, ",");
  const u32 f1 = e.bios(A, 0x23, tok, sep);
  CHECK(e.get(f1) == "");
  const u32 f2 = e.bios(A, 0x23, 0, sep);
  CHECK(e.get(f2) == "TEXT");
  const u32 f3 = e.bios(A, 0x23, 0, sep);
  CHECK(e.get(f3) == "END");
  CHECK(e.bios(A, 0x23, 0, sep) == 0);
  // Memory functions.
  for (u32 i = 0; i < 32; ++i) wr8(e.c, kBuf + i, static_cast<u8>(i));
  CHECK(e.bios(A, 0x2a, kBuf2, kBuf, 32) == kBuf2 && rd8(e.c, kBuf2 + 31) == 31);
  CHECK(e.bios(A, 0x2a, 0, kBuf, 32) == 0);
  CHECK(e.bios(A, 0x2b, kBuf2, 0x7f, 8) == kBuf2 && rd8(e.c, kBuf2 + 7) == 0x7f && rd8(e.c, kBuf2 + 8) == 8);
  e.bios(A, 0x28, kBuf2, 4);
  CHECK(rd32(e.c, kBuf2) == 0);
  CHECK(e.bios(A, 0x2e, kBuf, 20, 32) == kBuf + 20 && e.bios(A, 0x2e, kBuf, 0xee, 32) == 0);
  // memcmp returns the difference of the bytes AFTER the first mismatch (retail bug); equal blocks give 0.
  for (u32 i = 0; i < 8; ++i) {
    wr8(e.c, kBuf + i, static_cast<u8>(i));
    wr8(e.c, kBuf2 + i, static_cast<u8>(i));
  }
  CHECK(e.bios(A, 0x2d, kBuf, kBuf2, 8) == 0);
  wr8(e.c, kBuf2 + 3, 0x50);
  wr8(e.c, kBuf2 + 4, 1);
  CHECK(static_cast<s32>(e.bios(A, 0x2d, kBuf, kBuf2, 8)) == 3);  // [4]-[4'] = 4-1
  // bcopy has its arguments swapped; memmove copes with overlap.
  e.bios(A, 0x27, kBuf, kBuf2 + 0x100, 8);
  CHECK(rd8(e.c, kBuf2 + 0x100 + 5) == 5);
  for (u32 i = 0; i < 16; ++i) wr8(e.c, kBuf + i, static_cast<u8>(i));
  e.bios(A, 0x2c, kBuf + 2, kBuf, 8);
  CHECK(rd8(e.c, kBuf + 2) == 0 && rd8(e.c, kBuf + 9) == 7);
}

void test_numbers() {
  Env e;
  auto num = [&](const char* s, u32 base) {
    e.str(kData, s);
    return static_cast<s32>(e.bios(A, 0x0d, kData, kData + 0x80, base));
  };
  CHECK(num("123", 10) == 123 && num("  -45", 10) == -45 && num("0x1F", 10) == 31 && num("0b101", 10) == 5 && num("o17", 10) == 15);
  CHECK(num("ff", 16) == 255 && num("12abc", 10) == 12);
  CHECK(rd32(e.c, kData + 0x80) == kData + 2);  // the end address stops at the first non digit
  e.str(kData, "-7");
  CHECK(e.bios(A, 0x0c, kData, 0, 10) == 0);  // strtoul does not know the minus sign
  CHECK(static_cast<s32>(e.bios(A, 0x10, e.str(kData, "-12"))) == -12);
  CHECK(e.bios(A, 0x10, e.str(kData, "012")) == 10);  // atoi's leading zero means octal
  CHECK(e.bios(A, 0x10, e.str(kData, "0x10")) == 16);
  CHECK(e.bios(A, 0x11, e.str(kData, "99")) == 99);
  CHECK(e.bios(A, 0x12, e.str(kData, "77x"), kBuf) == kData + 2 && rd32(e.c, kBuf) == 77);
  CHECK(e.bios(A, 0x0e, 0xfffffff9) == 7 && e.bios(A, 0x0f, 5) == 5);
  CHECK(e.bios(A, 0x25, 'q') == 'Q' && e.bios(A, 0x26, 'Q') == 'q' && e.bios(A, 0x25, '3') == '3');
  CHECK(e.bios(A, 0x0a, '7') == 7 && e.bios(A, 0x0a, 'z') == 35 && e.bios(A, 0x0a, '$') == 0x98967f);
  // rand: x = x * 41C64E6D + 3039, 15 bits of x >> 16.
  e.bios(A, 0x30, 1);
  u32 x = 1;
  bool same = true;
  for (int i = 0; i < 5; ++i) {
    x = x * 0x41c64e6du + 0x3039;
    same &= e.bios(A, 0x2f) == ((x >> 16) & 0x7fff);
  }
  CHECK(same);
  // qsort and bsearch with a game comparison function.
  const s32 values[8] = {5, -3, 9, 0, 9, 2, -8, 1};
  for (int i = 0; i < 8; ++i) wr32(e.c, kBuf + 4 * i, static_cast<u32>(values[i]));
  e.bios(A, 0x31, kBuf, 8, 4, kFnCompare);
  bool sorted = true;
  for (int i = 1; i < 8; ++i) sorted &= static_cast<s32>(rd32(e.c, kBuf + 4 * i - 4)) <= static_cast<s32>(rd32(e.c, kBuf + 4 * i));
  CHECK(sorted && static_cast<s32>(rd32(e.c, kBuf)) == -8 && static_cast<s32>(rd32(e.c, kBuf + 28)) == 9);
  wr32(e.c, kBuf2, 2);
  e.c.r[4] = kBuf2;
  e.c.r[5] = kBuf;
  e.c.r[6] = 8;
  e.c.r[7] = 4;
  wr32(e.c, e.c.r[29] + 0x10, kFnCompare);
  e.m.kernel.bios_call(e.c, A, 0x36);
  CHECK(e.c.r[2] != 0 && rd32(e.c, e.c.r[2]) == 2);
  wr32(e.c, kBuf2, 4);
  e.c.r[4] = kBuf2;
  e.c.r[5] = kBuf;
  e.c.r[6] = 8;
  e.c.r[7] = 4;
  e.m.kernel.bios_call(e.c, A, 0x36);
  CHECK(e.c.r[2] == 0);
  // setjmp stores ra, sp, fp, s0-s7, gp.
  e.c.r[31] = 0x80012345;
  e.c.r[16] = 0xa0;
  e.bios(A, 0x13, kBuf);
  CHECK(rd32(e.c, kBuf) == 0x80012345 && rd32(e.c, kBuf + 0xc) == 0xa0 && e.c.r[2] == 0);
}

#ifndef _WIN32
void run_printf(void* arg) {
  Env& e = *static_cast<Env*>(arg);
  e.str(kData, "[%d|%5d|%-4d|%04x|%s|%c|%u|%X|%#x|%+d|%.2s|%o]\n");
  e.str(kData + 0x100, "abc");
  e.c.r[4] = kData;
  e.c.r[5] = static_cast<u32>(-42);
  e.c.r[6] = 77;
  e.c.r[7] = 9;
  const u32 sp = e.c.r[29];
  wr32(e.c, sp + 0x10, 0xbeef);
  wr32(e.c, sp + 0x14, kData + 0x100);
  wr32(e.c, sp + 0x18, 'Z');
  wr32(e.c, sp + 0x1c, 3000000000u);
  wr32(e.c, sp + 0x20, 0xabc);
  wr32(e.c, sp + 0x24, 0x1f);
  wr32(e.c, sp + 0x28, 5);
  wr32(e.c, sp + 0x2c, kData + 0x100);
  wr32(e.c, sp + 0x30, 8);
  e.m.kernel.bios_call(e.c, A, 0x3f);
  e.str(kData + 0x200, "puts line");
  e.bios(A, 0x3e, kData + 0x200);
  e.bios(A, 0x3e, 0);
  e.bios(B, 0x3d, 'k');
}
void run_unimplemented(void* arg) {
  Env& e = *static_cast<Env*>(arg);
  CHECK(e.bios(A, 0x41, 0, 0) == 0);
  CHECK(e.bios(A, 0x41, 0, 0) == 0);
  CHECK(e.bios(B, 0x0e, 0, 0) == 0);
}
void test_tty_and_unimplemented() {
  Env e;
  const std::string out = capture_stderr(run_printf, &e);
  CHECK(out == "[-42|   77|9   |beef|abc|Z|3000000000|ABC|0x1f|+5|ab|10]\nputs line\n<NULL>k");
  Env f;
  const std::string msg = capture_stderr(run_unimplemented, &f);
  CHECK(msg.find("A0(0x41)") != std::string::npos && msg.find("A0(0x41)") == msg.rfind("A0(0x41)"));  // reported once
  CHECK(msg.find("B0(0x0e)") != std::string::npos);
}
#endif

void test_events() {
  Env e;
  const u32 cls = 0xf3000001;
  const u32 h = e.bios(B, 0x08, cls, 0x20, 0x2000, 0);
  CHECK((h >> 16) == 0xf100 && h != 0xffffffffu);
  e.bios(B, 0x07, cls, 0x20);  // disabled events are not triggered
  CHECK(e.bios(B, 0x0b, h) == 0);
  CHECK(e.bios(B, 0x0c, h) == 1);
  e.bios(B, 0x07, cls, 0x21);  // other spec
  CHECK(e.bios(B, 0x0b, h) == 0);
  e.bios(B, 0x07, cls, 0x20);
  CHECK(e.bios(B, 0x0b, h) == 1);  // ready, test clears it
  CHECK(e.bios(B, 0x0b, h) == 0);
  e.bios(B, 0x07, cls, 0x20);
  e.bios(B, 0x20, cls, 0x20);  // UnDeliverEvent
  CHECK(e.bios(B, 0x0b, h) == 0);
  e.bios(B, 0x07, cls, 0x20);
  CHECK(e.bios(B, 0x0d, h) == 1);  // disabled again: the ready flag no longer reads
  CHECK(e.bios(B, 0x0b, h) == 0);
  CHECK(e.bios(B, 0x0a, h) == 0);  // WaitEvent on a disabled event returns at once
  // The event control block in kernel memory.
  const u32 evcb = rd32(e.c, 0x120) + (h & 0xffff) * 0x1c;
  CHECK(rd32(e.c, evcb) == cls && rd32(e.c, evcb + 8) == 0x20 && rd32(e.c, evcb + 0xc) == 0x2000 && rd32(e.c, evcb + 4) == 0x1000);
  // Callback events run the function and stay busy.
  const u32 hc = e.bios(B, 0x08, cls, 0x30, 0x1000, kFnCallback);
  e.bios(B, 0x0c, hc);
  g_cb_count = 0;
  e.bios(B, 0x07, cls, 0x30);
  e.bios(B, 0x07, cls, 0x30);
  CHECK(g_cb_count == 2 && e.bios(B, 0x0b, hc) == 0);
  // CloseEvent releases the slot; 16 slots exist and 5 belong to the BIOS (CD-ROM).
  CHECK(e.bios(B, 0x09, h) == 1 && e.bios(B, 0x09, 0xf1000099) == 1);
  Env f;
  int opened = 0;
  for (int i = 0; i < 20; ++i)
    if (f.bios(B, 0x08, cls, i, 0x2000, 0) != 0xffffffffu) ++opened;
  CHECK(opened == 11);
}

void test_syscall_events() {
  Env e;
  const u32 hs = e.bios(B, 0x08, 0xf0000010, 0x4000, 0x2000, 0);
  CHECK(hs != 0xffffffffu);
  e.bios(B, 0x0c, hs);
  e.sys(7);
  CHECK(e.bios(B, 0x0b, hs) == 1);
  e.sys(0);
  CHECK(e.bios(B, 0x0b, hs) == 0);
}

void test_critical_section() {
  Env e;
  e.c.sr() = 0x40000401;
  CHECK(e.sys(1) == 1 && (e.c.sr() & 0x401) == 0);  // returns 1 when interrupts were on
  CHECK(e.sys(1) == 0 && (e.c.sr() & 0x401) == 0);  // nested: they were already off
  e.sys(2);
  CHECK((e.c.sr() & 0x401) == 0x401);
  CHECK(e.sys(1) == 1);
  e.sys(2);
  CHECK((e.c.sr() & 0x40000000) != 0);  // other SR bits untouched
  e.c.sr() = 0x400;                     // IM2 on, IE off
  CHECK(e.sys(1) == 0);
  // While in a critical section a pending interrupt is held back until ExitCriticalSection.
  e.c.sr() = 0x401;
  g_trace.clear();
  const u32 el = kElem;
  wr32(e.c, el + 4, 0);
  wr32(e.c, el + 8, kFnFirstNo);
  e.c.r[4] = 0;
  e.bios(C, 0x02, 0, el);
  e.m.i_mask = 1;
  e.sys(1);
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(g_trace.empty());
  e.sys(2);
  e.m.run_events();
  CHECK(g_trace.size() == 1 && g_trace[0] == 3);
}

void test_interrupt_chain() {
  Env e;
  g_trace.clear();
  // Two chain elements: (verifier -> handler) at priority 1, and a verifier that declines at priority 1 inserted after it.
  const u32 first = kElem, second = kElem + 0x20;
  wr32(e.c, first + 4, kFnSecondAck);
  wr32(e.c, first + 8, kFnFirstYes);
  wr32(e.c, second + 4, kFnSecondAck);
  wr32(e.c, second + 8, kFnFirstNo);
  e.bios(C, 0x02, 1, second);
  e.bios(C, 0x02, 1, first);  // inserted at the head: runs first
  CHECK(rd32(e.c, first) == second);
  e.c.sr() = 0x40000401;
  e.m.i_mask = 1;
  for (unsigned i = 1; i < 32; ++i) e.c.r[i] = 0x1000 + i;
  e.c.hi = 0xaaaa;
  e.c.lo = 0xbbbb;
  e.c.epc() = 0x80012340;
  const u32 cause_before = e.c.cause();
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(g_trace.size() == 3 && g_trace[0] == 1 && g_trace[1] == 2 && g_trace[2] == 3);  // verifier, handler, then the declining verifier
  CHECK((g_sr_in_handler & 1) == 0 && (g_sr_in_handler & 0x400) != 0);  // handlers run with IE off
  CHECK(g_a0_in_handler == first);
  bool restored = true;
  for (unsigned i = 1; i < 32; ++i) restored &= e.c.r[i] == 0x1000 + i || i == 26;
  CHECK(restored);
  CHECK(e.c.hi == 0xaaaa && e.c.lo == 0xbbbb && e.c.sr() == 0x40000401 && e.c.epc() == 0x80012340);
  (void)cause_before;
  CHECK((e.m.i_stat & 1) == 0);  // the handler acknowledged it: nothing is delivered again
  g_trace.clear();
  e.m.run_events();
  CHECK(g_trace.empty());
  // SysDeqIntRP removes the element.
  e.bios(C, 0x03, 1, first);
  CHECK(rd32(e.c, rd32(e.c, 0x100) + 8) == second);
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(g_trace.size() == 1 && g_trace[0] == 3);
  // Priority order: 0 before 1 before 3.
  Env f;
  g_trace.clear();
  const u32 p0 = kElem, p1 = kElem + 0x20, p3 = kElem + 0x40;
  wr32(f.c, p0 + 8, kFnPrio0);
  wr32(f.c, p0 + 4, 0);
  wr32(f.c, p1 + 8, kFnFirstNo);
  wr32(f.c, p3 + 8, kFnPrio3);
  wr32(f.c, p3 + 4, 0);
  f.bios(C, 0x02, 3, p3);
  f.bios(C, 0x02, 1, p1);
  f.bios(C, 0x02, 0, p0);
  f.c.sr() = 0x401;
  f.m.i_mask = 1;
  f.m.raise(Irq::VBlank);
  f.m.run_events();
  CHECK(g_trace.size() == 3 && g_trace[0] == 10 && g_trace[1] == 3 && g_trace[2] == 13);
  f.m.i_stat = 0;
  // Interrupts masked in COP0 are not delivered at all.
  g_trace.clear();
  f.c.sr() = 0x400;
  f.m.raise(Irq::VBlank);
  f.m.run_events();
  CHECK(g_trace.empty());
}

void test_hook_and_return_from_exception() {
  Env e;
  g_trace.clear();
  g_after_rfe = 0;
  // The exit structure: pc, sp, fp, s0-s7, gp. It runs after the chains with r2 = 1 and the structure's stack.
  const u32 hook = kData + 0x800;
  wr32(e.c, hook, kFnHook);
  wr32(e.c, hook + 4, 0x80123000);
  wr32(e.c, hook + 8, 0x80124000);
  e.bios(B, 0x19, hook);
  e.c.sr() = 0x401;
  e.m.i_mask = 1;
  e.c.r[29] = 0x801ffff0;
  e.c.r[16] = 0x77;
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(g_trace.size() == 1 && g_trace[0] == 20);
  CHECK(g_hook_v0 == 1 && g_hook_sp == 0x80123000);
  CHECK(g_after_rfe == 0);  // ReturnFromException does not return
  CHECK(e.c.r[29] == 0x801ffff0 && e.c.r[16] == 0x77 && e.c.sr() == 0x401);
  // ResetEntryInt restores the default exit: the hook no longer runs.
  e.m.i_stat = 0;
  const u32 def = e.bios(B, 0x18);
  CHECK(rd32(e.c, def) == rd32(e.c, 0x874 + 4 * 0x17));  // ReturnFromException
  g_trace.clear();
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(g_trace.empty());
  // A chain handler that calls ReturnFromException skips the hook; ChangeClearRCnt(3, 1) does it for the vertical blank.
  e.m.i_stat = 0;
  e.bios(B, 0x19, hook);
  CHECK(e.bios(C, 0x0a, 3, 1) == 0 && e.bios(C, 0x0a, 3, 1) == 1);
  g_trace.clear();
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(g_trace.empty() && (e.m.i_stat & 1) == 0);
  e.bios(C, 0x0a, 3, 0);
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(g_trace.size() == 1);
}

void test_irq_events_and_wait() {
  Env e;
  // The vertical blank is delivered as event F2000003/2 to whoever opened it; WaitEvent lets time pass until it fires.
  const u32 h = e.bios(B, 0x08, 0xf2000003, 2, 0x2000, 0);
  e.bios(B, 0x0c, h);
  e.c.sr() = 0x401;
  e.m.i_mask = 1;
  int ticks = 0;
  e.m.on_event = [&] {
    if (++ticks == 5) e.m.raise(Irq::VBlank);
  };
  e.m.kernel.set_wait_limit(10ull * kCpuHz);
  CHECK(e.bios(B, 0x0a, h) == 1);
  CHECK(ticks >= 5 && ticks < 50);
  CHECK(e.bios(B, 0x0b, h) == 0);  // WaitEvent switched it back to busy
  e.m.on_event = nullptr;
  e.m.i_stat = 0;
  // The default interrupt handler signals "general interrupt" events and acknowledges only what SetIrqAutoAck allows.
  const u32 g = e.bios(B, 0x08, 0xf0000001, 0x1000, 0x2000, 0);
  e.bios(B, 0x0c, g);
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(e.bios(B, 0x0b, g) == 1 && (e.m.i_stat & 1) != 0);
  e.m.i_stat = 0;
  e.bios(C, 0x0d, 0, 1);
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(e.bios(B, 0x0b, g) == 1 && (e.m.i_stat & 1) == 0);
}

void test_pad() {
  Env e;
  e.m.sio.set_pad(0, 0xfffe);  // select pressed
  const u32 b1 = kBuf, b2 = kBuf + 0x40;
  for (u32 i = 0; i < 0x22; ++i) {
    wr8(e.c, b1 + i, 0x99);
    wr8(e.c, b2 + i, 0x99);
  }
  e.bios(B, 0x12, b1, 0x22, b2, 0x22);
  CHECK(rd8(e.c, b1) == 0 && rd8(e.c, b1 + 0x21) == 0);  // InitPAD2 zero fills
  e.bios(B, 0x13);
  CHECK((e.m.i_mask & 1) == 1);
  e.c.sr() = 0x401;
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(rd8(e.c, b1) == 0x00 && rd8(e.c, b1 + 1) == 0x41);
  CHECK(rd8(e.c, b1 + 2) == 0xfe && rd8(e.c, b1 + 3) == 0xff);
  CHECK(rd8(e.c, b2) == 0xff);  // no pad in port 2
  CHECK((e.m.i_stat & 1) == 0);  // PadCardIrq acknowledged the vertical blank (ChangeClearPAD default)
  // ChangeClearPAD(0): the interrupt stays pending for the game's own handler.
  CHECK(e.bios(B, 0x5b, 0) == 1);
  e.m.sio.set_pad(0, 0x7fff);
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(rd8(e.c, b1 + 3) == 0x7f && (e.m.i_stat & 1) == 1);
  // StopPAD2 dequeues the handler.
  e.m.i_stat = 0;
  e.bios(B, 0x14);
  e.m.sio.set_pad(0, 0x1234);
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  CHECK(rd8(e.c, b1 + 3) == 0x7f);
}

void test_pad_init2() {
  Env e;
  e.m.sio.set_pad(0, 0xfffe);
  e.m.sio.set_pad(1, 0xfffd);
  CHECK(e.bios(B, 0x15, 0x12345678, kBuf) == 0);  // only 20000000h / 20000001h are accepted
  CHECK(e.bios(B, 0x15, 0x20000000, kBuf) == 2);
  wr32(e.c, kBuf, 0);
  e.c.sr() = 0x401;
  e.m.raise(Irq::VBlank);
  e.m.run_events();
  // PAD_dr: pad 1 in the lower halfword, pad 2 in the upper, first button byte in the upper byte of each.
  CHECK(rd32(e.c, kBuf) == (0xfeffu | (0xfdffu << 16)));
  CHECK(e.bios(B, 0x16) == (0xfeffu | (0xfdffu << 16)));
}

void test_timers() {
  Env e;
  CHECK(e.bios(B, 0x02, 0, 1000, 0x10) == 1);
  CHECK(e.bios(B, 0x02, 3, 1000, 0) == 0);
  CHECK(e.bios(B, 0x04, 1) == 1 && (e.m.i_mask & (1u << 5)) != 0);
  CHECK(e.bios(B, 0x04, 3) == 0 && (e.m.i_mask & 1) != 0);
  CHECK(e.bios(B, 0x05, 1) == 1 && (e.m.i_mask & (1u << 5)) == 0);
  CHECK(e.bios(B, 0x06, 0) == 1 && e.bios(B, 0x03, 0) < 0x10);
  CHECK(e.bios(B, 0x03, 5) == 0);
}

// ---- memory card -----------------------------------------------------------------------------------------------------------------------
u8 xor_frame(const u8* f) {
  u8 x = 0;
  for (int i = 0; i < 127; ++i) x ^= f[i];
  return x;
}

struct CardEnv : Env {
  std::filesystem::path path;
  CardEnv() {
    path = std::filesystem::temp_directory_path() / ("ps1rt_kernel_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".mcd");
    std::filesystem::remove(path);
    CHECK(m.sio.set_memcard(0, path.string()));
  }
  ~CardEnv() {
    m.sio.flush();
    std::error_code ec;
    std::filesystem::remove(path, ec);
  }
  u8* img() { return m.sio.memcard_image(0); }
};

void test_card_files() {
  CardEnv e;
  u8* img = e.img();
  CHECK(img != nullptr && img[0] == 'M' && img[1] == 'C');
  e.bios(A, 0x70);  // _bu_init
  const u32 name = e.str(kData, "bu00:BASLUS-00001TEST");
  const u32 fd = e.bios(B, 0x32, name, 0x200 | (2u << 16));
  CHECK(fd >= 2 && fd < 16);
  // The directory: two chained blocks, checksums correct.
  const u8* d1 = img + 1 * 128;
  const u8* d2 = img + 2 * 128;
  u32 st1, st2, size1;
  std::memcpy(&st1, d1, 4);
  std::memcpy(&size1, d1 + 4, 4);
  std::memcpy(&st2, d2, 4);
  CHECK(st1 == 0x51 && st2 == 0x53 && size1 == 0x4000);
  CHECK(d1[8] == 1 && d1[9] == 0 && d2[8] == 0xff && d2[9] == 0xff);  // next block (minus 1) = 1, then end
  CHECK(std::strcmp(reinterpret_cast<const char*>(d1 + 0x0a), "BASLUS-00001TEST") == 0);
  CHECK(xor_frame(d1) == d1[127] && xor_frame(d2) == d2[127]);
  // Write two blocks worth of data, read it back.
  std::vector<u8> pattern(0x4000);
  for (std::size_t i = 0; i < pattern.size(); ++i) pattern[i] = static_cast<u8>(i * 7 + (i >> 8));
  for (std::size_t i = 0; i < pattern.size(); ++i) wr8(e.c, kBuf + static_cast<u32>(i), pattern[i]);
  CHECK(e.bios(B, 0x35, fd, kBuf, 0x4000) == 0x4000);
  CHECK(e.bios(B, 0x33, fd, 0, 0) == 0);
  for (u32 i = 0; i < 0x4000; i += 4) wr32(e.c, kBuf2 + i, 0);
  CHECK(e.bios(B, 0x34, fd, kBuf2, 0x4000) == 0x4000);
  bool same = true;
  for (std::size_t i = 0; i < pattern.size(); ++i) same &= rd8(e.c, kBuf2 + static_cast<u32>(i)) == pattern[i];
  CHECK(same);
  CHECK(std::memcmp(img + 0x2000, pattern.data(), 0x2000) == 0 && std::memcmp(img + 0x4000, pattern.data() + 0x2000, 0x2000) == 0);
  // Errors: unaligned length, reading past the end, bad handle.
  e.bios(B, 0x33, fd, 0, 0);
  CHECK(static_cast<s32>(e.bios(B, 0x34, fd, kBuf2, 100)) == -1 && e.bios(B, 0x54) == 0x16);
  e.bios(B, 0x33, fd, 0x4000, 0);
  CHECK(static_cast<s32>(e.bios(B, 0x34, fd, kBuf2, 0x80)) == -1);
  CHECK(e.bios(B, 0x33, fd, 0x80, 0) == 0x80);
  CHECK(e.bios(B, 0x33, fd, 0x100, 1) == 0x180);  // relative
  CHECK(static_cast<s32>(e.bios(B, 0x34, 15, kBuf2, 0x80)) == -1 && e.bios(B, 0x54) == 9);
  CHECK(e.bios(B, 0x55, fd) == 0x16 || e.bios(B, 0x55, fd) == 0);
  CHECK(e.bios(B, 0x36, fd) == fd);
  CHECK(static_cast<s32>(e.bios(B, 0x34, fd, kBuf2, 0x80)) == -1);  // closed
  // Re-open the existing file read-only and read the first sector.
  const u32 fd2 = e.bios(B, 0x32, name, 1);
  CHECK(fd2 >= 2);
  for (u32 i = 0; i < 0x80; i += 4) wr32(e.c, kBuf2 + i, 0);
  CHECK(e.bios(B, 0x34, fd2, kBuf2, 0x80) == 0x80 && rd8(e.c, kBuf2 + 5) == pattern[5]);
  e.bios(B, 0x36, fd2);
  // Failures: missing file, duplicate creation, not enough blocks, unknown device.
  CHECK(static_cast<s32>(e.bios(B, 0x32, e.str(kData + 0x100, "bu00:nothere"), 1)) == -1 && e.bios(B, 0x54) == 2);
  CHECK(static_cast<s32>(e.bios(B, 0x32, name, 0x200 | (1u << 16))) == -1 && e.bios(B, 0x54) == 0x11);
  CHECK(static_cast<s32>(e.bios(B, 0x32, e.str(kData + 0x140, "bu00:big"), 0x200 | (14u << 16))) == -1 && e.bios(B, 0x54) == 0x1c);
  CHECK(static_cast<s32>(e.bios(B, 0x32, e.str(kData + 0x180, "xx00:file"), 1)) == -1 && e.bios(B, 0x54) == 0x13);
  CHECK(static_cast<s32>(e.bios(B, 0x32, e.str(kData + 0x1a0, "bu10:file"), 1)) == -1);  // no card in slot 2
}

void test_card_directory() {
  CardEnv e;
  u8* img = e.img();
  const u32 a = e.str(kData, "bu00:FILE-A"), b = e.str(kData + 0x40, "bu00:FILE-B");
  const u32 fa = e.bios(B, 0x32, a, 0x200 | (1u << 16));
  const u32 fb = e.bios(B, 0x32, b, 0x200 | (3u << 16));
  CHECK(fa >= 2 && fb >= 2 && fa != fb);
  e.bios(B, 0x36, fa);
  e.bios(B, 0x36, fb);
  // firstfile2 / nextfile walk the directory; the direntry has name, attribute, size (stride 0x28 in the game's array).
  const u32 pat = e.str(kData + 0x80, "bu00:*"), ents = kBuf;
  CHECK(e.bios(B, 0x42, pat, ents) == ents);
  CHECK(e.get(ents) == "FILE-A" && rd32(e.c, ents + 0x14) == 0x50 && rd32(e.c, ents + 0x18) == 0x2000);
  CHECK(e.bios(B, 0x43, ents + 0x28) == ents + 0x28);
  CHECK(e.get(ents + 0x28) == "FILE-B" && rd32(e.c, ents + 0x28 + 0x18) == 0x6000);
  CHECK(e.bios(B, 0x43, ents + 0x50) == 0);  // no more files
  // Wildcards.
  CHECK(e.bios(B, 0x42, e.str(kData + 0x100, "bu00:FILE-?"), kBuf2) == kBuf2 && e.get(kBuf2) == "FILE-A");
  CHECK(e.bios(B, 0x42, e.str(kData + 0x120, "bu00:other*"), kBuf2) == 0);
  // The kernel calls the device function through the DCB entry, so a game's hook on it is honoured.
  const u32 dcb_firstfile = 0x80005400 + 2 * 0x50 + 0x34;
  g_orig_firstfile = rd32(e.c, dcb_firstfile);
  wr32(e.c, dcb_firstfile, kFnFirstfileHook);
  g_orig_hook_calls = 0;
  CHECK(e.bios(B, 0x42, pat, ents) == ents && g_orig_hook_calls == 1 && e.get(ents) == "FILE-A");
  wr32(e.c, dcb_firstfile, g_orig_firstfile);
  // Delete: the blocks become free (A1/A3), the file disappears; undelete brings it back; free blocks are reused.
  CHECK(e.bios(B, 0x45, e.str(kData + 0x160, "bu00:FILE-B")) == 1);
  u32 st;
  std::memcpy(&st, img + 2 * 128, 4);
  CHECK(st == 0xa1);
  std::memcpy(&st, img + 4 * 128, 4);
  CHECK(st == 0xa3);
  CHECK(e.bios(B, 0x42, pat, ents) == ents && e.bios(B, 0x43, ents + 0x28) == 0);
  CHECK(e.bios(B, 0x45, kData + 0x160) == 0 && e.bios(B, 0x54) == 2);
  CHECK(e.bios(B, 0x46, kData + 0x160) == 1);
  std::memcpy(&st, img + 2 * 128, 4);
  CHECK(st == 0x51);
  std::memcpy(&st, img + 3 * 128, 4);
  CHECK(st == 0x52);
  CHECK(e.bios(B, 0x42, pat, ents) == ents && e.bios(B, 0x43, ents + 0x28) == ents + 0x28 && e.get(ents + 0x28) == "FILE-B");
  CHECK(xor_frame(img + 2 * 128) == img[2 * 128 + 127]);
  // Rename.
  CHECK(e.bios(B, 0x44, kData + 0x160, e.str(kData + 0x1a0, "bu00:FILE-C")) == 1);
  CHECK(e.bios(B, 0x42, e.str(kData + 0x1c0, "bu00:FILE-C"), kBuf2) == kBuf2);
  CHECK(e.bios(B, 0x44, kData + 0x160, kData + 0x1a0) == 0);  // the old name is gone
  CHECK(e.bios(B, 0x44, a, kData + 0x1a0) == 0 && e.bios(B, 0x54) == 0x11);  // target exists
  CHECK(e.bios(B, 0x44, a, e.str(kData + 0x1e0, "bu10:X")) == 0 && e.bios(B, 0x54) == 0x12);  // other device
  // A deleted file is only listed in "find deleted" mode.
  e.bios(B, 0x45, a);
  CHECK(e.bios(B, 0x42, e.str(kData + 0x200, "bu00:FILE-A"), kBuf2) == 0);
  e.bios(C, 0x1a, 1);
  CHECK(e.bios(C, 0x1d) == 1 && e.bios(B, 0x42, kData + 0x200, kBuf2) == kBuf2 && rd32(e.c, kBuf2 + 0x14) == 0xa0);
  e.bios(C, 0x1a, 0);
  // Format wipes the directory.
  CHECK(e.bios(B, 0x41, e.str(kData + 0x220, "bu00:")) == 1);
  CHECK(e.bios(B, 0x42, pat, ents) == 0);
  CHECK(img[0] == 'M' && std::memcmp(img + 63 * 128, "MC", 2) == 0);
  std::memcpy(&st, img + 1 * 128, 4);
  CHECK(st == 0xa0);
  // The image reaches the file when the Sio flushes it.
  e.m.sio.flush();
  CHECK(std::filesystem::file_size(e.path) == 128 * 1024);
}

void test_card_low_level() {
  CardEnv e;
  const u32 specs[4] = {0x4, 0x8000, 0x100, 0x2000};  // IOE, ERROR, TIMOUT, NEW
  u32 hw[4], sw[4];
  for (int i = 0; i < 4; ++i) {
    hw[i] = e.bios(B, 0x08, 0xf0000011, specs[i], 0x2000, 0);
    sw[i] = e.bios(B, 0x08, 0xf4000001, specs[i], 0x2000, 0);
    e.bios(B, 0x0c, hw[i]);
    e.bios(B, 0x0c, sw[i]);
  }
  // Which single event of a family fired (0..3), -1 for none; clears them.
  auto fired = [&](const u32* family) {
    int which = -1, count = 0;
    for (int i = 0; i < 4; ++i)
      if (e.bios(B, 0x0b, family[i]) == 1) {
        which = i;
        ++count;
      }
    return count <= 1 ? which : -2;
  };
  enum { IOE = 0, ERR = 1, TIMOUT = 2, NEW = 3 };
  e.bios(B, 0x4a, 1);  // InitCARD2
  e.bios(B, 0x4b);     // StartCARD2
  // A fresh card reports "new card" until it has been written; _card_info answers with the software events.
  CHECK(e.bios(A, 0xab, 0) == 1);
  CHECK(e.bios(B, 0x5c, 0) == 8);  // busy/info
  CHECK(fired(sw) == -1);          // not before the clock has moved
  CHECK(e.bios(B, 0x5d, 0) == 0x21);
  CHECK(fired(sw) == NEW && fired(hw) == -1);
  // _new_card + a write test (sector 3Fh, no source) clears the flag; the sector write answers with the hardware events.
  e.bios(B, 0x50);
  CHECK(e.bios(B, 0x4e, 0, 0x3f, 0) == 1);
  CHECK(e.bios(B, 0x5c, 0) == 4);
  CHECK(e.bios(B, 0x5d, 0) == 1);
  CHECK(fired(hw) == IOE && fired(sw) == -1);
  CHECK(e.bios(A, 0xab, 0) == 1 && e.bios(B, 0x5d, 0) == 1 && fired(sw) == IOE && fired(hw) == -1);
  // Without _new_card a write on a card flagged "new" is refused with the NEW event; flag it again with a fresh Env below.
  // Write and read back a sector.
  for (u32 i = 0; i < 128; ++i) wr8(e.c, kBuf + i, static_cast<u8>(0xa0 + i));
  CHECK(e.bios(B, 0x4e, 0, 200, kBuf) == 1);
  CHECK(e.bios(B, 0x5d, 0) == 1 && fired(hw) == IOE);
  CHECK(std::memcmp(e.img() + 200 * 128, e.m.ram.data() + (kBuf & 0x1fffff), 128) == 0);
  CHECK(e.bios(B, 0x4f, 0, 200, kBuf2) == 1);
  CHECK(e.bios(B, 0x5c, 0) == 2);
  CHECK(e.bios(B, 0x5d, 0) == 1 && fired(hw) == IOE);
  CHECK(rd8(e.c, kBuf2 + 77) == static_cast<u8>(0xa0 + 77));
  CHECK(e.bios(B, 0x4f, 0, 0x401, kBuf2) == 0);  // invalid sector
  CHECK(e.bios(B, 0x4f, 0, 0x400, kBuf2) == 1);  // 0x400 passes the check and fails on completion
  e.bios(B, 0x5d, 0);
  CHECK(fired(hw) == ERR);
  // No card in slot 2: timeout, for both layers.
  CHECK(e.bios(B, 0x4f, 0x10, 1, kBuf2) == 1);
  CHECK(e.bios(B, 0x5d, 1) == 0x11);
  CHECK(fired(hw) == TIMOUT);
  CHECK(e.bios(A, 0xab, 0x10) == 1);
  e.bios(B, 0x5d, 1);
  CHECK(fired(sw) == TIMOUT);
  // _card_load completes like _card_info with the flag ignored.
  CHECK(e.bios(A, 0xac, 0) == 1 && e.bios(B, 0x5d, 0) == 1 && fired(sw) == IOE && fired(hw) == -1);
  // A completion is not early: the operation is still busy right after the call, and the clock decides.
  CHECK(e.bios(B, 0x4e, 0, 5, kBuf) == 1 && e.bios(B, 0x0b, hw[IOE]) == 0);
  e.c.cycles += kCyclesPerFrame60 + 10;
  CHECK(e.bios(B, 0x0b, hw[IOE]) == 1);
  // Asynchronous file access (accessmode bit 15) completes with the software events.
  const u32 fd = e.bios(B, 0x32, e.str(kData, "bu00:ASYNC"), 0x200 | 0x8000 | (1u << 16));
  CHECK(fd >= 2);
  for (u32 i = 0; i < 0x80; ++i) wr8(e.c, kBuf + i, static_cast<u8>(i + 1));
  CHECK(e.bios(B, 0x35, fd, kBuf, 0x80) == 0x80);
  CHECK(e.bios(B, 0x0b, sw[IOE]) == 0);
  e.c.cycles += kCyclesPerFrame60 + 10;
  CHECK(e.bios(B, 0x0b, sw[IOE]) == 1);
  // Formatting (the file API's `format`) signals the hardware events when the card is done, as the retail BIOS's sector writes do: a game
  // that formats and then waits for them must not hang. The data is there at once, the event comes after the card's time.
  fired(hw);
  CHECK(e.bios(B, 0x41, e.str(kData + 0x240, "bu00:")) == 1);
  CHECK(e.img()[0] == 'M' && e.bios(B, 0x0b, hw[IOE]) == 0);
  e.c.cycles += 600 * kCyclesPerFrame60;
  CHECK(e.bios(B, 0x0b, hw[IOE]) == 1 && fired(hw) == -1);
  CHECK(e.bios(B, 0x41, e.str(kData + 0x240, "bu10:")) == 0);  // no card in slot 2: the TIMOUT event
  e.c.cycles += 600 * kCyclesPerFrame60;
  CHECK(e.bios(B, 0x0b, hw[TIMOUT]) == 1);
  // A card that was never written refuses a write with the NEW event unless _new_card was called.
  CardEnv f;
  const u32 nh = f.bios(B, 0x08, 0xf0000011, 0x2000, 0x2000, 0);
  f.bios(B, 0x0c, nh);
  for (u32 i = 0; i < 128; ++i) wr8(f.c, kBuf + i, 0x5a);
  f.bios(B, 0x4e, 0, 9, kBuf);
  f.bios(B, 0x5d, 0);
  CHECK(f.bios(B, 0x0b, nh) == 1);
  CHECK(std::memcmp(f.img() + 9 * 128, f.m.ram.data() + (kBuf & 0x1fffff), 128) != 0);  // nothing was written
}

}  // namespace

int main() {
  register_game();
  test_boot_state();
  test_heap();
  test_strings();
  test_numbers();
#ifndef _WIN32
  test_tty_and_unimplemented();
#endif
  test_events();
  test_syscall_events();
  test_critical_section();
  test_interrupt_chain();
  test_hook_and_return_from_exception();
  test_irq_events_and_wait();
  test_pad();
  test_pad_init2();
  test_timers();
  test_card_files();
  test_card_directory();
  test_card_low_level();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("ps1rt kernel tests passed (%d checks)\n", g_checks);
  return 0;
}
