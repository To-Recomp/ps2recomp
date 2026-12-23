// SPDX-License-Identifier: GPL-3.0-or-later
// Unit tests of the run-time semantics. Expected values are worked out by hand from the EE manuals.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>

#include "ps2rt/fpu.hpp"
#include "ps2rt/mmi.hpp"
#include "ps2rt/ops.hpp"
#include "ps2rt/runtime.hpp"
#include "ps2rt/vu0.hpp"

using namespace ps2rt;

static int g_failures = 0;
#define CHECK(cond)                                                                       \
  do {                                                                                    \
    if (!(cond)) {                                                                        \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);       \
      ++g_failures;                                                                       \
    }                                                                                     \
  } while (0)
#define CHECK_THROWS(expr)                                                                \
  do {                                                                                    \
    bool threw_ = false;                                                                  \
    try { expr; } catch (const Fault&) { threw_ = true; }                                 \
    if (!threw_) { std::fprintf(stderr, "%s:%d: expected Fault from %s\n", __FILE__, __LINE__, #expr); ++g_failures; } \
  } while (0)

namespace {

struct Machine {
  std::unique_ptr<Memory> mem = std::make_unique<Memory>();
  Cpu cpu;
  Machine() { cpu.mem = mem.get(); mem->strict = true; }
  void set(unsigned r, u64 v) { cpu.r[r].d[0] = v; }
  void set128(unsigned r, u64 lo, u64 hi) { cpu.r[r].d[0] = lo; cpu.r[r].d[1] = hi; }
  u64 get(unsigned r) const { return cpu.r[r].d[0]; }
};

void test_alu() {
  Machine m;
  Cpu& c = m.cpu;
  m.set(1, 0x7FFFFFFF);
  m.set(2, 1);
  op_addu(c, 3, 1, 2);
  CHECK(m.get(3) == 0xFFFFFFFF80000000ull);  // 32-bit results sign extend
  op_daddu(c, 4, 1, 2);
  CHECK(m.get(4) == 0x80000000ull);
  op_addiu(c, 5, 0, -1);
  CHECK(m.get(5) == ~0ull);
  op_addu(c, 0, 1, 2);
  CHECK(m.get(0) == 0);  // $zero stays zero
  m.set(6, 0x1234);
  op_ori(c, 7, 6, 0x8000);
  CHECK(m.get(7) == 0x9234);  // andi/ori/xori zero-extend the immediate
  op_lui(c, 8, 0x8000);
  CHECK(m.get(8) == 0xFFFFFFFF80000000ull);

  m.set(1, 0xFFFFFFFF80000000ull);
  op_sra(c, 2, 1, 4);
  CHECK(m.get(2) == 0xFFFFFFFFF8000000ull);
  op_srl(c, 3, 1, 4);
  CHECK(m.get(3) == 0x08000000ull);
  op_dsra32(c, 4, 1, 0);
  CHECK(m.get(4) == ~0ull);
  op_dsll32(c, 5, 1, 1);
  CHECK(m.get(5) == 0);
  m.set(1, 0x80000000ull);  // the 32-bit shifts look only at the low word
  op_sll(c, 6, 1, 1);
  CHECK(m.get(6) == 0);

  m.set(1, static_cast<u64>(-1));
  m.set(2, 1);
  op_slt(c, 3, 1, 2);
  op_sltu(c, 4, 1, 2);
  CHECK(m.get(3) == 1 && m.get(4) == 0);
  op_sltiu(c, 5, 2, -1);  // the immediate is sign extended, then compared unsigned
  CHECK(m.get(5) == 1);
  m.set(1, 5);
  m.set(2, 0);
  m.set(3, 99);
  op_movz(c, 3, 1, 2);
  CHECK(m.get(3) == 5);
  op_movn(c, 3, 2, 2);  // rt == 0: no move
  CHECK(m.get(3) == 5);
  // The upper half of a register survives 64-bit writes and 32-bit results.
  m.set128(9, 0x1111, 0xDEADBEEFCAFEF00Dull);
  op_addiu(c, 9, 9, 1);
  CHECK(c.r[9].d[0] == 0x1112 && c.r[9].d[1] == 0xDEADBEEFCAFEF00Dull);
}

void test_hilo() {
  Machine m;
  Cpu& c = m.cpu;
  m.set(1, 0xFFFFFFFFull);  // -1 as a signed word
  m.set(2, 2);
  op_mult(c, 3, 1, 2);
  CHECK(static_cast<s64>(c.lo.d[0]) == -2 && static_cast<s64>(c.hi.d[0]) == -1 && m.get(3) == static_cast<u64>(-2ll));
  op_multu(c, 0, 1, 2);
  CHECK(c.lo.d[0] == 0xFFFFFFFFFFFFFFFEull && c.hi.d[0] == 1);  // 0xFFFFFFFF * 2 = 0x1_FFFFFFFE, both halves sign extended
  op_mult1(c, 4, 1, 2);
  CHECK(static_cast<s64>(c.lo.d[1]) == -2 && c.lo.d[0] == 0xFFFFFFFFFFFFFFFEull && m.get(4) == static_cast<u64>(-2ll));
  op_mfhi1(c, 5);
  CHECK(m.get(5) == ~0ull);

  m.set(1, 7);
  m.set(2, static_cast<u64>(-2ll));
  op_div(c, 1, 2);
  CHECK(static_cast<s64>(c.lo.d[0]) == -3 && static_cast<s64>(c.hi.d[0]) == 1);  // truncates toward zero
  m.set(2, 0);
  op_div(c, 1, 2);
  CHECK(static_cast<s64>(c.lo.d[0]) == -1 && c.hi.d[0] == 7);  // divide by zero: no trap
  m.set(1, static_cast<u64>(-5ll));
  op_div(c, 1, 2);
  CHECK(c.lo.d[0] == 1 && static_cast<s64>(c.hi.d[0]) == -5);
  m.set(1, 0x80000000u);
  m.set(2, 0xFFFFFFFFu);
  op_div(c, 1, 2);
  CHECK(c.lo.d[0] == 0xFFFFFFFF80000000ull && c.hi.d[0] == 0);  // INT_MIN / -1
  op_divu(c, 1, 2);
  CHECK(c.lo.d[0] == 0 && c.hi.d[0] == 0xFFFFFFFF80000000ull);  // 0x80000000 / 0xFFFFFFFF
  m.set(2, 0);
  op_divu1(c, 1, 2);
  CHECK(static_cast<s64>(c.lo.d[1]) == -1 && c.hi.d[1] == 0xFFFFFFFF80000000ull);

  m.set(1, 3);
  m.set(2, 4);
  op_mult(c, 0, 1, 2);
  op_madd(c, 5, 1, 2);
  CHECK(c.lo.d[0] == 24 && c.hi.d[0] == 0 && m.get(5) == 24);
  m.set(1, 0x80000000u);
  m.set(2, 2);
  op_maddu(c, 0, 1, 2);  // 24 + 0x1_00000000
  CHECK(c.lo.d[0] == 24 && c.hi.d[0] == 1);
  op_mthi(c, 1);
  op_mtlo(c, 2);
  op_mflo(c, 6);
  op_mfhi(c, 7);
  CHECK(m.get(6) == 2 && m.get(7) == 0x80000000ull);

  op_mtsab(c, 1, 5);  // (0x80000000 & 15) ^ 5
  CHECK(c.sa == 5);
  m.set(1, 3);
  op_mtsah(c, 1, 1);  // ((3 & 7) ^ 1) << 1
  CHECK(c.sa == 4);
  op_mtsa(c, 1);
  op_mfsa(c, 2);
  CHECK(m.get(2) == 3);
}

void test_memory_access() {
  Machine m;
  Cpu& c = m.cpu;
  const u8 bytes[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
  std::memcpy(m.mem->ptr(0x1000, 8), bytes, 8);
  m.set(1, 0x1000);
  op_lb(c, 2, 1, 0);
  CHECK(m.get(2) == 0x11);
  std::memset(m.mem->ptr(0x1010, 4), 0xFF, 4);
  op_lb(c, 2, 1, 0x10);
  CHECK(m.get(2) == ~0ull);
  op_lbu(c, 2, 1, 0x10);
  CHECK(m.get(2) == 0xFF);
  op_lh(c, 2, 1, 0x10);
  CHECK(m.get(2) == ~0ull);
  op_lhu(c, 2, 1, 0x10);
  CHECK(m.get(2) == 0xFFFF);
  op_lw(c, 2, 1, 0x10);
  CHECK(m.get(2) == ~0ull);
  op_lwu(c, 2, 1, 0x10);
  CHECK(m.get(2) == 0xFFFFFFFFull);
  op_ld(c, 2, 1, 0);
  CHECK(m.get(2) == 0x8877665544332211ull);

  // Unaligned word load at 0x1001: lwr + lwl read bytes 22 33 44 55.
  m.set(3, 0xAAAAAAAABBBBBBBBull);
  op_lwr(c, 3, 1, 1);
  op_lwl(c, 3, 1, 4);
  CHECK(m.get(3) == 0x55443322ull);
  // The same load of bytes 80 00 00 90 sign extends.
  const u8 neg[4] = {0x80, 0x00, 0x00, 0x90};
  std::memcpy(m.mem->ptr(0x1021, 4), neg, 4);
  op_lwr(c, 3, 1, 0x21);
  op_lwl(c, 3, 1, 0x24);
  CHECK(m.get(3) == 0xFFFFFFFF90000080ull);
  // lwr alone keeps the upper bytes of the register unless it loads the whole word.
  m.set(3, 0x1122334455667788ull);
  op_lwr(c, 3, 1, 1);  // bytes 22 33 44 -> low three bytes 33... see below
  CHECK((m.get(3) >> 32) == 0x11223344ull);

  // Unaligned stores.
  m.set(4, 0xAABBCCDDull);
  op_swr(c, 4, 1, 0x101);
  op_swl(c, 4, 1, 0x104);
  CHECK(m.mem->rd<u8>(0x1101) == 0xDD && m.mem->rd<u8>(0x1102) == 0xCC && m.mem->rd<u8>(0x1103) == 0xBB && m.mem->rd<u8>(0x1104) == 0xAA);
  CHECK(m.mem->rd<u8>(0x1100) == 0 && m.mem->rd<u8>(0x1105) == 0);
  // 64-bit pair at 0x1203.
  m.set(4, 0x8877665544332211ull);
  op_sdr(c, 4, 1, 0x203);
  op_sdl(c, 4, 1, 0x20A);
  for (int i = 0; i < 8; ++i) CHECK(m.mem->rd<u8>(0x1203 + i) == 0x11 * (i + 1));
  m.set(5, 0);
  op_ldr(c, 5, 1, 0x203);
  op_ldl(c, 5, 1, 0x20A);
  CHECK(m.get(5) == 0x8877665544332211ull);

  // 128-bit accesses ignore the low address bits.
  m.set128(6, 0x0102030405060708ull, 0x090A0B0C0D0E0F10ull);
  op_sq(c, 6, 1, 0x305);
  CHECK(m.mem->rd<u64>(0x1300) == 0x0102030405060708ull && m.mem->rd<u64>(0x1308) == 0x090A0B0C0D0E0F10ull);
  op_lq(c, 7, 1, 0x30F);
  CHECK(c.r[7].d[0] == c.r[6].d[0] && c.r[7].d[1] == c.r[6].d[1]);
  // KSEG0/KSEG1 alias physical memory; the scratchpad is at 0x70000000.
  m.mem->wr<u32>(0x80002000u, 0xCAFEBABE);
  CHECK(m.mem->rd<u32>(0xA0002000u) == 0xCAFEBABE && m.mem->rd<u32>(0x2000) == 0xCAFEBABE);
  m.mem->wr<u32>(0x70000010u, 0x12345678);
  CHECK(m.mem->rd<u32>(0x70000010u) == 0x12345678);
  CHECK_THROWS(m.mem->rd<u32>(0x12000000u));
  CHECK_THROWS(m.mem->wr<u32>(0x10003000u, 1));
  // Outside strict mode the bus does not answer: reads give zero, writes are dropped, both are counted.
  m.mem->strict = false;
  CHECK(m.mem->rd<u32>(0x12000000u) == 0 && m.mem->rd<u64>(0x02000000u) == 0);
  m.mem->wr<u32>(0x10003000u, 1);
  CHECK(m.mem->unmapped_reads == 2 && m.mem->unmapped_writes == 1 && m.mem->last_unmapped == 0x10003000u);
}

// RAM answers at 0x00000000 (cached), 0x20000000 (uncached) and 0x30000000 (uncached accelerated): one store, one value.
void test_ram_aliases() {
  Memory m;
  m.wr<u32>(0x30123450, 0xCAFEF00Du);
  CHECK(m.rd<u32>(0x00123450) == 0xCAFEF00Du);
  CHECK(m.rd<u32>(0x20123450) == 0xCAFEF00Du);
  m.wr<u8>(0x20123451, 0x11);
  CHECK(m.rd<u32>(0x30123450) == 0xCAFE110Du);
  Reg128 v;
  for (int i = 0; i < 4; ++i) v.w[i] = 0x100u + i;
  m.wr128(0x30200010, v);
  CHECK(m.rd128(0x00200010).w[3] == 0x103u);
  CHECK(m.ptr(0x30200010, 16) == m.ptr(0x00200010, 16));
  CHECK(m.rd<u32>(0x32000000) == 0);  // past the 32 MiB of RAM: nothing there
}

void test_mmi() {
  Machine m;
  Cpu& c = m.cpu;
  m.set128(1, 0x00000002FFFFFFFFull, 0x7FFFFFFF80000000ull);
  m.set128(2, 0x0000000100000001ull, 0x0000000100000001ull);
  op_paddw(c, 3, 1, 2);
  CHECK(c.r[3].w[0] == 0 && c.r[3].w[1] == 3 && c.r[3].w[2] == 0x80000001u && c.r[3].w[3] == 0x80000000u);
  op_paddsw(c, 4, 1, 2);  // signed saturation
  CHECK(c.r[4].w[0] == 0 && c.r[4].w[3] == 0x7FFFFFFFu && c.r[4].w[2] == 0x80000001u);
  op_psubuw(c, 5, 2, 1);  // unsigned saturation at zero
  CHECK(c.r[5].w[0] == 0 && c.r[5].w[1] == 0);
  op_padduw(c, 6, 1, 1);
  CHECK(c.r[6].w[0] == 0xFFFFFFFFu && c.r[6].w[1] == 4);
  op_pabsw(c, 7, 1);
  CHECK(c.r[7].w[2] == 0x7FFFFFFFu);  // |INT_MIN| saturates
  CHECK(c.r[7].w[3] == 0x7FFFFFFFu && c.r[7].w[0] == 1 && c.r[7].w[1] == 2);
  op_pcgtw(c, 8, 1, 2);
  CHECK(c.r[8].w[0] == 0 && c.r[8].w[1] == ~0u && c.r[8].w[2] == 0 && c.r[8].w[3] == ~0u);

  m.set128(1, 0x1111111100000000ull | 0x00000000AAAAAAAAull, 0x4444444433333333ull);
  m.set128(2, 0xEEEEEEEEDDDDDDDDull, 0x8888888877777777ull);
  op_pextlw(c, 3, 1, 2);  // rt0 rs0 rt1 rs1
  CHECK(c.r[3].w[0] == 0xDDDDDDDDu && c.r[3].w[1] == 0xAAAAAAAAu && c.r[3].w[2] == 0xEEEEEEEEu && c.r[3].w[3] == 0x11111111u);
  op_pextuw(c, 4, 1, 2);
  CHECK(c.r[4].w[0] == 0x77777777u && c.r[4].w[1] == 0x33333333u && c.r[4].w[2] == 0x88888888u && c.r[4].w[3] == 0x44444444u);
  op_ppacw(c, 5, 1, 2);  // rt0 rt2 rs0 rs2
  CHECK(c.r[5].w[0] == 0xDDDDDDDDu && c.r[5].w[1] == 0x77777777u && c.r[5].w[2] == 0xAAAAAAAAu && c.r[5].w[3] == 0x33333333u);
  op_pcpyld(c, 6, 1, 2);
  CHECK(c.r[6].d[0] == c.r[2].d[0] && c.r[6].d[1] == c.r[1].d[0]);
  op_pcpyud(c, 7, 1, 2);
  CHECK(c.r[7].d[0] == c.r[1].d[1] && c.r[7].d[1] == c.r[2].d[1]);
  op_pand(c, 8, 1, 2);
  CHECK(c.r[8].d[0] == (c.r[1].d[0] & c.r[2].d[0]));
  op_pnor(c, 9, 1, 2);
  CHECK(c.r[9].d[1] == ~(c.r[1].d[1] | c.r[2].d[1]));

  m.set128(1, 0x0004000300020001ull, 0x0008000700060005ull);
  op_prevh(c, 2, 1);
  CHECK(c.r[2].h[0] == 4 && c.r[2].h[3] == 1 && c.r[2].h[4] == 8 && c.r[2].h[7] == 5);
  op_pcpyh(c, 3, 1);
  CHECK(c.r[3].h[0] == 1 && c.r[3].h[3] == 1 && c.r[3].h[4] == 5 && c.r[3].h[7] == 5);
  op_psllh(c, 4, 1, 4);
  CHECK(c.r[4].h[0] == 0x10 && c.r[4].h[7] == 0x80);
  m.set128(1, 0xFFFFFFFF00000004ull, 0x80000000FFFFFFF0ull);
  op_psraw(c, 5, 1, 2);
  CHECK(c.r[5].w[0] == 1 && c.r[5].sw[1] == -1 && c.r[5].sw[2] == -4 && c.r[5].w[3] == 0xE0000000u);
  op_plzcw(c, 6, 1);  // leading sign bits minus one
  CHECK(c.r[6].w[0] == 28 && c.r[6].w[1] == 31);

  // qfsrv: bytes shifted right through rs:rt by SA.
  m.set128(1, 0x1716151413121110ull, 0x1F1E1D1C1B1A1918ull);  // rs
  m.set128(2, 0x0706050403020100ull, 0x0F0E0D0C0B0A0908ull);  // rt
  c.sa = 3;
  op_qfsrv(c, 3, 1, 2);
  for (int i = 0; i < 16; ++i) CHECK(c.r[3].b[i] == i + 3);
  c.sa = 0;
  op_qfsrv(c, 3, 1, 2);
  CHECK(c.r[3].d[0] == c.r[2].d[0] && c.r[3].d[1] == c.r[2].d[1]);
  c.sa = 8;
  op_qfsrv(c, 3, 1, 2);
  CHECK(c.r[3].d[0] == c.r[2].d[1] && c.r[3].d[1] == c.r[1].d[0]);

  // pmultw writes both pipelines and the full products to rd.
  m.set128(1, 0xFFFFFFFE00000003ull, 0x0000000500000002ull);
  m.set128(2, 0x0000000700000004ull, 0x0000000600000003ull);
  op_pmultw(c, 3, 1, 2);
  CHECK(c.r[3].sd[0] == 12 && c.r[3].sd[1] == 6);
  CHECK(c.lo.sd[0] == 12 && c.hi.sd[0] == 0 && c.lo.sd[1] == 6 && c.hi.sd[1] == 0);
  op_pmaddw(c, 4, 1, 2);
  CHECK(c.r[4].sd[0] == 24 && c.r[4].sd[1] == 12);
  op_pmfhl(c, 5, 0);  // lw
  CHECK(c.r[5].w[0] == 24 && c.r[5].w[1] == 0 && c.r[5].w[2] == 12 && c.r[5].w[3] == 0);
  m.set128(1, 0, 0);
  m.set128(2, 0x0000000200000001ull, 0x0000000400000003ull);
  op_pmthl(c, 2, 0);
  CHECK(c.lo.w[0] == 1 && c.hi.w[0] == 2 && c.lo.w[2] == 3 && c.hi.w[2] == 4);
  // pdivw: words 0 and 2, pipelines 0 and 1.
  m.set128(1, 0x0000000000000007ull, 0x00000000FFFFFFF9ull);  // 7, -7
  m.set128(2, 0x0000000000000002ull, 0x0000000000000002ull);
  op_pdivw(c, 1, 2);
  CHECK(c.lo.sd[0] == 3 && c.hi.sd[0] == 1 && c.lo.sd[1] == -3 && c.hi.sd[1] == -1);
  // phmadh: LO0 = h0*h0 + h1*h1 ...
  m.set128(1, 0x0004000300020001ull, 0x0008000700060005ull);
  m.set128(2, 0x0001000100010001ull, 0x0001000100010001ull);
  op_phmadh(c, 3, 1, 2);
  CHECK(c.lo.w[0] == 3 && c.lo.w[1] == 2 && c.hi.w[0] == 7 && c.hi.w[1] == 4);
  CHECK(c.lo.w[2] == 11 && c.hi.w[2] == 15 && c.r[3].w[0] == 3 && c.r[3].w[1] == 7 && c.r[3].w[2] == 11 && c.r[3].w[3] == 15);
}

void test_fpu() {
  Machine m;
  Cpu& c = m.cpu;
  auto setf = [&](unsigned r, float v) { c.f[r] = v; };
  setf(1, 1.5f);
  setf(2, 2.25f);
  op_add_s(c, 3, 1, 2);
  CHECK(c.f[3] == 3.75f);
  op_mul_s(c, 3, 1, 2);
  CHECK(c.f[3] == 3.375f);
  op_sub_s(c, 3, 1, 2);
  CHECK(c.f[3] == -0.75f);
  // Rounding is toward zero: 1 - 2^-30 does not round up to 1.
  setf(1, 1.0f);
  setf(2, std::ldexp(1.0f, -30));
  op_sub_s(c, 3, 1, 2);
  CHECK(fpu::as_bits(c.f[3]) == 0x3F7FFFFFu);
  op_add_s(c, 3, 1, 2);
  CHECK(c.f[3] == 1.0f);
  // Overflow saturates and sets O (and the sticky SO).
  c.f[1] = fpu::as_float(0x7F7FFFFF);
  setf(2, 2.0f);
  op_mul_s(c, 3, 1, 2);
  CHECK(fpu::as_bits(c.f[3]) == 0x7F7FFFFFu && (c.fcr31 & fpu::kO) && (c.fcr31 & fpu::kSO));
  op_add_s(c, 3, 2, 2);  // the next arithmetic instruction clears O, the sticky flag stays
  CHECK(!(c.fcr31 & fpu::kO) && (c.fcr31 & fpu::kSO));
  // No infinities: exponent 255 reads as a large normal number.
  c.f[1] = fpu::as_float(0x7F800000);
  setf(2, 1.0f);
  op_add_s(c, 3, 1, 2);
  CHECK(fpu::as_bits(c.f[3]) == 0x7F7FFFFFu);
  // Denormals read and write as zero, underflow sets U.
  c.f[1] = fpu::as_float(0x00800000);  // smallest normal
  setf(2, 0.5f);
  op_mul_s(c, 3, 1, 2);
  CHECK(fpu::as_bits(c.f[3]) == 0 && (c.fcr31 & fpu::kU));
  c.f[1] = fpu::as_float(0x80000001);
  setf(2, 3.0f);
  op_add_s(c, 3, 1, 2);
  CHECK(c.f[3] == 3.0f);
  // Division: by zero gives the signed maximum with D, 0/0 sets I.
  setf(1, -1.0f);
  setf(2, 0.0f);
  op_div_s(c, 3, 1, 2);
  CHECK(fpu::as_bits(c.f[3]) == 0xFF7FFFFFu && (c.fcr31 & fpu::kD));
  setf(1, 0.0f);
  op_div_s(c, 3, 1, 2);
  CHECK(fpu::as_bits(c.f[3]) == 0x7F7FFFFFu && (c.fcr31 & fpu::kI) && !(c.fcr31 & fpu::kD));
  setf(1, 9.0f);
  setf(2, 3.0f);
  op_div_s(c, 3, 1, 2);
  CHECK(c.f[3] == 3.0f);
  setf(2, 16.0f);
  op_sqrt_s(c, 3, 0, 2);
  CHECK(c.f[3] == 4.0f);
  setf(2, -16.0f);
  op_sqrt_s(c, 3, 0, 2);
  CHECK(c.f[3] == 4.0f && (c.fcr31 & fpu::kI));
  setf(1, 8.0f);
  setf(2, 4.0f);
  op_rsqrt_s(c, 3, 1, 2);
  CHECK(c.f[3] == 4.0f);

  setf(1, 2.0f);
  setf(2, 3.0f);
  op_mula_s(c, 1, 2);
  CHECK(c.acc == 6.0f);
  op_madd_s(c, 3, 1, 2);
  CHECK(c.f[3] == 12.0f && c.acc == 6.0f);
  op_msub_s(c, 3, 1, 2);
  CHECK(c.f[3] == 0.0f);
  op_madda_s(c, 1, 2);
  CHECK(c.acc == 12.0f);
  op_msuba_s(c, 1, 2);
  CHECK(c.acc == 6.0f);
  op_adda_s(c, 1, 2);
  CHECK(c.acc == 5.0f);
  op_suba_s(c, 1, 2);
  CHECK(c.acc == -1.0f);

  setf(1, 2.9f);
  op_cvt_w_s(c, 4, 1);
  CHECK(fpu::as_bits(c.f[4]) == 2u);
  setf(1, -2.9f);
  op_cvt_w_s(c, 4, 1);
  CHECK(fpu::as_bits(c.f[4]) == 0xFFFFFFFEu);
  setf(1, 3.0e9f);
  op_cvt_w_s(c, 4, 1);
  CHECK(fpu::as_bits(c.f[4]) == 0x7FFFFFFFu);
  setf(1, -3.0e9f);
  op_cvt_w_s(c, 4, 1);
  CHECK(fpu::as_bits(c.f[4]) == 0x80000000u);
  c.f[5] = fpu::as_float(static_cast<u32>(-7));
  op_cvt_s_w(c, 6, 5);
  CHECK(c.f[6] == -7.0f);

  setf(1, 1.0f);
  setf(2, 2.0f);
  op_c_lt_s(c, 1, 2);
  CHECK(c.fcr31 & fpu::kC);
  op_c_eq_s(c, 1, 2);
  CHECK(!(c.fcr31 & fpu::kC));
  op_c_le_s(c, 2, 2);
  CHECK(c.fcr31 & fpu::kC);
  op_c_f_s(c, 1, 2);
  CHECK(!(c.fcr31 & fpu::kC));
  setf(1, -3.5f);
  op_abs_s(c, 2, 1);
  op_neg_s(c, 3, 1);
  CHECK(c.f[2] == 3.5f && c.f[3] == 3.5f);
  setf(1, 1.0f);
  setf(2, 2.0f);
  op_max_s(c, 3, 1, 2);
  op_min_s(c, 4, 1, 2);
  CHECK(c.f[3] == 2.0f && c.f[4] == 1.0f);

  m.set(1, 0x3F800000u);
  op_mtc1(c, 1, 7);
  CHECK(c.f[7] == 1.0f);
  op_mfc1(c, 2, 7);
  CHECK(m.get(2) == 0x3F800000u);
  m.set(1, 0xC0000000u);
  op_mtc1(c, 1, 7);
  op_mfc1(c, 2, 7);
  CHECK(m.get(2) == 0xFFFFFFFFC0000000ull);  // mfc1 sign extends
  m.set(3, 0x800000);
  op_ctc1(c, 3, 31);
  op_cfc1(c, 4, 31);
  CHECK(m.get(4) == 0x800000);
  m.set(5, 0x2000);
  m.mem->wr<u32>(0x2008, fpu::as_bits(7.5f));
  op_lwc1(c, 8, 5, 8);
  CHECK(c.f[8] == 7.5f);
  op_swc1(c, 8, 5, 12);
  CHECK(m.mem->rd<u32>(0x200C) == fpu::as_bits(7.5f));
}

// COP2 word: opcode 0x12, CO bit, dest mask, ft, fs, fd, function.
u32 vu(u32 dest, u32 ft, u32 fs, u32 fd, u32 funct) { return (0x12u << 26) | (1u << 25) | (dest << 21) | (ft << 16) | (fs << 11) | (fd << 6) | funct; }
// SPECIAL2 words carry the operation index in fd and the low function bits.
u32 vu2(u32 dest, u32 ft, u32 fs, u32 index) { return vu(dest, ft, fs, index >> 2, 0x3C | (index & 3)); }

void setv(Cpu& c, unsigned r, float x, float y, float z, float w) {
  c.vu.vf[r].f[0] = x; c.vu.vf[r].f[1] = y; c.vu.vf[r].f[2] = z; c.vu.vf[r].f[3] = w;
}

// The conversion of a double result to the FPU's float (truncation toward zero, saturation, flush of denormals) against the plain
// formulation: round to nearest, step down when that rounded up.
u32 out_reference(double d, u32& flags) {
  const u32 sign = std::signbit(d) ? 0x80000000u : 0;
  const double a = std::fabs(d);
  if (a > static_cast<double>(fpu::as_float(fpu::kFmax))) {
    flags |= fpu::kO | fpu::kSO;
    return sign | fpu::kFmax;
  }
  float f = static_cast<float>(a);
  if (static_cast<double>(f) > a) f = std::nextafter(f, 0.0f);
  const u32 bits = fpu::as_bits(f);
  if ((bits & 0x7F800000) == 0) {
    if (a != 0.0) flags |= fpu::kU | fpu::kSU;
    return sign;
  }
  return sign | bits;
}

void test_fpu_out() {
  std::uint64_t seed = 88172645463325252ull;
  const auto next = [&seed] { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; return seed; };
  const auto check = [&](double d) {
    u32 f1 = 0, f2 = 0;
    const u32 a = fpu::out(d, f1), b = out_reference(d, f2);
    if (a != b || f1 != f2) {
      std::fprintf(stderr, "%s:%d: out(%.17g) = %08x flags %x, reference %08x flags %x\n", __FILE__, __LINE__, d, a, f1, b, f2);
      ++g_failures;
    }
  };
  for (int i = 0; i < 2000000; ++i) {
    std::uint64_t bits = next();
    if (i & 1) {  // around the float range: exponents -160 .. 140
      const std::uint64_t e = 1023 - 160 + next() % 300;
      bits = (bits & 0x800FFFFFFFFFFFFFull) | (e << 52);
    }
    double d;
    std::memcpy(&d, &bits, 8);
    if (d != d || std::isinf(d)) continue;  // the FPU never produces these
    check(d);
  }
  // exact edges: the smallest normal, the largest value, one step either side, zeros
  for (const double d : {0.0, -0.0, 1.1754943508222875e-38, 1.1754943508222874e-38, 1.1754943508222876e-38, 3.4028234663852886e38,
                         3.4028234663852889e38, 3.4028235677973366e38, 1.0, 1.0000000596046448, 1.0000000596046447, 5e-324}) {
    check(d);
    check(-d);
  }
}

void test_vu0() {
  Machine m;
  Cpu& c = m.cpu;
  CHECK(c.vu.vf[0].f[3] == 1.0f && c.vu.vf[0].f[0] == 0.0f);
  setv(c, 1, 1, 2, 3, 4);
  setv(c, 2, 10, 20, 30, 40);
  vu0::exec(c, vu(0xF, 2, 1, 3, 0x28));  // vadd.xyzw vf3, vf1, vf2
  CHECK(c.vu.vf[3].f[0] == 11 && c.vu.vf[3].f[1] == 22 && c.vu.vf[3].f[2] == 33 && c.vu.vf[3].f[3] == 44);
  vu0::exec(c, vu(0x8, 2, 1, 4, 0x28));  // .x only: the other lanes keep their value
  CHECK(c.vu.vf[4].f[0] == 11 && c.vu.vf[4].f[1] == 0);
  vu0::exec(c, vu(0xF, 2, 1, 5, 0x03));  // vaddw: broadcast ft.w = 40
  CHECK(c.vu.vf[5].f[0] == 41 && c.vu.vf[5].f[3] == 44);
  vu0::exec(c, vu(0xF, 2, 1, 6, 0x2A));  // vmul
  CHECK(c.vu.vf[6].f[2] == 90);
  vu0::exec(c, vu(0xF, 2, 1, 7, 0x2C));  // vsub
  CHECK(c.vu.vf[7].f[0] == -9);
  CHECK((c.vu.mac >> 12) == 0xF && (c.vu.status & 2));  // all four lanes negative: sign flags set
  vu0::exec(c, vu(0xF, 1, 0, 8, 0x2C));  // vsub vf8, vf0, vf1 = (0,0,0,1) - (1,2,3,4)
  CHECK(c.vu.vf[8].f[3] == -3 && c.vu.vf[8].f[0] == -1);
  vu0::exec(c, vu(0xC, 1, 1, 9, 0x2C));  // x and y: v - v is zero
  CHECK((c.vu.mac & 0x0F00) == 0x0C00 && (c.vu.status & 1));
  CHECK(c.vu.vf[0].f[3] == 1.0f);

  // A 4x4 matrix times a vector in the usual vmulax / vmadday / vmaddaz / vmaddw sequence.
  setv(c, 10, 1, 0, 0, 0);
  setv(c, 11, 0, 1, 0, 0);
  setv(c, 12, 0, 0, 1, 0);
  setv(c, 13, 5, 6, 7, 1);  // translation row
  setv(c, 14, 2, 3, 4, 1);  // the vector
  vu0::exec(c, vu2(0xF, 14, 10, 24));  // vmulax acc, vf10, vf14.x
  vu0::exec(c, vu2(0xF, 14, 11, 9));   // vmadday
  vu0::exec(c, vu2(0xF, 14, 12, 10));  // vmaddaz
  vu0::exec(c, vu(0xF, 14, 13, 15, 0x0B));  // vmaddw vf15, vf13, vf14.w
  CHECK(c.vu.vf[15].f[0] == 7 && c.vu.vf[15].f[1] == 9 && c.vu.vf[15].f[2] == 11 && c.vu.vf[15].f[3] == 1);

  // vopmula / vopmsub: (1,2,3) x (4,5,6) = (-3,6,-3).
  setv(c, 1, 1, 2, 3, 0);
  setv(c, 2, 4, 5, 6, 0);
  vu0::exec(c, vu2(0xE, 2, 1, 46));          // vopmula.xyz acc, vf1, vf2
  vu0::exec(c, vu(0xE, 1, 2, 3, 0x2E));      // vopmsub.xyz vf3, vf2, vf1
  CHECK(c.vu.vf[3].f[0] == -3 && c.vu.vf[3].f[1] == 6 && c.vu.vf[3].f[2] == -3);

  // Conversions.
  setv(c, 1, 1.5f, -2.5f, 100.0f, 0.0f);
  vu0::exec(c, vu2(0xF, 2, 1, 21));  // vftoi4 vf2, vf1
  CHECK(c.vu.vf[2].sw[0] == 24 && c.vu.vf[2].sw[1] == -40 && c.vu.vf[2].sw[2] == 1600);
  vu0::exec(c, vu2(0xF, 3, 2, 17));  // vitof4 vf3, vf2
  CHECK(c.vu.vf[3].f[0] == 1.5f && c.vu.vf[3].f[1] == -2.5f);
  setv(c, 1, 1.0e30f, -1.0e30f, 0, 0);
  vu0::exec(c, vu2(0xF, 2, 1, 20));  // vftoi0 saturates
  CHECK(c.vu.vf[2].sw[0] == INT32_MAX && c.vu.vf[2].sw[1] == INT32_MIN);

  // vmove, vmr32, vabs.
  setv(c, 1, 1, -2, 3, -4);
  vu0::exec(c, vu2(0xF, 2, 1, 48));
  CHECK(c.vu.vf[2].f[1] == -2);
  vu0::exec(c, vu2(0xF, 3, 1, 49));
  CHECK(c.vu.vf[3].f[0] == -2 && c.vu.vf[3].f[1] == 3 && c.vu.vf[3].f[2] == -4 && c.vu.vf[3].f[3] == 1);
  vu0::exec(c, vu2(0xF, 4, 1, 29));
  CHECK(c.vu.vf[4].f[1] == 2 && c.vu.vf[4].f[3] == 4);

  // Divider: vdiv Q = vf1.x / vf2.y, the field selectors sit in the dest bits (fsf in 22..21, ftf in 24..23).
  setv(c, 1, 9, 0, 0, 0);
  setv(c, 2, 0, 3, 0, 0);
  vu0::exec(c, vu2(0x4, 2, 1, 56));  // the dest bits carry the field selectors: fsf = x, ftf = y
  CHECK(c.vu.q == 3.0f);
  setv(c, 2, 0, 0, 0, 0);
  vu0::exec(c, vu2(0x4, 2, 1, 56));
  CHECK(fpu::as_bits(c.vu.q) == 0x7F7FFFFFu && (c.vu.status & 0x20));

  // vclipw: x > |w| sets bit 0, x < -|w| bit 1.
  setv(c, 1, 5, -5, 1, 0);
  setv(c, 2, 0, 0, 0, 2);
  vu0::exec(c, vu2(0xE, 2, 1, 31));
  CHECK((c.vu.clip & 0x3F) == (1u | (2u << 2)));

  // Integer registers and data memory: vsqi stores vf1 at vi1 and increments it, vlqi reads it back.
  c.vu.vi[1] = 4;
  setv(c, 1, 1, 2, 3, 4);
  vu0::exec(c, vu2(0xF, 1, 1, 53));  // vsqi vf1, (vi1++): the address register is the ft field
  CHECK(c.vu.vi[1] == 5);
  Reg128 q;
  std::memcpy(&q, m.mem->vu0_data() + 4 * 16, 16);
  CHECK(q.f[0] == 1 && q.f[3] == 4);
  c.vu.vi[2] = 4;
  vu0::exec(c, vu2(0xF, 5, 2, 52));  // vlqi vf5, (vi2++)
  CHECK(c.vu.vf[5].f[2] == 3 && c.vu.vi[2] == 5);
  vu0::exec(c, vu2(0xF, 6, 2, 54));  // vlqd vf6, (--vi2)
  CHECK(c.vu.vi[2] == 4 && c.vu.vf[6].f[1] == 2);
  c.vu.vi[3] = 7;
  c.vu.vi[4] = 8;
  vu0::exec(c, vu(0, 4, 3, 5, 0x30));  // viadd vi5 = vi3 + vi4
  CHECK(c.vu.vi[5] == 15);
  vu0::exec(c, vu(0, 4, 3, 6, 0x31));  // visub
  CHECK(c.vu.vi[6] == 0xFFFF);
  vu0::exec(c, vu(0, 7, 3, 0x1F, 0x32));  // viaddi vi7 = vi3 - 1
  CHECK(c.vu.vi[7] == 6);
  vu0::exec(c, vu(0, 4, 3, 8, 0x34));  // viand
  CHECK(c.vu.vi[8] == (7 & 8));
  setv(c, 9, 0, 0, 0, 0);
  m.mem->wr<u32>(0x11004000u + 0x20, 0x12345678);
  c.vu.vi[9] = 2;
  vu0::exec(c, vu2(0x8, 10, 9, 62));  // vilwr.x vi10, (vi9): the x lane of quad 2
  CHECK(c.vu.vi[10] == 0x5678);

  // COP2 moves: qmtc2 / qmfc2, cfc2 / ctc2, lqc2 / sqc2.
  m.set128(1, 0x4000000040800000ull, 0x4100000040C00000ull);
  op_qmtc2(c, 1, 20);
  CHECK(c.vu.vf[20].f[0] == 4.0f && c.vu.vf[20].f[3] == 8.0f);
  op_qmfc2(c, 2, 20);
  CHECK(c.r[2].d[0] == c.r[1].d[0] && c.r[2].d[1] == c.r[1].d[1]);
  m.set(3, 0x3F800000u);
  op_ctc2(c, 3, vu0::kI);
  CHECK(c.vu.i == 1.0f);
  op_cfc2(c, 4, vu0::kI);
  CHECK(m.get(4) == 0x3F800000u);
  m.set(3, 0x1234);
  op_ctc2(c, 3, 5);
  CHECK(c.vu.vi[5] == 0x1234);
  op_ctc2(c, 3, 0);
  CHECK(c.vu.vi[0] == 0);  // vi0 reads as zero
  m.set(5, 0x4000);
  op_sqc2(c, 20, 5, 0);
  op_lqc2(c, 21, 5, 0);
  CHECK(c.vu.vf[21].f[0] == 4.0f && c.vu.vf[21].f[3] == 8.0f);
  op_lqc2(c, 0, 5, 0);
  CHECK(c.vu.vf[0].f[3] == 1.0f);  // vf0 is read only
  CHECK_THROWS(vu0::exec(c, vu(0, 0, 0, 0, 0x38)));  // vcallms
  CHECK_THROWS(vu0::exec(c, 0x12345678u));
}

}  // namespace

namespace {
int g_ran = 0;
void fn_a(Cpu&) { g_ran = 1; }
void fn_b(Cpu&) { g_ran = 2; }
void fn_ov1(Cpu&) { g_ran = 3; }
void fn_ov2(Cpu&) { g_ran = 4; }

// call() remembers the target of an address; the memory must be the one that decides whenever it changes: a new function table, another
// overlay over the same range, a range that stops matching.
void test_call_targets_follow_tables_and_overlays() {
  Machine m;
  Cpu& c = m.cpu;
  const FuncEntry t1[] = {{0x100000, fn_a}};
  register_functions(t1, 1);
  g_ran = 0;
  call(c, 0x100000);
  CHECK(g_ran == 1);
  g_ran = 0;
  call(c, 0x100000);  // from the cache
  CHECK(g_ran == 1);
  const FuncEntry t2[] = {{0x100000, fn_b}};
  register_functions(t2, 1);
  call(c, 0x100000);
  CHECK(g_ran == 2);

  u8* p = m.mem->ptr(0x200000, 16);
  std::memset(p, 0x11, 16);
  const u64 h1 = overlay_hash(p, 16);
  std::memset(p, 0x22, 16);
  const u64 h2 = overlay_hash(p, 16);
  const FuncEntry o1[] = {{0x200000, fn_ov1}}, o2[] = {{0x200000, fn_ov2}};
  register_overlay({"one", 0x200000, 16, h1}, o1, 1);
  register_overlay({"two", 0x200000, 16, h2}, o2, 1);
  std::memset(p, 0x11, 16);
  call(c, 0x200000);
  CHECK(g_ran == 3);
  call(c, 0x200000);
  CHECK(g_ran == 3);
  std::memset(p, 0x22, 16);
  invalidate_overlays(0x200000, 0x200010);  // another file was loaded over the first overlay
  call(c, 0x200000);
  CHECK(g_ran == 4);
  std::memset(p, 0x33, 16);
  invalidate_overlays(0x200000, 0x200010);  // nothing matches any more: the old target must not run
  g_ran = 0;
  CHECK_THROWS(call(c, 0x200000));
  CHECK(g_ran == 0);
  CHECK_THROWS(call(c, 0x300000));
}
}  // namespace

int main() {
  test_call_targets_follow_tables_and_overlays();
  test_alu();
  test_hilo();
  test_memory_access();
  test_ram_aliases();
  test_mmi();
  test_fpu();
  test_fpu_out();
  test_vu0();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("all runtime tests passed");
  return 0;
}
