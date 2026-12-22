// SPDX-License-Identifier: GPL-3.0-or-later
// Tests of the IOP's processor, its bus hardware and the IRX runtime. All programs are hand-assembled MIPS words and every expected
// value is worked out by hand; nothing here comes from a game.
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "ps2rt/iop.hpp"
#include "ps2rt/iop_cpu.hpp"
#include "ps2rt/iop_runtime.hpp"
#include "ps2rt/spu2.hpp"

using namespace ps2rt;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)
#define CHECK_EQ(a, b)                                                                                                   \
  do {                                                                                                                   \
    const unsigned long long va_ = static_cast<unsigned long long>(a), vb_ = static_cast<unsigned long long>(b);        \
    if (va_ != vb_) {                                                                                                    \
      std::fprintf(stderr, "%s:%d: CHECK_EQ failed: %s = 0x%llx, %s = 0x%llx\n", __FILE__, __LINE__, #a, va_, #b, vb_); \
      ++g_failures;                                                                                                      \
    }                                                                                                                    \
  } while (0)

namespace {

// ---- a tiny assembler ---------------------------------------------------------------------------------------------------

enum Reg : u32 {
  zero = 0, at, v0, v1, a0, a1, a2, a3, t0, t1, t2, t3, t4, t5, t6, t7, s0, s1, s2, s3, s4, s5, s6, s7, t8, t9, k0, k1, gp, sp, fp, ra
};

u32 R(u32 funct, u32 rs, u32 rt, u32 rd, u32 sa = 0) { return (rs << 21) | (rt << 16) | (rd << 11) | (sa << 6) | funct; }
u32 I(u32 op, u32 rs, u32 rt, u32 imm) { return (op << 26) | (rs << 21) | (rt << 16) | (imm & 0xFFFF); }
u32 J(u32 op, u32 target) { return (op << 26) | ((target >> 2) & 0x03FFFFFF); }

u32 sll(u32 rd, u32 rt, u32 sa) { return R(0x00, 0, rt, rd, sa); }
u32 srl(u32 rd, u32 rt, u32 sa) { return R(0x02, 0, rt, rd, sa); }
u32 sra(u32 rd, u32 rt, u32 sa) { return R(0x03, 0, rt, rd, sa); }
u32 sllv(u32 rd, u32 rt, u32 rs) { return R(0x04, rs, rt, rd); }
u32 srlv(u32 rd, u32 rt, u32 rs) { return R(0x06, rs, rt, rd); }
u32 srav(u32 rd, u32 rt, u32 rs) { return R(0x07, rs, rt, rd); }
u32 jr(u32 rs) { return R(0x08, rs, 0, 0); }
u32 jalr(u32 rd, u32 rs) { return R(0x09, rs, 0, rd); }
u32 syscall_() { return 0x0C; }
u32 break_() { return 0x0D; }
u32 mfhi(u32 rd) { return R(0x10, 0, 0, rd); }
u32 mthi(u32 rs) { return R(0x11, rs, 0, 0); }
u32 mflo(u32 rd) { return R(0x12, 0, 0, rd); }
u32 mtlo(u32 rs) { return R(0x13, rs, 0, 0); }
u32 mult(u32 rs, u32 rt) { return R(0x18, rs, rt, 0); }
u32 multu(u32 rs, u32 rt) { return R(0x19, rs, rt, 0); }
u32 div_(u32 rs, u32 rt) { return R(0x1A, rs, rt, 0); }
u32 divu(u32 rs, u32 rt) { return R(0x1B, rs, rt, 0); }
u32 add(u32 rd, u32 rs, u32 rt) { return R(0x20, rs, rt, rd); }
u32 addu(u32 rd, u32 rs, u32 rt) { return R(0x21, rs, rt, rd); }
u32 sub(u32 rd, u32 rs, u32 rt) { return R(0x22, rs, rt, rd); }
u32 subu(u32 rd, u32 rs, u32 rt) { return R(0x23, rs, rt, rd); }
u32 and_(u32 rd, u32 rs, u32 rt) { return R(0x24, rs, rt, rd); }
u32 or_(u32 rd, u32 rs, u32 rt) { return R(0x25, rs, rt, rd); }
u32 xor_(u32 rd, u32 rs, u32 rt) { return R(0x26, rs, rt, rd); }
u32 nor_(u32 rd, u32 rs, u32 rt) { return R(0x27, rs, rt, rd); }
u32 slt(u32 rd, u32 rs, u32 rt) { return R(0x2A, rs, rt, rd); }
u32 sltu(u32 rd, u32 rs, u32 rt) { return R(0x2B, rs, rt, rd); }
u32 addi(u32 rt, u32 rs, u32 imm) { return I(0x08, rs, rt, imm); }
u32 addiu(u32 rt, u32 rs, u32 imm) { return I(0x09, rs, rt, imm); }
u32 slti(u32 rt, u32 rs, u32 imm) { return I(0x0A, rs, rt, imm); }
u32 sltiu(u32 rt, u32 rs, u32 imm) { return I(0x0B, rs, rt, imm); }
u32 andi(u32 rt, u32 rs, u32 imm) { return I(0x0C, rs, rt, imm); }
u32 ori(u32 rt, u32 rs, u32 imm) { return I(0x0D, rs, rt, imm); }
u32 xori(u32 rt, u32 rs, u32 imm) { return I(0x0E, rs, rt, imm); }
u32 lui(u32 rt, u32 imm) { return I(0x0F, 0, rt, imm); }
u32 beq(u32 rs, u32 rt, s32 off) { return I(0x04, rs, rt, static_cast<u32>(off)); }
u32 bne(u32 rs, u32 rt, s32 off) { return I(0x05, rs, rt, static_cast<u32>(off)); }
u32 blez(u32 rs, s32 off) { return I(0x06, rs, 0, static_cast<u32>(off)); }
u32 bgtz(u32 rs, s32 off) { return I(0x07, rs, 0, static_cast<u32>(off)); }
u32 bltz(u32 rs, s32 off) { return I(0x01, rs, 0x00, static_cast<u32>(off)); }
u32 bgez(u32 rs, s32 off) { return I(0x01, rs, 0x01, static_cast<u32>(off)); }
u32 bltzal(u32 rs, s32 off) { return I(0x01, rs, 0x10, static_cast<u32>(off)); }
u32 bgezal(u32 rs, s32 off) { return I(0x01, rs, 0x11, static_cast<u32>(off)); }
u32 j(u32 target) { return J(0x02, target); }
u32 jal(u32 target) { return J(0x03, target); }
u32 lb(u32 rt, s32 off, u32 base) { return I(0x20, base, rt, static_cast<u32>(off)); }
u32 lh(u32 rt, s32 off, u32 base) { return I(0x21, base, rt, static_cast<u32>(off)); }
u32 lwl(u32 rt, s32 off, u32 base) { return I(0x22, base, rt, static_cast<u32>(off)); }
u32 lw(u32 rt, s32 off, u32 base) { return I(0x23, base, rt, static_cast<u32>(off)); }
u32 lbu(u32 rt, s32 off, u32 base) { return I(0x24, base, rt, static_cast<u32>(off)); }
u32 lhu(u32 rt, s32 off, u32 base) { return I(0x25, base, rt, static_cast<u32>(off)); }
u32 lwr(u32 rt, s32 off, u32 base) { return I(0x26, base, rt, static_cast<u32>(off)); }
u32 sb(u32 rt, s32 off, u32 base) { return I(0x28, base, rt, static_cast<u32>(off)); }
u32 sh(u32 rt, s32 off, u32 base) { return I(0x29, base, rt, static_cast<u32>(off)); }
u32 swl(u32 rt, s32 off, u32 base) { return I(0x2A, base, rt, static_cast<u32>(off)); }
u32 sw(u32 rt, s32 off, u32 base) { return I(0x2B, base, rt, static_cast<u32>(off)); }
u32 swr(u32 rt, s32 off, u32 base) { return I(0x2E, base, rt, static_cast<u32>(off)); }
u32 mfc0(u32 rt, u32 rd) { return (0x10u << 26) | (rt << 16) | (rd << 11); }
u32 mtc0(u32 rt, u32 rd) { return (0x10u << 26) | (4u << 21) | (rt << 16) | (rd << 11); }
u32 rfe() { return 0x42000010u; }
u32 trap(u32 index) { return IopCpu::trap_word(index); }
const u32 nop = 0;

// Load a 32-bit constant (two instructions).
void li(std::vector<u32>& p, u32 rt, u32 value) {
  p.push_back(lui(rt, value >> 16));
  p.push_back(ori(rt, rt, value & 0xFFFF));
}

// ---- the machine --------------------------------------------------------------------------------------------------------

class FakeSpu2 : public Spu2Port {
public:
  u16 regs[0x400] = {};
  struct Xfer {
    int core;
    u32 bytes;
    bool write;
    std::vector<u8> data;
  };
  std::vector<Xfer> xfers;
  std::vector<std::pair<u32, u16>> writes;
  std::function<void(int, int)> irq;
  u16 read16(u32 off) override { return regs[(off / 2) & 0x3FF]; }
  void write16(u32 off, u16 v) override {
    writes.push_back({off, v});
    regs[(off / 2) & 0x3FF] = v;
  }
  void dma_write(int core, const u8* d, u32 bytes) override { xfers.push_back({core, bytes, true, std::vector<u8>(d, d + bytes)}); }
  void dma_read(int core, u8* d, u32 bytes) override {
    for (u32 i = 0; i < bytes; ++i) d[i] = static_cast<u8>(0xA0 + (i & 15));
    xfers.push_back({core, bytes, false, {}});
  }
  void set_irq_callback(std::function<void(int, int)> cb) override { irq = std::move(cb); }
  u64 ran_ns = 0;
  void run(u64 ns) override { ran_ns += ns; }
  std::string describe() const override { return "fake"; }
};

struct Machine : IopCpu::Hooks {
  std::vector<u8> ram = std::vector<u8>(kIopRamBytes);
  IopBus bus{ram.data(), kIopRamBytes};
  IopCpu cpu{bus};
  std::function<void(u32)> on_trap_fn;
  Machine() {
    cpu.sr = 0;  // exceptions vector to 0x80000080
    cpu.set_hooks(this);
  }
  void on_trap(IopCpu& c, u32 index) override {
    c.jump(c.pc + 4);
    if (index == 0) {
      c.stop();
      return;
    }
    if (on_trap_fn) on_trap_fn(index);
  }
  bool on_exception(IopCpu&, u32, u32, bool) override { return false; }  // the processor vectors itself

  void put(u32 addr, const std::vector<u32>& words) {
    for (std::size_t i = 0; i < words.size(); ++i) std::memcpy(ram.data() + (addr & 0x1FFFFF) + 4 * i, &words[i], 4);
  }
  u32 peek(u32 addr) const {
    u32 v;
    std::memcpy(&v, ram.data() + (addr & 0x1FFFFF), 4);
    return v;
  }
  void poke(u32 addr, u32 v) { std::memcpy(ram.data() + (addr & 0x1FFFFF), &v, 4); }
  // Runs the program at `at` (it ends with trap 0).
  u64 run(u32 at, u64 budget = 200000) {
    cpu.jump(at);
    return cpu.run(budget);
  }
};

constexpr u32 kProg = 0x80001000;
constexpr u32 kData = 0x80002000;

// Assembles `body`, appends the stop trap, runs it.
u64 exec(Machine& m, std::vector<u32> body, u32 at = kProg) {
  body.push_back(trap(0));
  m.put(at, body);
  return m.run(at);
}

// ---- tests --------------------------------------------------------------------------------------------------------------

void test_alu() {
  Machine m;
  std::vector<u32> p;
  li(p, t0, 0xFFFFFFFF);  // -1
  li(p, t1, 1);
  p.push_back(slt(s0, t0, t1));    // -1 < 1 signed
  p.push_back(sltu(s1, t0, t1));   // 0xFFFFFFFF < 1 unsigned: no
  p.push_back(sltiu(s2, t1, 0xFFFF));  // 1 < sign-extended -1 = 0xFFFFFFFF unsigned: yes
  p.push_back(slti(s3, t0, 0));    // -1 < 0
  p.push_back(slti(s4, t1, 0xFFFF));  // 1 < -1 signed: no
  li(p, t2, 0x80000000);
  p.push_back(slt(s5, t2, t1));    // INT_MIN < 1
  p.push_back(sltu(s6, t2, t1));   // 0x80000000 < 1 unsigned: no
  p.push_back(subu(s7, t1, t0));   // 1 - (-1) = 2
  li(p, t3, 0x0F0F0F0F);
  li(p, t4, 0x00FFFF00);
  p.push_back(and_(t5, t3, t4));   // 0x000F0F00
  p.push_back(or_(t6, t3, t4));    // 0x0FFFFF0F
  p.push_back(xor_(t7, t3, t4));   // 0x0FF0F00F
  p.push_back(nor_(t8, t3, t4));   // ~0x0FFFFF0F = 0xF00000F0
  p.push_back(addiu(t9, zero, 0xFFFF));  // sign-extended: 0xFFFFFFFF
  p.push_back(andi(v0, t9, 0xFFFF));     // zero-extended mask: 0x0000FFFF
  p.push_back(xori(v1, t3, 0xFFFF));     // 0x0F0FF0F0
  p.push_back(addu(zero, t1, t1));       // writes to $zero vanish
  p.push_back(lui(a0, 0x8123));          // 0x81230000
  exec(m, p);
  CHECK_EQ(m.cpu.r[s0], 1);
  CHECK_EQ(m.cpu.r[s1], 0);
  CHECK_EQ(m.cpu.r[s2], 1);
  CHECK_EQ(m.cpu.r[s3], 1);
  CHECK_EQ(m.cpu.r[s4], 0);
  CHECK_EQ(m.cpu.r[s5], 1);
  CHECK_EQ(m.cpu.r[s6], 0);
  CHECK_EQ(m.cpu.r[s7], 2);
  CHECK_EQ(m.cpu.r[t5], 0x000F0F00);
  CHECK_EQ(m.cpu.r[t6], 0x0FFFFF0F);
  CHECK_EQ(m.cpu.r[t7], 0x0FF0F00F);
  CHECK_EQ(m.cpu.r[t8], 0xF00000F0);
  CHECK_EQ(m.cpu.r[t9], 0xFFFFFFFF);
  CHECK_EQ(m.cpu.r[v0], 0xFFFF);
  CHECK_EQ(m.cpu.r[v1], 0x0F0FF0F0);
  CHECK_EQ(m.cpu.r[zero], 0);
  CHECK_EQ(m.cpu.r[a0], 0x81230000);
}

void test_shifts() {
  Machine m;
  std::vector<u32> p;
  li(p, t0, 0x80000010);
  p.push_back(sll(s0, t0, 4));   // 0x00000100
  p.push_back(srl(s1, t0, 4));   // 0x08000001
  p.push_back(sra(s2, t0, 4));   // 0xF8000001
  p.push_back(addiu(t1, zero, 36));  // the variable amount uses only the low 5 bits: 4
  p.push_back(sllv(s3, t0, t1));
  p.push_back(srlv(s4, t0, t1));
  p.push_back(srav(s5, t0, t1));
  p.push_back(sra(s6, t0, 31));  // all sign bits
  p.push_back(srl(s7, t0, 0));   // shift by zero keeps the value
  exec(m, p);
  CHECK_EQ(m.cpu.r[s0], 0x00000100);
  CHECK_EQ(m.cpu.r[s1], 0x08000001);
  CHECK_EQ(m.cpu.r[s2], 0xF8000001);
  CHECK_EQ(m.cpu.r[s3], 0x00000100);
  CHECK_EQ(m.cpu.r[s4], 0x08000001);
  CHECK_EQ(m.cpu.r[s5], 0xF8000001);
  CHECK_EQ(m.cpu.r[s6], 0xFFFFFFFF);
  CHECK_EQ(m.cpu.r[s7], 0x80000010);
}

void test_muldiv() {
  Machine m;
  std::vector<u32> p;
  li(p, t0, 0xFFFFFFFD);  // -3
  li(p, t1, 5);
  p.push_back(mult(t0, t1));  // -15
  p.push_back(mfhi(s0));      // 0xFFFFFFFF
  p.push_back(mflo(s1));      // 0xFFFFFFF1
  li(p, t2, 0xFFFFFFFF);
  p.push_back(multu(t2, t2));  // 0xFFFFFFFE00000001
  p.push_back(mfhi(s2));
  p.push_back(mflo(s3));
  li(p, t3, 0xFFFFFFF9);  // -7
  li(p, t4, 2);
  p.push_back(div_(t3, t4));  // -7 / 2 = -3 remainder -1 (truncating)
  p.push_back(mfhi(s4));
  p.push_back(mflo(s5));
  p.push_back(div_(t3, zero));  // x / 0: lo = 1 for negative x, hi = x
  p.push_back(mfhi(s6));
  p.push_back(mflo(s7));
  p.push_back(div_(t1, zero));  // positive: lo = -1
  p.push_back(mflo(t5));
  p.push_back(divu(t2, zero));  // lo = 0xFFFFFFFF, hi = dividend
  p.push_back(mfhi(t6));
  p.push_back(mflo(t7));
  li(p, t8, 0x80000000);
  li(p, t9, 0xFFFFFFFF);
  p.push_back(div_(t8, t9));  // INT_MIN / -1 = INT_MIN, remainder 0
  p.push_back(mfhi(v0));
  p.push_back(mflo(v1));
  li(p, a0, 0x12345678);
  p.push_back(mthi(a0));
  p.push_back(mtlo(t1));
  p.push_back(mfhi(a1));
  p.push_back(mflo(a2));
  li(p, a3, 100);
  p.push_back(divu(a3, t1));  // 100 / 5
  p.push_back(mflo(t0));
  p.push_back(mfhi(t4));
  exec(m, p);
  CHECK_EQ(m.cpu.r[s0], 0xFFFFFFFF);
  CHECK_EQ(m.cpu.r[s1], 0xFFFFFFF1);
  CHECK_EQ(m.cpu.r[s2], 0xFFFFFFFE);
  CHECK_EQ(m.cpu.r[s3], 1);
  CHECK_EQ(m.cpu.r[s4], 0xFFFFFFFF);
  CHECK_EQ(m.cpu.r[s5], 0xFFFFFFFD);
  CHECK_EQ(m.cpu.r[s6], 0xFFFFFFF9);
  CHECK_EQ(m.cpu.r[s7], 1);
  CHECK_EQ(m.cpu.r[t5], 0xFFFFFFFF);
  CHECK_EQ(m.cpu.r[t6], 0xFFFFFFFF);
  CHECK_EQ(m.cpu.r[t7], 0xFFFFFFFF);
  CHECK_EQ(m.cpu.r[v0], 0);
  CHECK_EQ(m.cpu.r[v1], 0x80000000);
  CHECK_EQ(m.cpu.r[a1], 0x12345678);
  CHECK_EQ(m.cpu.r[a2], 5);
  CHECK_EQ(m.cpu.r[t0], 20);
  CHECK_EQ(m.cpu.r[t4], 0);
}

void test_loadstore() {
  Machine m;
  m.poke(kData, 0x8081F27F);  // bytes 7F F2 81 80
  std::vector<u32> p;
  li(p, a0, kData);
  p.push_back(lb(s0, 0, a0));    // 0x7F
  p.push_back(lb(s1, 1, a0));    // 0xF2 sign-extended
  p.push_back(lbu(s2, 1, a0));   // 0xF2
  p.push_back(lh(s3, 2, a0));    // 0x8081 sign-extended
  p.push_back(lhu(s4, 2, a0));   // 0x8081
  p.push_back(lw(s5, 0, a0));
  li(p, t0, 0xAABBCCDD);
  p.push_back(sw(t0, 8, a0));
  p.push_back(sh(t0, 12, a0));   // CC DD at +12, +13
  p.push_back(sb(t0, 14, a0));   // DD at +14
  p.push_back(lw(s6, 12, a0));
  // The mirrors: the same RAM through kuseg, kseg0 and kseg1.
  li(p, t1, 0x00002008);
  li(p, t2, 0xA0002008);
  p.push_back(lw(s7, 0, t1));
  p.push_back(lw(t3, 0, t2));
  // Load delay slot: the instruction after a load still sees the old register value.
  p.push_back(addiu(t4, zero, 5));
  p.push_back(lw(t4, 0, a0));          // t4 <- 0x8081F27F, lands after the next instruction
  p.push_back(or_(t5, t4, zero));      // delay slot: sees 5
  p.push_back(or_(t6, t4, zero));      // sees the loaded value
  // A write by the delay-slot instruction to the same register wins over the load.
  p.push_back(lw(t7, 0, a0));
  p.push_back(addiu(t7, zero, 9));
  p.push_back(or_(t8, t7, zero));
  exec(m, p);
  CHECK_EQ(m.cpu.r[s0], 0x7F);
  CHECK_EQ(m.cpu.r[s1], 0xFFFFFFF2);
  CHECK_EQ(m.cpu.r[s2], 0xF2);
  CHECK_EQ(m.cpu.r[s3], 0xFFFF8081);
  CHECK_EQ(m.cpu.r[s4], 0x8081);
  CHECK_EQ(m.cpu.r[s5], 0x8081F27F);
  CHECK_EQ(m.peek(kData + 8), 0xAABBCCDD);
  CHECK_EQ(m.cpu.r[s6], 0x00DDCCDD);  // +12: DD CC at +12/+13? halfword stores low half 0xCCDD little-endian: DD CC; then DD at +14
  CHECK_EQ(m.cpu.r[s7], 0xAABBCCDD);
  CHECK_EQ(m.cpu.r[t3], 0xAABBCCDD);
  CHECK_EQ(m.cpu.r[t5], 5);
  CHECK_EQ(m.cpu.r[t6], 0x8081F27F);
  CHECK_EQ(m.cpu.r[t8], 9);
  CHECK_EQ(m.cpu.r[t7], 9);
}

void test_unaligned() {
  Machine m;
  m.poke(kData, 0x44332211);
  m.poke(kData + 4, 0x88776655);
  std::vector<u32> p;
  li(p, a0, kData + 1);
  p.push_back(lwr(t0, 0, a0));   // bytes 22 33 44 into the low three bytes
  p.push_back(lwl(t0, 3, a0));   // next word's first byte (55) on top: merges with the load still in flight
  li(p, a1, kData + 2);
  li(p, t1, 0xDEADBEEF);
  p.push_back(lwl(t1, 0, a1));   // bytes +0..+2 (11 22 33) become the top three bytes, the low byte is kept
  li(p, t2, 0xAABBCCDD);
  li(p, a2, kData + 0x101);
  p.push_back(swr(t2, 0, a2));   // DD CC BB at +0x101..+0x103
  p.push_back(swl(t2, 3, a2));   // AA at +0x104
  li(p, a3, kData + 0x200);
  p.push_back(swl(t2, 3, a3));   // offset 3: the whole register at the aligned word +0x200
  li(p, t3, 0x11223344);
  li(p, t4, kData + 0x300);
  p.push_back(swr(t3, 1, t4));   // 44 33 22 at +0x301..+0x303, byte +0x300 untouched
  p.push_back(lwr(t5, -1, a0));  // address aligned: the whole word
  exec(m, p);
  CHECK_EQ(m.cpu.r[t0], 0x55443322);
  CHECK_EQ(m.cpu.r[t1], 0x332211EF);
  CHECK_EQ(m.peek(kData + 0x100), 0xBBCCDD00);
  CHECK_EQ(m.peek(kData + 0x104), 0x000000AA);
  CHECK_EQ(m.peek(kData + 0x200), 0xAABBCCDD);
  CHECK_EQ(m.peek(kData + 0x300), 0x22334400);
  CHECK_EQ(m.cpu.r[t5], 0x44332211);
}

u32 pa(u32 idx) { return kProg + 4 * idx; }

void test_branches() {
  Machine m;
  std::vector<u32> p;
  p.push_back(addiu(s0, zero, 0));            // 0
  p.push_back(beq(zero, zero, 2));            // 1: taken to 4
  p.push_back(addiu(s0, s0, 1));              // 2: delay slot runs
  p.push_back(addiu(s0, s0, 100));            // 3: skipped
  p.push_back(bne(zero, zero, 2));            // 4: not taken
  p.push_back(addiu(s1, zero, 7));            // 5: delay slot runs anyway
  p.push_back(addiu(s2, zero, 8));            // 6: falls through
  p.push_back(addiu(t0, zero, 0xFFFF));       // 7: -1
  p.push_back(bltz(t0, 2));                   // 8: taken to 11
  p.push_back(addiu(s3, zero, 1));            // 9
  p.push_back(addiu(s3, s3, 100));            // 10: skipped
  p.push_back(bgez(t0, 2));                   // 11: not taken
  p.push_back(addiu(s4, zero, 3));            // 12
  p.push_back(addiu(s4, s4, 10));             // 13
  p.push_back(blez(zero, 2));                 // 14: 0 <= 0 taken to 17
  p.push_back(nop);                           // 15
  p.push_back(addiu(s5, zero, 99));           // 16: skipped
  p.push_back(bgtz(zero, 2));                 // 17: not taken
  p.push_back(nop);                           // 18
  p.push_back(addiu(s6, zero, 5));            // 19
  p.push_back(jal(pa(25)));                   // 20
  p.push_back(addiu(s7, zero, 1));            // 21: delay slot
  p.push_back(addiu(s7, s7, 10));             // 22: the return lands here (ra = 20*4 + 8)
  p.push_back(j(pa(30)));                     // 23
  p.push_back(nop);                           // 24
  p.push_back(addiu(t1, zero, 42));           // 25: callee
  p.push_back(jr(ra));                        // 26
  p.push_back(addiu(t2, zero, 77));           // 27: delay slot of the return
  p.push_back(nop);                           // 28
  p.push_back(nop);                           // 29
  li(p, t3, pa(38));                          // 30, 31
  p.push_back(jalr(t4, t3));                  // 32
  p.push_back(addiu(t5, zero, 1));            // 33
  p.push_back(addiu(t5, t5, 10));             // 34: return lands here
  p.push_back(j(pa(42)));                     // 35
  p.push_back(nop);                           // 36
  p.push_back(nop);                           // 37
  p.push_back(addiu(t6, zero, 3));            // 38: JALR target
  p.push_back(jr(t4));                        // 39
  p.push_back(nop);                           // 40
  p.push_back(nop);                           // 41
  p.push_back(addiu(t0, zero, 0xFFFF));       // 42
  p.push_back(bltzal(t0, 3));                 // 43: taken to 47, links to 45
  p.push_back(nop);                           // 44
  p.push_back(addiu(t7, zero, 1));            // 45: skipped
  p.push_back(nop);                           // 46
  p.push_back(or_(v0, ra, zero));             // 47
  p.push_back(bgezal(zero, 2));               // 48: taken to 51, links to 50
  p.push_back(nop);                           // 49
  p.push_back(addiu(t7, zero, 1));            // 50: skipped
  p.push_back(or_(v1, ra, zero));             // 51
  p.push_back(bltzal(zero, 2));               // 52: not taken but still links (to 54)
  p.push_back(nop);                           // 53
  p.push_back(or_(a0, ra, zero));             // 54
  exec(m, p);
  CHECK_EQ(m.cpu.r[s0], 1);
  CHECK_EQ(m.cpu.r[s1], 7);
  CHECK_EQ(m.cpu.r[s2], 8);
  CHECK_EQ(m.cpu.r[s3], 1);
  CHECK_EQ(m.cpu.r[s4], 13);
  CHECK_EQ(m.cpu.r[s5], 0);
  CHECK_EQ(m.cpu.r[s6], 5);
  CHECK_EQ(m.cpu.r[s7], 11);
  CHECK_EQ(m.cpu.r[t1], 42);
  CHECK_EQ(m.cpu.r[t2], 77);
  CHECK_EQ(m.cpu.r[t5], 11);
  CHECK_EQ(m.cpu.r[t6], 3);
  CHECK_EQ(m.cpu.r[t4], pa(34));
  CHECK_EQ(m.cpu.r[v0], pa(45));
  CHECK_EQ(m.cpu.r[v1], pa(50));
  CHECK_EQ(m.cpu.r[a0], pa(54));
  CHECK_EQ(m.cpu.r[t7], 0);
}

// An exception handler at the vector: records Cause, BadVAddr, Status and EPC at 0x3000.., counts its invocations at 0x3010 and
// returns after the faulting instruction (or to the address at 0x3020) with RFE in the delay slot of the JR.
void install_handler(Machine& m, bool skip) {
  std::vector<u32> h;
  h.push_back(mfc0(k0, 14));
  h.push_back(mfc0(k1, 13));
  h.push_back(nop);
  h.push_back(sw(k1, 0x3000, zero));
  h.push_back(mfc0(k1, 8));
  h.push_back(nop);
  h.push_back(sw(k1, 0x3004, zero));
  h.push_back(mfc0(k1, 12));
  h.push_back(nop);
  h.push_back(sw(k1, 0x3008, zero));
  h.push_back(sw(k0, 0x300C, zero));
  h.push_back(lw(k1, 0x3010, zero));
  h.push_back(nop);
  h.push_back(addiu(k1, k1, 1));
  h.push_back(sw(k1, 0x3010, zero));
  if (skip) {
    h.push_back(addiu(k0, k0, 4));
  } else {
    h.push_back(lw(k0, 0x3020, zero));
    h.push_back(nop);
  }
  h.push_back(jr(k0));
  h.push_back(rfe());
  m.put(0x80000080, h);
}

struct Exc {
  u32 cause, badv, sr, epc, count;
};
Exc read_exc(Machine& m) { return {m.peek(0x3000), m.peek(0x3004), m.peek(0x3008), m.peek(0x300C), m.peek(0x3010)}; }

void test_exceptions() {
  {  // syscall: EPC is the syscall itself, the handler returns after it; Status' mode stack is pushed and RFE pops it
    Machine m;
    install_handler(m, true);
    std::vector<u32> p;
    p.push_back(addiu(t0, zero, 1));
    p.push_back(mtc0(t0, 12));  // IEc = 1
    p.push_back(addiu(s0, zero, 1));
    p.push_back(syscall_());  // index 3
    p.push_back(addiu(s0, s0, 10));
    exec(m, p);
    const Exc e = read_exc(m);
    CHECK_EQ(e.count, 1);
    CHECK_EQ(e.cause & 0x8000007C, 8u << 2);
    CHECK_EQ(e.epc, pa(3));
    CHECK_EQ(e.sr & 0x3F, 0x04);  // IEc moved to IEp, IEc cleared
    CHECK_EQ(m.cpu.sr & 0x3F, 0x01);  // RFE restored it
    CHECK_EQ(m.cpu.r[s0], 11);
  }
  {  // break
    Machine m;
    install_handler(m, true);
    exec(m, {break_(), addiu(s0, zero, 3)});
    CHECK_EQ(read_exc(m).count, 1);
    CHECK_EQ(read_exc(m).cause & 0x7C, 9u << 2);
    CHECK_EQ(m.cpu.r[s0], 3);
  }
  {  // overflow: ADD, ADDI and SUB trap and leave the destination alone; the U variants wrap silently
    Machine m;
    install_handler(m, true);
    std::vector<u32> p;
    li(p, t0, 0x7FFFFFFF);
    li(p, t1, 1);
    p.push_back(addiu(s0, zero, 77));
    p.push_back(addiu(s1, zero, 77));
    p.push_back(addiu(s2, zero, 77));
    p.push_back(add(s0, t0, t1));
    p.push_back(addi(s1, t0, 1));
    li(p, t2, 0x80000000);
    p.push_back(sub(s2, t2, t1));
    p.push_back(addu(s3, t0, t1));
    p.push_back(subu(s4, t2, t1));
    p.push_back(addi(s5, t0, 0xFFFF));  // + (-1): no overflow
    exec(m, p);
    CHECK_EQ(read_exc(m).count, 3);
    CHECK_EQ(read_exc(m).cause & 0x7C, 12u << 2);
    CHECK_EQ(m.cpu.r[s0], 77);
    CHECK_EQ(m.cpu.r[s1], 77);
    CHECK_EQ(m.cpu.r[s2], 77);
    CHECK_EQ(m.cpu.r[s3], 0x80000000);
    CHECK_EQ(m.cpu.r[s4], 0x7FFFFFFF);
    CHECK_EQ(m.cpu.r[s5], 0x7FFFFFFE);
  }
  {  // an exception in a branch delay slot: EPC points at the branch and Cause.BD is set
    Machine m;
    install_handler(m, false);
    m.poke(0x3020, pa(5));  // the handler resumes after the branch pair
    std::vector<u32> p;
    p.push_back(addiu(s0, zero, 1));
    p.push_back(j(pa(4)));
    p.push_back(syscall_());   // delay slot, index 2
    p.push_back(addiu(s0, zero, 99));  // skipped by the jump
    p.push_back(addiu(s1, zero, 5));   // index 4, reached through the jump... only if the handler returned to 5? see below
    p.push_back(addiu(s2, zero, 6));   // index 5
    exec(m, p);
    const Exc e = read_exc(m);
    CHECK_EQ(e.count, 1);
    CHECK((e.cause & 0x80000000u) != 0);
    CHECK_EQ(e.epc, pa(1));
    CHECK_EQ(m.cpu.r[s1], 0);  // the handler skipped index 4
    CHECK_EQ(m.cpu.r[s2], 6);
    CHECK_EQ(m.cpu.r[s0], 1);
  }
  {  // address errors
    Machine m;
    install_handler(m, true);
    std::vector<u32> p;
    li(p, a0, kData);
    p.push_back(addiu(s0, zero, 55));
    p.push_back(lw(s0, 1, a0));      // AdEL, BadVAddr = kData+1, s0 untouched
    p.push_back(sw(s0, 2, a0));      // AdES: nothing stored
    p.push_back(lh(s1, 1, a0));      // AdEL for halfwords
    p.push_back(sh(s0, 3, a0));      // AdES
    exec(m, p);
    CHECK_EQ(read_exc(m).count, 4);
    CHECK_EQ(read_exc(m).badv, kData + 3);
    CHECK_EQ(m.cpu.r[s0], 55);
    CHECK_EQ(m.peek(kData), 0);
    CHECK_EQ(m.peek(kData + 4), 0);
  }
  {  // each address error kind reports its own code
    Machine m;
    install_handler(m, true);
    std::vector<u32> p;
    li(p, a0, kData);
    p.push_back(sw(zero, 2, a0));
    exec(m, p);
    CHECK_EQ(read_exc(m).cause & 0x7C, 5u << 2);
    CHECK_EQ(read_exc(m).badv, kData + 2);
  }
  {  // reserved instructions: branch-likely does not exist on the R3000A, nor does opcode 0x1F
    Machine m;
    install_handler(m, true);
    exec(m, {I(0x14, 0, 0, 1), I(0x1F, 0, 0, 0)});
    CHECK_EQ(read_exc(m).count, 2);
    CHECK_EQ(read_exc(m).cause & 0x7C, 10u << 2);
  }
  {  // coprocessor 2 is not there: Coprocessor Unusable with the coprocessor number in Cause.CE
    Machine m;
    install_handler(m, true);
    exec(m, {I(0x12, 0, 0, 0)});
    CHECK_EQ(read_exc(m).cause & 0x3000007C, (2u << 28) | (11u << 2));
  }
}

void test_interrupts() {
  // The handler records I_STAT, acknowledges it by writing zero and returns to the interrupted instruction.
  auto handler = [](Machine& m) {
    std::vector<u32> h;
    h.push_back(lui(k0, 0x1F80));
    h.push_back(lw(k1, 0x1070, k0));
    h.push_back(nop);
    h.push_back(sw(k1, 0x3000, zero));
    h.push_back(sw(zero, 0x1070, k0));
    h.push_back(lw(k1, 0x3010, zero));
    h.push_back(nop);
    h.push_back(addiu(k1, k1, 1));
    h.push_back(sw(k1, 0x3010, zero));
    h.push_back(mtc0(zero, 13));  // drops a software interrupt request
    h.push_back(mfc0(k0, 14));
    h.push_back(nop);
    h.push_back(jr(k0));
    h.push_back(rfe());
    m.put(0x80000080, h);
  };
  struct Case {
    u32 imask, ictrl, sr;
    u32 expect_count;
  };
  const Case cases[] = {{0x10, 1, 0x401, 1}, {0x00, 1, 0x401, 0}, {0x10, 1, 0x400, 0}, {0x10, 0, 0x401, 0}, {0x10, 1, 0x001, 0}};
  for (const Case& c : cases) {
    Machine m;
    handler(m);
    m.on_trap_fn = [&](u32 index) {
      if (index == 1) m.bus.raise(4);  // root counter 0 raises line 4
    };
    std::vector<u32> p;
    p.push_back(lui(t0, 0x1F80));
    p.push_back(addiu(t1, zero, c.imask));
    p.push_back(sw(t1, 0x1074, t0));
    p.push_back(addiu(t1, zero, c.ictrl));
    p.push_back(sw(t1, 0x1078, t0));
    p.push_back(addiu(t2, zero, c.sr));
    p.push_back(mtc0(t2, 12));
    p.push_back(trap(1));
    for (int i = 0; i < 5; ++i) p.push_back(addiu(s0, s0, 1));
    exec(m, p);
    CHECK_EQ(m.peek(0x3010), c.expect_count);
    CHECK_EQ(m.cpu.r[s0], 5);  // the interrupted program completes unharmed
    if (c.expect_count) {
      CHECK_EQ(m.peek(0x3000), 0x10);
      CHECK_EQ(m.bus.istat(), 0);  // acknowledged
      CHECK_EQ(m.cpu.sr & 0x3F, c.sr & 0x3F);  // RFE restored the interrupt enable
    } else {
      CHECK_EQ(m.bus.istat(), 0x10);
    }
  }
  {  // I_CTRL clears when read; I_STAT is acknowledged by writing zeros; byte/halfword writes only touch their own lines
    Machine m;
    m.bus.write(0x1F801078, 4, 1);
    CHECK_EQ(m.bus.read(0x1F801078, 4), 1);
    CHECK_EQ(m.bus.read(0x1F801078, 4), 0);
    m.bus.raise(1);
    m.bus.raise(20);
    m.bus.write(0x1F801070, 2, 0);  // clears lines 0..15 only
    CHECK_EQ(m.bus.read(0x1F801070, 4), 1u << 20);
    m.bus.write(0x1F801070, 4, 0);
    CHECK_EQ(m.bus.read(0x1F801070, 4), 0);
  }
  {  // a software interrupt (Cause.IP0) is taken without the interrupt controller
    Machine m;
    handler(m);
    std::vector<u32> p;
    p.push_back(addiu(t2, zero, 0x101));
    p.push_back(mtc0(t2, 12));
    p.push_back(addiu(t1, zero, 0x100));
    p.push_back(mtc0(t1, 13));  // raises the software interrupt
    p.push_back(addiu(s0, zero, 1));
    exec(m, p);
    CHECK_EQ(m.peek(0x3010), 1);
    CHECK_EQ(m.cpu.r[s0], 1);
  }
}

void test_counters_and_dma() {
  Machine m;
  IopBus& b = m.bus;
  // counter 0: sysclock, free running
  b.write(0x1F801104, 4, 0x0);
  u64 c0 = m.cpu.cycles;
  m.cpu.skip_to(c0 + 100);
  CHECK_EQ(b.read(0x1F801100, 4), 100);
  // counter 2 runs at 1/8: the fractional tick survives between reads
  b.write(0x1F801124, 4, 0x200);
  c0 = m.cpu.cycles;
  m.cpu.skip_to(c0 + 807);
  CHECK_EQ(b.read(0x1F801120, 4), 100);
  m.cpu.skip_to(c0 + 808);
  CHECK_EQ(b.read(0x1F801120, 4), 101);
  // counter 1: reset on target + interrupt on target, target 50 -> period 51
  b.write(0x1F801118, 4, 50);
  b.write(0x1F801114, 4, 0x18);
  c0 = m.cpu.cycles;
  CHECK_EQ(b.next_event(), c0 + 50);
  m.cpu.skip_to(c0 + 100);
  CHECK_EQ(b.read(0x1F801110, 4), 49);
  CHECK((b.istat() & (1u << 5)) != 0);
  CHECK((b.read(0x1F801114, 4) & 0x800) != 0);   // target reached flag...
  CHECK((b.read(0x1F801114, 4) & 0x800) == 0);   // ...cleared by reading
  b.ack(1u << 5);
  m.cpu.skip_to(c0 + 200);  // one-shot: no second interrupt without the repeat bit
  CHECK((b.istat() & (1u << 5)) == 0);
  // counter 0: 16-bit overflow
  b.write(0x1F801104, 4, 0x20);
  c0 = m.cpu.cycles;
  CHECK_EQ(b.next_event(), c0 + 65536);
  m.cpu.skip_to(c0 + 65541);
  CHECK_EQ(b.read(0x1F801100, 4), 5);
  CHECK((b.istat() & (1u << 4)) != 0);
  CHECK((b.read(0x1F801104, 4) & 0x1000) != 0);
  b.ack(~0u);
  // counter 3 is 32 bits wide with its own prescaler: 1/8, 1/16, 1/256
  b.write(0x1F801484, 4, 0x2000);
  c0 = m.cpu.cycles;
  m.cpu.skip_to(c0 + 8000);
  CHECK_EQ(b.read(0x1F801480, 4), 1000);
  b.write(0x1F801484, 4, 0x6000);
  c0 = m.cpu.cycles;
  m.cpu.skip_to(c0 + 256 * 70000);
  CHECK_EQ(b.read(0x1F801480, 4), 70000);  // beyond 16 bits

  // the processor stops its slice exactly at the counter's event
  Machine m2;
  m2.bus.write(0x1F801108, 4, 100);
  m2.bus.write(0x1F801104, 4, 0x10);  // irq on target 100
  m2.put(kProg, {j(kProg), nop});
  m2.cpu.jump(kProg);
  m2.cpu.run(99);
  CHECK((m2.bus.istat() & 0x10) == 0);
  m2.cpu.run(2);
  CHECK((m2.bus.istat() & 0x10) != 0);

  // ---- DMA to and from the SPU2 ----
  Machine d;
  FakeSpu2 spu;
  d.bus.set_spu2(&spu);
  for (u32 i = 0; i < 128; ++i) d.ram[0x4000 + i] = static_cast<u8>(i * 3 + 1);
  d.bus.write(0x1F8010F4, 4, (1u << 20) | (1u << 23));  // channel 4 interrupt enabled, master enable
  d.bus.write(0x1F8010C0, 4, 0x4000);
  d.bus.write(0x1F8010C4, 4, 0x00020010);  // 2 blocks of 16 words
  const u64 start = d.cpu.cycles;
  d.bus.write(0x1F8010C8, 4, 0x01000201);
  CHECK_EQ(spu.xfers.size(), 1);
  CHECK(spu.xfers[0].core == 0 && spu.xfers[0].write && spu.xfers[0].bytes == 128);
  CHECK(spu.xfers[0].data == std::vector<u8>(d.ram.begin() + 0x4000, d.ram.begin() + 0x4000 + 128));
  CHECK((d.bus.read(0x1F8010C8, 4) & 0x01000000) != 0);  // still running
  d.cpu.skip_to(start + 127);
  CHECK((d.bus.read(0x1F8010C8, 4) & 0x01000000) != 0);
  d.cpu.skip_to(start + 128);
  CHECK((d.bus.read(0x1F8010C8, 4) & 0x01000000) == 0);
  CHECK((d.bus.istat() & 8) != 0);
  CHECK((d.bus.read(0x1F8010F4, 4) & (1u << 28)) != 0);  // channel 4's flag
  CHECK((d.bus.read(0x1F8010F4, 4) & 0x80000000u) != 0);  // master flag
  CHECK_EQ(d.bus.read(0x1F8010C0, 4), 0x4080);
  CHECK_EQ(d.bus.take_dma_flags(), 1u << 4);
  CHECK((d.bus.read(0x1F8010F4, 4) & (1u << 28)) == 0);
  // channel 7 (second register bank) reads from the SPU2 into RAM
  d.bus.write(0x1F801574, 4, 1u << 16);  // DICR2: channel 7 enabled
  d.bus.write(0x1F801500, 4, 0x5000);
  d.bus.write(0x1F801504, 4, 0x00010008);
  const u64 s2 = d.cpu.cycles;
  d.bus.write(0x1F801508, 4, 0x01000200);
  CHECK_EQ(spu.xfers.size(), 2);
  CHECK(spu.xfers[1].core == 1 && !spu.xfers[1].write && spu.xfers[1].bytes == 32);
  CHECK_EQ(d.ram[0x5000 + 17], 0xA1);
  CHECK_EQ(d.ram[0x5000 + 31], 0xAF);
  d.cpu.skip_to(s2 + 32);
  CHECK_EQ(d.bus.take_dma_flags(), 1u << 7);
  // the register window
  d.bus.write(0x1F900760, 2, 0x1234);
  CHECK(!spu.writes.empty() && spu.writes.back() == std::make_pair(0x760u, u16(0x1234)));
  CHECK_EQ(d.bus.read(0x1F900760, 2), 0x1234);
  d.bus.write(0x1F900010, 4, 0xBEEF1357);  // a word is two halfword accesses
  CHECK_EQ(spu.regs[8], 0x1357);
  CHECK_EQ(spu.regs[9], 0xBEEF);
  CHECK_EQ(d.bus.read(0x1F900010, 4), 0xBEEF1357);
  spu.irq(1, 5);
  CHECK((d.bus.istat() & (1u << 9)) != 0);
  // without a chip: reads are zero, writes vanish, DMA completes
  Machine n;
  n.bus.write(0x1F900760, 2, 0x1234);
  CHECK_EQ(n.bus.read(0x1F900760, 2), 0);
  n.bus.write(0x1F8010F4, 4, (1u << 20) | (1u << 23));
  n.bus.write(0x1F8010C4, 4, 0x00010004);
  n.bus.write(0x1F8010C8, 4, 0x01000201);
  n.cpu.skip_to(n.cpu.cycles + 100);
  CHECK((n.bus.read(0x1F8010C8, 4) & 0x01000000) == 0);
  CHECK((n.bus.istat() & 8) != 0);
  // scratchpad and unmapped space
  n.bus.write(0x1F800010, 4, 0xCAFEF00D);
  CHECK_EQ(n.bus.read(0xBF800010, 4), 0xCAFEF00D);
  CHECK_EQ(n.bus.read(0x1F801234, 4), 0);
  CHECK_EQ(n.bus.read(0x1FC00000, 4), 0);
}


// ---- a synthetic IRX ----------------------------------------------------------------------------------------------------------

// A little assembler with labels, MIPS relocations and import/export tables, producing the bytes of an IRX file (ELF 0xFF80).
class IrxAsm {
public:
  struct Fix {
    std::size_t word;
    std::string label;
    int kind;  // 0 branch (16-bit word offset), 1 HI16, 2 LO16, 3 R_MIPS_26, 4 R_MIPS_32
  };
  std::vector<u32> w;
  std::map<std::string, u32> labels;
  std::vector<Fix> fixes;

  u32 here() const { return static_cast<u32>(w.size()) * 4; }
  void label(const std::string& n) { labels[n] = here(); }
  void ins(u32 x) { w.push_back(x); }
  void ins(std::initializer_list<u32> xs) {
    for (u32 x : xs) w.push_back(x);
  }
  void word(u32 v) { w.push_back(v); }
  void word_label(const std::string& n) {  // R_MIPS_32
    fixes.push_back({w.size(), n, 4});
    w.push_back(0);
  }
  void ascii(const std::string& s) {
    std::string t = s;
    t.push_back('\0');
    while (t.size() % 4) t.push_back('\0');
    for (std::size_t i = 0; i < t.size(); i += 4) {
      u32 v;
      std::memcpy(&v, t.data() + i, 4);
      w.push_back(v);
    }
  }
  void la(u32 rt, const std::string& n) {
    fixes.push_back({w.size(), n, 1});
    w.push_back(lui(rt, 0));
    fixes.push_back({w.size(), n, 2});
    w.push_back(addiu(rt, rt, 0));  // the toolchain's pair: lui + addiu, so the high half carries when the low half is negative
  }
  void jal(const std::string& n) {
    fixes.push_back({w.size(), n, 3});
    w.push_back(0x0C000000);
    w.push_back(nop);
  }
  void jmp(const std::string& n) {
    fixes.push_back({w.size(), n, 3});
    w.push_back(0x08000000);
    w.push_back(nop);
  }
  void br(u32 op, u32 rs, u32 rt, const std::string& n) {
    fixes.push_back({w.size(), n, 0});
    w.push_back(I(op, rs, rt, 0));
    w.push_back(nop);
  }
  void beq(u32 rs, u32 rt, const std::string& n) { br(0x04, rs, rt, n); }
  void bne(u32 rs, u32 rt, const std::string& n) { br(0x05, rs, rt, n); }
  // An import table; the stubs are labelled "<lib>:<ordinal>".
  void imports(const std::string& lib, u16 version, std::initializer_list<u32> ordinals) {
    w.push_back(0x41E00000);
    w.push_back(0);
    w.push_back(version);
    std::string name = lib;
    name.resize(8, '\0');
    for (int i = 0; i < 8; i += 4) {
      u32 v;
      std::memcpy(&v, name.data() + i, 4);
      w.push_back(v);
    }
    for (u32 o : ordinals) {
      labels[lib + ":" + std::to_string(o)] = here();
      w.push_back(0x03E00008);
      w.push_back(0x24000000 | o);
    }
    w.push_back(0);
    w.push_back(0);
  }

  struct Built {
    std::vector<u8> elf;
    std::map<std::string, u32> labels;
    std::vector<u32> image;
  };
  Built build(const std::string& module_name, const std::string& entry_label, const std::string& gp_label, u32 bss = 0x40) {
    std::vector<u32> img = w;
    std::vector<std::pair<u32, u32>> relocs;  // offset, type
    for (const Fix& f : fixes) {
      const u32 target = labels.at(f.label);
      const u32 at = static_cast<u32>(f.word) * 4;
      switch (f.kind) {
        case 0: {
          const s32 off = (static_cast<s32>(target) - static_cast<s32>(at + 4)) / 4;
          img[f.word] |= static_cast<u32>(off) & 0xFFFF;
          break;
        }
        case 1: img[f.word] |= ((target + 0x8000) >> 16) & 0xFFFF; relocs.push_back({at, 5}); break;
        case 2: img[f.word] |= target & 0xFFFF; relocs.push_back({at, 6}); break;
        case 3: img[f.word] |= (target >> 2) & 0x03FFFFFF; relocs.push_back({at, 4}); break;
        default: img[f.word] = target; relocs.push_back({at, 2}); break;
      }
    }
    const u32 image_bytes = static_cast<u32>(img.size()) * 4;
    std::vector<u8> out(0xA0, 0);
    auto put32 = [&](std::size_t at, u32 v) { std::memcpy(out.data() + at, &v, 4); };
    auto put16 = [&](std::size_t at, u16 v) { std::memcpy(out.data() + at, &v, 2); };
    // .iopmod at 0x74
    put32(0x74, 0);
    put32(0x78, labels.at(entry_label));
    put32(0x7C, labels.at(gp_label));
    put32(0x80, image_bytes);
    put32(0x84, 0);
    put32(0x88, bss);
    put16(0x8C, 0x0101);
    std::memcpy(out.data() + 0x8E, module_name.c_str(), module_name.size() + 1);
    for (u32 v : img) {
      const u8* p = reinterpret_cast<const u8*>(&v);
      out.insert(out.end(), p, p + 4);
    }
    const u32 rel_off = static_cast<u32>(out.size());
    for (auto& r : relocs) {
      const u32 e[2] = {r.first, (0u << 8) | r.second};
      const u8* p = reinterpret_cast<const u8*>(e);
      out.insert(out.end(), p, p + 8);
    }
    const u32 rel_size = static_cast<u32>(relocs.size()) * 8;
    const u32 str_off = static_cast<u32>(out.size());
    const char strtab[] = "\0.iopmod\0.text\0.rel.text\0.shstrtab\0";
    out.insert(out.end(), strtab, strtab + sizeof strtab);
    while (out.size() % 4) out.push_back(0);
    const u32 sh_off = static_cast<u32>(out.size());
    struct Sh {
      u32 name, type, flags, addr, off, size, link, info, align, entsize;
    };
    const Sh shs[] = {{0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
                      {1, 0x70000080, 0, 0, 0x74, static_cast<u32>(0x1A + module_name.size() + 1), 0, 0, 4, 0},
                      {9, 1, 6, 0, 0xA0, image_bytes, 0, 0, 16, 0},
                      {15, 9, 0, 0, rel_off, rel_size, 0, 2, 4, 8},
                      {25, 3, 0, 0, str_off, static_cast<u32>(sizeof strtab), 0, 0, 1, 0}};
    for (const Sh& s : shs) {
      const u8* p = reinterpret_cast<const u8*>(&s);
      out.insert(out.end(), p, p + sizeof s);
    }
    // headers
    std::memcpy(out.data(), "\x7f" "ELF\1\1\1", 7);
    put16(16, 0xFF80);
    put16(18, 8);
    put32(20, 1);
    put32(28, 0x34);
    put32(32, sh_off);
    put16(40, 0x34);
    put16(42, 0x20);
    put16(44, 2);
    put16(46, 0x28);
    put16(48, 5);
    put16(50, 4);
    put32(0x34, 0x70000080);  // program header 0: the module header
    put32(0x34 + 4, 0x74);
    put32(0x34 + 16, static_cast<u32>(0x1A + module_name.size() + 1));
    put32(0x54, 1);  // program header 1: the image
    put32(0x54 + 4, 0xA0);
    put32(0x54 + 16, image_bytes);
    put32(0x54 + 20, image_bytes + bss);
    put32(0x54 + 24, 7);
    put32(0x54 + 28, 0x10);
    return {out, labels, img};
  }
};

u32 rd32(const std::vector<u8>& v, std::size_t at) {
  u32 x;
  std::memcpy(&x, v.data() + at, 4);
  return x;
}

void test_irx_format() {
  IrxAsm a;
  a.label("code");
  a.la(a0, "data");              // HI16/LO16 pair, the low half has its top bit set below
  a.jal("fn");                   // R_MIPS_26
  a.ins(addiu(v0, zero, 1));
  a.label("fn");
  a.ins(jr(ra));
  a.ins(nop);
  a.label("table");
  a.word_label("fn");            // R_MIPS_32
  a.imports("thbase", 0x0102, {4, 6});
  a.label("pad");
  for (int i = 0; i < 0x2000; ++i) a.ins(nop);  // push `data` beyond 0x8000 so that the LO16 half is negative
  a.label("data");
  a.word(0xAAAA5555);
  const auto b = a.build("synth", "code", "data");
  IrxInfo info;
  std::string err;
  CHECK(irx_parse(b.elf.data(), b.elf.size(), info, err));
  CHECK(info.name == "synth");
  CHECK_EQ(info.version, 0x0101);
  CHECK_EQ(info.entry, b.labels.at("code"));
  CHECK_EQ(info.gp, b.labels.at("data"));
  CHECK_EQ(info.mem_size, b.image.size() * 4 + 0x40);
  CHECK_EQ(info.relocs.size(), 4);
  const u32 data_off = b.labels.at("data");
  CHECK(data_off >= 0x8000);

  // relocate at a base for which the absolute address has bit 15 set (the signed low half is negative: the high half must carry)
  const u32 base = 0x00084000;
  std::vector<u8> image(info.mem_size, 0xEE);
  CHECK(irx_relocate(b.elf.data(), info, base, image.data(), err));
  const u32 abs_data = base + data_off;
  CHECK((abs_data & 0x8000) != 0);
  const u32 lui_w = rd32(image, 0), addiu_w = rd32(image, 4);
  CHECK_EQ(lui_w >> 16, (lui(a0, 0) >> 16));
  CHECK_EQ(addiu_w >> 16, addiu(a0, a0, 0) >> 16);
  CHECK_EQ((lui_w & 0xFFFF) << 16, (abs_data + 0x8000) & 0xFFFF0000u);
  CHECK_EQ(((lui_w & 0xFFFF) << 16) + static_cast<u32>(static_cast<s32>(static_cast<s16>(addiu_w & 0xFFFF))), abs_data);
  {  // and without the carry at a base where the low half is positive
    std::vector<u8> image2(info.mem_size, 0xEE);
    CHECK(irx_relocate(b.elf.data(), info, 0x0008C000, image2.data(), err));
    const u32 abs2 = 0x0008C000 + data_off;
    CHECK((abs2 & 0x8000) == 0);
    CHECK_EQ(((rd32(image2, 0) & 0xFFFF) << 16) + (rd32(image2, 4) & 0xFFFF), abs2);
  }
  const u32 jal_w = rd32(image, 8);
  CHECK_EQ(jal_w & 0xFC000000, 0x0C000000);
  CHECK_EQ((jal_w & 0x03FFFFFF) << 2, base + b.labels.at("fn"));
  CHECK_EQ(rd32(image, b.labels.at("table")), base + b.labels.at("fn"));  // R_MIPS_32
  CHECK_EQ(rd32(image, data_off), 0xAAAA5555);                              // untouched data
  CHECK_EQ(image[info.mem_size - 1], 0);                                     // bss zero-filled
  const auto imps = irx_find_imports(image.data(), info.mem_size);
  CHECK_EQ(imps.size(), 1);
  if (imps.size() == 1) {
    CHECK(imps[0].lib == "thbase");
    CHECK_EQ(imps[0].version, 0x0102);
    CHECK_EQ(imps[0].table, b.labels.at("table") + 4);
    CHECK(imps[0].ordinals == (std::vector<u32>{4, 6}));
  }
  // not an IRX
  std::vector<u8> bad = b.elf;
  bad[16] = 2;  // ET_EXEC
  CHECK(!irx_parse(bad.data(), bad.size(), info, err));
}

// ---- running modules ----------------------------------------------------------------------------------------------------------

s32 sys(Cpu& c, int nr, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0) {
  c.r[3].d[0] = static_cast<u64>(static_cast<s64>(nr));
  c.r[4].d[0] = a0;
  c.r[5].d[0] = a1;
  c.r[6].d[0] = a2;
  c.r[7].d[0] = a3;
  do_syscall(c, 0);
  return static_cast<s32>(c.r[2].d[0]);
}

constexpr u32 kPktBuf = 0x300000;
constexpr u32 kScratch = 0x310000;
s32 g_main = 0;
std::vector<u32> g_cids;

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
  sys(c, 119, list, n);
}

void dma_to_iop(Cpu& c, u32 src, u32 dest, u32 size) {
  Memory& m = *c.mem;
  const u32 list = kScratch + 0x2800;
  m.wr<u32>(list, src);
  m.wr<u32>(list + 4, dest);
  m.wr<u32>(list + 8, size);
  m.wr<u32>(list + 12, 0);
  sys(c, 119, list, 1);
}

struct Env {
  std::unique_ptr<Memory> mem = std::make_unique<Memory>();
  VirtualClock clock;
  std::unique_ptr<Kernel> kernel;
  std::unique_ptr<Iop> iop;
  FakeSpu2 spu;
  Env() {
    KernelConfig cfg;
    cfg.clock = &clock;
    kernel = std::make_unique<Kernel>(*mem, cfg);
    iop = std::make_unique<Iop>(*mem, nullptr);
    iop->set_cpu_enabled(true);
    if (std::getenv("IOPCPU_TEST_LOG")) iop->set_log(true);
    iop->set_spu2_port(&spu);
    iop->attach(*kernel);
    FuncEntry t[] = {{0x100100, sif0_handler}, {0x100200, alarm_handler}};
    register_functions(t, 2);
    g_cids.clear();
  }
};

// Waits until `n` command packets arrived since the last clear.
void wait_packets(Cpu& c, std::size_t n) {
  for (int i = 0; i < 2000 && g_cids.size() < n; ++i) {
    sys(c, 24, 200, 0x100200, 0);  // a timeout alarm keeps the loop moving even if no packet comes
    sys(c, 50);
  }
}

struct Server {
  u32 sd = 0, buf = 0;
};

// sceSifBindRpc until the server exists.
Server bind(Cpu& c, u32 sid, int tries = 60) {
  Memory& m = *c.mem;
  Server s;
  for (int i = 0; i < tries && !s.sd; ++i) {
    g_cids.clear();
    send_cmd(c, 0x80000009, {0x5, kScratch + 0x1000, 1, 0x330000, sid});
    wait_packets(c, 1);
    if (!g_cids.empty() && m.rd<u32>(kScratch + 0x8000 + 36)) {
      s.sd = m.rd<u32>(kScratch + 0x8000 + 36);
      s.buf = m.rd<u32>(kScratch + 0x8000 + 40);
    } else {
      sys(c, 24, 2000, 0x100200, 0);
      sys(c, 50);
    }
  }
  return s;
}

// One call: `send` bytes at EE address `src`, reply into `recv`; returns when the end packet arrived.
void call(Cpu& c, const Server& s, u32 fno, u32 src, u32 ssize, u32 recv, u32 rsize) {
  g_cids.clear();
  send_cmd(c, 0x8000000A, {0x5, kScratch + 0x1000, 2, 0x330000, fno, ssize, recv, rsize, 1, s.sd}, src, s.buf, ssize);
  wait_packets(c, 1);
}

constexpr u32 kModAddr = 0x1E0000;  // where the test uploads module images (above the heap and the native servers' buffers)

// Uploads an IRX to IOP memory and runs loadfile's "load module from buffer" for it; returns {id, start result}.
std::pair<s32, s32> load_module_buffer(Cpu& c, const Server& lf, const std::vector<u8>& elf, const std::string& args, u32 arg_len) {
  Memory& m = *c.mem;
  const u32 img = kScratch + 0x10000;
  std::memcpy(m.ptr(img, elf.size()), elf.data(), elf.size());
  dma_to_iop(c, img, kModAddr, static_cast<u32>(elf.size()));
  const u32 arg = kScratch + 0x4000, recv = kScratch + 0x5000;
  std::memset(m.ptr(arg, 512), 0, 512);
  m.wr<u32>(arg, kModAddr);
  m.wr<u32>(arg + 4, arg_len);
  std::memcpy(m.ptr(arg + 260, args.size() + 1), args.c_str(), args.size() + 1);
  if (arg_len > 0 && args.size() + 1 <= arg_len) {
    // the argument block may contain several strings: the caller passes them with embedded NULs through `args`+NUL layout
  }
  m.wr<u32>(recv, 0xDEADBEEF);
  call(c, lf, 6, arg, 512, recv, 8);
  return {static_cast<s32>(m.rd<u32>(recv)), static_cast<s32>(m.rd<u32>(recv + 4))};
}

std::pair<IrxAsm::Built, IrxAsm::Built> build_modules() {
  // ---- module A: a library, a sound-driver-like RPC server, worker threads and an interrupt handler ----
  IrxAsm a;
  a.label("exp_table");
  a.word(0x41C00000);
  a.word(0);
  a.word(0x0101);
  a.ascii("testlib");  // 8 bytes with the NUL
  a.word(0), a.word(0), a.word(0), a.word(0);  // ordinals 0..3 are reserved
  a.word_label("exp_add");                     // ordinal 4
  a.word(0);
  a.imports("loadcore", 0x0103, {6});
  a.imports("intrman", 0x0102, {4, 6, 17, 18});
  a.imports("thbase", 0x0102, {4, 6, 20, 33, 34, 200});
  a.imports("thsemap", 0x0101, {4, 6, 7, 8});
  a.imports("sifcmd", 0x0101, {14, 17, 19, 22});
  a.imports("timrman", 0x0103, {4, 6, 20, 22, 23, 24});
  // exp_add(a0, a1) -> a0 + a1
  a.label("exp_add");
  a.ins({addu(v0, a0, a1), jr(ra), nop});
  // _start(argc, argv)
  a.label("_start");
  a.ins({addiu(sp, sp, static_cast<u32>(-48)), sw(ra, 44, sp)});
  a.la(t0, "d_argc");
  a.ins(sw(a0, 0, t0));
  a.ins({lw(t1, 4, a1), nop});
  a.la(t0, "d_argv1");
  a.ins(sw(t1, 0, t0));
  a.la(a0, "exp_table");
  a.jal("loadcore:6");
  for (const char* sem : {"d_sem_hi", "d_sem_lo", "d_sem_irq", "d_sem_tick"}) {
    a.la(a0, "p_sema");
    a.jal("thsemap:4");
    a.la(t0, sem);
    a.ins(sw(v0, 0, t0));
  }
  for (const char* thr : {"p_thr_hi", "p_thr_lo", "p_thr_irq", "p_thr_rpc", "p_thr_tick"}) {
    a.la(a0, thr);
    a.jal("thbase:4");
    a.ins(addu(a0, v0, zero));
    a.ins(addu(a1, zero, zero));
    a.jal("thbase:6");
  }
  a.ins({addiu(a0, zero, 9), addiu(a1, zero, 1)});
  a.la(a2, "irq_handler");
  a.ins(addiu(a3, zero, 0x55));
  a.jal("intrman:4");
  a.ins(addiu(a0, zero, 9));
  a.jal("intrman:6");
  a.ins({lw(ra, 44, sp), addiu(sp, sp, 48), addu(v0, zero, zero), jr(ra), nop});

  auto worker = [&](const char* name, const char* sem, const char* marker) {
    a.label(name);
    a.label(std::string(name) + "_loop");
    a.la(t0, sem);
    a.ins({lw(a0, 0, t0), nop});
    a.jal("thsemap:8");
    a.la(t0, marker);
    a.ins({lw(t1, 0, t0), nop, addiu(t1, t1, 1), sw(t1, 0, t0)});
    a.jmp(std::string(name) + "_loop");
  };
  worker("thr_hi", "d_sem_hi", "d_hi_marker");
  worker("thr_lo", "d_sem_lo", "d_lo_marker");
  worker("thr_irq", "d_sem_irq", "d_irq_marker");
  a.label("thr_tick");  // waits for a signal, then counts one tick per DelayThread(100 us), for ever
  a.la(t0, "d_sem_tick");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("thsemap:8");
  a.label("tick_loop");
  a.ins(addiu(a0, zero, 100));
  a.jal("thbase:33");
  a.la(t0, "d_tick_marker");
  a.ins({lw(t1, 0, t0), nop, addiu(t1, t1, 1), sw(t1, 0, t0)});
  a.jmp("tick_loop");

  a.label("irq_handler");  // (arg) -> 1; signals the interrupt thread's semaphore; the argument shows up in d_irq_arg
  a.ins({addiu(sp, sp, static_cast<u32>(-16)), sw(ra, 12, sp)});
  a.la(t0, "d_irq_arg");
  a.ins(sw(a0, 0, t0));
  a.la(t0, "d_sem_irq");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("thsemap:7");
  a.ins({lw(ra, 12, sp), addiu(sp, sp, 16), addiu(v0, zero, 1), jr(ra), nop});

  a.label("thr_rpc");
  a.ins({addiu(sp, sp, static_cast<u32>(-48)), sw(ra, 44, sp), addu(a0, zero, zero)});
  a.jal("sifcmd:14");
  a.jal("thbase:20");
  a.ins(addu(a1, v0, zero));
  a.la(a0, "d_queue");
  a.jal("sifcmd:19");
  a.la(a0, "d_sd");
  a.ins(lui(a1, 0x1234));
  a.ins(ori(a1, a1, 0x5678));
  a.la(a2, "rpc_func");
  a.la(a3, "d_rpcbuf");
  a.ins({sw(zero, 16, sp), sw(zero, 20, sp)});
  a.la(t0, "d_queue");
  a.ins(sw(t0, 24, sp));
  a.jal("sifcmd:17");
  a.la(a0, "d_queue");
  a.jal("sifcmd:22");
  a.ins({lw(ra, 44, sp), addiu(sp, sp, 48), jr(ra), nop});

  a.label("rpc_func");  // (fno, buf, size) -> buf
  a.ins({addiu(sp, sp, static_cast<u32>(-48)), sw(ra, 44, sp), sw(s0, 40, sp), sw(s1, 36, sp), sw(s2, 32, sp)});
  a.ins({addu(s0, a0, zero), addu(s1, a1, zero), addu(s2, a2, zero)});
  a.ins(addiu(t0, zero, 6));
  a.beq(s0, t0, "fno6");
  a.ins(addiu(t0, zero, 7));
  a.beq(s0, t0, "fno7");
  a.ins(addiu(t0, zero, 10));
  a.beq(s0, t0, "fno10");
  a.ins(addiu(t0, zero, 11));
  a.beq(s0, t0, "fno11");
  a.ins(addiu(t0, zero, 12));
  a.beq(s0, t0, "fno12");
  a.ins(addiu(t0, zero, 13));
  a.beq(s0, t0, "fno13");
  a.ins(addiu(t0, zero, 14));
  a.beq(s0, t0, "fno14");
  a.ins({srl(t1, s2, 2), addu(t2, s1, zero)});
  a.label("add_loop");
  a.beq(t1, zero, "rpc_ret");
  a.ins({lw(t3, 0, t2), nop, addu(t3, t3, s0), addiu(t3, t3, 1), sw(t3, 0, t2), addiu(t2, t2, 4), addiu(t1, t1, static_cast<u32>(-1))});
  a.beq(zero, zero, "add_loop");
  a.label("fno6");  // wake the high-priority worker (it preempts at once), then the low one (it does not)
  a.la(t0, "d_sem_hi");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("thsemap:6");
  a.la(t0, "d_sem_lo");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("thsemap:6");
  a.la(t0, "d_hi_marker");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 0, s1)});
  a.la(t0, "d_lo_marker");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 4, s1)});
  a.jmp("rpc_ret");
  a.label("fno7");  // DelayThread(1000 us), measured with the system clock
  a.la(a0, "d_clk1");
  a.jal("thbase:34");
  a.ins(addiu(a0, zero, 1000));
  a.jal("thbase:33");
  a.la(a0, "d_clk2");
  a.jal("thbase:34");
  a.la(t0, "d_clk1");
  a.ins({lw(t1, 0, t0), nop});
  a.la(t0, "d_clk2");
  a.ins({lw(t2, 0, t0), nop, subu(t2, t2, t1), sw(t2, 0, s1)});
  a.jmp("rpc_ret");
  a.label("fno10");  // the interrupt thread's marker and the handler's argument
  a.la(t0, "d_irq_marker");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 0, s1)});
  a.la(t0, "d_irq_arg");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 4, s1)});
  a.jmp("rpc_ret");
  a.label("fno11");  // a hardware timer: 32 bits, prescale 8, a handler every 100 ticks, for 1 ms
  a.ins({addiu(a0, zero, 1), addiu(a1, zero, 32), addiu(a2, zero, 8)});
  a.jal("timrman:4");
  a.la(t0, "d_timid");
  a.ins(sw(v0, 0, t0));
  a.ins({addu(a0, v0, zero), addiu(a1, zero, 100)});
  a.la(a2, "timer_handler");
  a.ins(addiu(a3, zero, 0x77));
  a.jal("timrman:20");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), addiu(a1, zero, 1), addu(a2, zero, zero), addiu(a3, zero, 8)});
  a.jal("timrman:22");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("timrman:23");
  a.ins(addiu(a0, zero, 1000));
  a.jal("thbase:33");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("timrman:24");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("timrman:6");
  a.la(t0, "d_timer_hits");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 0, s1)});
  a.la(t0, "d_timer_arg");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 4, s1)});
  a.la(t0, "d_timid");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 8, s1)});
  a.jmp("rpc_ret");
  a.label("fno12");  // a 32-bit counter without a prescaler (prescale 1): setup must succeed; a handler every 3687 clocks (100 us) for 1 ms
  a.ins({addiu(a0, zero, 1), addiu(a1, zero, 32), addiu(a2, zero, 1)});
  a.jal("timrman:4");
  a.la(t0, "d_timid");
  a.ins(sw(v0, 0, t0));
  a.ins({addu(a0, v0, zero), addiu(a1, zero, 3687)});
  a.la(a2, "timer_handler2");
  a.ins(addiu(a3, zero, 0x78));
  a.jal("timrman:20");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), addiu(a1, zero, 1), addu(a2, zero, zero), addiu(a3, zero, 1)});
  a.jal("timrman:22");
  a.la(t0, "d_setup_ret");
  a.ins(sw(v0, 0, t0));
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("timrman:23");
  a.ins(addiu(a0, zero, 1000));
  a.jal("thbase:33");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("timrman:24");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("timrman:6");
  a.la(t0, "d_timer2_hits");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 0, s1)});
  a.la(t0, "d_setup_ret");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 4, s1)});
  a.jmp("rpc_ret");
  a.label("fno13");  // a critical section (CpuSuspendIntr) that outlasts the tick thread's 100 us delay: the thread must not run inside it
  a.la(t0, "d_sem_tick");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("thsemap:6");
  a.la(a0, "d_intr_state");
  a.jal("intrman:17");
  a.la(t0, "d_tick_marker");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 0, s1), addiu(t4, zero, 6000)});
  a.label("crit_spin");
  a.ins(addiu(t4, t4, static_cast<u32>(-1)));
  a.bne(t4, zero, "crit_spin");
  a.ins(nop);
  a.la(t0, "d_tick_marker");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 4, s1)});
  a.la(t0, "d_intr_state");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("intrman:18");
  a.ins(addiu(a0, zero, 500));
  a.jal("thbase:33");
  a.la(t0, "d_tick_marker");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 8, s1)});
  a.jmp("rpc_ret");
  a.label("fno14");  // the fno11 timer while the thread spins on `lw ra; nop; jr ra`: an interrupt between the load and its use must not leak
                     // the load into the handler (it would return into the thread's code)
  a.la(t0, "d_timer_hits");
  a.ins(sw(zero, 0, t0));
  a.ins({addiu(a0, zero, 1), addiu(a1, zero, 32), addiu(a2, zero, 8)});
  a.jal("timrman:4");
  a.la(t0, "d_timid");
  a.ins(sw(v0, 0, t0));
  a.ins({addu(a0, v0, zero), addiu(a1, zero, 100)});
  a.la(a2, "timer_handler");
  a.ins(addiu(a3, zero, 0x77));
  a.jal("timrman:20");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), addiu(a1, zero, 1), addu(a2, zero, zero), addiu(a3, zero, 8)});
  a.jal("timrman:22");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("timrman:23");
  a.la(t1, "spin_next");
  a.la(t0, "d_cont");
  a.ins({sw(t1, 0, t0), addiu(t6, zero, 8000)});
  a.label("spin_loop");
  a.la(t0, "d_cont");
  a.ins(lw(ra, 0, t0));
  a.ins(nop);
  a.ins(jr(ra));
  a.ins(nop);
  a.label("spin_next");
  a.ins({nop, nop, addiu(t6, t6, static_cast<u32>(-1))});
  a.bne(t6, zero, "spin_loop");
  a.ins(nop);
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("timrman:24");
  a.la(t0, "d_timid");
  a.ins({lw(a0, 0, t0), nop});
  a.jal("timrman:6");
  a.la(t0, "d_timer_hits");
  a.ins({lw(t1, 0, t0), nop, sw(t1, 0, s1), addu(t2, t6, zero), sw(t2, 4, s1)});
  a.jmp("rpc_ret");
  a.label("timer_handler2");  // (arg) -> the next compare value
  a.la(t0, "d_timer2_hits");
  a.ins({lw(t1, 0, t0), nop, addiu(t1, t1, 1), sw(t1, 0, t0), addiu(v0, zero, 3687), jr(ra), nop});
  a.label("timer_handler");  // (arg) -> the next compare value
  a.la(t0, "d_timer_hits");
  a.ins({lw(t1, 0, t0), nop, addiu(t1, t1, 1), sw(t1, 0, t0)});
  a.la(t0, "d_timer_arg");
  a.ins({sw(a0, 0, t0), addiu(v0, zero, 100), jr(ra), nop});
  a.label("rpc_ret");
  a.ins({addu(v0, s1, zero), lw(ra, 44, sp), lw(s0, 40, sp), lw(s1, 36, sp), lw(s2, 32, sp), addiu(sp, sp, 48), jr(ra), nop});

  a.label("p_sema");
  a.word(0), a.word(0), a.word(0), a.word(1000);
  for (auto& t : std::vector<std::pair<const char*, std::pair<const char*, u32>>>{
           {"p_thr_hi", {"thr_hi", 5}}, {"p_thr_lo", {"thr_lo", 20}}, {"p_thr_irq", {"thr_irq", 4}}, {"p_thr_rpc", {"thr_rpc", 10}}, {"p_thr_tick", {"thr_tick", 3}}}) {
    a.label(t.first);
    a.word(0x02000000), a.word(0);
    a.word_label(t.second.first);
    a.word(0x800), a.word(t.second.second);
  }
  a.label("data");
  for (const char* d : {"d_argc", "d_argv1", "d_sem_hi", "d_sem_lo", "d_sem_irq", "d_sem_tick", "d_hi_marker", "d_lo_marker", "d_irq_marker", "d_irq_arg", "d_tick_marker", "d_intr_state", "d_cont", "d_timid", "d_timer_hits", "d_timer_arg", "d_timer2_hits", "d_setup_ret", "d_clk1", "d_clk1b", "d_clk2",
                        "d_clk2b", "d_queue", "d_queue1", "d_queue2", "d_queue3", "d_queue4", "d_queue5", "d_sd"}) {
    a.label(d);
    a.word(0);
  }
  for (int i = 0; i < 16; ++i) a.word(0);  // d_sd is 17 words
  a.label("d_rpcbuf");
  for (int i = 0; i < 64; ++i) a.word(0);
  const auto A = a.build("testmod_a", "_start", "data");

  // ---- module B: uses module A's library and some C library functions ----
  IrxAsm b;
  b.imports("testlib", 0x0101, {4});
  b.imports("sysclib", 0x0104, {12, 19});
  b.imports("thbase", 0x0102, {200});
  b.label("_start");
  b.ins({addiu(sp, sp, static_cast<u32>(-48)), sw(ra, 44, sp), addiu(a0, zero, 5), addiu(a1, zero, 6)});
  b.jal("testlib:4");
  b.la(t0, "d_sum");
  b.ins(sw(v0, 0, t0));
  b.la(a0, "d_text");
  b.la(a1, "fmt");
  b.ins({addiu(a2, zero, static_cast<u32>(-5)), addiu(a3, zero, 0xAB)});
  b.la(t0, "str_hi");
  b.ins(sw(t0, 16, sp));
  b.jal("sysclib:19");
  b.la(t0, "d_len");
  b.ins(sw(v0, 0, t0));
  b.la(a0, "d_copy");
  b.la(a1, "fmt");
  b.ins(addiu(a2, zero, 8));
  b.jal("sysclib:12");
  b.ins({lw(ra, 44, sp), addiu(sp, sp, 48), addiu(v0, zero, 7), jr(ra), nop});
  b.label("fmt");
  b.ascii("v=%d x=%04x s=%s");
  b.label("str_hi");
  b.ascii("hi");
  b.label("data");
  for (const char* d : {"d_sum", "d_len"}) {
    b.label(d);
    b.word(0);
  }
  b.label("d_text");
  for (int i = 0; i < 16; ++i) b.word(0);
  b.label("d_copy");
  b.word(0), b.word(0);
  const auto B = b.build("testmod_b", "_start", "data");
  return {A, B};
}

std::string str_at(Memory&, Iop& iop, u32 addr) {
  std::string s;
  while (const u8* p = iop.ram(addr, 1)) {
    if (!*p) break;
    s.push_back(static_cast<char>(*p));
    ++addr;
  }
  return s;
}

void test_modules_run() {
  const auto mods = build_modules();
  const IrxAsm::Built& A = mods.first;
  const IrxAsm::Built& B = mods.second;
  Env e;
  Iop& iop = *e.iop;
  e.kernel->run([&](Cpu& c) {
    Memory& m = *c.mem;
    g_main = sys(c, 47);
    sys(c, 18, 5, 0x100100, 0, 0);
    sys(c, 22, 5);
    send_cmd(c, 0x80000002, {kPktBuf});
    send_cmd(c, 0x80000002, {}, 0, 0, 0, 1);
    wait_packets(c, 1);

    const Server lf = bind(c, 0x80000006);
    CHECK(lf.sd != 0);

    // A stock module (named like one the native services replace) is recorded, not run.
    {
      IrxAsm s;
      s.label("_start");
      s.ins({addiu(v0, zero, 9), jr(ra), nop});
      s.label("data");
      s.word(0);
      const auto st = s.build("padman", "_start", "data");
      const auto r = load_module_buffer(c, lf, st.elf, "", 0);
      CHECK(r.first > 0);
      CHECK_EQ(r.second, 0);
      CHECK(iop.runtime() == nullptr);
    }

    // Module A: arguments "ab" and "cd"
    const auto ra = load_module_buffer(c, lf, A.elf, std::string("ab\0cd", 5), 6);
    CHECK(ra.first > 0);
    CHECK_EQ(ra.second, 0);  // the start function returned 0 (RESIDENT_END)
    IopRuntime* rt = iop.runtime();
    CHECK(rt != nullptr);
    if (!rt) return;
    CHECK_EQ(rt->modules().size(), 1);
    const u32 base_a = rt->modules()[0].base;
    CHECK(base_a != 0);
    auto data_a = [&](const char* name) { return base_a + A.labels.at(name); };
    // _start saw argc = 3 (the path of the module and the two strings) and argv[1] = "ab"
    CHECK_EQ(iop.ram(data_a("d_argc"), 4) ? rd32(std::vector<u8>(iop.ram(data_a("d_argc"), 4), iop.ram(data_a("d_argc"), 4) + 4), 0) : 0, 3);
    {
      const u8* p = iop.ram(data_a("d_argv1"), 4);
      u32 argv1 = 0;
      if (p) std::memcpy(&argv1, p, 4);
      CHECK(str_at(m, iop, argv1) == "ab");
    }
    // the import stubs were patched into HLE traps
    {
      u32 w0 = 0;
      std::memcpy(&w0, iop.ram(base_a + A.labels.at("thbase:4"), 4), 4);
      CHECK_EQ(w0 >> 26, 63);
    }
    CHECK(std::find(rt->unimplemented().begin(), rt->unimplemented().end(), "thbase:200") != rt->unimplemented().end());

    // Module B imports module A's library: its stub became a plain jump into A's code
    const auto rb = load_module_buffer(c, lf, B.elf, "", 0);
    CHECK(rb.first > 0);
    CHECK_EQ(rb.second, 7);  // whatever the start function returns is what the EE sees
    CHECK_EQ(rt->modules().size(), 2);
    const u32 base_b = rt->modules()[1].base;
    {
      u32 w0 = 0;
      std::memcpy(&w0, iop.ram(base_b + B.labels.at("testlib:4"), 4), 4);
      CHECK_EQ(w0, 0x08000000u | (((base_a + A.labels.at("exp_add")) >> 2) & 0x03FFFFFF));
      u32 sum = 0;
      std::memcpy(&sum, iop.ram(base_b + B.labels.at("d_sum"), 4), 4);
      CHECK_EQ(sum, 11);  // exp_add(5, 6) through the exported library
      u32 len = 0;
      std::memcpy(&len, iop.ram(base_b + B.labels.at("d_len"), 4), 4);
      CHECK(str_at(m, iop, base_b + B.labels.at("d_text")) == "v=-5 x=00ab s=hi");
      CHECK_EQ(len, 16);
      u8 cp[8];
      std::memcpy(cp, iop.ram(base_b + B.labels.at("d_copy"), 8), 8);
      CHECK(std::memcmp(cp, "v=%d x=%", 8) == 0);  // memcpy from the format string
    }

    // The RPC server A registered becomes reachable from the EE
    const Server srv = bind(c, 0x12345678);
    CHECK(srv.sd != 0);
    CHECK_EQ(srv.buf, base_a + A.labels.at("d_rpcbuf"));
    if (!srv.sd) return;
    const u32 send = kScratch + 0x6000, recv = kScratch + 0x7000;
    for (u32 i = 0; i < 4; ++i) {
      m.wr<u32>(send + 4 * i, 100 * (i + 1));
      m.wr<u32>(recv + 4 * i, 0xDEADBEEF);
    }
    call(c, srv, 3, send, 16, recv, 16);
    CHECK_EQ(g_cids.size(), 1);
    for (u32 i = 0; i < 4; ++i) CHECK_EQ(m.rd<u32>(recv + 4 * i), 100 * (i + 1) + 4);  // + fno + 1

    // Priorities: fno 6 signals a priority-5 worker (it runs at once) and a priority-20 one (it waits for the server thread, 10)
    call(c, srv, 6, send, 16, recv, 8);
    CHECK_EQ(m.rd<u32>(recv), 1);
    CHECK_EQ(m.rd<u32>(recv + 4), 0);
    {
      // by the time the answer reached the EE the server thread went back to sleep and the low worker ran
      u32 lo = 0;
      std::memcpy(&lo, iop.ram(data_a("d_lo_marker"), 4), 4);
      CHECK_EQ(lo, 1);
    }

    // DelayThread(1000 us) advances the emulated clock by 36864 +- the call overhead, and the reply comes after that long
    const u64 t0 = e.clock.now_ns();
    call(c, srv, 7, send, 16, recv, 4);
    const u64 took = e.clock.now_ns() - t0;
    CHECK(m.rd<u32>(recv) >= 36864 && m.rd<u32>(recv) < 36864 + 3000);
    CHECK(took >= 1000000);

    // An interrupt: the SPU2 raises its line, the handler (registered with intrman, argument 0x55) signals a priority-4 thread
    call(c, srv, 10, send, 16, recv, 8);
    CHECK_EQ(m.rd<u32>(recv), 0);
    CHECK_EQ(m.rd<u32>(recv + 4), 0);
    {
      std::lock_guard<std::mutex> g(iop.mutex());
      e.spu.irq(0, 1);
    }
    sys(c, 24, 2000, 0x100200, 0);
    sys(c, 50);
    call(c, srv, 10, send, 16, recv, 8);
    CHECK_EQ(m.rd<u32>(recv), 1);
    CHECK_EQ(m.rd<u32>(recv + 4), 0x55);

    // A hardware timer through timrman: the compare handler runs in interrupt context with its argument, about every 101 ticks of
    // the 1/8 clock (808 IOP clocks) while the thread sleeps 1000 us (36864 clocks): 45 times, give or take a start-up tick
    call(c, srv, 11, send, 16, recv, 12);
    CHECK(m.rd<u32>(recv) >= 44 && m.rd<u32>(recv) <= 46);
    CHECK_EQ(m.rd<u32>(recv + 4), 0x77);
    CHECK_EQ(m.rd<u32>(recv + 8) >> 28, 5);  // counter 4 is the first free 32-bit one that allows prescale 8: timer id (4 + 1) << 28 | ...
    CHECK_EQ(m.rd<u32>(recv + 8) & 0x0FFFFFFF, 0x1F801490u >> 4);

    // The same without a prescaler (CEI's 4 ms timer, Namco's sound engine): SetupHardTimer must accept prescale 1, and the handler runs
    call(c, srv, 12, send, 16, recv, 8);
    CHECK_EQ(m.rd<u32>(recv + 4), 0);
    CHECK(m.rd<u32>(recv) >= 9 && m.rd<u32>(recv) <= 11);

    // A critical section is not preempted by a timed wake-up: the priority-3 thread sleeps 100 us at a time, the section spins for
    // longer than that, and the thread only runs once interrupts are enabled again
    call(c, srv, 13, send, 16, recv, 12);
    CHECK_EQ(m.rd<u32>(recv + 4), m.rd<u32>(recv));
    CHECK(m.rd<u32>(recv + 8) > m.rd<u32>(recv + 4));

    // An interrupt that arrives between a load and the instruction after it (here `lw ra` and `nop`, then `jr ra`) leaves the thread's
    // load in flight: it completes for the thread afterwards, not inside the handler, which would return into the thread's code
    call(c, srv, 14, send, 16, recv, 8);
    CHECK(m.rd<u32>(recv) >= 100 && m.rd<u32>(recv) <= 120);
    CHECK_EQ(m.rd<u32>(recv + 4), 0);  // the loop ran to its end

    // The description names what runs
    {
      const std::string d = iop.describe();  // takes the IOP lock itself
      CHECK(d.find("testmod_a") != std::string::npos);
      CHECK(d.find("0x12345678") != std::string::npos);
      CHECK(d.find("library testlib") != std::string::npos);
    }

    // IOP reset: everything the modules did is discarded
    send_cmd(c, 0x80000003, {8, 0}, 0, 0, 0, 0);
    sys(c, 24, 4000, 0x100200, 0);
    sys(c, 50);
    CHECK(iop.runtime() == nullptr);
    g_cids.clear();
    send_cmd(c, 0x80000009, {0x5, kScratch + 0x1000, 1, 0x330000, 0x12345678});
    wait_packets(c, 1);
  });
}

// The command channel between a module and the EE: sceSifSetSreg from the EE reaches the module's sceSifGetSreg (shared software
// registers), and sceSifSendCmdIntr sends like sceSifSendCmd and then runs its completion callback with the caller's data.
void test_sif_sreg_and_send_cmd_intr() {
  Env e;
  Iop& iop = *e.iop;
  e.kernel->run([&](Cpu& c) {
    g_main = sys(c, 47);
    sys(c, 18, 5, 0x100100, 0, 0);
    sys(c, 22, 5);
    send_cmd(c, 0x80000002, {kPktBuf});
    send_cmd(c, 0x80000002, {}, 0, 0, 0, 1);
    wait_packets(c, 1);
    for (int i = 0; i < 200 && iop.sreg(5) != 0xABCD; ++i) {
      if (i == 0) send_cmd(c, 0x80000001, {5, 0xABCD});
      sys(c, 24, 200, 0x100200, 0);
      sys(c, 50);
    }
    CHECK_EQ(iop.sreg(5), 0xABCD);

    const Server lf = bind(c, 0x80000006);
    IrxAsm s;
    s.imports("sifcmd", 0x0101, {28});
    s.label("_start");
    s.ins({addiu(sp, sp, static_cast<u32>(-48)), sw(ra, 44, sp)});
    s.la(t0, "cb");
    s.ins({sw(zero, 16, sp), sw(zero, 20, sp), sw(t0, 24, sp), addiu(t1, zero, 0x1234), sw(t1, 28, sp)});
    s.ins(addiu(a0, zero, 0x77));
    s.la(a1, "d_pkt");
    s.ins({addiu(a2, zero, 0x20), addu(a3, zero, zero)});
    s.jal("sifcmd:28");
    s.ins({addu(v0, zero, zero), lw(ra, 44, sp), addiu(sp, sp, 48), jr(ra), nop});
    s.label("cb");  // (data): remember it
    s.la(t0, "d_cb");
    s.ins({sw(a0, 0, t0), jr(ra), nop});
    s.label("data");
    s.label("d_cb");
    s.word(0);
    s.label("d_pkt");
    for (int i = 0; i < 8; ++i) s.word(0);
    const auto st = s.build("sendcmd", "_start", "data");
    g_cids.clear();
    load_module_buffer(c, lf, st.elf, "", 0);
    IopRuntime* rt = iop.runtime();
    CHECK(rt != nullptr);
    if (!rt) return;
    const u8* cb_word = iop.ram(rt->modules()[0].base + st.labels.at("d_cb"), 4);
    u32 got = 0;
    for (int i = 0; i < 200; ++i) {
      std::memcpy(&got, cb_word, 4);
      if (got && std::find(g_cids.begin(), g_cids.end(), 0x77u) != g_cids.end()) break;
      sys(c, 24, 200, 0x100200, 0);
      sys(c, 50);
    }
    CHECK(std::find(g_cids.begin(), g_cids.end(), 0x77u) != g_cids.end());
    CHECK_EQ(got, 0x1234);
  });
}

// Commands the EE sends in quick succession arrive in the same IOP receive buffer; a module's handler runs a little later (the IOP
// takes the interrupt when its time slice comes) and must still see each packet as it was sent, in order.
void test_sif_commands_are_not_overwritten() {
  Env e;
  Iop& iop = *e.iop;
  e.kernel->run([&](Cpu& c) {
    g_main = sys(c, 47);
    sys(c, 18, 5, 0x100100, 0, 0);
    sys(c, 22, 5);
    send_cmd(c, 0x80000002, {kPktBuf});
    send_cmd(c, 0x80000002, {}, 0, 0, 0, 1);
    wait_packets(c, 1);
    const Server lf = bind(c, 0x80000006);
    IrxAsm s;
    s.imports("sifcmd", 0x0101, {10});
    s.label("_start");
    s.ins({addiu(sp, sp, static_cast<u32>(-24)), sw(ra, 20, sp), addiu(a0, zero, 0x55)});
    s.la(a1, "handler");
    s.ins(addu(a2, zero, zero));
    s.jal("sifcmd:10");
    s.ins({addu(v0, zero, zero), lw(ra, 20, sp), addiu(sp, sp, 24), jr(ra), nop});
    s.label("handler");  // (packet, arg): log the first payload word
    s.ins({lw(t1, 16, a0), nop});
    s.la(t0, "d_log");
    s.ins({lw(t2, 0, t0), nop, sll(t3, t2, 2), addu(t3, t3, t0), sw(t1, 4, t3), addiu(t2, t2, 1), sw(t2, 0, t0), jr(ra), nop});
    s.label("data");
    s.label("d_log");
    for (int i = 0; i < 8; ++i) s.word(0);
    const auto st = s.build("cmdlog", "_start", "data");
    load_module_buffer(c, lf, st.elf, "", 0);
    IopRuntime* rt = iop.runtime();
    CHECK(rt != nullptr);
    if (!rt) return;
    send_cmd(c, 0x55, {0x1111});
    send_cmd(c, 0x55, {0x2222});
    send_cmd(c, 0x55, {0x3333});
    const u8* log = iop.ram(rt->modules()[0].base + st.labels.at("d_log"), 16);
    u32 w[4] = {};
    for (int i = 0; i < 200; ++i) {
      std::memcpy(w, log, 16);
      if (w[0] >= 3) break;
      sys(c, 24, 200, 0x100200, 0);
      sys(c, 50);
    }
    CHECK_EQ(w[0], 3);
    CHECK_EQ(w[1], 0x1111);
    CHECK_EQ(w[2], 0x2222);
    CHECK_EQ(w[3], 0x3333);
  });
}

void test_spu2_adapter() {
  // The real chip behind the bus: the register window reaches it, and its interrupt callback raises the IOP's SPU line.
  Spu2 spu;
  std::unique_ptr<Spu2Port> port = make_spu2_adapter(&spu);
  CHECK(port != nullptr);
  Machine m;
  m.bus.set_spu2(port.get());
  m.bus.write(0x1F900000, 2, 0x1234);  // voice 0, left volume
  CHECK_EQ(m.bus.read(0x1F900000, 2), 0x1234);
  CHECK(port->describe().find("voices") != std::string::npos);
  port->run(1000000);  // must not crash with nothing playing
}

}  // namespace

int main() {
  test_alu();
  test_shifts();
  test_muldiv();
  test_loadstore();
  test_unaligned();
  test_branches();
  test_exceptions();
  test_interrupts();
  test_counters_and_dma();
  test_irx_format();
  test_modules_run();
  test_sif_sreg_and_send_cmd_intr();
  test_sif_commands_are_not_overwritten();
  test_spu2_adapter();
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("ps2rt_iopcpu_tests: all passed");
  return 0;
}
