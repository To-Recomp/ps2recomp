// SPDX-License-Identifier: GPL-3.0-or-later
// The R3000A interpreter, instruction by instruction: ALU, multiply/divide, memory (aligned and unaligned), branch delay slots, load
// delay slots, calls, COP0 and the GTE moves.
#include <cstdio>
#include <cstring>
#include <vector>

#include "../../tests/e2e_ps1_asm.hpp"
#include "ps1rt/dispatch.hpp"
#include "ps1rt/machine.hpp"
#include "ps1rt/ops.hpp"

using namespace ps1rt;
using namespace ps1asm;

static int g_failures = 0;
#define CHECK(cond)                                                                    \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);    \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)
#define CHECK_EQ(a, b)                                                                                                           \
  do {                                                                                                                           \
    const unsigned long long x_ = static_cast<unsigned long long>(a), y_ = static_cast<unsigned long long>(b);                  \
    if (x_ != y_) {                                                                                                              \
      std::fprintf(stderr, "%s:%d: CHECK_EQ failed: %s = 0x%llx, expected %s = 0x%llx\n", __FILE__, __LINE__, #a, x_, #b, y_);   \
      ++g_failures;                                                                                                              \
    }                                                                                                                            \
  } while (0)

namespace {

constexpr u32 kCode = 0x80010000u;  // where test programs are loaded
constexpr u32 kRet = 0x80001000u;   // the return address of the interpreted "function": no code there
constexpr u32 kData = 0x80020000u;  // scratch data

Machine* M;
Cpu& cpu() { return M->cpu; }
u32 mem32(u32 a) { u32 v; std::memcpy(&v, M->ram.data() + (a & 0x1fffff), 4); return v; }
void set_mem32(u32 a, u32 v) { std::memcpy(M->ram.data() + (a & 0x1fffff), &v, 4); }

// Clean registers, data and cop0; the code is loaded by run().
void reset() {
  Cpu& c = cpu();
  std::memset(c.r, 0, sizeof c.r);
  c.hi = c.lo = 0;
  std::memset(c.cop0, 0, sizeof c.cop0);
  std::memset(c.gte.data, 0, sizeof c.gte.data);
  std::memset(c.gte.ctrl, 0, sizeof c.gte.ctrl);
  std::memset(M->ram.data() + (kData & 0x1fffff), 0, 0x1000);
  set_mem32(kData, 0x44332211u);
  set_mem32(kData + 4, 0x88776655u);
  c.r[31] = kRet;
}

void end(Asm& a) {
  a.jr(ra);
  a.nop();
}

// Loads the program and runs it as an interpreted function that returns to kRet.
void run(Asm& a) {
  const std::vector<u32> w = a.finish();
  std::memcpy(M->ram.data() + (kCode & 0x1fffff), w.data(), w.size() * 4);
  M->cpu.ovl_dirty = true;
  interpret(cpu(), kCode);
}

// One instruction between registers: t0 and t1 hold the operands, the result is read from t2 (or HI/LO).
u32 one(u32 word, u32 a, u32 b) {
  reset();
  cpu().r[8] = a;
  cpu().r[9] = b;
  cpu().r[10] = 0xdeadbeefu;
  Asm p(kCode);
  p.emit(word);
  end(p);
  run(p);
  return cpu().r[10];
}
// The same for HI/LO: returns lo, hi in `hi`.
u32 muldiv(u32 word, u32 a, u32 b, u32& hi) {
  reset();
  cpu().r[8] = a;
  cpu().r[9] = b;
  Asm p(kCode);
  p.emit(word);
  p.mfhi(t3);
  p.mflo(t2);
  end(p);
  run(p);
  hi = cpu().r[11];
  return cpu().r[10];
}

void test_alu() {
  CHECK_EQ(one(Asm::r(0, t1, t2, 4, 0x00), 0, 0x0f), 0xf0);                       // sll
  CHECK_EQ(one(Asm::r(0, t1, t2, 4, 0x02), 0, 0xf0000000u), 0x0f000000u);        // srl
  CHECK_EQ(one(Asm::r(0, t1, t2, 4, 0x03), 0, 0xf0000000u), 0xff000000u);        // sra keeps the sign
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x04), 33, 1), 2);                           // sllv uses the low 5 bits of rs
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x06), 4, 0x80000000u), 0x08000000u);       // srlv
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x07), 36, 0x80000000u), 0xf8000000u);      // srav
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x20), 0x7fffffffu, 1), 0x80000000u);       // add overflows: wraps, no exception
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x21), 0xffffffffu, 2), 1);                  // addu
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x22), 0x80000000u, 1), 0x7fffffffu);       // sub wraps
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x23), 5, 7), 0xfffffffeu);                  // subu
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x24), 0xff00ff00u, 0x0ff00ff0u), 0x0f000f00u);
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x25), 0xff00ff00u, 0x0ff00ff0u), 0xfff0fff0u);
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x26), 0xff00ff00u, 0x0ff00ff0u), 0xf0f0f0f0u);
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x27), 0xff00ff00u, 0x0ff00ff0u), 0x000f000fu);
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x2a), 0xffffffffu, 1), 1);                  // slt is signed
  CHECK_EQ(one(Asm::r(t0, t1, t2, 0, 0x2b), 0xffffffffu, 1), 0);                  // sltu is not
  CHECK_EQ(one(Asm::i(0x0a, t0, t2, -4), static_cast<u32>(-5), 0), 1);            // slti
  CHECK_EQ(one(Asm::i(0x0b, t0, t2, -1), 5, 0), 1);                               // sltiu: the immediate is sign-extended, then unsigned
  CHECK_EQ(one(Asm::i(0x0b, t0, t2, 3), 5, 0), 0);
  CHECK_EQ(one(Asm::i(0x0c, t0, t2, 0x8001), 0xffffffffu, 0), 0x8001);            // andi zero-extends
  CHECK_EQ(one(Asm::i(0x0d, t0, t2, 0x8001), 0x10000u, 0), 0x18001u);
  CHECK_EQ(one(Asm::i(0x0e, t0, t2, 0xffff), 0xffff0000u, 0), 0xffffffffu);
  CHECK_EQ(one(Asm::i(0x08, t0, t2, -1), 0x80000000u, 0), 0x7fffffffu);           // addi, wraps at the other end too
  CHECK_EQ(one(Asm::i(0x09, t0, t2, -2), 1, 0), 0xffffffffu);
  CHECK_EQ(one(Asm::i(0x0f, 0, t2, 0x1234), 0, 0), 0x12340000u);                  // lui
  CHECK_EQ(one(Asm::r(t0, t1, 0, 0, 0x21), 1, 2), 0xdeadbeefu);                   // a write to $0 changes nothing
  CHECK_EQ(cpu().r[0], 0);
  CHECK_EQ(one(Asm::r(t0, 0, t2, 0, 0x21), 9, 99), 9);                            // $0 reads as zero
}

void test_muldiv() {
  u32 hi;
  u32 lo = muldiv(Asm::r(t0, t1, 0, 0, 0x18), static_cast<u32>(-2), 3, hi);       // mult
  CHECK_EQ(lo, 0xfffffffau);
  CHECK_EQ(hi, 0xffffffffu);
  lo = muldiv(Asm::r(t0, t1, 0, 0, 0x19), 0xffffffffu, 0xffffffffu, hi);          // multu
  CHECK_EQ(lo, 1);
  CHECK_EQ(hi, 0xfffffffeu);
  lo = muldiv(Asm::r(t0, t1, 0, 0, 0x1a), static_cast<u32>(-7), 2, hi);           // div truncates toward zero
  CHECK_EQ(lo, 0xfffffffdu);
  CHECK_EQ(hi, 0xffffffffu);
  lo = muldiv(Asm::r(t0, t1, 0, 0, 0x1a), 100, 0, hi);                            // division by zero, positive dividend
  CHECK_EQ(lo, 0xffffffffu);
  CHECK_EQ(hi, 100);
  lo = muldiv(Asm::r(t0, t1, 0, 0, 0x1a), static_cast<u32>(-100), 0, hi);        // negative dividend: quotient +1
  CHECK_EQ(lo, 1);
  CHECK_EQ(hi, static_cast<u32>(-100));
  lo = muldiv(Asm::r(t0, t1, 0, 0, 0x1a), 0x80000000u, 0xffffffffu, hi);         // INT_MIN / -1
  CHECK_EQ(lo, 0x80000000u);
  CHECK_EQ(hi, 0);
  lo = muldiv(Asm::r(t0, t1, 0, 0, 0x1b), 0xfffffff0u, 0x10, hi);                 // divu
  CHECK_EQ(lo, 0x0fffffffu);
  CHECK_EQ(hi, 0);
  lo = muldiv(Asm::r(t0, t1, 0, 0, 0x1b), 77, 0, hi);                             // divu by zero
  CHECK_EQ(lo, 0xffffffffu);
  CHECK_EQ(hi, 77);

  reset();  // mthi / mtlo / mfhi / mflo
  cpu().r[8] = 0x1111;
  cpu().r[9] = 0x2222;
  Asm p(kCode);
  p.mthi(t0);
  p.mtlo(t1);
  p.mfhi(t2);
  p.mflo(t3);
  end(p);
  run(p);
  CHECK_EQ(cpu().r[10], 0x1111);
  CHECK_EQ(cpu().r[11], 0x2222);
}

void test_memory() {
  reset();
  set_mem32(kData, 0x80ff7f01u);
  Asm p(kCode);
  p.li(s0, kData);
  p.lb(t0, s0, 0);   // 0x01
  p.lb(t1, s0, 1);   // 0x7f
  p.lb(t2, s0, 2);   // 0xff sign-extends
  p.lbu(t3, s0, 3);  // 0x80 does not
  p.lh(t4, s0, 2);   // 0x80ff
  p.lhu(t5, s0, 2);
  p.lh(t6, s0, 0);   // 0x7f01
  p.nop();           // retire the last load
  end(p);
  run(p);
  CHECK_EQ(cpu().r[8], 0x01);
  CHECK_EQ(cpu().r[9], 0x7f);
  CHECK_EQ(cpu().r[10], 0xffffffffu);
  CHECK_EQ(cpu().r[11], 0x80);
  CHECK_EQ(cpu().r[12], 0xffff80ffu);
  CHECK_EQ(cpu().r[13], 0x80ff);
  CHECK_EQ(cpu().r[14], 0x7f01);

  reset();
  Asm s(kCode);
  s.li(s0, kData + 0x100);
  s.li(t0, 0xaabbccddu);
  s.sw(t0, s0, 0);
  s.sh(t0, s0, 6);
  s.sb(t0, s0, 9);
  end(s);
  run(s);
  CHECK_EQ(mem32(kData + 0x100), 0xaabbccddu);
  CHECK_EQ(mem32(kData + 0x104), 0xccdd0000u);
  CHECK_EQ(mem32(kData + 0x108), 0x0000dd00u);
}

// The four alignments of lwl/lwr/swl/swr, against memory 0x44332211 and register 0xaabbccdd.
void test_unaligned() {
  const u32 lwl_exp[4] = {0x11bbccddu, 0x2211ccddu, 0x332211ddu, 0x44332211u};
  const u32 lwr_exp[4] = {0x44332211u, 0xaa443322u, 0xaabb4433u, 0xaabbcc44u};
  const u32 swl_exp[4] = {0x443322aau, 0x4433aabbu, 0x44aabbccu, 0xaabbccddu};
  const u32 swr_exp[4] = {0xaabbccddu, 0xbbccdd11u, 0xccdd2211u, 0xdd332211u};
  for (int k = 0; k < 4; ++k) {
    reset();
    cpu().r[8] = kData;
    cpu().r[9] = 0xaabbccddu;
    cpu().r[10] = 0xaabbccddu;
    cpu().r[11] = 0xaabbccddu;
    Asm p(kCode);
    p.lwl(t2, t0, k);
    p.lwr(t3, t0, k);
    p.swl(t1, t0, 0x100 + k);
    p.swr(t1, t0, 0x200 + k);
    p.nop();
    end(p);
    set_mem32(kData + 0x100, 0x44332211u);
    set_mem32(kData + 0x200, 0x44332211u);
    // reset() cleared the scratch area before the words above were written
    run(p);
    CHECK_EQ(cpu().r[10], lwl_exp[k]);
    CHECK_EQ(cpu().r[11], lwr_exp[k]);
    CHECK_EQ(mem32(kData + 0x100), swl_exp[k]);
    CHECK_EQ(mem32(kData + 0x200), swr_exp[k]);
  }
  // A word at an odd address through the pair: lwr first, lwl at the last byte (the second lwl/lwr sees the first one's result).
  reset();
  set_mem32(kData + 4, 0x88776655u);
  cpu().r[8] = kData;
  Asm p(kCode);
  p.lwr(t2, t0, 1);
  p.lwl(t2, t0, 4);
  p.nop();
  p.lwl(t3, t0, 4);  // and the other order
  p.lwr(t3, t0, 1);
  p.nop();
  end(p);
  run(p);
  CHECK_EQ(cpu().r[10], 0x55443322u);
  CHECK_EQ(cpu().r[11], 0x55443322u);
  // An unaligned store with the pair, read back with the pair.
  reset();
  cpu().r[8] = kData;
  cpu().r[9] = 0x01020304u;
  Asm q(kCode);
  q.swr(t1, t0, 0x101);
  q.swl(t1, t0, 0x104);
  q.lwr(t2, t0, 0x101);
  q.lwl(t2, t0, 0x104);
  q.nop();
  end(q);
  run(q);
  CHECK_EQ(cpu().r[10], 0x01020304u);
  CHECK_EQ(mem32(kData + 0x100), 0x02030400u);
  CHECK_EQ(mem32(kData + 0x104), 0x00000001u);
}

void test_load_delay() {
  // The next instruction sees the old value, the one after it the loaded one.
  reset();
  set_mem32(kData, 0x1234);
  cpu().r[8] = kData;
  cpu().r[10] = 7;
  Asm a(kCode);
  a.lw(t2, t0, 0);
  a.addu(t3, t2, zero);
  a.addu(t4, t2, zero);
  end(a);
  run(a);
  CHECK_EQ(cpu().r[11], 7);
  CHECK_EQ(cpu().r[12], 0x1234);
  CHECK_EQ(cpu().r[10], 0x1234);

  // A write to the register in the delay slot wins: the load is lost.
  reset();
  cpu().r[8] = kData;
  Asm b(kCode);
  b.lw(t2, t0, 0);
  b.addiu(t2, zero, 5);
  b.addu(t3, t2, zero);
  end(b);
  run(b);
  CHECK_EQ(cpu().r[10], 5);
  CHECK_EQ(cpu().r[11], 5);

  // Two loads of the same register in a row: the first is dropped, the second arrives one instruction late.
  reset();
  cpu().r[8] = kData;
  cpu().r[10] = 7;
  Asm c(kCode);
  c.lw(t2, t0, 0);
  c.lw(t2, t0, 4);
  c.addu(t3, t2, zero);
  c.addu(t4, t2, zero);
  end(c);
  run(c);
  CHECK_EQ(cpu().r[11], 7);
  CHECK_EQ(cpu().r[12], 0x88776655u);

  // Loads of different registers in a row both complete, each one instruction late.
  reset();
  cpu().r[8] = kData;
  cpu().r[10] = 1;
  cpu().r[11] = 2;
  Asm d(kCode);
  d.lw(t2, t0, 0);
  d.lw(t3, t0, 4);
  d.addu(t4, t3, zero);  // right after the second load: still the old t3
  d.addu(t5, t2, zero);  // t2 retired during the second load
  end(d);
  run(d);
  CHECK_EQ(cpu().r[12], 2);
  CHECK_EQ(cpu().r[13], 0x44332211u);
  CHECK_EQ(cpu().r[11], 0x88776655u);

  // lwl/lwr pair into one register: the second merges with the first's pending result.
  reset();
  cpu().r[8] = kData;
  cpu().r[10] = 0xffffffffu;
  Asm e(kCode);
  e.lwl(t2, t0, 3);
  e.lwr(t2, t0, 0);
  e.nop();
  end(e);
  run(e);
  CHECK_EQ(cpu().r[10], 0x44332211u);

  // A load into $0 does nothing.
  reset();
  cpu().r[8] = kData;
  Asm f(kCode);
  f.lw(zero, t0, 0);
  f.addu(t2, zero, zero);
  end(f);
  run(f);
  CHECK_EQ(cpu().r[0], 0);
  CHECK_EQ(cpu().r[10], 0);

  // COP0 and GTE register reads are delayed the same way.
  reset();
  cpu().cop0[12] = 0x401;
  cpu().gte.ctrl[0] = 0x55;
  cpu().r[10] = 3;
  cpu().r[12] = 4;
  Asm g(kCode);
  g.mfc0(t2, 12);
  g.addu(t3, t2, zero);
  g.cfc2(t4, 0);
  g.addu(t5, t4, zero);
  g.nop();
  end(g);
  run(g);
  CHECK_EQ(cpu().r[10], 0x401);
  CHECK_EQ(cpu().r[11], 3);
  CHECK_EQ(cpu().r[12], 0x55);
  CHECK_EQ(cpu().r[13], 4);

  // A branch decides on the old value; its own delay slot already sees the loaded one.
  reset();
  set_mem32(kData, 0x1234);
  cpu().r[8] = kData;
  cpu().r[9] = 7;
  cpu().r[10] = 7;
  Asm h(kCode);
  h.lw(t2, t0, 0);
  h.bne(t2, t1, "fail");  // t2 is still 7: not taken
  h.addu(t3, t2, zero);   // slot: the loaded value
  h.addiu(t4, zero, 1);
  h.label("fail");
  end(h);
  run(h);
  CHECK_EQ(cpu().r[11], 0x1234);
  CHECK_EQ(cpu().r[12], 1);

  // A load in a branch delay slot: the instruction at the target (taken) or after the slot (not taken) sees the old value.
  for (int taken = 0; taken < 2; ++taken) {
    reset();
    set_mem32(kData, 0x1234);
    cpu().r[8] = kData;
    cpu().r[10] = 7;
    Asm k(kCode);
    k.bne(taken ? t0 : zero, zero, "L");
    k.lw(t2, t0, 0);
    k.nop();  // not taken: the instruction after the slot... runs with the load pending and is a nop; the next one sees the result
    k.label("L");
    k.addu(t3, t2, zero);
    k.addu(t4, t2, zero);
    end(k);
    run(k);
    // taken: L: addu t3 sees the old 7. Not taken: the nop runs in the load's delay slot, so t3 already sees the loaded value.
    CHECK_EQ(cpu().r[11], taken ? 7u : 0x1234u);
    CHECK_EQ(cpu().r[12], 0x1234);
  }

  // A load in the delay slot of jal: the first instruction of the callee sees the old value when it reads the register...
  reset();
  set_mem32(kData, 0x1234);
  cpu().r[16] = kData;
  cpu().r[4] = 7;
  Asm m(kCode);
  m.move(s7, ra);
  m.jal("skips");
  m.lw(a0, s0, 0);
  m.move(s2, v0);
  m.jr(s7);
  m.nop();
  m.label("skips");  // ... and the new value when it does not
  m.addiu(v1, zero, 3);
  m.addu(v0, a0, zero);
  m.jr(ra);
  m.nop();
  run(m);
  CHECK_EQ(cpu().r[18], 0x1234);
  CHECK_EQ(cpu().r[3], 3);
  // the first case, alone
  reset();
  set_mem32(kData, 0x1234);
  cpu().r[16] = kData;
  cpu().r[4] = 7;
  Asm n(kCode);
  n.move(s7, ra);
  n.jal("reads");
  n.lw(a0, s0, 0);
  n.move(s1, v0);
  n.jr(s7);
  n.nop();
  n.label("reads");
  n.addu(v0, a0, zero);
  n.jr(ra);
  n.nop();
  run(n);
  CHECK_EQ(cpu().r[17], 7);
  CHECK_EQ(cpu().r[4], 0x1234);
}

void test_branches() {
  // Every branch kind, taken and not: the slot runs either way (t2 counts them).
  struct Case { int kind; u32 a, b; bool taken; };
  const Case cases[] = {
      {0, 5, 5, true},   {0, 5, 6, false},  {1, 5, 6, true},  {1, 5, 5, false},  {2, 0, 0, true},  {2, static_cast<u32>(-1), 0, true},
      {2, 1, 0, false},  {3, 1, 0, true},   {3, 0, 0, false}, {3, static_cast<u32>(-1), 0, false},   {4, static_cast<u32>(-1), 0, true},
      {4, 0, 0, false},  {5, 0, 0, true},   {5, static_cast<u32>(-1), 0, false}, {5, 9, 0, true},
  };
  for (const Case& k : cases) {
    reset();
    cpu().r[8] = k.a;
    cpu().r[9] = k.b;
    Asm p(kCode);
    switch (k.kind) {
      case 0: p.beq(t0, t1, "T"); break;
      case 1: p.bne(t0, t1, "T"); break;
      case 2: p.blez(t0, "T"); break;
      case 3: p.bgtz(t0, "T"); break;
      case 4: p.bltz(t0, "T"); break;
      default: p.bgez(t0, "T"); break;
    }
    p.addiu(t2, t2, 1);
    p.addiu(t3, zero, 100);  // reached when not taken
    p.label("T");
    end(p);
    run(p);
    CHECK_EQ(cpu().r[10], 1);
    CHECK_EQ(cpu().r[11], k.taken ? 0u : 100u);
  }

  // Loop with the counter decremented in the slot: sum 1..10; the slot runs once more on exit.
  reset();
  Asm l(kCode);
  l.addiu(t0, zero, 10);
  l.label("loop");
  l.addu(t1, t1, t0);
  l.bgtz(t0, "loop");
  l.addiu(t0, t0, -1);
  end(l);
  run(l);
  CHECK_EQ(cpu().r[9], 55);  // the branch tests t0 before the slot decrements it: the body runs for 10..0
  CHECK_EQ(cpu().r[8], 0xffffffffu);
}

void test_calls() {
  // jal / jalr link, bltzal / bgezal link even when not taken, jr to a code address.
  reset();
  Asm p(kCode);
  p.move(s7, ra);
  p.jal("f");                // link = kCode + 8
  p.addiu(a0, zero, 5);      // slot: argument
  p.move(s0, v0);
  p.la(t0, "f");
  p.jalr(ra, t0);
  p.addiu(a0, zero, 6);
  p.move(s1, v0);
  p.bltzal(zero, "f");       // not taken: ra is still written
  p.nop();
  p.move(s2, ra);
  p.bgezal(zero, "f");       // taken
  p.addiu(a0, zero, 7);
  p.move(s3, v0);
  p.la(t1, "next");
  p.jr(t1);
  p.nop();
  p.addiu(s4, zero, 99);     // skipped by the jump
  p.label("next");
  p.addiu(s5, zero, 1);
  p.jr(s7);
  p.nop();
  p.label("f");
  p.sll(v0, a0, 1);
  p.jr(ra);
  p.nop();
  run(p);
  CHECK_EQ(cpu().r[16], 10);
  CHECK_EQ(cpu().r[17], 12);
  CHECK_EQ(cpu().r[18], kCode + 4 * 9 + 8);  // bltzal is the tenth instruction: its link is the instruction after its slot
  CHECK_EQ(cpu().r[19], 14);
  CHECK_EQ(cpu().r[20], 0);
  CHECK_EQ(cpu().r[21], 1);
}

u32 g_marker_calls = 0;
void marker_fn(Cpu& c) {
  ++g_marker_calls;
  c.r[2] = c.r[4] * 3;
}

void test_dispatch_and_ticks() {
  // jal to an address with a generated function goes through call(); the interpreter does not run the code there.
  static const FuncEntry table[] = {{0x80030000u, &marker_fn}};
  register_functions(table, 1);
  reset();
  Asm q(kCode);
  q.move(s7, ra);
  q.emit(0x0c000000u | ((0x80030000u >> 2) & 0x03ffffffu));
  q.addiu(a0, zero, 14);
  q.addu(t0, v0, zero);
  q.jr(s7);
  q.nop();
  run(q);
  CHECK_EQ(g_marker_calls, 1);
  CHECK_EQ(cpu().r[8], 42);

  // Time: one cycle per executed instruction, delay slots included.
  reset();
  Asm r(kCode);
  r.addiu(t0, zero, 3);  // 1
  r.label("loop");
  r.addiu(t0, t0, -1);   // 3 x 3 = 9 (addiu, bne, slot)
  r.bne(t0, zero, "loop");
  r.nop();
  end(r);                // 2
  const u64 before = cpu().cycles;
  run(r);
  CHECK_EQ(cpu().cycles - before, (1 + 9 + 2) * cpu().cycles_per_instruction);

  // A device access sees the time of the end of its block: the clock advances a block (up to a branch and its slot) when control enters
  // it. Root counter 2 counts system clock cycles: the first read is in the block lui, lw, nop, jr, nop (five instructions), the second
  // one in the block entered by the jump back.
  reset();
  const u64 start = cpu().cycles;
  Asm t(kCode);
  t.lui(t0, 0x1f80);
  t.lw(t1, t0, 0x1120);
  t.nop();
  t.beq(zero, zero, "again");
  t.nop();
  t.label("again");
  t.lw(t2, t0, 0x1120);  // one block of its own: lw, nop, jr, nop
  t.nop();
  end(t);
  run(t);
  const u32 cpi = cpu().cycles_per_instruction;
  CHECK_EQ(cpu().r[9], (start + 5 * cpi) & 0xffff);
  CHECK_EQ(cpu().r[10], (start + (5 + 4) * cpi) & 0xffff);
}

void test_cop() {
  reset();
  Asm p(kCode);
  p.li(t0, 0x0f000403u);
  p.mtc0(t0, 12);       // SR is stored
  p.li(t1, 0xffffffffu);
  p.mtc0(t1, 13);       // CAUSE: only the software interrupt bits
  p.mtc0(t1, 14);       // EPC is read-only
  p.mtc0(t1, 3);        // BPC is stored
  p.mfc0(t2, 12);
  p.nop();
  p.mfc0(t3, 13);
  p.nop();
  p.mfc0(t4, 14);
  p.nop();
  p.mfc0(t5, 3);
  p.nop();
  p.mfc0(t6, 15);       // PRID
  p.nop();
  end(p);
  run(p);
  CHECK_EQ(cpu().r[10], 0x0f000403u);
  CHECK_EQ(cpu().r[11], 0x300);
  CHECK_EQ(cpu().r[12], 0);
  CHECK_EQ(cpu().r[13], 0xffffffffu);
  CHECK_EQ(cpu().r[14], 2);

  // rfe: the (IE,KU) pairs shift down; the old pair stays, bits above are untouched.
  reset();
  cpu().cop0[12] = 0x10000000u | 0x34;  // previous = 01 (bits 2..3 = 01), old = 11 (bits 4..5)
  Asm q(kCode);
  q.rfe();
  end(q);
  run(q);
  CHECK_EQ(cpu().cop0[12], 0x10000000u | 0x3d);

  // GTE registers: mtc2/ctc2 write, mfc2/cfc2 read back (the first data/control register store words unchanged), lwc2/swc2 go through memory.
  reset();
  cpu().r[8] = kData;
  Asm g(kCode);
  g.li(t1, 0x00020001u);
  g.ctc2(t1, 0);
  g.cfc2(t2, 0);
  g.nop();
  g.lwc2(0, t0, 4);   // data register 0 (VXY0) from memory
  g.swc2(0, t0, 0x100);
  g.mfc2(t3, 0);
  g.nop();
  end(g);
  run(g);
  CHECK_EQ(cpu().gte.ctrl[0], 0x00020001u);
  CHECK_EQ(cpu().r[10], 0x00020001u);
  CHECK_EQ(mem32(kData + 0x100), 0x88776655u);
  CHECK_EQ(cpu().r[11], 0x88776655u);
}

}  // namespace

int main() {
  Machine machine;
  M = &machine;
  test_alu();
  test_muldiv();
  test_memory();
  test_unaligned();
  test_load_delay();
  test_branches();
  test_calls();
  test_dispatch_and_ticks();
  test_cop();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("interpreter tests passed");
  return 0;
}
