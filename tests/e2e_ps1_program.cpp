// SPDX-License-Identifier: GPL-3.0-or-later
// Writes the synthetic PS-X EXE of the PlayStation 1 end-to-end test. It exercises what the generator has to get right: loops and
// delay slots, direct and indirect calls, recursion, a jump table, load delay slots (straight-line, around branches, in branch delay
// slots, in the delay slot of calls), multiply/divide corner cases, unaligned memory access, COP0, GTE and syscall.
//   e2e_ps1_program <out.exe>
#include <cstdio>
#include <filesystem>
#include <fstream>

#include "e2e_ps1_asm.hpp"

using namespace ps1asm;

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fputs("usage: e2e_ps1_program <out.exe>\n", stderr);
    return 2;
  }
  constexpr u32 kBase = 0x80010000u, kOut = 0x80100000u;
  Asm a(kBase);
  unsigned o = 0;  // next output word
  auto out = [&](unsigned reg) { a.sw(reg, s7, static_cast<int>(0x400 + 4 * o++)); };

  a.label("main");
  a.addiu(sp, sp, -64);
  a.sw(ra, sp, 60);
  a.sw(s0, sp, 56);
  a.sw(s1, sp, 52);
  a.sw(s7, sp, 48);
  a.li(s7, kOut);

  // 1. Loops: the counter changed before the branch, and in its delay slot (which then also runs on the last pass).
  a.addiu(t0, zero, 10);
  a.move(t1, zero);
  a.label("sum_loop");
  a.addu(t1, t1, t0);
  a.addiu(t0, t0, -1);
  a.bgtz(t0, "sum_loop");
  a.nop();
  out(t1);
  a.addiu(t0, zero, 10);
  a.move(t1, zero);
  a.label("slot_loop");
  a.addu(t1, t1, t0);
  a.bgtz(t0, "slot_loop");
  a.addiu(t0, t0, -1);
  out(t1);
  out(t0);
  a.addiu(t2, zero, 3);  // nested loops, the inner one jumping backwards to a label that follows another branch target
  a.move(t3, zero);
  a.label("outer");
  a.addiu(t4, zero, 4);
  a.label("inner");
  a.addu(t3, t3, t4);
  a.addiu(t4, t4, -1);
  a.bne(t4, zero, "inner");
  a.nop();
  a.addiu(t2, t2, -1);
  a.bne(t2, zero, "outer");
  a.nop();
  out(t3);

  // 1b. Two branches in a row on a path that is never run (as in data the analysis took for code): the second one sits in the delay slot of
  // the first, so control never reaches it as a branch; its target (inside another function) must not become a label of this one.
  a.beq(zero, zero, "pair_end");
  a.nop();
  a.bgtz(t1, "pair_end");
  a.bgtz(t1, "fact_done");
  a.nop();
  a.label("pair_end");

  // 2. Recursion; a jump table with a default; an indirect call; a tail call with an argument in the slot.
  a.jal("fact");
  a.addiu(a0, zero, 5);
  out(v0);
  for (int i = 0; i < 6; ++i) {
    a.jal("switcher");
    a.addiu(a0, zero, i);
    out(v0);
  }
  a.la(t0, "ptr_fn");
  a.jalr(ra, t0);
  a.addiu(a0, zero, 9);
  out(v0);
  a.jal("tail_caller");
  a.addiu(a0, zero, 5);
  out(v0);

  // 3. Load delay slots.
  a.li(t0, 0x11223344u);
  a.sw(t0, s7, 0x100);
  a.li(t0, 0x55667788u);
  a.sw(t0, s7, 0x104);
  a.li(t2, 7);  // the next instruction sees the old value, the one after the new one
  a.lw(t2, s7, 0x100);
  a.addu(t3, t2, zero);
  a.addu(t4, t2, zero);
  out(t3);
  out(t4);
  a.lw(t2, s7, 0x100);  // a write in the delay slot wins
  a.addiu(t2, zero, 5);
  a.addu(t3, t2, zero);
  out(t2);
  out(t3);
  a.li(t2, 7);  // two loads of one register: the first is lost
  a.lw(t2, s7, 0x100);
  a.lw(t2, s7, 0x104);
  a.addu(t3, t2, zero);
  a.addu(t4, t2, zero);
  out(t3);
  out(t4);
  a.li(t5, 1);  // two loads of two registers
  a.li(t6, 2);
  a.lw(t5, s7, 0x100);
  a.lw(t6, s7, 0x104);
  a.addu(t3, t6, zero);
  a.addu(t4, t5, zero);
  out(t3);
  out(t4);
  out(t6);
  a.li(t2, 0xffffffffu);  // lwl + lwr into one register
  a.lwl(t2, s7, 0x103);
  a.lwr(t2, s7, 0x100);
  a.nop();
  out(t2);
  a.li(t2, 7);  // a branch decides on the old value, its delay slot sees the new one
  a.li(t1, 7);
  a.lw(t2, s7, 0x100);
  a.bne(t2, t1, "ld_skip1");
  a.addu(t3, t2, zero);
  a.addiu(t4, zero, 1);
  a.label("ld_skip1");
  out(t3);
  out(t4);
  a.li(t2, 7);  // a load in the delay slot of a taken branch: the target sees the old value
  a.b("ld_t1");
  a.lw(t2, s7, 0x100);
  a.addiu(t2, zero, 99);  // skipped
  a.label("ld_t1");
  a.addu(t3, t2, zero);
  a.addu(t4, t2, zero);
  out(t3);
  out(t4);
  a.li(t2, 7);  // ... and of a branch that is not taken, to a label that the fall-through also reaches
  a.bne(zero, zero, "ld_t2");
  a.lw(t2, s7, 0x104);
  a.label("ld_t2");
  a.addu(t3, t2, zero);
  a.addu(t4, t2, zero);
  out(t3);
  out(t4);
  a.li(t2, 7);  // a load in the delay slot of a jump to a run of ten loads (a function epilogue): the chain of loads in flight is as long as the run
  a.j("ld_run");
  a.lw(t2, s7, 0x100);
  a.label("ld_run");
  const unsigned run_regs[10] = {t3, t4, t5, t6, t7, t8, t9, a1, a2, a3};
  for (unsigned i = 0; i < 10; ++i) a.lw(run_regs[i], s7, 0x100 + 4 * static_cast<int>(i % 2));
  a.addu(v0, t3, t9);
  a.addu(v1, a1, a3);
  out(v0);
  out(v1);
  out(t2);
  a.li(a0, 7);  // a load in the delay slot of a call whose callee reads that register first
  a.jal("callee_reads");
  a.lw(a0, s7, 0x100);
  out(v0);
  out(a0);
  a.li(a0, 7);  // ... and one whose callee does not touch it first
  a.jal("callee_skips");
  a.lw(a0, s7, 0x104);
  out(v0);
  out(v1);
  a.li(a0, 7);  // an indirect call, so the check happens at run time
  a.la(t0, "callee_reads");
  a.jalr(ra, t0);
  a.lw(a0, s7, 0x104);
  out(v0);
  out(a0);
  a.li(t2, 5);  // COP0 reads are delayed too
  a.mfc0(t2, 12);
  a.addu(t3, t2, zero);
  a.nop();
  out(t3);
  out(t2);

  // 3b. The time a device access sees. The clock advances a whole block when control enters it, so a root counter read anywhere in a
  // block returns the cycle count at the block's end; a label in the middle of a block (here a loop that jumps back into it) starts no
  // block for the code falling into it, but a jump to it charges the rest of the block. Generated code and interpreter must agree.
  a.li(t0, 0x1f801120u);  // root counter 2
  a.move(t8, zero);
  a.lw(t1, t0, 0);  // the first block: from here to the branch that is never taken
  a.nop();
  a.addu(t8, t8, t1);
  a.bne(zero, zero, "tm_never");
  a.nop();
  a.addiu(t4, zero, 3);
  a.addu(t8, t8, t8);
  a.label("tm_mid");  // reached by falling through and by the loop below
  a.lw(t2, t0, 0);
  a.nop();
  a.addu(t8, t8, t2);
  a.addiu(t4, t4, -1);
  a.bgtz(t4, "tm_mid");
  a.nop();
  a.label("tm_never");
  out(t8);
  out(t2);

  // 4. Multiply and divide.
  a.li(t0, 0xfffffff9u);  // -7
  a.li(t1, 2);
  a.div(t0, t1);
  a.mflo(t2);
  a.mfhi(t3);
  out(t2);
  out(t3);
  a.div(t0, zero);
  a.mflo(t2);
  a.mfhi(t3);
  out(t2);
  out(t3);
  a.li(t0, 0x80000000u);
  a.li(t1, 0xffffffffu);
  a.div(t0, t1);
  a.mflo(t2);
  a.mfhi(t3);
  out(t2);
  out(t3);
  a.divu(t1, zero);
  a.mflo(t2);
  a.mfhi(t3);
  out(t2);
  out(t3);
  a.mult(t1, t1);
  a.mflo(t2);
  a.mfhi(t3);
  out(t2);
  out(t3);
  a.multu(t1, t1);
  a.mflo(t2);
  a.mfhi(t3);
  out(t2);
  out(t3);
  a.add(t2, t0, t0);  // add overflows: wraps
  out(t2);

  // 5. Memory: widths, sign extension, unaligned access at every alignment.
  a.li(t0, 0x80ff7f01u);
  a.sw(t0, s7, 0x200);
  a.lb(t1, s7, 0x202);
  a.lbu(t2, s7, 0x203);
  a.lh(t3, s7, 0x202);
  a.lhu(t4, s7, 0x202);
  a.nop();
  out(t1);
  out(t2);
  out(t3);
  out(t4);
  for (int k = 0; k < 4; ++k) {
    a.li(t0, 0x44332211u);
    a.sw(t0, s7, 0x300 + 16 * k);
    a.sw(t0, s7, 0x304 + 16 * k);
    a.li(t1, 0xaabbccddu);
    a.swl(t1, s7, 0x300 + 16 * k + k);
    a.swr(t1, s7, 0x304 + 16 * k + k);
    a.li(t2, 0x01020304u);
    a.li(t3, 0x05060708u);
    a.lwl(t2, s7, 0x300 + 16 * k + k);
    a.lwr(t3, s7, 0x304 + 16 * k + k);
    a.nop();
    out(t2);
    out(t3);
  }
  a.sh(t1, s7, 0x2f6);
  a.sb(t1, s7, 0x2f9);

  // 5b. A function whose loop head lies below the entry it is called at (the generated function must start at its entry, not at its lowest address).
  a.li(t8, 30);  // already past the bound: the head must not run
  a.jal("loop_entry");
  a.nop();
  out(t8);

  // 5c. A run of consecutive loads with a branch target in the middle (a shared function epilogue): the pending load of each one reaches the next
  // instruction, the label included, so the generated code copies the run up to its end (more than a few instructions long).
  for (unsigned arg : {0u, 1u}) {
    a.li(a0, arg);
    a.li(t1, 0);
    a.li(t2, 0);
    a.jal("load_run");
    a.nop();
    out(t1);
    out(t2);
    out(t9);
  }

  // 6. Calls that link and branch-and-link that does not call.
  a.addiu(a0, zero, 6);
  a.bltzal(zero, "callee_skips");  // not taken, ra is written
  a.nop();
  a.addiu(t0, zero, 0);
  a.bgezal(zero, "callee_skips");  // taken
  a.addiu(a0, zero, 8);
  out(v0);

  // 7. COP0, GTE and syscall.
  a.li(t0, 0x0f000403u);
  a.mfc0(t1, 12);
  a.mtc0(t0, 3);
  a.mfc0(t2, 3);
  a.nop();
  out(t2);
  a.li(t0, 0x00010002u);
  a.mtc2(t0, 0);
  a.li(t0, 0x1000);
  a.mtc2(t0, 1);
  for (unsigned r = 0; r < 5; ++r) {
    a.li(t0, 0x00100010u * (r + 1));
    a.ctc2(t0, r);
  }
  for (unsigned r = 5; r < 8; ++r) {
    a.li(t0, 100 * r);
    a.ctc2(t0, r);
  }
  a.li(t0, 0x400);
  a.ctc2(t0, 26);  // H
  a.cop2(0x0180001);  // RTPS
  a.mfc2(t1, 14);
  a.mfc2(t2, 19);
  a.cfc2(t3, 31);
  a.nop();
  out(t1);
  out(t2);
  out(t3);
  a.swc2(25, s7, 0x700);
  a.lwc2(0, s7, 0x104);
  a.addiu(a0, zero, 1);  // EnterCriticalSection / ExitCriticalSection
  a.syscall();
  a.addiu(a0, zero, 2);
  a.syscall();
  out(v0);

  a.lw(ra, sp, 60);
  a.lw(s0, sp, 56);
  a.lw(s1, sp, 52);
  a.lw(s7, sp, 48);
  a.jr(ra);
  a.addiu(sp, sp, 64);

  // ---- Functions ----
  a.label("fact");  // factorial, recursive
  a.addiu(sp, sp, -16);
  a.sw(ra, sp, 12);
  a.sw(s0, sp, 8);
  a.move(s0, a0);
  a.slti(t0, a0, 2);
  a.bne(t0, zero, "fact_done");
  a.addiu(v0, zero, 1);
  a.jal("fact");
  a.addiu(a0, a0, -1);
  a.mult(v0, s0);
  a.mflo(v0);
  a.label("fact_done");
  a.lw(ra, sp, 12);
  a.lw(s0, sp, 8);
  a.jr(ra);
  a.addiu(sp, sp, 16);

  a.label("switcher");  // 0..3 through a jump table, anything else is the default
  a.sltiu(t0, a0, 4);
  a.beq(t0, zero, "sw_def");
  a.sll(t1, a0, 2);
  a.lui_hi(t2, "jt");
  a.addu(t2, t2, t1);
  a.lw_lo(t2, t2, "jt");
  a.nop();
  a.jr(t2);
  a.nop();
  for (int i = 0; i < 4; ++i) {
    a.label("sw_c" + std::to_string(i));
    a.addiu(v0, zero, 100 * (i + 1));
    a.jr(ra);
    a.nop();
  }
  a.label("sw_def");
  a.addiu(v0, zero, -1);
  a.jr(ra);
  a.nop();

  a.label("ptr_fn");  // called through a pointer
  a.addiu(sp, sp, -8);
  a.addu(v0, a0, a0);
  a.addiu(sp, sp, 8);
  a.jr(ra);
  a.nop();

  a.label("tail_caller");
  a.j("tail_target");
  a.addiu(a0, a0, 1);
  a.label("tail_target");
  a.sll(v0, a0, 2);
  a.jr(ra);
  a.nop();

  a.label("callee_reads");
  a.addu(v0, a0, zero);
  a.jr(ra);
  a.nop();
  a.label("callee_skips");
  a.addiu(v1, zero, 3);
  a.addu(v0, a0, zero);
  a.jr(ra);
  a.nop();

  a.label("loop_head");
  a.addiu(t8, t8, 10);
  a.label("loop_entry");
  a.slti(t9, t8, 25);
  a.bne(t9, zero, "loop_head");
  a.nop();
  a.jr(ra);
  a.nop();

  a.label("load_run");
  a.bne(a0, zero, "load_run_mid");
  a.nop();
  a.lw(t1, s7, 0x100);
  a.lw(t2, s7, 0x104);
  a.lw(t3, s7, 0x100);
  a.label("load_run_mid");
  for (unsigned k = 0; k < 12; ++k) a.lw(t9, s7, 0x100 + 4 * (k & 1));
  a.jr(ra);
  a.addiu(t4, zero, 1);

  a.label("jt");
  for (int i = 0; i < 4; ++i) a.word_label("sw_c" + std::to_string(i));

  const std::vector<std::uint8_t> exe = a.exe(a.addr("main"), 0x801fff00u);
  std::filesystem::create_directories(std::filesystem::path(argv[1]).parent_path());
  std::ofstream f(argv[1], std::ios::binary);
  f.write(reinterpret_cast<const char*>(exe.data()), static_cast<std::streamsize>(exe.size()));
  if (!f) {
    std::fputs("cannot write the executable\n", stderr);
    return 1;
  }
  return 0;
}
