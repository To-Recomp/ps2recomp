// SPDX-License-Identifier: GPL-3.0-or-later
// Writes the synthetic PlayStation 2 executable of the end-to-end test: small routines that exercise delay slots, likely
// branches, calls, a jump table, recursion, tail calls and a few MMI, FPU and VU0 instructions. ps2-gen translates it,
// the result is compiled and run by e2e_run.cpp.
//   e2e_program [--fault] <out.elf>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string_view>

#include "mips_asm.hpp"

using namespace mips;

// --fault writes a program that runs for a moment and then calls an address with no code: the runner must end with the reason.
static int write_fault_program(const std::filesystem::path& out) {
  Asm a(0x100000);
  a.label("_start");
  a.lui(t0, 0x100);
  a.label("spin");
  a.bne(t0, zero, "spin");
  a.addiu(t0, t0, -1);
  a.lui(t0, 0x30);
  a.jalr(ra, t0);
  a.nop();
  const auto text = words_to_bytes(a.words());
  std::vector<Segment> segs;
  segs.push_back({0x100000, static_cast<u32>(text.size()), static_cast<u32>(text.size()), 5, text});
  const auto elf = make_elf(a.addr("_start"), segs);
  if (out.has_parent_path()) std::filesystem::create_directories(out.parent_path());
  std::ofstream o(out, std::ios::binary);
  o.write(reinterpret_cast<const char*>(elf.data()), static_cast<std::streamsize>(elf.size()));
  return o ? 0 : 1;
}

int main(int argc, char** argv) {
  if (argc == 3 && std::string_view(argv[1]) == "--fault") return write_fault_program(argv[2]);
  if (argc != 2) {
    std::fputs("usage: e2e_program [--fault] <out.elf>\n", stderr);
    return 2;
  }
  Asm a(0x100000);

  // Entry: s0 points at the result area; every routine below leaves its results in v0/v1.
  a.label("_start");
  a.lui(sp, 0x0100);
  a.addiu(sp, sp, -64);
  a.sd(ra, sp, 0);
  a.sd(s0, sp, 8);
  a.lui(s0, 0x20);
  a.jal("t_sum");     a.nop(); a.sw(v0, s0, 0); a.sw(v1, s0, 4);
  a.jal("t_likely");  a.nop(); a.sw(v0, s0, 8);
  a.jal("t_calls");   a.nop(); a.sw(v0, s0, 12); a.sw(v1, s0, 16);
  a.jal("t_switch");  a.addiu(a0, zero, 0); a.sw(v0, s0, 20);
  a.jal("t_switch");  a.addiu(a0, zero, 1); a.sw(v0, s0, 24);
  a.jal("t_switch");  a.addiu(a0, zero, 2); a.sw(v0, s0, 28);
  a.jal("t_switch");  a.addiu(a0, zero, 7); a.sw(v0, s0, 32);
  a.jal("t_fpu");     a.nop(); a.sw(v0, s0, 36);
  a.jal("t_vu");      a.nop();
  a.jal("t_mmi");     a.nop();
  a.jal("t_unaligned"); a.nop(); a.sw(v0, s0, 40);
  a.jal("t_mult");    a.nop(); a.sw(v0, s0, 44); a.sw(v1, s0, 48);
  a.jal("t_fact");    a.addiu(a0, zero, 5); a.sw(v0, s0, 52);
  a.jal("t_tail");    a.nop(); a.sw(v0, s0, 56);
  a.jal("t_below");   a.addiu(a0, zero, 4); a.sw(v0, s0, 60);
  a.ld(ra, sp, 0);
  a.ld(s0, sp, 8);
  a.jr(ra);
  a.addiu(sp, sp, 64);

  // 10 + 9 + ... + 0 with the loop counter decremented in the branch's delay slot: the condition sees the old value.
  a.label("t_sum");
  a.addiu(t0, zero, 10);
  a.addiu(v0, zero, 0);
  a.label("sum_loop");
  a.addu(v0, v0, t0);
  a.bne(t0, zero, "sum_loop");
  a.addiu(t0, t0, -1);
  a.addu(v1, t0, zero);  // the slot ran once more after the last iteration: t0 = -1
  a.jr(ra);
  a.nop();

  // Branch-likely: the slot runs only when the branch is taken.
  a.label("t_likely");
  a.addiu(v0, zero, 1);
  a.beql(zero, zero, "likely_taken");
  a.addiu(v0, v0, 10);
  a.addiu(v0, v0, 100);
  a.label("likely_taken");
  a.bnel(zero, zero, "likely_end");
  a.addiu(v0, v0, 1000);
  a.label("likely_end");
  a.jr(ra);
  a.nop();

  a.label("t_double");
  a.addu(v0, a0, a0);
  a.jr(ra);
  a.nop();

  // jal and jalr with the argument set in the delay slot.
  a.label("t_calls");
  a.addiu(sp, sp, -16);
  a.sd(ra, sp, 0);
  a.jal("t_double");
  a.addiu(a0, zero, 21);
  a.addu(v1, v0, zero);
  a.la(t9, "t_double");
  a.jalr(ra, t9);
  a.addiu(a0, zero, 5);
  a.ld(ra, sp, 0);
  a.jr(ra);
  a.addiu(sp, sp, 16);

  // switch (a0) { case 0: 100; case 1: 200; case 2: 300; default: -1 } through a table at 0x200100.
  a.label("t_switch");
  a.sltiu(t1, a0, 3);
  a.beq(t1, zero, "switch_default");
  a.nop();
  a.sll(t1, a0, 2);
  a.lui(t2, 0x20);
  a.addiu(t2, t2, 0x100);
  a.addu(t2, t2, t1);
  a.lw(t2, t2, 0);
  a.jr(t2);
  a.nop();
  a.label("switch_case0"); a.addiu(v0, zero, 100); a.j("switch_end"); a.nop();
  a.label("switch_case1"); a.addiu(v0, zero, 200); a.j("switch_end"); a.nop();
  a.label("switch_case2"); a.addiu(v0, zero, 300); a.j("switch_end"); a.nop();
  a.label("switch_default");
  a.addiu(v0, zero, -1);
  a.label("switch_end");
  a.jr(ra);
  a.nop();

  // (1.5 + 2.25) * 2.0 = 7.5, converted to an integer by truncation.
  a.label("t_fpu");
  a.lui(t0, 0x20);
  a.addiu(t0, t0, 0x200);
  a.lwc1(1, t0, 0);
  a.lwc1(2, t0, 4);
  a.add_s(3, 1, 2);
  a.lwc1(4, t0, 8);
  a.mul_s(5, 3, 4);
  a.cvt_w_s(6, 5);
  a.mfc1(v0, 6);
  a.jr(ra);
  a.nop();

  // vf3 = vf1 + vf2 through VU0 macro mode.
  a.label("t_vu");
  a.lui(a0, 0x20);
  a.addiu(a0, a0, 0x300);
  a.lqc2(1, a0, 0);
  a.lqc2(2, a0, 16);
  a.vadd(0xF, 3, 1, 2);
  a.sqc2(3, a0, 32);
  a.jr(ra);
  a.nop();

  // 128-bit loads and stores with two MMI instructions.
  a.label("t_mmi");
  a.lui(a0, 0x20);
  a.addiu(a0, a0, 0x400);
  a.lq(t0, a0, 0);
  a.lq(t1, a0, 16);
  a.paddw(t2, t0, t1);
  a.sq(t2, a0, 32);
  a.pextlw(t3, t0, t1);
  a.sq(t3, a0, 48);
  a.jr(ra);
  a.nop();

  // An unaligned word read with lwr + lwl.
  a.label("t_unaligned");
  a.lui(a0, 0x20);
  a.addiu(a0, a0, 0x501);
  a.lwr(v0, a0, 0);
  a.lwl(v0, a0, 3);
  a.jr(ra);
  a.nop();

  // mult with a destination register, div and the HI/LO moves.
  a.label("t_mult");
  a.addiu(t0, zero, 7);
  a.addiu(t1, zero, 6);
  a.mult(v0, t0, t1);
  a.addiu(t2, zero, 100);
  a.addiu(t3, zero, 7);
  a.div(t2, t3);
  a.mflo(t4);
  a.mfhi(t5);
  a.addu(v1, t4, t5);
  a.jr(ra);
  a.nop();

  // Recursive factorial.
  a.label("t_fact");
  a.addiu(sp, sp, -16);
  a.sd(ra, sp, 0);
  a.sd(a0, sp, 8);
  a.slti(t0, a0, 2);
  a.beq(t0, zero, "fact_rec");
  a.nop();
  a.addiu(v0, zero, 1);
  a.j("fact_out");
  a.nop();
  a.label("fact_rec");
  a.addiu(a0, a0, -1);
  a.jal("t_fact");
  a.nop();
  a.ld(a0, sp, 8);
  a.mult(v0, v0, a0);
  a.label("fact_out");
  a.ld(ra, sp, 0);
  a.jr(ra);
  a.addiu(sp, sp, 16);

  // A tail call: the jump goes to another function and the slot sets its argument.
  a.label("t_tail");
  a.j("t_double");
  a.addiu(a0, zero, 8);

  // A routine whose entry is not its lowest address: a loop placed before the entry and reached by a backward branch. The
  // routine must start at its entry, not at the first instruction of the code emitted for it. 4 + 3 + 2 + 1.
  a.label("below_head");
  a.addu(v0, v0, a0);
  a.addiu(a0, a0, -1);
  a.bne(a0, zero, "below_head");
  a.nop();
  a.jr(ra);
  a.nop();
  a.label("t_below");
  a.addiu(v0, zero, 0);
  a.beq(zero, zero, "below_head");
  a.nop();

  a.finish();

  std::vector<std::uint8_t> data(0x600, 0);
  auto put = [&](std::size_t off, u32 v) { put32(data, off, v); };
  put(0x100, a.addr("switch_case0"));
  put(0x104, a.addr("switch_case1"));
  put(0x108, a.addr("switch_case2"));
  put(0x200, 0x3FC00000);  // 1.5
  put(0x204, 0x40100000);  // 2.25
  put(0x208, 0x40000000);  // 2.0
  const u32 va[4] = {0x3F800000, 0x40000000, 0x40400000, 0x40800000};  // 1 2 3 4
  const u32 vb[4] = {0x41200000, 0x41A00000, 0x41F00000, 0x42200000};  // 10 20 30 40
  for (int k = 0; k < 4; ++k) {
    put(0x300 + 4 * k, va[k]);
    put(0x310 + 4 * k, vb[k]);
    put(0x400 + 4 * k, static_cast<u32>(k + 1));
    put(0x410 + 4 * k, static_cast<u32>(10 * (k + 1)));
  }
  for (int k = 0; k < 8; ++k) data[0x500 + k] = static_cast<std::uint8_t>(0x11 * (k + 1));

  std::vector<Segment> segs;
  const auto text = words_to_bytes(a.words());
  segs.push_back({0x100000, static_cast<u32>(text.size()), static_cast<u32>(text.size()), 5, text});
  segs.push_back({0x200000, static_cast<u32>(data.size()), 0x1000, 6, data});
  const auto elf = make_elf(a.addr("_start"), segs);

  const std::filesystem::path out = argv[1];
  if (out.has_parent_path()) std::filesystem::create_directories(out.parent_path());
  std::ofstream o(out, std::ios::binary);
  o.write(reinterpret_cast<const char*>(elf.data()), static_cast<std::streamsize>(elf.size()));
  if (!o) {
    std::fprintf(stderr, "cannot write %s\n", out.string().c_str());
    return 1;
  }
  return 0;
}
