// SPDX-License-Identifier: GPL-3.0-or-later
// Writes the synthetic PSP program of the end-to-end test (an ELF with absolute addresses, a module info, one export and the imports of a few
// kernel functions). It makes threads, a semaphore and delays, then computes with the Allegrex extras, the FPU and the VFPU and leaves the results
// in memory; the test compares the generated code against the interpreter and against values computed by hand. No game data.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "e2e_psp_layout.hpp"
#include "ps2recomp/psp_module.hpp"

using namespace e2e_psp;
using u32 = std::uint32_t;

namespace {

enum Reg : unsigned { zero, at, v0, v1, a0, a1, a2, a3, t0, t1, t2, t3, t4, t5, t6, t7, s0, s1, s2, s3, s4, s5, s6, s7, t8, t9, k0, k1, gp, sp, fp, ra };

struct Asm {
  u32 base;
  std::vector<u32> w;
  std::map<std::string, u32> labels;
  struct Fix { size_t at; std::string label; bool branch; };
  std::vector<Fix> fix;
  explicit Asm(u32 b) : base(b) {}
  u32 here() const { return base + 4 * static_cast<u32>(w.size()); }
  void label(const std::string& n) { labels[n] = here(); }
  void emit(u32 x) { w.push_back(x); }
  static u32 r(unsigned rs, unsigned rt, unsigned rd, unsigned sa, unsigned fn) { return (rs << 21) | (rt << 16) | (rd << 11) | (sa << 6) | fn; }
  static u32 i(unsigned op, unsigned rs, unsigned rt, int imm) { return (op << 26) | (rs << 21) | (rt << 16) | (static_cast<u32>(imm) & 0xffff); }
  void nop() { emit(0); }
  void addiu(unsigned rt, unsigned rs, int imm) { emit(i(9, rs, rt, imm)); }
  void lui(unsigned rt, unsigned imm) { emit(i(0xf, 0, rt, static_cast<int>(imm))); }
  void ori(unsigned rt, unsigned rs, unsigned imm) { emit(i(0xd, rs, rt, static_cast<int>(imm))); }
  void li(unsigned rt, u32 v) {
    if (static_cast<int>(v) >= -32768 && static_cast<int>(v) < 32768) { addiu(rt, zero, static_cast<int>(v)); return; }
    lui(rt, v >> 16);
    if (v & 0xffff) ori(rt, rt, v & 0xffff);
  }
  void move(unsigned rd, unsigned rs) { emit(r(rs, zero, rd, 0, 0x21)); }
  void addu(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x21)); }
  void mult(unsigned rs, unsigned rt) { emit(r(rs, rt, 0, 0, 0x18)); }
  void madd(unsigned rs, unsigned rt) { emit(r(rs, rt, 0, 0, 0x1c)); }
  void mflo(unsigned rd) { emit(r(0, 0, rd, 0, 0x12)); }
  void sw(unsigned rt, unsigned rs, int off) { emit(i(0x2b, rs, rt, off)); }
  void lw(unsigned rt, unsigned rs, int off) { emit(i(0x23, rs, rt, off)); }
  void sb(unsigned rt, unsigned rs, int off) { emit(i(0x28, rs, rt, off)); }
  void lwl(unsigned rt, unsigned rs, int off) { emit(i(0x22, rs, rt, off)); }
  void lwr(unsigned rt, unsigned rs, int off) { emit(i(0x26, rs, rt, off)); }
  void swl(unsigned rt, unsigned rs, int off) { emit(i(0x2a, rs, rt, off)); }
  void swr(unsigned rt, unsigned rs, int off) { emit(i(0x2e, rs, rt, off)); }
  void lwc1(unsigned ft, unsigned rs, int off) { emit(i(0x31, rs, ft, off)); }
  void swc1(unsigned ft, unsigned rs, int off) { emit(i(0x39, rs, ft, off)); }
  void mtc1(unsigned rt, unsigned fs) { emit((0x11u << 26) | (4u << 21) | (rt << 16) | (fs << 11)); }
  void fop(unsigned fn, unsigned fd, unsigned fs, unsigned ft) { emit((0x11u << 26) | (0x10u << 21) | (ft << 16) | (fs << 11) | (fd << 6) | fn); }
  void ext(unsigned rt, unsigned rs, unsigned pos, unsigned size) { emit((0x1fu << 26) | (rs << 21) | (rt << 16) | ((size - 1) << 11) | (pos << 6)); }
  void ins(unsigned rt, unsigned rs, unsigned pos, unsigned size) { emit((0x1fu << 26) | (rs << 21) | (rt << 16) | ((pos + size - 1) << 11) | (pos << 6) | 4); }
  void bshfl(unsigned fn5, unsigned rd, unsigned rt) { emit((0x1fu << 26) | (rt << 16) | (rd << 11) | (fn5 << 6) | 0x20); }
  void clz(unsigned rd, unsigned rs) { emit(r(rs, 0, rd, 0, 0x16)); }
  void rotr(unsigned rd, unsigned rt, unsigned sa) { emit((rd << 11) | (rt << 16) | (1u << 21) | (sa << 6) | 2); }
  void max(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x2c)); }
  void min(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x2d)); }
  void movz(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x0a)); }
  void movn(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x0b)); }
  void jr(unsigned rs) { emit(r(rs, 0, 0, 0, 8)); }
  void jmp(const std::string& l) { fix.push_back({w.size(), l, false}); emit(2u << 26); }
  void jal(u32 target) { emit((3u << 26) | ((target >> 2) & 0x03ffffff)); }
  void jal(const std::string& l) { fix.push_back({w.size(), l, false}); emit(3u << 26); }
  void branch(unsigned op, unsigned rs, unsigned rt, const std::string& l) { fix.push_back({w.size(), l, true}); emit(i(op, rs, rt, 0)); }
  void bgtz(unsigned rs, const std::string& l) { branch(7, rs, 0, l); }
  void beql(unsigned rs, unsigned rt, const std::string& l) { branch(0x14, rs, rt, l); }
  void bc1(unsigned cond, const std::string& l) { fix.push_back({w.size(), l, true}); emit((0x11u << 26) | (8u << 21) | (cond << 16)); }  // 0 bc1f, 1 bc1t
  void vfpu_raw(u32 raw) { emit(raw); }
  void lvq(unsigned vt, unsigned rs, int off) { emit(0xd8000000u | (rs << 21) | ((vt & 31) << 16) | (static_cast<u32>(off) & 0xfffc) | ((vt >> 5) & 1)); }
  void svq(unsigned vt, unsigned rs, int off) { emit(0xf8000000u | (rs << 21) | ((vt & 31) << 16) | (static_cast<u32>(off) & 0xfffc) | ((vt >> 5) & 1)); }
  void svs(unsigned vt, unsigned rs, int off) { emit(0xe8000000u | (rs << 21) | ((vt & 31) << 16) | (static_cast<u32>(off) & 0xfffc) | ((vt >> 5) & 3)); }
  void finish() {
    for (const Fix& f : fix) {
      const u32 a = labels.at(f.label);
      if (f.branch) w[f.at] |= static_cast<u32>((static_cast<int>(a) - static_cast<int>(base + 4 * f.at + 4)) >> 2) & 0xffff;
      else w[f.at] |= (a >> 2) & 0x03ffffff;
    }
    fix.clear();
  }
};

void put32(std::vector<std::uint8_t>& b, size_t at, u32 v) { for (int k = 0; k < 4; ++k) b[at + k] = static_cast<std::uint8_t>(v >> (8 * k)); }
void put16(std::vector<std::uint8_t>& b, size_t at, unsigned v) { b[at] = static_cast<std::uint8_t>(v); b[at + 1] = static_cast<std::uint8_t>(v >> 8); }

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  constexpr u32 kStub = 0x08806000;
  const char* imports[][2] = {{"ThreadManForUser", "sceKernelCreateSema"}, {"ThreadManForUser", "sceKernelCreateThread"},
                              {"ThreadManForUser", "sceKernelStartThread"}, {"ThreadManForUser", "sceKernelWaitSema"},
                              {"ThreadManForUser", "sceKernelSignalSema"}, {"ThreadManForUser", "sceKernelDelayThread"},
                              {"LoadExecForUser", "sceKernelExitGame"}};
  enum { CreateSema, CreateThread, StartThread, WaitSema, SignalSema, DelayThread, ExitGame };
  auto stub = [&](int k) { return kStub + 8 * static_cast<u32>(k); };
  const u32 kName = kData + 0x20, kArg = kData + 0x30, kQuad = kData + 0x40, kMat = kData + 0x50 /* 4 quads */, kVec = kData + 0x90, kUnal = kData + 0xa0;
  auto R = [&](unsigned word) { return static_cast<int>(kRes - kData) + 4 * static_cast<int>(word); };  // offset from kData (held in s2)

  auto gen = [&](u32 worker_addr) {
  Asm a(kBase);
  // ---- module_start
  a.label("start");
  a.addiu(sp, sp, -32);
  a.sw(ra, sp, 28); a.sw(s0, sp, 24); a.sw(s1, sp, 20); a.sw(s2, sp, 16);
  a.li(s2, kData);
  a.li(a0, kName); a.li(a1, 0); a.li(a2, 0); a.li(a3, 1); a.li(t0, 0);
  a.jal(stub(CreateSema)); a.nop();
  a.move(s0, v0); a.sw(v0, s2, R(0));
  a.li(a0, kName); a.lui(a1, worker_addr >> 16); a.ori(a1, a1, worker_addr & 0xffff); a.li(a2, 0x30); a.li(a3, 0x2000); a.li(t0, 0); a.li(t1, 0);
  a.jal(stub(CreateThread)); a.nop();
  a.move(s1, v0); a.sw(v0, s2, R(1));
  a.move(a0, s1); a.li(a1, 4); a.li(a2, kArg);
  a.jal(stub(StartThread)); a.nop();
  a.move(a0, s0); a.li(a1, 1); a.li(a2, 0);
  a.jal(stub(WaitSema)); a.nop();
  a.sw(v0, s2, R(2));
  a.li(a0, 5000);
  a.jal(stub(DelayThread)); a.nop();
  a.move(a0, s2);
  a.jal("unwloop"); a.nop();
  a.jal("compute"); a.nop();
  a.move(a0, s2);
  a.jal("dbltest"); a.nop();
  a.jal(stub(ExitGame)); a.nop();
  a.lw(ra, sp, 28); a.lw(s0, sp, 24); a.lw(s1, sp, 20); a.lw(s2, sp, 16);
  a.addiu(v0, zero, 0);
  a.jr(ra); a.addiu(sp, sp, 32);
  // ---- worker thread: a0 = argument length, a1 = argument pointer
  a.label("worker");
  a.addiu(sp, sp, -32);
  a.sw(ra, sp, 28); a.sw(s0, sp, 24);
  a.li(s0, kData);
  a.lw(t0, a1, 0);
  a.li(t1, 6);
  a.mult(t0, t1); a.mflo(t2); a.sw(t2, s0, R(3));
  a.sw(a0, s0, R(4));
  a.li(a0, 2000);
  a.jal(stub(DelayThread)); a.nop();
  a.lw(a0, s0, R(0)); a.li(a1, 1);
  a.jal(stub(SignalSema)); a.nop();
  a.lw(ra, sp, 28); a.lw(s0, sp, 24);
  a.addiu(v0, zero, 0);
  a.jr(ra); a.addiu(sp, sp, 32);
  // ---- compute: a leaf with its own frame
  a.label("compute");
  a.addiu(sp, sp, -16);
  a.sw(s0, sp, 12);
  a.li(s0, kData);
  a.li(t0, 0x12345678); a.ext(t1, t0, 8, 12); a.sw(t1, s0, R(8));
  a.li(t0, 0xffffffffu); a.li(t1, 5); a.ins(t0, t1, 4, 8); a.sw(t0, s0, R(9));
  a.li(t0, 0x8000); a.bshfl(0x18, t1, t0); a.sw(t1, s0, R(10));        // seh
  a.li(t0, 0x00f00000); a.clz(t1, t0); a.sw(t1, s0, R(11));
  a.li(t0, 1); a.bshfl(0x14, t1, t0); a.sw(t1, s0, R(12));             // bitrev
  a.li(t0, 3); a.li(t1, 4); a.mult(t0, t1); a.mflo(t2); a.sw(t2, s0, R(13));
  a.li(t0, 2); a.li(t1, 5); a.madd(t0, t1); a.mflo(t2); a.sw(t2, s0, R(14));
  a.li(t0, 0x11223344); a.bshfl(2, t1, t0); a.sw(t1, s0, R(15));       // wsbh
  a.rotr(t1, t0, 8); a.sw(t1, s0, R(16));
  a.li(t0, 0xfffffffbu); a.li(t1, 3); a.max(t2, t0, t1); a.sw(t2, s0, R(17)); a.min(t3, t0, t1); a.sw(t3, s0, R(18));
  a.li(t0, 7); a.li(t1, 0); a.li(t2, 99); a.movz(t2, t0, t1); a.sw(t2, s0, R(19));
  a.li(t3, 55); a.movn(t3, t0, t1); a.sw(t3, s0, R(20));
  a.li(t0, 10); a.li(t1, 0);
  a.label("loop"); a.addu(t1, t1, t0); a.addiu(t0, t0, -1); a.bgtz(t0, "loop"); a.nop();
  a.sw(t1, s0, R(21));
  a.li(t0, 0); a.li(t1, 1); a.li(t2, 1);
  a.beql(t0, t1, "skip"); a.addiu(t2, t2, 100);                       // not taken: the slot is nullified
  a.addiu(t2, t2, 10);
  a.label("skip"); a.sw(t2, s0, R(22));
  a.li(t0, 0x3fc00000); a.mtc1(t0, 1); a.li(t0, 0x40100000); a.mtc1(t0, 2);
  a.fop(0, 3, 1, 2); a.swc1(3, s0, R(23));                             // add.s
  a.fop(0x24, 4, 3, 0); a.swc1(4, s0, R(24));                          // cvt.w.s (nearest: 4)
  a.emit((0x11u << 26) | (0x10u << 21) | (2u << 16) | (1u << 11) | 0x3c);  // c.lt.s f1, f2
  a.li(t3, 0); a.bc1(1, "lt"); a.nop(); a.li(t3, 7); a.label("lt"); a.addiu(t3, t3, 1); a.sw(t3, s0, R(25));  // taken: 0 + 1
  a.li(t4, kUnal + 1);                                                 // an unaligned read of bytes 22 33 44 55 at kUnal + 1
  a.lwr(t5, t4, 0); a.lwl(t5, t4, 3); a.sw(t5, s0, R(26));
  a.li(t6, 0xaabbccddu);
  a.li(t4, kUnal + 0x10 + 1);
  a.swr(t6, t4, 0); a.swl(t6, t4, 3);
  a.lwr(t7, t4, 0); a.lwl(t7, t4, 3); a.sw(t7, s0, R(27));
  // VFPU
  a.li(t0, kQuad); a.lvq(0, t0, 0);                                    // C000 = (1, 2, 3, 4)
  a.vfpu_raw(0x60008081);                                              // vadd.q C010, C000, C000
  a.svq(1, s0, R(32));
  a.vfpu_raw(0x64808084);                                              // vdot.q S100, C000, C000
  a.svs(0x04, s0, R(36));
  a.li(t0, kMat);
  a.lvq(4, t0, 0); a.lvq(5, t0, 16); a.lvq(6, t0, 32); a.lvq(7, t0, 48);
  a.li(t0, kVec); a.lvq(8, t0, 0);
  a.vfpu_raw(0xf188a48c);                                              // vtfm4.q C300, E100, C200
  a.svq(12, s0, R(40));
  a.lw(s0, sp, 12);
  a.jr(ra); a.addiu(sp, sp, 16);
  // ---- double return: a patch hook that makes its caller's epilogue run twice. F's epilogue `jr ra` goes to its own epilogue again (the ra
  // slot it reads holds the return address of the first call); the second pass restores everything. Generated code must follow that `ra`.
  a.label("dbltest");  // a0 = data
  a.addiu(sp, sp, -16);
  a.sw(ra, sp, 12); a.sw(s0, sp, 8); a.sw(s1, sp, 4);
  a.move(s1, a0); a.li(s0, 0x1234); a.move(t9, sp);
  a.jal("dbl_f"); a.nop();
  a.emit(Asm::r(sp, t9, t8, 0, 0x23));  // subu t8, sp, t9
  a.sw(s0, s1, R(28)); a.sw(t8, s1, R(29));
  a.lw(ra, sp, 12); a.lw(s0, sp, 8); a.lw(s1, sp, 4);
  a.jr(ra); a.addiu(sp, sp, 16);
  a.label("dbl_f");
  a.addiu(sp, sp, -16); a.sw(ra, sp, 12); a.sw(s0, sp, 4);
  a.li(s0, 0x77);
  a.jal("dbl_h"); a.nop();
  a.label("dbl_f_epilogue");
  a.lw(ra, sp, 12); a.lw(s0, sp, 4);
  a.jr(ra); a.addiu(sp, sp, 16);
  a.label("dbl_h");
  a.addiu(sp, sp, -16); a.sw(ra, sp, 12); a.li(t0, 0xdead); a.sw(t0, sp, 4);
  a.lw(ra, sp, 12);
  a.jmp("dbl_p"); a.addiu(sp, sp, 16);
  a.label("dbl_p");
  a.addiu(sp, sp, -16); a.sw(ra, sp, 12);
  a.lw(ra, sp, 12);
  a.jr(ra); a.nop();
  // ---- a callee that returns into the middle of its caller: unw_f's `jr ra` skips one instruction of unwtest, whose epilogue then runs (once) and
  // returns to its caller. The host frame of unwtest must continue there and return: done 100000 times, a host frame left behind each time
  // would overflow the host stack.
  a.label("unwloop");  // a0 = data
  a.addiu(sp, sp, -16); a.sw(ra, sp, 12); a.sw(s3, sp, 8); a.sw(s4, sp, 4);
  a.move(s4, a0); a.li(s3, 100000);
  a.label("unwloop_next");
  a.move(a0, s4);
  a.jal("unwtest"); a.nop();
  a.addiu(s3, s3, -1);
  a.branch(5, s3, zero, "unwloop_next"); a.nop();
  a.lw(ra, sp, 12); a.lw(s3, sp, 8); a.lw(s4, sp, 4);
  a.jr(ra); a.addiu(sp, sp, 16);
  a.label("unwtest");  // a0 = data
  a.addiu(sp, sp, -16); a.sw(ra, sp, 12); a.sw(s1, sp, 8);
  a.move(s1, a0); a.li(t0, 0x77); a.sw(t0, s1, R(30));
  a.jal("unw_f"); a.nop();
  a.sw(zero, s1, R(30));
  a.label("unw_m_epilogue");
  a.lw(t0, s1, R(31)); a.addiu(t0, t0, 1); a.sw(t0, s1, R(31));  // counts the epilogue runs
  a.lw(ra, sp, 12); a.lw(s1, sp, 8);
  a.jr(ra); a.addiu(sp, sp, 16);
  a.label("unw_f");
  a.addiu(ra, ra, 4);
  a.jr(ra); a.nop();
  a.finish();
  return a;
  };
  const Asm first = gen(0);
  const Asm a = gen(first.labels.at("worker"));

  // ---- the data segment
  std::vector<std::uint8_t> seg(0x3000, 0);
  for (size_t k = 0; k < a.w.size(); ++k) put32(seg, 4 * k, a.w[k]);
  const u32 off = kData - kBase;
  std::memcpy(&seg[off + 0x20], "e2e", 4);
  put32(seg, off + 0x30, 7);
  const float quad[4] = {1, 2, 3, 4};
  std::memcpy(&seg[off + 0x40], quad, 16);
  const float mat[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 10, 20, 30, 1};
  std::memcpy(&seg[off + 0x50], mat, 64);
  const float vec[4] = {1, 2, 3, 1};
  std::memcpy(&seg[off + 0x90], vec, 16);
  const std::uint8_t unal[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
  std::memcpy(&seg[off + 0xa0], unal, 8);
  // module info at kData + 0x400, exports at +0x440 (resident table +0x460), imports at +0x480
  const u32 mi = kData + 0x400, ent = kData + 0x440, resident = kData + 0x460, stubs = kData + 0x480, names = kData + 0x600, nids = kData + 0x700;
  auto at = [&](u32 addr) { return static_cast<size_t>(addr - kBase); };
  put16(seg, at(mi), 0); seg[at(mi) + 2] = 1; seg[at(mi) + 3] = 1;
  std::memcpy(&seg[at(mi) + 4], "E2E", 3);
  put32(seg, at(mi) + 0x20, 0);
  put32(seg, at(mi) + 0x24, ent); put32(seg, at(mi) + 0x28, ent + 16);
  put32(seg, at(mi) + 0x2c, stubs); put32(seg, at(mi) + 0x30, stubs + 40);  // two import entries
  // export entry: syslib, 3 functions: module_start, worker, compute
  put32(seg, at(ent), 0); put16(seg, at(ent) + 4, 0); put16(seg, at(ent) + 6, 0x8000);
  seg[at(ent) + 8] = 4; seg[at(ent) + 9] = 0; put16(seg, at(ent) + 10, 3); put32(seg, at(ent) + 12, resident);
  put32(seg, at(resident), 0xD632ACDBu); put32(seg, at(resident) + 4, 0x12345678u); put32(seg, at(resident) + 8, 0x12345679u);
  put32(seg, at(resident) + 12, a.labels.at("start")); put32(seg, at(resident) + 16, a.labels.at("worker")); put32(seg, at(resident) + 20, a.labels.at("compute"));
  // imports: ThreadManForUser (6), LoadExecForUser (1)
  u32 name_at = names, nid_at = nids;
  const char* libs[2] = {"ThreadManForUser", "LoadExecForUser"};
  const unsigned counts[2] = {6, 1};
  unsigned idx = 0;
  for (int l = 0; l < 2; ++l) {
    const u32 e = stubs + 20 * static_cast<u32>(l);
    std::memcpy(&seg[at(name_at)], libs[l], std::strlen(libs[l]) + 1);
    put32(seg, at(e), name_at);
    put16(seg, at(e) + 4, 0x11); put16(seg, at(e) + 6, 0x4001);
    seg[at(e) + 8] = 5; seg[at(e) + 9] = 0; put16(seg, at(e) + 10, counts[l]);
    put32(seg, at(e) + 12, nid_at); put32(seg, at(e) + 16, stub(static_cast<int>(idx)));
    for (unsigned k = 0; k < counts[l]; ++k, ++idx) {
      put32(seg, at(nid_at) + 4 * k, ps2recomp::psp_nid_of(imports[idx][1]));
      put32(seg, at(stub(static_cast<int>(idx))), 0x03e00008);  // jr ra
    }
    name_at += 32;
    nid_at += 4 * counts[l];
  }
  // ELF header and one program header
  std::vector<std::uint8_t> elf(0x100, 0);
  std::memcpy(elf.data(), "\x7f" "ELF\1\1\1", 7);
  put16(elf, 16, 2); put16(elf, 18, 8); put32(elf, 20, 1); put32(elf, 24, kBase); put32(elf, 28, 52); put32(elf, 36, 0x10a23001);
  put16(elf, 40, 52); put16(elf, 42, 32); put16(elf, 44, 1);
  put32(elf, 52, 1); put32(elf, 56, 0x100); put32(elf, 60, kBase); put32(elf, 64, mi); put32(elf, 68, static_cast<u32>(seg.size())); put32(elf, 72, static_cast<u32>(seg.size()));
  put32(elf, 76, 7); put32(elf, 80, 0x10);
  elf.insert(elf.end(), seg.begin(), seg.end());
  std::ofstream(argv[1], std::ios::binary).write(reinterpret_cast<const char*>(elf.data()), static_cast<std::streamsize>(elf.size()));
  return 0;
}
