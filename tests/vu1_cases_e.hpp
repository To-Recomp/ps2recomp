// VU1 micro-mode timing (the model of PCSX2's VU interpreter): register interlocks per lane, load latency, accumulator forwarding,
// Q/status/P timing, branch VI delay, ILW latency for branches, a pair that writes one register twice. A DIV started at cycle c0
// delivers Q to instructions issued at c0 + 7 or later, so two ADDq probes at c0 + 6 and c0 + 7 (old Q = 0, new Q = 3) pin the
// cycle at which the instructions before them issued, to the cycle.
#pragma once
#include "vu1_cases_d.hpp"

namespace t {
namespace e {

inline u32 ADDQ(u32 fd) { return U(0x20, XYZW, 0, 0, fd); }  // vf[fd] = vf0 + Q: x is Q

// vf1 = (4, ., ., 3), vf2 = (9, ., ., .), vf5 = (1, 1, 1, 1): loaded and settled; ends with DIV Q = vf2.x / vf1.w = 3 issued at "c0".
inline void prelude(Rig& r, Prog& p) {
  r.wrf(0, 4, 0, 0, 3);
  r.wrf(1, 9, 0, 0, 0);
  r.wrf(2, 1, 1, 1, 1);
  load_vf(p, 1, 0); load_vf(p, 2, 1); load_vf(p, 5, 2);
  p.nops(4);
  p.add(UNOP, L2(56, SF(0, 3), 1, 2));  // c0: DIV
}

inline void probes(Prog& p) {  // ADDq into vf6 and vf7, stored at quadwords 20 and 21 (x lanes)
  p.add(ADDQ(6), LNOP);
  p.add(ADDQ(7), LNOP);
  store(p, 6, 20, X);
  store(p, 7, 21, X);
}

}  // namespace e

// ADDx writes vf3.x at c1 (readable at c5). A reader of vf3.y issues at c2 without waiting (the old model waited for the whole
// register); a reader of vf3.x waits for c5.
inline void test_lane_interlock() {
  for (int reads_x = 0; reads_x < 2; ++reads_x) {
    Rig r;
    Prog p;
    e::prelude(r, p);                                                // c0
    p.add(U(0x00, X, 5, 5, 3), LNOP);                                // c1: ADDx vf3.x = vf5.x + vf5.x
    p.add(U(0x28, reads_x ? X : Y, 3, 3, 4), LNOP);                  // c2, or c5 after the stall
    if (!reads_x) p.nops(3);                                         // c3..c5
    e::probes(p);                                                    // c6 and c7 either way
    p.end();
    r.run(p);
    CHECK_F(r.rd(20, 0), 0);
    CHECK_F(r.rd(21, 0), 3);
  }
}

// The accumulator is forwarded inside the FMAC: MULA, MADDA, MADD issue in consecutive cycles (c1..c3), then one NOP, probes at c5 and c6.
// With a 4 cycle stall on ACC they would issue at c1, c5, c9. Also checks the product: ACC = vf5 * vf5.x + vf5 * vf5.y (+ vf5 * vf5.z).
inline void test_accumulator_forwarding() {
  Rig r;
  Prog p;
  e::prelude(r, p);                                                  // c0
  p.add(US(24, XYZW, 5, 5), LNOP);                                   // c1: MULAx ACC = vf5 * vf5.x = 1
  p.add(US(9, XYZW, 5, 5), LNOP);                                    // c2: MADDAy ACC += vf5 * vf5.y = 2
  p.add(U(0x0A, XYZW, 5, 5, 3), LNOP);                               // c3: MADDz vf3 = ACC + vf5 * vf5.z = 3
  p.nops(2);                                                         // c4, c5
  e::probes(p);                                                      // c6, c7
  store(p, 3, 22);
  p.end();
  r.run(p);
  CHECK_F(r.rd(20, 0), 0);
  CHECK_F(r.rd(21, 0), 3);
  CHECK_F(r.rd(22, 0), 3);
}

// A load's result is readable 4 cycles later like every vf result: LQ at c1, its reader waits from c2 to c5, the probes follow at c6, c7.
inline void test_load_latency() {
  Rig r;
  r.wrf(8, 5, 6, 7, 8);
  Prog p;
  e::prelude(r, p);                                                  // c0
  p.add(UNOP, LQ(XYZW, 4, 0, 8));                                    // c1
  p.add(U(0x28, XYZW, 4, 4, 3), LNOP);                               // c2 -> c5: vf3 = vf4 + vf4
  e::probes(p);
  store(p, 3, 22);
  p.end();
  r.run(p);
  CHECK_F(r.rd(20, 0), 0);
  CHECK_F(r.rd(21, 0), 3);
  CHECK_F(r.rd(22, 0), 10); CHECK_F(r.rd(22, 3), 16);
}

// DIV's D/I status bits arrive with Q (c0 + 7), not at issue.
inline void test_div_status_with_q() {
  Rig r;
  r.wrf(0, 1, 0, 0, 0);
  Prog p;
  load_vf(p, 1, 0);
  p.nops(4);
  p.add(UNOP, L2(56, SF(0, 1), 1, 1));                               // c0: DIV Q = 1 / 0: D flag (bits 5 and 11 as in test_div_flags)
  p.nops(5);                                                         // c1..c5
  p.add(UNOP, FLAG12(0x16, 1, 0xFFF));                               // c6: FSAND: still 0
  p.add(UNOP, FLAG12(0x16, 2, 0xFFF));                               // c7: 0x820
  p.add(UNOP, ISW(X, 1, 0, 8)); p.add(UNOP, ISW(X, 2, 0, 9));
  p.end();
  r.run(p);
  CHECK_EQ(r.rd(8, 0), 0);
  CHECK_EQ(r.rd(9, 0), 0x20 | 0x800);
}

// ESADD at c0 delivers P at c11; WAITP issued at c2 is released at c10 (one cycle before P changes), the next instruction at c11
// sees the new P. RSQRT at c1 delivers Q at c14: the probes at c13 and c14 only fit if WAITP was released at c10 (the old model: c11).
inline void test_waitp_release() {
  Rig r;
  r.wrf(0, 3, 4, 0, 0);
  r.wrf(1, 1, 0, 0, 4);                                              // RSQRT Q = vf1.x / sqrt(vf1.w) = 1/2: probes differ from 0
  Prog p;
  load_vf(p, 1, 1); load_vf(p, 2, 0);
  p.nops(4);
  p.add(UNOP, L2(112, 0, 0, 2));                                     // c0: ESADD P = 9 + 16 = 25
  p.add(UNOP, L2(58, SF(0, 3), 1, 1));                               // c1: RSQRT
  p.add(UNOP, L2(123, 0, 0, 0));                                     // c2 -> c10: WAITP
  p.add(UNOP, L2(100, XYZW, 10, 0));                                 // c11: MFP (new P)
  p.add(UNOP, LNOP);                                                 // c12
  p.add(e::ADDQ(6), LNOP);                                            // c13: old Q
  p.add(e::ADDQ(7), LNOP);                                           // c14: new Q
  store(p, 6, 20, X); store(p, 7, 21, X); store(p, 10, 22);
  p.end();
  r.run(p);
  CHECK_F(r.rd(20, 0), 0);
  CHECK_F(r.rd(21, 0), 0.5);
  CHECK_F(r.rd(22, 0), 25);
}

// A branch right after an integer write to the register it tests reads the register as it was before that write; one instruction
// later, it reads the new value. A chain of writes keeps the value from before the first of them.
inline void test_branch_vi_delay() {
  // variant 0: IADDIU vi1 = 5, IBNE vi1, vi0 directly after: sees 0, not taken (vi4 = 1)
  // variant 1: a NOP in between: sees 5, taken (vi4 stays 0)
  // variant 2: IADDIU vi1 = 5, IADDIU vi1 = 6, IBNE: the chain still shows the value before the first write: not taken
  // variant 3: IADD vi1 = vi2 + vi2 = 6 right before IBEQ vi1, vi0: the old vi1 (0) equals vi0, the new one does not: taken
  for (int variant = 0; variant < 4; ++variant) {
    Rig r;
    Prog p;
    p.add(UNOP, IADDIU(2, 0, 3));                                    // 0
    p.nops(4);                                                       // 1..4: settled
    if (variant == 3) p.add(UNOP, L2f(0x30, 2, 2, 1));               // 5: IADD vi1 = vi2 + vi2 = 6
    else p.add(UNOP, IADDIU(1, 0, 5));                               // 5
    if (variant == 1) p.add(UNOP, LNOP);                             // 6
    if (variant == 2) p.add(UNOP, IADDIU(1, 1, 1));                  // 6: vi1 = 6
    p.add(UNOP, BR(variant == 3 ? 0x28 : 0x29, 0, 1, 2));            // IBNE/IBEQ vi1, vi0 -> three instructions on
    p.add(UNOP, IADDIU(3, 0, 1));                                    // delay slot: always
    p.add(UNOP, IADDIU(4, 0, 1));                                    // skipped when taken
    p.add(UNOP, ISW(X, 3, 0, 1), kE);                                // target
    p.add(UNOP, ISW(X, 4, 0, 2));
    r.run(p);
    CHECK_EQ(r.rd(1, 0), 1);                                         // the delay slot ran
    CHECK_EQ(r.rd(2, 0), variant == 1 || variant == 3 ? 0 : 1);
  }
}

// ILW's result reaches a branch 4 cycles after the load: ILW at c1, IBNE at c2 waits for c5, its delay slot issues at c6 and the branch
// target at c7 (probes of Q from a DIV at c0).
inline void test_ilw_branch_stall() {
  Rig r;
  r.wr(8, 3, 0, 0, 0);
  Prog p;
  e::prelude(r, p);                                                  // c0
  p.add(UNOP, ILW(X, 1, 0, 8));                                      // c1: vi1 = 3
  p.add(UNOP, BR(0x29, 0, 1, 2));                                    // c2 -> c5: IBNE vi1, vi0 -> past the skipped pair
  p.add(e::ADDQ(6), LNOP);                                           // c6: delay slot, old Q
  p.add(e::ADDQ(8), LNOP);                                           // skipped
  p.add(e::ADDQ(7), LNOP);                                           // c7: target, new Q
  store(p, 6, 20, X); store(p, 7, 21, X); store(p, 8, 22, X);
  p.end();
  r.run(p);
  CHECK_F(r.rd(20, 0), 0);
  CHECK_F(r.rd(21, 0), 3);
  CHECK_F(r.rd(22, 0), 0);
}

// When both halves of a pair write the same vf register the lower half is dropped, side effects included (LQI would add 1 to vi1).
inline void test_pair_writes_same_register() {
  Rig r;
  r.wrf(0, 1, 2, 3, 4);
  r.wrf(1, 10, 20, 30, 40);
  r.wrf(2, 100, 100, 100, 100);
  Prog p;
  load_vf(p, 1, 0); load_vf(p, 2, 1);
  p.nops(4);
  p.add(U(0x28, XYZW, 2, 1, 3), L2(52, XYZW, 3, 1));                 // ADD vf3 = vf1 + vf2 | LQI vf3, (vi1++): the LQI is dropped
  p.add(U(0x28, XYZW, 2, 1, 4), L2(52, XYZW, 5, 1));                 // different registers: both happen; LQI reads qword 0 (vi1 = 0)
  p.nops(4);
  p.add(UNOP, ISW(X, 1, 0, 8));
  store(p, 3, 9); store(p, 4, 10); store(p, 5, 11);
  p.end();
  r.run(p);
  CHECK_F(r.rd(9, 0), 11); CHECK_F(r.rd(9, 3), 44);
  CHECK_F(r.rd(10, 0), 11);
  CHECK_F(r.rd(11, 0), 1); CHECK_F(r.rd(11, 3), 4);
  CHECK_EQ(r.rd(8, 0), 1);                                           // vi1 incremented once, by the second pair
}

}  // namespace t
