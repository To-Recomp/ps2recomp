// VU1 microprogram cases: arithmetic, I register, Q/P units, integer ops and branches.
#pragma once
#include "vu1_asm.hpp"

namespace t {

inline void load_vf(Prog& p, u32 vf, u32 q) { p.add(UNOP, LQ(XYZW, vf, 0, static_cast<int>(q))); }
inline void store(Prog& p, u32 vf, u32 q, u32 dest = XYZW) { p.add(UNOP, SQ(dest, vf, 0, static_cast<int>(q))); }

inline void test_arith() {
  Rig r;
  r.wrf(0, 1, 2, 3, 4);
  r.wrf(1, 10, 20, 30, 40);
  r.wrf(4, 7, 7, 7, 7);
  r.wrf(5, 1, 2, 3, 9);
  r.wrf(6, 4, 5, 6, 9);
  Prog p;
  load_vf(p, 1, 0); load_vf(p, 2, 1); load_vf(p, 3, 4); load_vf(p, 4, 4); load_vf(p, 5, 4);
  load_vf(p, 20, 5); load_vf(p, 21, 6);
  p.add(U(0x28, XYZ, 2, 1, 3), LNOP);        // ADD.xyz vf3 = vf1 + vf2
  p.add(U(0x18, Y | W, 2, 1, 4), LNOP);      // MULx.yw vf4 = vf1 * vf2.x
  p.add(U(0x07, X | Z, 1, 2, 5), LNOP);      // SUBw.xz vf5 = vf2 - vf1.w
  p.add(US(24, XYZW, 2, 1), LNOP);           // MULAx ACC = vf1 * vf2.x
  p.add(US(9, XYZW, 2, 1), LNOP);            // MADDAy ACC += vf1 * vf2.y
  p.add(U(0x0A, XYZW, 2, 1, 6), LNOP);       // MADDz vf6 = ACC + vf1 * vf2.z
  p.add(US(46, XYZ, 21, 20), LNOP);          // OPMULA with a = vf20, b = vf21
  p.add(U(0x2E, XYZ, 20, 21, 8), LNOP);      // OPMSUB vf8 = a x b
  store(p, 3, 8); store(p, 4, 9); store(p, 5, 10); store(p, 6, 11); store(p, 8, 12);
  p.end();
  r.run(p);
  CHECK_F(r.rd(8, 0), 11); CHECK_F(r.rd(8, 1), 22); CHECK_F(r.rd(8, 2), 33); CHECK_F(r.rd(8, 3), 7);
  CHECK_F(r.rd(9, 0), 7); CHECK_F(r.rd(9, 1), 20); CHECK_F(r.rd(9, 2), 7); CHECK_F(r.rd(9, 3), 40);
  CHECK_F(r.rd(10, 0), 6); CHECK_F(r.rd(10, 1), 7); CHECK_F(r.rd(10, 2), 26); CHECK_F(r.rd(10, 3), 7);
  CHECK_F(r.rd(11, 0), 60); CHECK_F(r.rd(11, 1), 120); CHECK_F(r.rd(11, 2), 180); CHECK_F(r.rd(11, 3), 240);
  CHECK_F(r.rd(12, 0), -3); CHECK_F(r.rd(12, 1), 6); CHECK_F(r.rd(12, 2), -3); CHECK_F(r.rd(12, 3), 0);
}

// LOI (the upper instruction of the same pair still sees the old I), MAXi/MINIi, ABS, MOVE/MR32, vf0 is constant, a lower op in the
// same pair reads the pre-pair registers.
inline void test_misc_upper() {
  Rig r;
  r.wrf(0, 1, -2, 3, -4);
  Prog p;
  load_vf(p, 1, 0);
  p.add(U(0x22, XYZW, 0, 1, 2), fb(0.5f), kI);   // ADDi vf2 = vf1 + I (the old I, 0), LOI 0.5 in the same pair
  p.add(U(0x22, XYZW, 0, 1, 8), LNOP);           // ADDi vf8 = vf1 + I (now 0.5)
  p.add(U(0x1D, XYZW, 0, 1, 3), LNOP);           // MAXi vf3
  p.add(U(0x1F, XYZW, 0, 1, 4), LNOP);           // MINIi vf4
  p.add(US(29, XYZW, 5, 1), LNOP);               // ABS vf5 = |vf1|
  p.add(U(0x28, XYZW, 1, 1, 0), LNOP);           // ADD vf0 = vf1 + vf1: ignored
  p.add(U(0x28, XYZW, 1, 1, 6), L2(48, XYZW, 1, 5));  // ADD vf6 = vf1 + vf1 while MOVE vf1 <- vf5: the ADD reads the old vf1
  p.add(UNOP, L2(49, XYZW, 7, 6));               // MR32 vf7 = (vf6.y, z, w, x)
  store(p, 8, 16); store(p, 2, 8); store(p, 3, 9); store(p, 4, 10); store(p, 5, 11); store(p, 0, 12); store(p, 6, 13); store(p, 1, 14); store(p, 7, 15);
  p.end();
  r.run(p);
  CHECK_F(r.rd(8, 0), 1); CHECK_F(r.rd(8, 1), -2); CHECK_F(r.rd(8, 2), 3); CHECK_F(r.rd(8, 3), -4);
  CHECK_F(r.rd(16, 0), 1.5); CHECK_F(r.rd(16, 1), -1.5); CHECK_F(r.rd(16, 2), 3.5); CHECK_F(r.rd(16, 3), -3.5);
  CHECK_F(r.rd(9, 0), 1); CHECK_F(r.rd(9, 1), 0.5); CHECK_F(r.rd(9, 2), 3); CHECK_F(r.rd(9, 3), 0.5);
  CHECK_F(r.rd(10, 0), 0.5); CHECK_F(r.rd(10, 1), -2); CHECK_F(r.rd(10, 2), 0.5); CHECK_F(r.rd(10, 3), -4);
  CHECK_F(r.rd(11, 0), 1); CHECK_F(r.rd(11, 1), 2); CHECK_F(r.rd(11, 2), 3); CHECK_F(r.rd(11, 3), 4);
  CHECK_F(r.rd(12, 0), 0); CHECK_F(r.rd(12, 1), 0); CHECK_F(r.rd(12, 2), 0); CHECK_F(r.rd(12, 3), 1);
  CHECK_F(r.rd(13, 0), 2); CHECK_F(r.rd(13, 1), -4); CHECK_F(r.rd(13, 2), 6); CHECK_F(r.rd(13, 3), -8);
  CHECK_F(r.rd(14, 0), 1); CHECK_F(r.rd(14, 1), 2); CHECK_F(r.rd(14, 2), 3); CHECK_F(r.rd(14, 3), 4);
  CHECK_F(r.rd(15, 0), -4); CHECK_F(r.rd(15, 1), 6); CHECK_F(r.rd(15, 2), -8); CHECK_F(r.rd(15, 3), 2);
}

inline void test_qp() {
  Rig r;
  r.wrf(0, 1, 2, 3, 4);
  r.wrf(1, 10, 20, 30, 40);
  r.wrf(2, 3, 4, 0, 16);
  Prog p;
  load_vf(p, 1, 0); load_vf(p, 2, 1); load_vf(p, 9, 2);   // 0..2
  p.add(UNOP, L2(56, SF(3, 3), 1, 2));            // 3: DIV Q = vf2.w / vf1.w = 10
  p.nops(5);                                       // 4..8
  p.add(U(0x20, XYZW, 0, 1, 3), LNOP);             // 9: 6 cycles after DIV, ADDq still sees the old Q = 0
  p.add(U(0x20, XYZW, 0, 1, 4), LNOP);             // 10: 7 cycles after, sees Q = 10
  p.add(UNOP, L2(57, SF(0, 3), 1, 0));             // SQRT Q = sqrt(vf1.w) = 2
  p.add(UNOP, L2(59, 0, 0, 0));                    // WAITQ
  p.add(U(0x20, XYZW, 0, 1, 5), LNOP);             // vf5 = vf1 + 2
  p.add(UNOP, L2(58, SF(3, 3), 1, 2));             // RSQRT Q = vf2.w / sqrt(vf1.w) = 20
  p.add(UNOP, L2(59, 0, 0, 0));
  p.add(U(0x1C, XYZW, 0, 1, 6), LNOP);             // MULq vf6 = vf1 * Q
  p.add(UNOP, L2(112, 0, 0, 9));                   // ESADD P = 3*3 + 4*4 + 0 = 25
  p.add(UNOP, L2(100, XYZW, 10, 0));               // MFP before the EFU latency: old P = 0
  p.add(UNOP, L2(123, 0, 0, 0));                   // WAITP
  p.add(UNOP, L2(100, XYZW, 11, 0));               // MFP: 25
  p.add(UNOP, L2(114, 0, 0, 9));                   // ELENG P = 5
  p.add(UNOP, L2(123, 0, 0, 0));
  p.add(UNOP, L2(100, XYZW, 12, 0));
  p.add(UNOP, L2(118, 0, 0, 9));                   // ESUM P = 3 + 4 + 0 + 16 = 23
  p.add(UNOP, L2(123, 0, 0, 0));
  p.add(UNOP, L2(100, XYZW, 13, 0));
  p.add(UNOP, L2(122, SF(1, 0), 0, 9));            // ERCPR P = 1 / vf9.y = 0.25
  p.add(UNOP, L2(123, 0, 0, 0));
  p.add(UNOP, L2(100, XYZW, 14, 0));
  for (u32 k = 0; k < 4; ++k) store(p, 3 + k, 8 + k);
  store(p, 10, 15); store(p, 11, 16); store(p, 12, 17); store(p, 13, 18); store(p, 14, 19);
  p.end();
  r.run(p);
  CHECK_F(r.rd(8, 0), 1); CHECK_F(r.rd(8, 3), 4);
  CHECK_F(r.rd(9, 0), 11); CHECK_F(r.rd(9, 3), 14);
  CHECK_F(r.rd(10, 0), 3); CHECK_F(r.rd(10, 2), 5);
  CHECK_F(r.rd(11, 0), 20); CHECK_F(r.rd(11, 3), 80);
  CHECK_F(r.rd(15, 0), 0);
  CHECK_F(r.rd(16, 0), 25); CHECK_F(r.rd(16, 3), 25);
  CHECK_F(r.rd(17, 1), 5);
  CHECK_F(r.rd(18, 2), 23);
  CHECK_F(r.rd(19, 0), 0.25);
}

// Division by zero sets the D flag (I for 0/0, which replaces D); the result is +-Fmax.
inline void test_div_flags() {
  Rig r;
  r.wrf(0, 1, 0, -1, 0);
  Prog p;
  load_vf(p, 1, 0);
  p.add(UNOP, L2(56, SF(0, 1), 1, 1));            // DIV Q = vf1.x / vf1.y = 1 / 0
  p.add(UNOP, L2(59, 0, 0, 0));
  p.add(UNOP, FLAG12(0x16, 1, 0xFFF));            // FSAND vi1 = status & 0xFFF
  p.add(UNOP, L2(56, SF(1, 1), 1, 1));            // DIV Q = 0 / 0: I flag
  p.add(UNOP, L2(59, 0, 0, 0));
  p.add(UNOP, FLAG12(0x16, 2, 0xFFF));
  p.add(UNOP, L2(56, SF(2, 1), 1, 1));            // DIV Q = -1 / 0: -Fmax
  p.add(UNOP, L2(59, 0, 0, 0));
  p.add(U(0x20, XYZW, 0, 0, 3), LNOP);            // vf3 = vf0 + Q
  p.add(UNOP, ISW(X, 1, 0, 8)); p.add(UNOP, ISW(X, 2, 0, 9));
  store(p, 3, 10);
  p.end();
  r.run(p);
  CHECK_EQ(r.rd(8, 0), 0x20 | 0x800);
  CHECK_EQ(r.rd(9, 0), 0x10 | 0x400 | 0x800);
  CHECK_EQ(r.rd(10, 0), 0xFF7FFFFFu);
}

inline void test_branches() {
  Rig r;
  Prog p;
  p.add(UNOP, IADDIU(2, 0, 5));                       // 0
  p.add(UNOP, L2f(0x32, 1, 1, 1));                    // 1 loop: IADDI vi1 = vi1 + 1
  p.add(UNOP, L2f(0x30, 1, 3, 3));                    // 2 IADD vi3 = vi3 + vi1
  p.add(UNOP, BR(0x29, 2, 1, 1 - 4));                 // 3 IBNE vi1, vi2 -> 1
  p.add(UNOP, IADDIU(4, 4, 100));                     // 4 delay slot, runs on every iteration
  p.add(UNOP, ISW(X, 3, 0, 0)); p.add(UNOP, ISW(Y, 4, 0, 0)); p.add(UNOP, ISW(Z, 1, 0, 0));  // 5..7
  p.add(UNOP, BR(0x20, 0, 0, 11 - 9));                // 8 B -> 11
  p.add(UNOP, IADDIU(5, 0, 1));                       // 9 delay slot: executes
  p.add(UNOP, IADDIU(5, 0, 99));                      // 10 skipped
  p.add(UNOP, ISW(X, 5, 0, 1));                       // 11
  p.add(UNOP, BR(0x20, 0, 0, 14 - 13));               // 12 B -> 14
  p.add(UNOP, BR(0x20, 0, 0, 16 - 14));               // 13 B -> 16, sitting in the delay slot of 12
  p.add(UNOP, IADDIU(6, 6, 1));                       // 14 runs once, as the delay slot of the second branch
  p.add(UNOP, IADDIU(6, 6, 10));                      // 15 never runs
  p.add(UNOP, ISW(X, 6, 0, 2), kE);                   // 16
  p.add(UNOP, ISW(Y, 6, 0, 2));                       // 17 delay slot of the E bit: runs
  p.add(UNOP, ISW(Z, 6, 0, 2));                       // 18 never runs
  r.run(p);
  CHECK_EQ(r.rd(0, 0), 15); CHECK_EQ(r.rd(0, 1), 500); CHECK_EQ(r.rd(0, 2), 5);
  CHECK_EQ(r.rd(1, 0), 1);
  CHECK_EQ(r.rd(2, 0), 1); CHECK_EQ(r.rd(2, 1), 1); CHECK_EQ(r.rd(2, 2), 0);
}

// BAL/JR, JALR, IBEQ/IBLTZ/IBGTZ/IBLEZ/IBGEZ taken and not taken.
inline void test_calls() {
  Rig r;
  Prog p;
  p.add(UNOP, BR(0x21, 1, 0, 5 - 1));                 // 0 BAL vi1 -> 5; vi1 = 2
  p.add(UNOP, LNOP);                                  // 1 delay slot
  p.add(UNOP, ISW(X, 1, 0, 0));                       // 2 return point: store link (2)
  p.add(UNOP, IADDIU(2, 0, 9));                       // 3
  p.add(UNOP, BR(0x20, 0, 0, 12 - 5));                // 4 B -> 12
  p.add(UNOP, IADDIU(3, 0, 7));                       // 5 subroutine (also the delay slot of 4 on the way)
  p.add(UNOP, BR(0x24, 0, 1, 0));                     // 6 JR vi1 -> 2
  p.add(UNOP, LNOP);                                  // 7
  for (int i = 8; i < 12; ++i) p.add(UNOP, LNOP);     // 8..11
  p.add(UNOP, IADDIU(4, 0, 0));                       // 12
  p.add(UNOP, ISW(X, 3, 0, 1));                       // 13: vi3 = 7
  p.add(UNOP, IADDIU(5, 0, 0xFFFF & 0x7FFF));         // 14
  p.add(UNOP, L2f(0x32, 5, 5, 0x1F));                 // 15 IADDI vi5 += -1 -> 0x7FFE
  // vi6 = -1 (0xFFFF): IADDIU 0 then IADDI -1
  p.add(UNOP, L2f(0x32, 6, 0, 0x1F));                 // 16 vi6 = -1
  p.add(UNOP, LNOP);                                  // 17 (a branch reads a VI written by the instruction right before it as it was before: see test_branch_vi_delay)
  p.add(UNOP, BR(0x2C, 0, 6, 2));                     // 18 IBLTZ vi6 -> 21 (taken)
  p.add(UNOP, IADDIU(7, 7, 1));                       // 19 delay slot: runs
  p.add(UNOP, IADDIU(7, 7, 100));                     // 20 skipped
  p.add(UNOP, BR(0x2D, 0, 6, 1));                     // 21 IBGTZ vi6 (not taken)
  p.add(UNOP, IADDIU(7, 7, 10));                      // 22 delay slot: runs
  p.add(UNOP, BR(0x2F, 0, 6, 1));                     // 23 IBGEZ vi6 (not taken)
  p.add(UNOP, IADDIU(7, 7, 20));                      // 23
  p.add(UNOP, BR(0x2E, 0, 6, 2));                     // 25 IBLEZ vi6 -> 27 (taken)
  p.add(UNOP, IADDIU(7, 7, 40));                      // 26 delay slot: runs
  p.add(UNOP, IADDIU(7, 7, 1000));                    // 27 skipped
  p.add(UNOP, BR(0x28, 4, 0, 2));                     // 28 IBEQ vi4, vi0 (both 0) -> 30
  p.add(UNOP, IADDIU(8, 8, 1));                       // 29 delay slot
  p.add(UNOP, IADDIU(8, 8, 50));                      // 30 skipped
  p.add(UNOP, ISW(X, 7, 0, 2), kE);                   // 30
  p.add(UNOP, ISW(X, 8, 0, 3));                       // 32 delay slot of E
  r.run(p);
  CHECK_EQ(r.rd(0, 0), 2);
  CHECK_EQ(r.rd(1, 0), 7);
  CHECK_EQ(r.rd(2, 0), 1 + 10 + 20 + 40);
  CHECK_EQ(r.rd(3, 0), 1);
}

// Integer arithmetic, ILW/ISW lanes, ILWR/ISWR, MTIR/MFIR.
inline void test_integer_ops() {
  Rig r;
  r.wr(0, 0x12345678, 0xFFFF8001, 3, 4);
  r.wr(4, 0, 0, 0x1234, 0);
  Prog p;
  load_vf(p, 1, 0);
  p.add(UNOP, IADDIU(1, 0, 0x7FFF));                  // vi1 = 0x7FFF (15-bit zero-extended immediate)
  p.add(UNOP, IADDIU(2, 0, 10));
  p.add(UNOP, L2f(0x30, 2, 1, 3));                    // IADD vi3 = 0x8009
  p.add(UNOP, L2f(0x31, 2, 1, 4));                    // ISUB vi4 = 0x7FF5
  p.add(UNOP, L2f(0x34, 2, 1, 5));                    // IAND vi5 = 10
  p.add(UNOP, L2f(0x35, 2, 1, 6));                    // IOR vi6 = 0x7FFF
  p.add(UNOP, (0x09u << 25) | (7u << 16) | (2u << 11) | 3);  // ISUBIU vi7 = vi2 - 3 = 7
  p.add(UNOP, ILW(Y, 8, 0, 0));                       // vi8 = 0x8001
  p.add(UNOP, L2(61, XYZW, 9, 8));                    // MFIR vf9 = sign-extended vi8
  p.add(UNOP, L2(60, SF(0, 0), 10, 1));               // MTIR vi10 = low 16 bits of vf1.x = 0x5678
  p.add(UNOP, IADDIU(12, 0, 4));
  p.add(UNOP, L2(62, Z, 13, 12));                     // ILWR.z vi13 = q4.z = 0x1234
  p.add(UNOP, IADDIU(14, 0, 3));
  p.add(UNOP, L2(63, XYZW, 14, 12));                  // ISWR.xyzw q4 = vi14 = 3 in every lane
  store(p, 9, 8);
  p.add(UNOP, ISW(X, 3, 0, 9)); p.add(UNOP, ISW(Y, 4, 0, 9)); p.add(UNOP, ISW(Z, 5, 0, 9)); p.add(UNOP, ISW(W, 6, 0, 9));
  p.add(UNOP, ISW(X, 7, 0, 10)); p.add(UNOP, ISW(Y, 8, 0, 10)); p.add(UNOP, ISW(Z, 10, 0, 10)); p.add(UNOP, ISW(W, 13, 0, 10));
  p.end();
  r.run(p);
  CHECK_EQ(r.rd(9, 0), 0x8009); CHECK_EQ(r.rd(9, 1), 0x7FF5); CHECK_EQ(r.rd(9, 2), 10); CHECK_EQ(r.rd(9, 3), 0x7FFF);
  CHECK_EQ(r.rd(10, 0), 7); CHECK_EQ(r.rd(10, 1), 0x8001); CHECK_EQ(r.rd(10, 2), 0x5678); CHECK_EQ(r.rd(10, 3), 0x1234);
  for (int k = 0; k < 4; ++k) CHECK_EQ(r.rd(8, k), 0xFFFF8001u);
  for (int k = 0; k < 4; ++k) CHECK_EQ(r.rd(4, k), 3);
}

}  // namespace t
