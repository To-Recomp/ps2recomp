// VU1 microprogram cases: flags and their latency, conversions, load/store forms, R unit, XGKICK, runaway programs.
#pragma once
#include "vu1_cases_a.hpp"

namespace t {

inline u32 FCGET(u32 it) { return (0x1Cu << 25) | (it << 16); }
inline u32 FMOR(u32 it, u32 is) { return (0x1Bu << 25) | (it << 16) | (is << 11); }
inline u32 FMAND(u32 it, u32 is) { return (0x1Au << 25) | (it << 16) | (is << 11); }

inline void test_clip_flags() {
  Rig r;
  r.wrf(0, 2, -3, 1, 0);
  r.wrf(1, 0, 0, 0, 2);
  r.wrf(2, 3, 0, -9, 0);
  Prog p;
  load_vf(p, 1, 0); load_vf(p, 2, 1); load_vf(p, 3, 2);            // 0..2
  p.add(US(31, XYZW, 2, 1), LNOP);                                  // 3: CLIPw.xyz vf1, vf2: only -y (|w| = 2): bit 3
  p.add(UNOP, FCGET(1));                                            // 4: one cycle later: old flag (0)
  p.nops(2);                                                        // 5, 6
  p.add(UNOP, FCGET(2));                                            // 7: four cycles later: 8
  p.add(US(31, XYZW, 2, 3), LNOP);                                  // 8: second clip: +x (bit 0) and -z (bit 5) = 33
  p.nops(3);                                                        // 9..11
  p.add(UNOP, FCGET(3));                                            // 12: (8 << 6) | 33 = 545
  p.add(UNOP, FLAG24(0x10, 545));                                   // FCEQ -> vi1 = 1
  p.add(UNOP, ISW(X, 1, 0, 10));
  p.add(UNOP, FLAG24(0x12, 0x20));                                  // FCAND 0x20 -> 1
  p.add(UNOP, ISW(Y, 1, 0, 10));
  p.add(UNOP, FLAG24(0x12, 0x10));                                  // FCAND 0x10 -> 0
  p.add(UNOP, ISW(Z, 1, 0, 10));
  p.add(UNOP, FLAG24(0x13, 0xFFFDFE));                              // FCOR: bits 0 and 9 missing from imm, supplied by the flag -> 1
  p.add(UNOP, ISW(W, 1, 0, 10));
  p.add(UNOP, FLAG24(0x13, 0xFFEDFE));                              // FCOR: bit 12 missing -> 0
  p.add(UNOP, ISW(X, 1, 0, 11));
  p.add(UNOP, FLAG24(0x11, 0x123456));                              // FCSET
  p.add(UNOP, FCGET(1));                                            // 0x456
  p.add(UNOP, ISW(Y, 1, 0, 11));
  p.add(UNOP, ISW(X, 1, 0, 12)); p.add(UNOP, ISW(X, 2, 0, 13)); p.add(UNOP, ISW(X, 3, 0, 14));
  p.end();
  // the FCGET results of 4/7/12 were overwritten by later vi1 writes only for vi1; vi2 and vi3 keep theirs
  r.run(p);
  CHECK_EQ(r.rd(10, 0), 1); CHECK_EQ(r.rd(10, 1), 1); CHECK_EQ(r.rd(10, 2), 0); CHECK_EQ(r.rd(10, 3), 1);
  CHECK_EQ(r.rd(11, 0), 0); CHECK_EQ(r.rd(11, 1), 0x456);
  CHECK_EQ(r.rd(13, 0), 8);
  CHECK_EQ(r.rd(14, 0), 545);
}

// The first FCGET (one cycle after CLIP) must have read the old value: capture it in a register nothing else overwrites.
inline void test_clip_latency_old_value() {
  Rig r;
  r.wrf(0, 2, -3, 1, 0);
  r.wrf(1, 0, 0, 0, 2);
  Prog p;
  load_vf(p, 1, 0); load_vf(p, 2, 1);
  p.add(US(31, XYZW, 2, 1), LNOP);
  p.add(UNOP, FCGET(5));            // +1: old
  p.add(UNOP, FCGET(6));            // +2: old
  p.add(UNOP, FCGET(7));            // +3: old
  p.add(UNOP, FCGET(8));            // +4: new
  p.add(UNOP, ISW(X, 5, 0, 0)); p.add(UNOP, ISW(Y, 6, 0, 0)); p.add(UNOP, ISW(Z, 7, 0, 0)); p.add(UNOP, ISW(W, 8, 0, 0));
  p.end();
  r.run(p);
  CHECK_EQ(r.rd(0, 0), 0); CHECK_EQ(r.rd(0, 1), 0); CHECK_EQ(r.rd(0, 2), 0); CHECK_EQ(r.rd(0, 3), 8);
}

inline void test_mac_flags() {
  Rig r;
  r.wrf(0, 1, -1, bf(0x7F7FFFFF), 0);
  r.wrf(1, -1, -1, bf(0x7F7FFFFF), 0);
  Prog p;
  load_vf(p, 1, 0); load_vf(p, 2, 1);                               // 0, 1
  p.add(U(0x28, XYZW, 2, 1, 3), LNOP);                              // 2: ADD vf3 = (0, -2, Fmax (overflow), 0)
  p.add(U(0x2B, XYZW, 2, 2, 4), FMOR(1, 0));                        // 3: MAX sets no flags; FMOR sees the old MAC (0)
  p.add(UNOP, FMOR(2, 0));                                          // 4
  p.add(UNOP, FMOR(3, 0));                                          // 5
  p.add(UNOP, FMOR(4, 0));                                          // 6: 4 cycles after the ADD: 0x2049
  p.add(UNOP, FLAG12(0x16, 5, 0xFFF));                              // FSAND vi5 = status
  p.add(UNOP, IADDIU(6, 0, 0x7FFF));
  p.add(UNOP, FMAND(7, 6));                                         // vi7 = mac & 0x7FFF
  p.add(UNOP, ISW(X, 1, 0, 8)); p.add(UNOP, ISW(Y, 3, 0, 8)); p.add(UNOP, ISW(Z, 4, 0, 8)); p.add(UNOP, ISW(W, 5, 0, 8));
  p.add(UNOP, ISW(X, 7, 0, 9));
  store(p, 3, 10);
  p.end();
  r.run(p);
  // MAC: zero x (bit 3) and w (bit 0), sign y (bit 6), overflow z (bit 13)
  CHECK_EQ(r.rd(8, 0), 0); CHECK_EQ(r.rd(8, 1), 0); CHECK_EQ(r.rd(8, 2), 0x2049);
  CHECK_EQ(r.rd(8, 3), 0x2CB);   // Z|S|O plus the sticky copies
  CHECK_EQ(r.rd(9, 0), 0x2049);
  CHECK_EQ(r.rd(10, 2), 0x7F7FFFFFu);
  CHECK_EQ(r.rd(10, 1), fb(-2.0f));
}

// MAX and MINI compare with denormals flushed but return the winning operand's own bits; programs rely on it to move small integers
// (loaded as raw words) into vector registers.
inline void test_max_min_keep_bits() {
  Rig r;
  r.wr(0, 0, 0x80000000u, 0x00000003u, 0x00000003u);  // 0, -0, denormal, denormal
  r.wr(1, 0x00000003u, 0x00000003u, 0, fb(-1.0f));    // denormal, denormal, 0, -1
  Prog p;
  load_vf(p, 1, 0); load_vf(p, 2, 1);
  p.add(U(0x2B, XYZW, 2, 1, 3), LNOP);  // MAX vf3 = max(vf1, vf2)
  p.add(U(0x2F, XYZW, 2, 1, 4), LNOP);  // MINI vf4 = min(vf1, vf2)
  p.nops(4);
  store(p, 3, 8); store(p, 4, 9);
  p.end();
  r.run(p);
  // x: 0 vs denormal: not greater, so MAX returns the second operand (bits 3); MINI also returns the second
  CHECK_EQ(r.rd(8, 0), 3u); CHECK_EQ(r.rd(9, 0), 3u);
  // z: denormal vs 0: equal after flushing, the second operand (0) wins in both
  CHECK_EQ(r.rd(8, 2), 0u); CHECK_EQ(r.rd(9, 2), 0u);
  // w: denormal vs -1: MAX keeps the denormal's bits, MINI returns -1
  CHECK_EQ(r.rd(8, 3), 3u); CHECK_EQ(r.rd(9, 3), fb(-1.0f));
}

inline void test_underflow_flag() {
  Rig r;
  r.wr(0, 0x00800000, fb(1), fb(1), fb(1));
  r.wr(1, fb(0.5f), fb(1), fb(1), fb(1));
  Prog p;
  load_vf(p, 1, 0); load_vf(p, 2, 1); load_vf(p, 3, 1);
  p.add(U(0x2A, X, 2, 1, 3), LNOP);                                 // MUL.x vf3 = 2^-126 * 0.5: denormal, flushed to zero
  p.nops(3);
  p.add(UNOP, FMOR(1, 0));
  p.add(UNOP, FLAG12(0x16, 2, 0xFFF));
  p.add(UNOP, ISW(X, 1, 0, 8)); p.add(UNOP, ISW(Y, 2, 0, 8));
  store(p, 3, 9);
  p.end();
  r.run(p);
  CHECK_EQ(r.rd(8, 0), 0x808);   // zero x (bit 3), underflow x (bit 11)
  CHECK_EQ(r.rd(8, 1), 0x145);   // Z|U and sticky
  CHECK_EQ(r.rd(9, 0), 0);
  CHECK_EQ(r.rd(9, 1), fb(1.0f));
}

inline void test_convert() {
  Rig r;
  r.wrf(0, 1.5f, -2.5f, 100.25f, 0.5f);
  r.wrf(1, 3e9f, -3e9f, 1e-3f, 0);
  r.wr(2, 3, static_cast<u32>(-4), 0, 100000);
  r.wr(3, 16, static_cast<u32>(-32), 8, 24);
  r.wr(4, 4096, static_cast<u32>(-8192), 2048, 6144);
  r.wr(5, 32768, static_cast<u32>(-65536), 16384, 49152);
  Prog p;
  for (u32 k = 0; k < 6; ++k) load_vf(p, 1 + k, k);
  p.add(US(20, XYZW, 10, 1), LNOP); p.add(US(21, XYZW, 11, 1), LNOP);
  p.add(US(22, XYZW, 12, 1), LNOP); p.add(US(23, XYZW, 13, 1), LNOP);
  p.add(US(20, XYZW, 14, 2), LNOP);
  p.add(US(16, XYZW, 15, 3), LNOP); p.add(US(17, XYZW, 16, 4), LNOP); p.add(US(18, XYZW, 17, 5), LNOP); p.add(US(19, XYZW, 18, 6), LNOP);
  for (u32 k = 0; k < 9; ++k) store(p, 10 + k, 16 + k);
  p.end();
  r.run(p);
  CHECK_EQ(r.rd(16, 0), 1); CHECK_EQ(r.rd(16, 1), static_cast<u32>(-2)); CHECK_EQ(r.rd(16, 2), 100); CHECK_EQ(r.rd(16, 3), 0);
  CHECK_EQ(r.rd(17, 0), 24); CHECK_EQ(r.rd(17, 1), static_cast<u32>(-40)); CHECK_EQ(r.rd(17, 2), 1604); CHECK_EQ(r.rd(17, 3), 8);
  CHECK_EQ(r.rd(18, 0), 6144); CHECK_EQ(r.rd(18, 1), static_cast<u32>(-10240)); CHECK_EQ(r.rd(18, 2), 410624); CHECK_EQ(r.rd(18, 3), 2048);
  CHECK_EQ(r.rd(19, 0), 49152); CHECK_EQ(r.rd(19, 1), static_cast<u32>(-81920)); CHECK_EQ(r.rd(19, 2), 3284992); CHECK_EQ(r.rd(19, 3), 16384);
  CHECK_EQ(r.rd(20, 0), 0x7FFFFFFFu); CHECK_EQ(r.rd(20, 1), 0x80000000u); CHECK_EQ(r.rd(20, 2), 0);
  CHECK_F(r.rd(21, 0), 3); CHECK_F(r.rd(21, 1), -4); CHECK_F(r.rd(21, 2), 0); CHECK_F(r.rd(21, 3), 100000);
  CHECK_F(r.rd(22, 0), 1); CHECK_F(r.rd(22, 1), -2); CHECK_F(r.rd(22, 2), 0.5); CHECK_F(r.rd(22, 3), 1.5);
  CHECK_F(r.rd(23, 0), 1); CHECK_F(r.rd(23, 1), -2); CHECK_F(r.rd(23, 2), 0.5); CHECK_F(r.rd(23, 3), 1.5);
  CHECK_F(r.rd(24, 0), 1); CHECK_F(r.rd(24, 1), -2); CHECK_F(r.rd(24, 2), 0.5); CHECK_F(r.rd(24, 3), 1.5);
}

inline void test_ldst_forms() {
  Rig r;
  r.wr(4, 1, 2, 3, 4); r.wr(5, 5, 6, 7, 8); r.wr(6, 9, 10, 11, 12);
  r.wr(11, 99, 99, 99, 99);
  r.wr(7, 50, 50, 50, 50);
  Prog p;
  p.add(UNOP, IADDIU(1, 0, 4)); p.add(UNOP, IADDIU(2, 0, 10));
  p.add(UNOP, L2(52, XYZW, 1, 1));            // LQI vf1, (vi1++): q4, vi1 = 5
  p.add(UNOP, L2(52, X | Z, 2, 1));           // LQI.xz vf2, (vi1++): q5 lanes x, z; vi1 = 6
  p.add(UNOP, L2(53, XYZW, 2, 1));            // SQI vf1, (vi2++): q10 = q4; vi2 = 11
  p.add(UNOP, L2(53, X | Z, 2, 2));           // SQI.xz vf2, (vi2++): q11.x, q11.z = 5, 7; vi2 = 12
  p.add(UNOP, LQ(XYZW, 5, 0, 11)); store(p, 5, 13);   // q11 after the partial SQI: (5, 99, 7, 99)
  p.add(UNOP, L2(54, XYZW, 3, 1));            // LQD vf3, (--vi1): vi1 = 5: q5
  p.add(UNOP, L2(55, XYZW, 2, 3));            // SQD vf3, (--vi2): vi2 = 11: q11 = q5
  p.add(UNOP, ISW(X, 1, 0, 0)); p.add(UNOP, ISW(Y, 2, 0, 0));
  p.add(UNOP, LQ(Y | W, 4, 1, 1));            // LQ.yw vf4, 1(vi1 = 5): q6
  p.add(UNOP, SQ(Z, 4, 1, 2));                // SQ.z vf4, 2(vi1): q7.z = vf4.z = 0
  store(p, 4, 12);
  p.end();
  r.run(p);
  CHECK_EQ(r.rd(0, 0), 5); CHECK_EQ(r.rd(0, 1), 11);
  for (int k = 0; k < 4; ++k) CHECK_EQ(r.rd(10, k), static_cast<u32>(k + 1));
  for (int k = 0; k < 4; ++k) CHECK_EQ(r.rd(11, k), static_cast<u32>(k + 5));
  CHECK_EQ(r.rd(12, 0), 0); CHECK_EQ(r.rd(12, 1), 10); CHECK_EQ(r.rd(12, 2), 0); CHECK_EQ(r.rd(12, 3), 12);
  CHECK_EQ(r.rd(13, 0), 5); CHECK_EQ(r.rd(13, 1), 99); CHECK_EQ(r.rd(13, 2), 7); CHECK_EQ(r.rd(13, 3), 99);
  CHECK_EQ(r.rd(7, 0), 50); CHECK_EQ(r.rd(7, 2), 0); CHECK_EQ(r.rd(7, 3), 50);
}

inline void test_random_unit() {
  Rig r;
  r.wr(0, 0x12345678, 0, 0, 0);
  Prog p;
  load_vf(p, 1, 0);
  p.add(UNOP, L2(66, SF(0, 0), 0, 1));        // RINIT R = 0x3F800000 | (x & 0x7FFFFF)
  p.add(UNOP, L2(65, XYZW, 2, 0));            // RGET
  p.add(UNOP, L2(64, XYZW, 3, 0));            // RNEXT
  p.add(UNOP, L2(65, XYZW, 4, 0));
  p.add(UNOP, L2(67, SF(0, 0), 0, 1));        // RXOR
  p.add(UNOP, L2(65, XYZW, 5, 0));
  store(p, 2, 8); store(p, 3, 9); store(p, 4, 10); store(p, 5, 11);
  p.end();
  r.run(p);
  CHECK_EQ(r.rd(8, 0), 0x3FB45678u); CHECK_EQ(r.rd(8, 3), 0x3FB45678u);
  CHECK_EQ(r.rd(9, 1), 0x3FE8ACF1u);
  CHECK_EQ(r.rd(10, 2), 0x3FE8ACF1u);
  CHECK_EQ(r.rd(11, 0), 0x3FDCFA89u);
}

struct GifTag { u32 w[4]; };
inline GifTag gtag(u32 nloop, u32 eop, u32 flg, u32 nreg, u32 regs_lo = 0) {
  return GifTag{{nloop | (eop << 15), (flg << 26) | (nreg << 28), regs_lo, 0}};
}

inline void test_xgkick() {
  Rig r;
  const GifTag t1 = gtag(1, 1, 0, 1, 0xE);
  std::memcpy(r.d() + 16 * 16, t1.w, 16);
  r.wr(17, 0x1111, 0x2222, 0x3333, 0x4444);
  const GifTag a = gtag(2, 0, 2, 0), b = gtag(1, 1, 1, 3, 0x00000412);
  std::memcpy(r.d() + 32 * 16, a.w, 16);
  r.wr(33, 1, 2, 3, 4); r.wr(34, 5, 6, 7, 8);
  std::memcpy(r.d() + 35 * 16, b.w, 16);
  r.wr(36, 9, 10, 11, 12); r.wr(37, 13, 14, 15, 16);
  r.wr(38, 0xDEAD, 0xDEAD, 0xDEAD, 0xDEAD);         // beyond the packet: must not be sent
  Prog p;
  p.add(UNOP, IADDIU(1, 0, 16));
  p.add(UNOP, L2(108, 0, 0, 1));                   // XGKICK vi1
  p.add(UNOP, IADDIU(1, 0, 32));
  p.add(UNOP, L2(108, 0, 0, 1));
  p.end();
  r.run(p);
  CHECK_EQ(r.sink.recs.size(), 2);
  if (r.sink.recs.size() == 2) {
    CHECK_EQ(r.sink.recs[0].path, 1);
    CHECK_EQ(r.sink.recs[0].bytes.size(), 32);
    CHECK(std::memcmp(r.sink.recs[0].bytes.data(), r.d() + 16 * 16, 32) == 0);
    CHECK_EQ(r.sink.recs[1].path, 1);
    CHECK_EQ(r.sink.recs[1].bytes.size(), 6 * 16);   // tag + 2 image + tag + ceil(1*3/2) = 2 reglist qwords
    CHECK(std::memcmp(r.sink.recs[1].bytes.data(), r.d() + 32 * 16, 96) == 0);
  }
}

// XGKICK data addresses wrap around the 1024-qword data memory.
inline void test_xgkick_wrap() {
  Rig r;
  const GifTag a = gtag(2, 1, 2, 0);
  std::memcpy(r.d() + 1023 * 16, a.w, 16);
  r.wr(0, 1, 2, 3, 4); r.wr(1, 5, 6, 7, 8);
  Prog p;
  p.add(UNOP, IADDIU(1, 0, 1023));
  p.add(UNOP, L2(108, 0, 0, 1));
  p.end();
  r.run(p);
  CHECK_EQ(r.sink.recs.size(), 1);
  if (r.sink.recs.size() == 1) {
    CHECK_EQ(r.sink.recs[0].bytes.size(), 48);
    CHECK(std::memcmp(r.sink.recs[0].bytes.data() + 16, r.d(), 32) == 0);
  }
}

inline void test_runaway() {
  Rig r;
  Prog p;
  p.add(UNOP, BR(0x20, 0, 0, -1));
  p.add(UNOP, LNOP);
  bool threw = false;
  try { r.run(p); } catch (const ps2rt::Fault& e) { threw = std::strstr(e.what(), "VU1") != nullptr; }
  CHECK(threw);
}

}  // namespace t
