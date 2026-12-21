// SPDX-License-Identifier: GPL-3.0-or-later
// VFPU semantics against hand-computed results: loads and stores, arithmetic, prefixes, matrix transforms (the game's own sequence: transform,
// reciprocal of w, scale), comparisons and branches, conversions. Registers are indexed as v[matrix * 16 + column * 4 + row].
#include <cmath>

#include "test_util.hpp"

using namespace psprt;
using namespace psprt::ops;

static float f(const Cpu& c, unsigned i) { return c.v[i]; }
static void set4(Cpu& c, unsigned at, float a, float b, float d, float e) { c.v[at] = a; c.v[at + 1] = b; c.v[at + 2] = d; c.v[at + 3] = e; }
static bool near(float a, float b) { return std::fabs(a - b) < 1e-5f; }
static void run(Cpu& c, u32 raw) { vfpu(c, 0x08804000, raw); }

static void test_load_store() {
  Env e;
  Cpu& c = e.c;
  const float in[4] = {1, 2, 3, 4};
  std::memcpy(e.m.host_ptr(0x08900000, 16), in, 16);
  lv_q(c, 0xd8800000, 0x08900000);  // lv.q C000
  CHECK(f(c, 0) == 1 && f(c, 1) == 2 && f(c, 2) == 3 && f(c, 3) == 4);
  sv_q(c, 0xf8800000, 0x08900100);  // sv.q C000 elsewhere
  float out[4];
  std::memcpy(out, e.m.host_ptr(0x08900100, 16), 16);
  CHECK(out[0] == 1 && out[3] == 4);
  // lv.q C130 (register 0x07 of matrix 1, column 3 -> index 28..31)
  lv_q(c, 0xd8000000u | (4u << 21) | (7u << 16), 0x08900000);
  CHECK(f(c, 28) == 1 && f(c, 31) == 4);
  // single: lv.s S101 is register 0x05 + ... lv.s's low two bits hold bits 5..6 of the register: register 0x25 -> row 1, column 1, matrix 1
  const float one = 9.5f;
  std::memcpy(e.m.host_ptr(0x08900200, 4), &one, 4);
  lv_s(c, 0xc8000000u | (5u << 16) | 1u, 0x08900200);
  CHECK(f(c, 16 + 4 + 1) == 9.5f);
  sv_s(c, 0xe8000000u | (5u << 16) | 1u, 0x08900204);
  float back;
  std::memcpy(&back, e.m.host_ptr(0x08900204, 4), 4);
  CHECK(back == 9.5f);
  // mtv / mfv with the same single register encoding
  mtv(c, 0x48e00000u | 0x25, 0x3f800000u);
  CHECK(f(c, 16 + 4 + 1) == 1.0f && mfv(c, 0x48600000u | 0x25) == 0x3f800000u);
}

static void test_arithmetic() {
  Env e;
  Cpu& c = e.c;
  set4(c, 0, 1, 2, 3, 4);
  run(c, 0x60008081);  // vadd.q C010, C000, C000
  CHECK(f(c, 4) == 2 && f(c, 5) == 4 && f(c, 6) == 6 && f(c, 7) == 8);
  run(c, 0x64808084);  // vdot.q S100, C000, C000
  CHECK(f(c, 16) == 30);
  c.v[16] = 0.5f;
  run(c, 0x65048082);  // vscl.q C020, C000, S100
  CHECK(f(c, 8) == 0.5f && f(c, 9) == 1 && f(c, 10) == 1.5f && f(c, 11) == 2);
  // the game's perspective divide: vrcp.s S003, S003 replaces w by 1/w, then vscl.q C000, C000, S003 scales all four elements by it
  run(c, 0xd0106060);
  CHECK(near(f(c, 3), 0.25f));
  run(c, 0x65608080);
  CHECK(near(f(c, 0), 0.25f) && near(f(c, 1), 0.5f) && near(f(c, 2), 0.75f) && near(f(c, 3), 0.0625f));
}

static void test_matrix() {
  Env e;
  Cpu& c = e.c;
  // matrix M100: columns loaded by lv.q C100..C130 (a translation by (10, 20, 30)), the vector (1, 2, 3, 1) in C200
  set4(c, 16, 1, 0, 0, 0);
  set4(c, 20, 0, 1, 0, 0);
  set4(c, 24, 0, 0, 1, 0);
  set4(c, 28, 10, 20, 30, 1);
  set4(c, 32, 1, 2, 3, 1);
  run(c, 0xf188a48c);  // vtfm4.q C300, E100, C200: M * v with M's columns as loaded
  CHECK(f(c, 48) == 11 && f(c, 49) == 22 && f(c, 50) == 33 && f(c, 51) == 1);
  run(c, 0xf188848c);  // vtfm4.q C300, M100, C200: the transposed product: column i of M dotted with v
  CHECK(f(c, 48) == 1 && f(c, 49) == 2 && f(c, 50) == 3 && f(c, 51) == 141);
  // vmmul.q M300, E100, M200 with M200 = identity gives M100 as it is: the product of the transposed-read left operand
  set4(c, 32, 1, 0, 0, 0);
  set4(c, 36, 0, 1, 0, 0);
  set4(c, 40, 0, 0, 1, 0);
  set4(c, 44, 0, 0, 0, 1);
  run(c, 0xf0008080u | (8u << 16) | (0x24u << 8) | 12u);
  for (unsigned i = 0; i < 16; ++i) CHECK(f(c, 48 + i) == f(c, 16 + i));
  // vmidt.q M300 / vmzero.q M300
  run(c, 0xf3838080u | 12u);
  CHECK(f(c, 48) == 1 && f(c, 49) == 0 && f(c, 53) == 1 && f(c, 63) == 1);
  run(c, 0xf3868080u | 12u);
  CHECK(f(c, 48) == 0 && f(c, 63) == 0);
}

static void test_prefixes() {
  Env e;
  Cpu& c = e.c;
  set4(c, 0, 1, 2, 3, 4);
  run(c, 0xdc0000b1);  // vpfxs: x<-y, y<-x, z<-w, w<-z
  run(c, 0xd0008081);  // vmov.q C010, C000
  CHECK(f(c, 4) == 2 && f(c, 5) == 1 && f(c, 6) == 4 && f(c, 7) == 3);
  run(c, 0xd0008081);  // the prefix applies to one instruction only
  CHECK(f(c, 4) == 1 && f(c, 5) == 2 && f(c, 6) == 3 && f(c, 7) == 4);
  set4(c, 0, 2, -1, 0.5f, 3);
  set4(c, 4, 7, 7, 7, 7);
  run(c, 0xde000201);  // vpfxd: saturate x to [0,1], mask y
  run(c, 0xd0008081);
  CHECK(f(c, 4) == 1 && f(c, 5) == 7 && f(c, 6) == 0.5f && f(c, 7) == 3);
  // vpfxs with absolute value and negation: abs on x (bit 8), negate on y (bit 17)
  set4(c, 0, -2, 5, 0, 0);
  run(c, 0xdc000000u | 0xe4 | (1u << 8) | (1u << 17));
  run(c, 0xd0000081);  // vmov.p C010, C000 (a pair)
  CHECK(f(c, 4) == 2 && f(c, 5) == -5);
}

static void test_compare_and_branch() {
  Env e;
  Cpu& c = e.c;
  set4(c, 0, 1, 2, 3, 4);
  set4(c, 4, 2, 2, 4, 3);
  run(c, 0x6c018082);  // vcmp.q LT, C000, C010
  CHECK((c.vcc & 0xf) == 0x5 && (c.vcc & 0x10) && !(c.vcc & 0x20));
  CHECK(vfpu_branch_condition(c, 0x49110000));   // bvt cc[4] (any)
  CHECK(!vfpu_branch_condition(c, 0x49150000));  // bvt cc[5] (all)
  CHECK(vfpu_branch_condition(c, 0x49140000));   // bvf cc[5]
  CHECK(vfpu_branch_condition(c, 0x49010000));   // bvt cc[0]
  CHECK(!vfpu_branch_condition(c, 0x49050000));  // bvt cc[1]
  // vcmovt.q C020, C000, cc[0..5] per element (selector 6)
  set4(c, 8, 9, 9, 9, 9);
  run(c, 0xd2a08080u | (6u << 16) | (0u << 8) | 2u);
  CHECK(f(c, 8) == 1 && f(c, 9) == 9 && f(c, 10) == 3 && f(c, 11) == 9);
}

static void test_conversions() {
  Env e;
  Cpu& c = e.c;
  set4(c, 0, 1.5f, -1.5f, 2.5f, 100.0f);
  run(c, 0xd2008081);  // vf2in.q C010, C000, 0 (round to nearest even)
  u32 w[4];
  std::memcpy(w, &c.v[4], 16);
  CHECK(w[0] == 2 && w[1] == static_cast<u32>(-2) && w[2] == 2 && w[3] == 100);
  run(c, 0xd2208081);  // vf2iz.q C010, C000, 0 (toward zero)
  std::memcpy(w, &c.v[4], 16);
  CHECK(w[0] == 1 && w[1] == static_cast<u32>(-1) && w[2] == 2);
  // vf2in with a scale of 2^2 (value * 4), then vi2f with the same scale gives the value back
  run(c, 0xd2028081);
  std::memcpy(w, &c.v[4], 16);
  CHECK(w[0] == 6 && w[1] == static_cast<u32>(-6) && w[2] == 10 && w[3] == 400);
  run(c, 0xd2828182);  // vi2f.q C020, C010, 2
  CHECK(f(c, 8) == 1.5f && f(c, 9) == -1.5f && f(c, 10) == 2.5f && f(c, 11) == 100.0f);
}

int main() {
  test_load_store();
  test_arithmetic();
  test_matrix();
  test_prefixes();
  test_compare_and_branch();
  test_conversions();
  return finish();
}
