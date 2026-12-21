// SPDX-License-Identifier: GPL-3.0-or-later
// Allegrex instruction semantics (ops.hpp) against values worked out by hand from the instruction set documentation.
#include <cmath>

#include "test_util.hpp"

using namespace psprt;
using namespace psprt::ops;

static void test_bit_ops() {
  CHECK(clz(0) == 32 && clz(1) == 31 && clz(0x00f00000u) == 8 && clz(0x80000000u) == 0);
  CHECK(clo(0xff000000u) == 8 && clo(0xffffffffu) == 32 && clo(0) == 0);
  CHECK(seb(0x80) == 0xffffff80u && seb(0x17f) == 0x7f && seh(0x7fff) == 0x7fff && seh(0x8000) == 0xffff8000u);
  CHECK(wsbh(0x11223344u) == 0x22114433u && wsbw(0x11223344u) == 0x44332211u);
  CHECK(bitrev(1) == 0x80000000u && bitrev(0xf) == 0xf0000000u && bitrev(0x12345678u) == 0x1e6a2c48u);
  CHECK(rotr(0x80000001u, 1) == 0xc0000000u && rotr(0x12345678u, 0) == 0x12345678u && rotr(0x12345678u, 8) == 0x78123456u);
  CHECK(ext(0x12345678u, 8, 12) == 0x456u && ext(0xffffffffu, 0, 32) == 0xffffffffu && ext(0x80000000u, 31, 1) == 1);
  CHECK(ins(0xffffffffu, 5, 4, 8) == 0xfffff05fu && ins(0, 0xffffffffu, 28, 4) == 0xf0000000u);
  CHECK(smax(0xffffffffu, 2) == 2 && smin(0x80000000u, 1) == 0x80000000u && smax(3, 3) == 3);
  CHECK(slt(0xffffffffu, 0) == 1 && sltu(0xffffffffu, 0) == 0 && sra(0x80000000u, 31) == 0xffffffffu);
}

static void test_multiply_divide() {
  Env e;
  Cpu& c = e.c;
  mult(c, static_cast<u32>(-3), 4);
  CHECK(c.lo == 0xfffffff4u && c.hi == 0xffffffffu);
  multu(c, 0xffffffffu, 2);
  CHECK(c.lo == 0xfffffffeu && c.hi == 1);
  mult(c, 2, 3);
  madd(c, 4, 5);
  CHECK(c.lo == 26 && c.hi == 0);
  msub(c, 1, 2);
  CHECK(c.lo == 24 && c.hi == 0);
  maddu(c, 0xffffffffu, 0xffffffffu);  // 24 + (2^32-1)^2 = 0xfffffffe00000001 + 24
  CHECK(c.lo == 0x00000019u && c.hi == 0xfffffffeu);
  msubu(c, 0xffffffffu, 0xffffffffu);
  CHECK(c.lo == 24 && c.hi == 0);
  divs(c, 7, 2);
  CHECK(c.lo == 3 && c.hi == 1);
  divs(c, static_cast<u32>(-7), 2);
  CHECK(c.lo == static_cast<u32>(-3) && c.hi == static_cast<u32>(-1));
  divu(c, 7, 0);
  CHECK(c.lo == 0xffffffffu && c.hi == 7);
  divs(c, 5, 0);
  CHECK(c.lo == 0xffffffffu && c.hi == 5);
  divs(c, static_cast<u32>(-5), 0);
  CHECK(c.lo == 1 && c.hi == static_cast<u32>(-5));
  divs(c, 0x80000000u, 0xffffffffu);
  CHECK(c.lo == 0x80000000u && c.hi == 0);
}

static void test_unaligned_memory() {
  Env e;
  Cpu& c = e.c;
  const u32 a = 0x08900000;
  const u8 bytes[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
  std::memcpy(e.m.host_ptr(a, 8), bytes, 8);
  // the unaligned word at a+1 is bytes 22 33 44 55: lwr at a+1 gives the low part, lwl at a+4 the top byte
  u32 r = lwr(c, a + 1, 0xdeadbeefu);
  CHECK(r == 0xde443322u);
  r = lwl(c, a + 4, r);
  CHECK(r == 0x55443322u);
  // stores: the same word written back at a+1 of a cleared area
  std::memset(e.m.host_ptr(a + 0x100, 8), 0, 8);
  swr(c, a + 0x101, 0xaabbccddu);
  swl(c, a + 0x104, 0xaabbccddu);
  const u8* p = e.m.host_ptr(a + 0x100, 8);
  CHECK(p[0] == 0 && p[1] == 0xdd && p[2] == 0xcc && p[3] == 0xbb && p[4] == 0xaa && p[5] == 0);
  CHECK(lb(c, a + 0x101) == 0xffffffddu && lbu(c, a + 0x101) == 0xdd && lh(c, a + 0x101) == 0xffffccddu && lhu(c, a + 0x101) == 0xccdd);
  // the cached, uncached and kernel views of RAM are one memory
  wr32(c, a + 0x200, 0x01020304u);
  CHECK(rd32(c, 0x48900200u) == 0x01020304u && rd32(c, 0xa8900200u) == 0x01020304u && rd32(c, 0x88900200u) == 0x01020304u);
}

static void test_fpu() {
  Env e;
  Cpu& c = e.c;
  CHECK(cvt_w(3.75f, 0) == 4 && cvt_w(3.75f, 1) == 3 && cvt_w(3.25f, 2) == 4 && cvt_w(3.75f, 3) == 3);
  CHECK(cvt_w(2.5f, 0) == 2 && cvt_w(3.5f, 0) == 4 && cvt_w(-2.5f, 0) == static_cast<u32>(-2));
  CHECK(cvt_w(-2.5f, 1) == static_cast<u32>(-2) && cvt_w(-2.5f, 2) == static_cast<u32>(-2) && cvt_w(-2.5f, 3) == static_cast<u32>(-3));
  CHECK(cvt_w(NAN, 0) == 0x7fffffffu && cvt_w(3.0e9f, 1) == 0x7fffffffu && cvt_w(-3.0e9f, 1) == 0x80000000u);
  fset(c, 1, 1.5f);
  fset(c, 2, 2.25f);
  fset(c, 3, fget(c, 1) + fget(c, 2));
  CHECK(fget(c, 3) == 3.75f);
  cvt_w_s(c, 4, 3);  // fcr31 rounding mode 0: nearest
  CHECK(c.f[4] == 4);
  c.fcr31 = 1;  // toward zero
  cvt_w_s(c, 4, 3);
  CHECK(c.f[4] == 3);
  c.fcr31 = 0;
  c.f[5] = static_cast<u32>(-7);
  cvt_s_w(c, 6, 5);
  CHECK(fget(c, 6) == -7.0f);
  c_cond_s(c, 1, 2, 4);  // c.olt: 1.5 < 2.25
  CHECK(c.fcc());
  c_cond_s(c, 2, 1, 4);
  CHECK(!c.fcc());
  c_cond_s(c, 1, 1, 2);  // c.eq
  CHECK(c.fcc() && (cfc1(c, 31) & (1u << 23)));
  fset(c, 7, NAN);
  c_cond_s(c, 7, 1, 1);  // c.un
  CHECK(c.fcc());
  c_cond_s(c, 7, 1, 4);  // ordered less than with a NaN is false
  CHECK(!c.fcc());
  c_cond_s(c, 7, 7, 2);  // NaN == NaN is false
  CHECK(!c.fcc());
  ctc1(c, 31, 0x00800003u);
  CHECK(c.fcc() && (c.fcr31 & 3) == 3);
}

int main() {
  test_bit_ops();
  test_multiply_divide();
  test_unaligned_memory();
  test_fpu();
  return finish();
}
