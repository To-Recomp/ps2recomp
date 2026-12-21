// SPDX-License-Identifier: GPL-3.0-or-later
// GTE tests. Every expected value below was worked out by hand from the psx-spx formulas (not by running the implementation).
#include <cstdio>

#include "ps1rt/gte.hpp"

using namespace ps1rt;

static int g_fail = 0;
#define CHECK(cond)                                                                \
  do {                                                                             \
    if (!(cond)) {                                                                 \
      std::printf("%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);         \
      g_fail++;                                                                    \
    }                                                                              \
  } while (0)
#define CHECK_EQ(a, b)                                                                                          \
  do {                                                                                                          \
    unsigned long long va_ = static_cast<u32>(a), vb_ = static_cast<u32>(b);                                    \
    if (va_ != vb_) {                                                                                           \
      std::printf("%s:%d: CHECK_EQ failed: %s = 0x%llx, expected 0x%llx\n", __FILE__, __LINE__, #a, va_, vb_); \
      g_fail++;                                                                                                 \
    }                                                                                                           \
  } while (0)

namespace {

constexpr unsigned RT = 0, TR = 5, LLM = 8, BK = 13, LCM = 16, FC = 21, OFX = 24, OFY = 25, H = 26, DQA = 27, DQB = 28,
                   ZSF3 = 29, ZSF4 = 30, FLAG = 31;
enum : unsigned {
  OP_RTPS = 0x01, OP_NCLIP = 0x06, OP_OP = 0x0C, OP_DPCS = 0x10, OP_INTPL = 0x11, OP_MVMVA = 0x12, OP_NCDS = 0x13,
  OP_CDP = 0x14, OP_NCDT = 0x16, OP_NCCS = 0x1B, OP_CC = 0x1C, OP_NCS = 0x1E, OP_NCT = 0x20, OP_SQR = 0x28,
  OP_DCPL = 0x29, OP_DPCT = 0x2A, OP_AVSZ3 = 0x2D, OP_AVSZ4 = 0x2E, OP_RTPT = 0x30, OP_GPF = 0x3D, OP_GPL = 0x3E,
  OP_NCCT = 0x3F
};

u32 cmd(unsigned op, unsigned sf = 1, unsigned lm = 0, unsigned mx = 0, unsigned v = 0, unsigned cv = 0) {
  return (1u << 24) | (sf << 19) | (mx << 17) | (v << 15) | (cv << 13) | (lm << 10) | op;
}

// 3x3 matrix with 1.0 (0x1000) on the diagonal.
void diag(Gte& g, unsigned base) {
  g.ctc2(base, 0x1000);
  g.ctc2(base + 2, 0x1000);
  g.ctc2(base + 4, 0x1000);
}
void setV(Gte& g, int n, s32 x, s32 y, s32 z) {
  g.mtc2(n * 2, (static_cast<u32>(x) & 0xFFFF) | (static_cast<u32>(y) << 16));
  g.mtc2(n * 2 + 1, static_cast<u32>(z));
}
void setIR(Gte& g, s32 i0, s32 i1, s32 i2, s32 i3) {
  g.mtc2(8, static_cast<u32>(i0));
  g.mtc2(9, static_cast<u32>(i1));
  g.mtc2(10, static_cast<u32>(i2));
  g.mtc2(11, static_cast<u32>(i3));
}
constexpr u32 kRgbc = 0x2C302010;  // code 2C, B=30 G=20 R=10

void test_registers() {
  Gte g;
  // SXYP: writes push the FIFO, reads return SXY2.
  g.mtc2(12, 1); g.mtc2(13, 2); g.mtc2(14, 3);
  g.mtc2(15, 0x00040005);
  CHECK_EQ(g.mfc2(12), 2); CHECK_EQ(g.mfc2(13), 3); CHECK_EQ(g.mfc2(14), 0x00040005); CHECK_EQ(g.mfc2(15), 0x00040005);
  // IRGB write expands 5-bit channels to IR*0x80; ORGB reads back the compressed IR (clamped).
  g.mtc2(28, 0x7FFF);
  CHECK_EQ(g.mfc2(9), 0xF80); CHECK_EQ(g.mfc2(10), 0xF80); CHECK_EQ(g.mfc2(11), 0xF80);
  CHECK_EQ(g.mfc2(29), 0x7FFF);
  g.mtc2(28, (1 << 10) | (2 << 5) | 3);
  CHECK_EQ(g.mfc2(9), 0x180); CHECK_EQ(g.mfc2(10), 0x100); CHECK_EQ(g.mfc2(11), 0x80);
  CHECK_EQ(g.mfc2(28), (1 << 10) | (2 << 5) | 3);
  g.mtc2(29, 0);  // read-only
  CHECK_EQ(g.mfc2(29), (1 << 10) | (2 << 5) | 3);
  setIR(g, 0, -5, 0x7FFF, 0x40);  // negative -> 0, large -> 0x1F, 0x40>>7 = 0
  CHECK_EQ(g.mfc2(29), 0x1Fu << 5);
  // 16-bit registers sign-extend on read.
  g.mtc2(9, 0xFFFF8000); CHECK_EQ(g.mfc2(9), 0xFFFF8000);
  g.mtc2(1, 0x00018000); CHECK_EQ(g.mfc2(1), 0xFFFF8000);
  g.mtc2(19, 0x12345678); CHECK_EQ(g.mfc2(19), 0x5678);
  g.mtc2(7, 0xFFFFFFFF); CHECK_EQ(g.mfc2(7), 0xFFFF);
  // LZCS -> LZCR: counts leading bits equal to the sign bit.
  struct { u32 in, out; } lz[] = {{0, 32}, {0xFFFFFFFF, 32}, {1, 31}, {0x00010000, 15}, {0xFFFF0000, 16}, {0x80000000, 1},
                                  {0x7FFFFFFF, 1}};
  for (auto& t : lz) {
    g.mtc2(30, t.in);
    CHECK_EQ(g.mfc2(30), t.in);
    CHECK_EQ(g.mfc2(31), t.out);
  }
  g.mtc2(31, 5);
  CHECK_EQ(g.mfc2(31), 1);  // read-only: still derived from LZCS = 0x7FFFFFFF
  // Control registers: 16-bit ones sign-extend (including H), 32-bit ones don't.
  g.ctc2(H, 0x8000); CHECK_EQ(g.cfc2(H), 0xFFFF8000);
  g.ctc2(DQA, 0x00017FFF); CHECK_EQ(g.cfc2(DQA), 0x7FFF);
  g.ctc2(4, 0xFFFF); CHECK_EQ(g.cfc2(4), 0xFFFFFFFF);
  g.ctc2(TR, 0x80000000); CHECK_EQ(g.cfc2(TR), 0x80000000);
  g.ctc2(0, 0x12348765); CHECK_EQ(g.cfc2(0), 0x12348765);
  // FLAG: low 12 bits read-only, bit 31 is the OR of the error bits.
  g.ctc2(FLAG, 0xFFF); CHECK_EQ(g.cfc2(FLAG), 0);
  g.ctc2(FLAG, 1u << 12); CHECK_EQ(g.cfc2(FLAG), 1u << 12);  // IR0 saturation does not raise bit 31
  g.ctc2(FLAG, 1u << 13); CHECK_EQ(g.cfc2(FLAG), 0x80002000u);
  g.ctc2(FLAG, 1u << 22); CHECK_EQ(g.cfc2(FLAG), 1u << 22);  // bits 22..19 are not summarised either
  g.ctc2(FLAG, 1u << 23); CHECK_EQ(g.cfc2(FLAG), 0x80800000u);
}

void test_rtps() {
  Gte g;
  diag(g, RT);
  g.ctc2(H, 0x200); g.ctc2(OFX, 160u << 16); g.ctc2(OFY, 100u << 16); g.ctc2(DQA, 0x80); g.ctc2(DQB, 0x2000);
  setV(g, 0, 100, -50, 0x200);
  g.mtc2(12, 7); g.mtc2(13, 8); g.mtc2(14, 9);
  g.mtc2(16, 1); g.mtc2(17, 2); g.mtc2(18, 3); g.mtc2(19, 4);
  g.command(cmd(OP_RTPS));
  // Identity rotation: MAC = V. H == SZ3 so the division gives exactly 1.0 (0x10000).
  CHECK_EQ(g.mfc2(25), 100); CHECK_EQ(g.mfc2(26), static_cast<u32>(-50)); CHECK_EQ(g.mfc2(27), 0x200);
  CHECK_EQ(g.mfc2(9), 100); CHECK_EQ(g.mfc2(10), static_cast<u32>(-50)); CHECK_EQ(g.mfc2(11), 0x200);
  CHECK_EQ(g.mfc2(16), 2); CHECK_EQ(g.mfc2(17), 3); CHECK_EQ(g.mfc2(18), 4); CHECK_EQ(g.mfc2(19), 0x200);
  CHECK_EQ(g.mfc2(12), 8); CHECK_EQ(g.mfc2(13), 9);
  CHECK_EQ(g.mfc2(14), (50u << 16) | 260u);  // (100 + 160, -50 + 100)
  CHECK_EQ(g.mfc2(24), 0x802000);            // 0x10000*0x80 + 0x2000
  CHECK_EQ(g.mfc2(8), 0x802);
  CHECK_EQ(g.cfc2(FLAG), 0);

  // Divide overflow (H >= 2*SZ3): quotient saturates at 0x1FFFF, flag 17.
  Gte d;
  diag(d, RT);
  d.ctc2(H, 0x1000);
  setV(d, 0, 1, 0, 0x800);
  d.command(cmd(OP_RTPS));
  CHECK_EQ(d.mfc2(14), 1);  // (0x1FFFF*1) >> 16 = 1, y = 0
  CHECK_EQ(d.cfc2(FLAG), 0x80020000u);

  // SZ3 and IR3 saturation (Z = 0x10000).
  Gte s;
  diag(s, RT);
  s.ctc2(TR + 2, 0x10000);
  setV(s, 0, 0, 0, 0);
  s.command(cmd(OP_RTPS));
  CHECK_EQ(s.mfc2(27), 0x10000); CHECK_EQ(s.mfc2(11), 0x7FFF); CHECK_EQ(s.mfc2(19), 0xFFFF);
  CHECK_EQ(s.cfc2(FLAG), 0x80440000u);  // bits 22 (IR3) and 18 (SZ3), summary bit 31

  // Negative Z: SZ3 clamps to 0.
  Gte n;
  diag(n, RT);
  n.ctc2(TR + 2, static_cast<u32>(-5));
  n.command(cmd(OP_RTPS));
  CHECK_EQ(n.mfc2(19), 0);
  CHECK_EQ(n.mfc2(27), static_cast<u32>(-5));
  CHECK_EQ(n.cfc2(FLAG) & 0x40000u, 0x40000u);

  // sf=0: IR3's saturation flag looks at MAC3>>12 (here 8>>12 = 0), so IR3 saturates silently.
  Gte q;
  diag(q, RT);
  q.ctc2(TR + 2, 8);
  q.command(cmd(OP_RTPS, 0));
  CHECK_EQ(q.mfc2(27), 0x8000);
  CHECK_EQ(q.mfc2(11), 0x7FFF);
  CHECK_EQ(q.mfc2(19), 8);
  CHECK_EQ(q.cfc2(FLAG), 0);
  // ...while a Z whose >>12 value really overflows does set it.
  Gte q2;
  diag(q2, RT);
  q2.ctc2(TR + 2, 0x8000);
  q2.command(cmd(OP_RTPS, 0));
  CHECK_EQ(q2.cfc2(FLAG) & (1u << 22), 1u << 22);

  // Screen coordinate saturation: SX -> 0x3FF (flag 14), SY -> -0x400 (flag 13).
  Gte c;
  diag(c, RT);
  c.ctc2(H, 0x200);
  setV(c, 0, 0x7000, -0x7000, 0x200);
  c.command(cmd(OP_RTPS));
  CHECK_EQ(c.mfc2(14), 0xFC0003FFu);
  CHECK_EQ(c.cfc2(FLAG), 0x80006000u);
}

void test_rtpt() {
  Gte g;
  diag(g, RT);
  g.ctc2(H, 0x100);
  g.ctc2(DQB, 0x1000 * 0x1000);
  setV(g, 0, 10, 20, 0x100);
  setV(g, 1, 30, 40, 0x100);
  setV(g, 2, -5, -6, 0x100);
  g.command(cmd(OP_RTPT));
  CHECK_EQ(g.mfc2(12), (20u << 16) | 10u);
  CHECK_EQ(g.mfc2(13), (40u << 16) | 30u);
  CHECK_EQ(g.mfc2(14), (0xFFFAu << 16) | 0xFFFBu);  // (-5, -6)
  CHECK_EQ(g.mfc2(16), 0); CHECK_EQ(g.mfc2(17), 0x100); CHECK_EQ(g.mfc2(18), 0x100); CHECK_EQ(g.mfc2(19), 0x100);
  CHECK_EQ(g.mfc2(24), 0x1000000);
  CHECK_EQ(g.mfc2(8), 0x1000);  // 0x1000000 >> 12 = exactly the IR0 limit, no flag
  CHECK_EQ(g.cfc2(FLAG), 0);
}

void test_nclip_op_sqr() {
  Gte g;
  g.mtc2(12, 0); g.mtc2(13, 10); g.mtc2(14, 10u << 16);
  g.command(cmd(OP_NCLIP));
  CHECK_EQ(g.mfc2(24), 100);
  g.mtc2(13, 10u << 16); g.mtc2(14, 10);  // swapped winding
  g.command(cmd(OP_NCLIP));
  CHECK_EQ(g.mfc2(24), static_cast<u32>(-100));
  // MAC0 overflow: sum is 4294836225 = 0xFFFE0001 (wraps to s32), flag 16.
  g.mtc2(12, (0x7FFFu << 16) | 0x7FFF);          // x0 = 0x7FFF, y0 = 0x7FFF
  g.mtc2(13, (0x7FFFu << 16) | 0x8000);          // x1 = -0x8000, y1 = 0x7FFF
  g.mtc2(14, (0x8000u << 16) | 0x7FFF);          // x2 = 0x7FFF, y2 = -0x8000
  g.command(cmd(OP_NCLIP));
  CHECK_EQ(g.mfc2(24), 0xFFFE0001u);
  CHECK_EQ(g.cfc2(FLAG), 0x80010000u);

  // OP with D = diag(0x1000): cross product of D and IR.
  Gte o;
  diag(o, RT);
  setIR(o, 0, 1, 2, 3);
  o.command(cmd(OP_OP));
  CHECK_EQ(o.mfc2(25), 1); CHECK_EQ(o.mfc2(26), static_cast<u32>(-2)); CHECK_EQ(o.mfc2(27), 1);
  CHECK_EQ(o.mfc2(10), static_cast<u32>(-2));
  setIR(o, 0, 1, 2, 3);
  o.command(cmd(OP_OP, 1, 1));  // lm: IR2 clamps at 0 and flags
  CHECK_EQ(o.mfc2(10), 0);
  CHECK_EQ(o.cfc2(FLAG), 0x80800000u);

  Gte s;
  setIR(s, 0, 3, -4, 0x100);
  s.command(cmd(OP_SQR, 0));
  CHECK_EQ(s.mfc2(25), 9); CHECK_EQ(s.mfc2(26), 16); CHECK_EQ(s.mfc2(27), 0x10000);
  CHECK_EQ(s.mfc2(11), 0x7FFF);
  CHECK_EQ(s.cfc2(FLAG), 0x00400000u);
  setIR(s, 0, 3, -4, 0x100);
  s.command(cmd(OP_SQR, 1));  // >>12
  CHECK_EQ(s.mfc2(25), 0); CHECK_EQ(s.mfc2(26), 0); CHECK_EQ(s.mfc2(27), 16);
  CHECK_EQ(s.cfc2(FLAG), 0);
}

void test_mvmva() {
  // 90 degree rotation: x' = -y, y' = x, z' = z.
  Gte g;
  g.ctc2(0, 0xF0000000); g.ctc2(1, 0x10000000); g.ctc2(2, 0); g.ctc2(3, 0); g.ctc2(4, 0x1000);
  g.ctc2(TR, 100); g.ctc2(TR + 1, 200); g.ctc2(TR + 2, 300);
  g.ctc2(BK, 7); g.ctc2(BK + 1, 8); g.ctc2(BK + 2, 9);
  setV(g, 0, 10, 20, 30);
  g.command(cmd(OP_MVMVA, 1, 0, 0, 0, 0));
  CHECK_EQ(g.mfc2(25), 80); CHECK_EQ(g.mfc2(26), 210); CHECK_EQ(g.mfc2(27), 330);
  g.command(cmd(OP_MVMVA, 1, 0, 0, 0, 1));  // background colour as translation
  CHECK_EQ(g.mfc2(25), static_cast<u32>(-13)); CHECK_EQ(g.mfc2(26), 18); CHECK_EQ(g.mfc2(27), 39);
  g.command(cmd(OP_MVMVA, 1, 0, 0, 0, 3));  // no translation
  CHECK_EQ(g.mfc2(25), static_cast<u32>(-20)); CHECK_EQ(g.mfc2(26), 10); CHECK_EQ(g.mfc2(27), 30);
  CHECK_EQ(g.cfc2(FLAG), 0);
  g.command(cmd(OP_MVMVA, 1, 1, 0, 0, 3));  // lm: IR1 = -20 -> 0 with flag 24
  CHECK_EQ(g.mfc2(9), 0);
  CHECK_EQ(g.cfc2(FLAG), 0x81000000u);

  // Multiplying the IR vector with the light matrix (mx=1, v=3).
  Gte l;
  diag(l, LLM);
  setIR(l, 0, 1, 2, 3);
  l.command(cmd(OP_MVMVA, 1, 0, 1, 3, 3));
  CHECK_EQ(l.mfc2(25), 1); CHECK_EQ(l.mfc2(26), 2); CHECK_EQ(l.mfc2(27), 3);

  // The "garbage" matrix (mx=3): rows (-R<<4, R<<4, IR0), (RT13 x3), (RT22 x3).
  Gte m;
  m.ctc2(1, 5);  // RT13 = 5
  m.ctc2(2, 7);  // RT22 = 7
  m.mtc2(6, 0x10);
  setIR(m, 0x20, 0, 0, 0);
  setV(m, 0, 1, 2, 3);
  m.command(cmd(OP_MVMVA, 0, 0, 3, 0, 3));
  CHECK_EQ(m.mfc2(25), 352);  // -256*1 + 256*2 + 0x20*3
  CHECK_EQ(m.mfc2(26), 30);   // 5 * (1+2+3)
  CHECK_EQ(m.mfc2(27), 42);   // 7 * 6

  // cv=2 (far colour) bug: the first product (with FC) only produces flags, MAC sees only the other two.
  Gte b;
  diag(b, RT);
  b.ctc2(FC, 0x8000);
  setV(b, 0, 1, 2, 3);
  b.command(cmd(OP_MVMVA, 1, 0, 0, 0, 2));
  CHECK_EQ(b.mfc2(25), 0); CHECK_EQ(b.mfc2(26), 2); CHECK_EQ(b.mfc2(27), 3);
  CHECK_EQ(b.cfc2(FLAG), 0x81000000u);  // (0x8000<<12 + 0x1000)>>12 = 0x8001 overflowed IR1 in the flag-only step

  // 44-bit accumulator overflow, positive (MAC1 flag 30) and negative (MAC1 flag 27).
  Gte p;
  p.ctc2(0, 0x7FFF);
  p.ctc2(TR, 0x7FFFFFFF);
  setV(p, 0, 0x7FFF, 0, 0);
  p.command(cmd(OP_MVMVA, 0, 0, 0, 0, 0));
  CHECK_EQ(p.cfc2(FLAG) & (1u << 30), 1u << 30);
  CHECK_EQ(p.cfc2(FLAG) & (1u << 27), 0);
  CHECK_EQ(p.mfc2(25), 0x3FFEF001);  // low 32 bits of the wrapped 44-bit sum 0x8003FFEF001
  Gte q;
  q.ctc2(0, 0x7FFF);
  q.ctc2(TR, 0x80000000);
  setV(q, 0, -0x8000, 0, 0);
  q.command(cmd(OP_MVMVA, 0, 0, 0, 0, 0));
  CHECK_EQ(q.cfc2(FLAG) & (1u << 27), 1u << 27);
  CHECK_EQ(q.cfc2(FLAG) & (1u << 30), 0);
}

void light_setup(Gte& g) {
  diag(g, LLM);
  diag(g, LCM);
  g.mtc2(6, kRgbc);
}

void test_lighting() {
  // NCS: light (identity) then colour (identity + BK), result >> 4 into the colour FIFO, code from RGBC.
  Gte g;
  light_setup(g);
  g.ctc2(BK, 0x100);
  setV(g, 0, 0x800, 0x400, 0x200);
  g.mtc2(21, 0x11111111); g.mtc2(22, 0x22222222);
  g.command(cmd(OP_NCS));
  CHECK_EQ(g.mfc2(25), 0x900); CHECK_EQ(g.mfc2(26), 0x400); CHECK_EQ(g.mfc2(27), 0x200);
  CHECK_EQ(g.mfc2(20), 0x11111111);
  CHECK_EQ(g.mfc2(21), 0x22222222);
  CHECK_EQ(g.mfc2(22), 0x2C204090);
  CHECK_EQ(g.cfc2(FLAG), 0);

  // Colour saturation does not set summary bit 31 (bit 21 is not an error bit).
  Gte s;
  light_setup(s);
  s.ctc2(BK, 0x2000);
  setV(s, 0, 0x800, 0x400, 0x200);
  s.command(cmd(OP_NCS));
  CHECK_EQ(s.mfc2(22), 0x2C2040FFu);
  CHECK_EQ(s.cfc2(FLAG), 0x00200000u);

  // NCCS: colour times (R<<4 * IR) >> 12.
  Gte c;
  light_setup(c);
  setV(c, 0, 0x100, 0x200, 0x300);
  c.command(cmd(OP_NCCS));
  CHECK_EQ(c.mfc2(25), 0x10); CHECK_EQ(c.mfc2(26), 0x40); CHECK_EQ(c.mfc2(27), 0x90);
  CHECK_EQ(c.mfc2(22), 0x2C090401);

  // NCDS with IR0 = 0.5 and a far colour: lerp between the lit colour and FC.
  Gte d;
  light_setup(d);
  setV(d, 0, 0x100, 0x200, 0x300);
  d.ctc2(FC, 0x30); d.ctc2(FC + 1, 0); d.ctc2(FC + 2, 0x90);
  d.mtc2(8, 0x800);
  d.command(cmd(OP_NCDS));
  CHECK_EQ(d.mfc2(25), 0x20); CHECK_EQ(d.mfc2(26), 0x20); CHECK_EQ(d.mfc2(27), 0x90);
  CHECK_EQ(d.mfc2(22), 0x2C090202);

  // CC and CDP (IR0 = 0, FC = 0): colour matrix from the IR vector.
  Gte k;
  light_setup(k);
  k.ctc2(BK, 0x100);
  setIR(k, 0, 0x100, 0x200, 0x300);
  k.command(cmd(OP_CC));
  CHECK_EQ(k.mfc2(22), 0x2C090402);
  Gte k2;
  light_setup(k2);
  k2.ctc2(BK, 0x100);
  setIR(k2, 0, 0x100, 0x200, 0x300);
  k2.command(cmd(OP_CDP));
  CHECK_EQ(k2.mfc2(22), 0x2C090402);

  // DCPL: IR times colour, interpolated with IR0 = 0 -> plain modulation.
  Gte p;
  p.mtc2(6, kRgbc);
  setIR(p, 0, 0x100, 0x200, 0x300);
  p.command(cmd(OP_DCPL));
  CHECK_EQ(p.mfc2(22), 0x2C090401);

  // NCT / NCCT / NCDT: three vertices, three colour pushes.
  for (int pass = 0; pass < 3; pass++) {
    Gte t;
    light_setup(t);
    setV(t, 0, 0x100, 0, 0);
    setV(t, 1, 0x200, 0x100, 0);
    setV(t, 2, 0, 0, 0x400);
    if (pass == 0) {
      t.mtc2(6, 0x2C000000);
      setV(t, 0, 0x100, 0x200, 0x300); setV(t, 1, 0x400, 0, 0); setV(t, 2, 0, 0x500, 0);
      t.command(cmd(OP_NCT));
      CHECK_EQ(t.mfc2(20), 0x2C302010); CHECK_EQ(t.mfc2(21), 0x2C000040); CHECK_EQ(t.mfc2(22), 0x2C005000);
    } else {
      t.mtc2(6, 0x2C101010);
      t.command(cmd(pass == 1 ? OP_NCCT : OP_NCDT));
      CHECK_EQ(t.mfc2(20), 0x2C000001); CHECK_EQ(t.mfc2(21), 0x2C000102); CHECK_EQ(t.mfc2(22), 0x2C040000);
    }
  }
}

void test_depth_cue_and_misc() {
  // DPCS: R=0x10 -> 0x108 after a half-way lerp to FC1=0x110; G -> 0x100; B unchanged.
  Gte g;
  g.mtc2(6, kRgbc);
  g.ctc2(FC, 0x110); g.ctc2(FC + 1, 0); g.ctc2(FC + 2, 0x300);
  g.mtc2(8, 0x800);
  g.command(cmd(OP_DPCS));
  CHECK_EQ(g.mfc2(25), 0x108); CHECK_EQ(g.mfc2(26), 0x100); CHECK_EQ(g.mfc2(27), 0x300);
  CHECK_EQ(g.mfc2(22), 0x2C301010);

  // INTPL with IR0 = 1.0 yields FC.
  Gte i;
  i.mtc2(6, kRgbc);
  i.ctc2(FC, 0x500); i.ctc2(FC + 1, 0); i.ctc2(FC + 2, 0x300);
  setIR(i, 0x1000, 0x100, 0x200, 0x300);
  i.command(cmd(OP_INTPL));
  CHECK_EQ(i.mfc2(25), 0x500); CHECK_EQ(i.mfc2(26), 0); CHECK_EQ(i.mfc2(27), 0x300);
  CHECK_EQ(i.mfc2(9), 0x500); CHECK_EQ(i.mfc2(10), 0);
  CHECK_EQ(i.mfc2(22), 0x2C300050);

  // DPCT walks RGB0 three times, so with IR0 = 0 the colours come back with the code replaced.
  Gte t;
  t.mtc2(6, 0x2C000000);
  t.mtc2(20, 0x00030201); t.mtc2(21, 0x00060504); t.mtc2(22, 0x00090807);
  t.command(cmd(OP_DPCT));
  CHECK_EQ(t.mfc2(20), 0x2C030201); CHECK_EQ(t.mfc2(21), 0x2C060504); CHECK_EQ(t.mfc2(22), 0x2C090807);

  // GPF: IR*IR0 >> 12; negative G clamps to 0 in the colour FIFO (flag 20).
  Gte f;
  f.mtc2(6, 0x2C000000);
  setIR(f, 0x800, 0x100, -0x100, 0x200);
  f.command(cmd(OP_GPF));
  CHECK_EQ(f.mfc2(25), 0x80); CHECK_EQ(f.mfc2(26), static_cast<u32>(-0x80)); CHECK_EQ(f.mfc2(27), 0x100);
  CHECK_EQ(f.mfc2(22), 0x2C100008);
  CHECK_EQ(f.cfc2(FLAG), 0x00100000u);

  // GPL adds IR*IR0 to the existing MAC.
  Gte p;
  p.mtc2(6, 0x2C000000);
  p.mtc2(25, 0x100); p.mtc2(26, 0x200); p.mtc2(27, 0x300);
  setIR(p, 0x1000, 0x10, 0x10, 0x10);
  p.command(cmd(OP_GPL));
  CHECK_EQ(p.mfc2(25), 0x110); CHECK_EQ(p.mfc2(26), 0x210); CHECK_EQ(p.mfc2(27), 0x310);
  CHECK_EQ(p.mfc2(22), 0x2C312111);

  // AVSZ3 / AVSZ4.
  Gte a;
  a.mtc2(16, 0x80); a.mtc2(17, 0x100); a.mtc2(18, 0x200); a.mtc2(19, 0x300);
  a.ctc2(ZSF3, 0x555); a.ctc2(ZSF4, 0x400);
  a.command(cmd(OP_AVSZ3));
  CHECK_EQ(a.mfc2(24), 0x1FFE00); CHECK_EQ(a.mfc2(7), 511);
  a.command(cmd(OP_AVSZ4));
  CHECK_EQ(a.mfc2(24), 0x1A0000); CHECK_EQ(a.mfc2(7), 416);
  Gte o;
  o.mtc2(17, 0xFFFF); o.mtc2(18, 0xFFFF); o.mtc2(19, 0xFFFF);
  o.ctc2(ZSF3, 0x7FFF);
  o.command(cmd(OP_AVSZ3));
  CHECK_EQ(o.mfc2(7), 0xFFFF);
  CHECK_EQ(o.mfc2(24), 2147188739u);
  CHECK_EQ(o.cfc2(FLAG), 0x80050000u);
}

}  // namespace

int main() {
  test_registers();
  test_rtps();
  test_rtpt();
  test_nclip_op_sqr();
  test_mvmva();
  test_lighting();
  test_depth_cue_and_misc();
  if (g_fail) {
    std::printf("%d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("ps1rt_test_gte: all checks passed\n");
  return 0;
}
