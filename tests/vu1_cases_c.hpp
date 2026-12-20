// VIF1 cases: UNPACK formats and write cycles, masking, MPG, DIRECT, registers, double buffering, stalls, stream splitting.
#pragma once
#include "vu1_cases_b.hpp"

namespace t {

inline u32 vc(u32 cmd, u32 num, u32 imm, bool irq = false) { return (irq ? 0x80000000u : 0u) | (cmd << 24) | (num << 16) | imm; }
inline u32 unpack_cmd(u32 fmt, bool mask = false) { return 0x60u | fmt | (mask ? 0x10u : 0u); }
constexpr u32 kPat = 0x77777777;

inline void fill_pattern(Rig& r, u32 quads = 16) { for (u32 q = 0; q < quads; ++q) r.wr(q, kPat, kPat, kPat, kPat); }

inline void expect_quad(Rig& r, int line, u32 q, u32 x, u32 y, u32 z, u32 w) {
  if (r.rd(q, 0) != x || r.rd(q, 1) != y || r.rd(q, 2) != z || r.rd(q, 3) != w) {
    std::printf("FAIL line %d: quad %u = (%08x %08x %08x %08x), expected (%08x %08x %08x %08x)\n", line, q, r.rd(q, 0), r.rd(q, 1), r.rd(q, 2),
                r.rd(q, 3), x, y, z, w);
    ++failures();
  }
}
#define QUAD(r, q, x, y, z, w) expect_quad(r, __LINE__, q, x, y, z, w)

// One UNPACK with CL = WL = 1 at address 0 followed by a MARK code that proves the decoder resumed at the right word.
inline Rig* unpack_one(Rig& r, u32 fmt, bool usn, u32 num, const std::vector<u32>& data) {
  fill_pattern(r);
  std::vector<u32> s = {vc(0x01, 0, 0x0101), vc(unpack_cmd(fmt), num, usn ? 0x4000u : 0u)};
  s.insert(s.end(), data.begin(), data.end());
  s.push_back(vc(0x07, 0, 0x4000 + fmt));
  r.send(s);
  CHECK_EQ(r.vif.reg_read(0x30), 0x4000 + fmt);
  return &r;
}

inline void test_unpack_formats() {
  { Rig r; unpack_one(r, 0, false, 2, {0xAABBCCDD, 5}); QUAD(r, 0, 0xAABBCCDD, 0xAABBCCDD, 0xAABBCCDD, 0xAABBCCDD); QUAD(r, 1, 5, 5, 5, 5); QUAD(r, 2, kPat, kPat, kPat, kPat); }
  { Rig r; unpack_one(r, 1, false, 2, {0x7FFF8001}); QUAD(r, 0, 0xFFFF8001, 0xFFFF8001, 0xFFFF8001, 0xFFFF8001); QUAD(r, 1, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF); }
  { Rig r; unpack_one(r, 1, true, 2, {0x7FFF8001}); QUAD(r, 0, 0x8001, 0x8001, 0x8001, 0x8001); }
  { Rig r; unpack_one(r, 2, false, 4, {0x80017F02}); QUAD(r, 0, 2, 2, 2, 2); QUAD(r, 1, 0x7F, 0x7F, 0x7F, 0x7F); QUAD(r, 2, 1, 1, 1, 1);
    QUAD(r, 3, 0xFFFFFF80, 0xFFFFFF80, 0xFFFFFF80, 0xFFFFFF80); QUAD(r, 4, kPat, kPat, kPat, kPat); }
  { Rig r; unpack_one(r, 2, true, 4, {0x80017F02}); QUAD(r, 3, 0x80, 0x80, 0x80, 0x80); }
  { Rig r; unpack_one(r, 4, false, 1, {0x11111111, 0x22222222}); QUAD(r, 0, 0x11111111, 0x22222222, 0, 0); QUAD(r, 1, kPat, kPat, kPat, kPat); }
  { Rig r; unpack_one(r, 5, false, 2, {0xFFFE0001, 0x00040003}); QUAD(r, 0, 1, 0xFFFFFFFE, 0, 0); QUAD(r, 1, 3, 4, 0, 0); }
  { Rig r; unpack_one(r, 5, true, 2, {0xFFFE0001, 0x00040003}); QUAD(r, 0, 1, 0xFFFE, 0, 0); }
  { Rig r; unpack_one(r, 6, false, 2, {0x84038201}); QUAD(r, 0, 1, 0xFFFFFF82, 0, 0); QUAD(r, 1, 3, 0xFFFFFF84, 0, 0); }
  { Rig r; unpack_one(r, 6, true, 2, {0x84038201}); QUAD(r, 0, 1, 0x82, 0, 0); QUAD(r, 1, 3, 0x84, 0, 0); }
  { Rig r; unpack_one(r, 8, false, 1, {1, 2, 3}); QUAD(r, 0, 1, 2, 3, 0); QUAD(r, 1, kPat, kPat, kPat, kPat); }
  { Rig r; unpack_one(r, 9, false, 2, {0x00020001, 0x00040003, 0x00060005}); QUAD(r, 0, 1, 2, 3, 0); QUAD(r, 1, 4, 5, 6, 0); }
  { Rig r; unpack_one(r, 10, false, 4, {0x04030201, 0x08070605, 0x0C0B0A09}); QUAD(r, 0, 1, 2, 3, 0); QUAD(r, 1, 4, 5, 6, 0); QUAD(r, 2, 7, 8, 9, 0); QUAD(r, 3, 10, 11, 12, 0); }
  { Rig r; unpack_one(r, 12, false, 1, {1, 2, 3, 4}); QUAD(r, 0, 1, 2, 3, 4); QUAD(r, 1, kPat, kPat, kPat, kPat); }
  { Rig r; unpack_one(r, 13, false, 2, {0x00020001, 0x00040003, 0xFFFE0005, 0x00080007}); QUAD(r, 0, 1, 2, 3, 4); QUAD(r, 1, 5, 0xFFFFFFFE, 7, 8); }
  { Rig r; unpack_one(r, 14, false, 2, {0x7F80FF01, 0x08070605}); QUAD(r, 0, 1, 0xFFFFFFFF, 0xFFFFFF80, 0x7F); QUAD(r, 1, 5, 6, 7, 8); }
  { Rig r; unpack_one(r, 14, true, 1, {0x7F80FF01}); QUAD(r, 0, 1, 0xFF, 0x80, 0x7F); }
  { Rig r; unpack_one(r, 15, false, 2, {0x03FF8C41}); QUAD(r, 0, 8, 16, 24, 128); QUAD(r, 1, 248, 248, 0, 0); }
}

inline void test_write_cycles_and_masks() {
  {  // masks per write cycle, row/col registers, write protect
    Rig r; fill_pattern(r);
    r.send({vc(0x01, 0, 0x0202), vc(0x30, 0, 0), 100, 200, 300, 400, vc(0x31, 0, 0), 5, 6, 7, 8, vc(0x20, 0, 0), 0x39E4,
            vc(unpack_cmd(12, true), 2, 0), 1, 2, 3, 4, 11, 12, 13, 14});
    QUAD(r, 0, 1, 200, 5, kPat);
    QUAD(r, 1, 100, 6, kPat, 14);
    CHECK_EQ(r.vif.reg_read(0x70), 0x39E4); CHECK_EQ(r.vif.reg_read(0x100), 100);
    CHECK_EQ(r.vif.reg_read(0x150), 6);   // C1
  }
  {  // MODE 1: offset by the row register
    Rig r; fill_pattern(r);
    r.send({vc(0x01, 0, 0x0101), vc(0x30, 0, 0), 100, 200, 300, 400, vc(0x05, 0, 1), vc(unpack_cmd(12), 1, 0), 1, 2, 3, 4});
    QUAD(r, 0, 101, 202, 303, 404);
  }
  {  // MODE 2: difference, the row register accumulates
    Rig r; fill_pattern(r);
    r.send({vc(0x01, 0, 0x0101), vc(0x30, 0, 0), 100, 200, 300, 400, vc(0x05, 0, 2), vc(unpack_cmd(12), 2, 0), 1, 1, 1, 1, 2, 2, 2, 2});
    QUAD(r, 0, 101, 201, 301, 401);
    QUAD(r, 1, 103, 203, 303, 403);
    CHECK_EQ(r.vif.reg_read(0x100), 103); CHECK_EQ(r.vif.reg_read(0x130), 403);
  }
  {  // skipping write: CL = 3, WL = 2 leaves every third quadword alone
    Rig r; fill_pattern(r);
    r.send({vc(0x01, 0, 0x0203), vc(unpack_cmd(0), 4, 0), 1, 2, 3, 4});
    QUAD(r, 0, 1, 1, 1, 1); QUAD(r, 1, 2, 2, 2, 2); QUAD(r, 2, kPat, kPat, kPat, kPat); QUAD(r, 3, 3, 3, 3, 3); QUAD(r, 4, 4, 4, 4, 4);
    QUAD(r, 5, kPat, kPat, kPat, kPat);
  }
  {  // filling write: CL = 1, WL = 3, the two filler cycles are driven by the mask (row)
    Rig r; fill_pattern(r, 8);
    r.send({vc(0x01, 0, 0x0301), vc(0x30, 0, 0), 9, 8, 7, 6, vc(0x20, 0, 0), 0x00555500, vc(unpack_cmd(12, true), 6, 0), 1, 2, 3, 4, 5, 6, 7, 8,
            vc(0x07, 0, 0x99)});
    QUAD(r, 0, 1, 2, 3, 4); QUAD(r, 1, 9, 8, 7, 6); QUAD(r, 2, 9, 8, 7, 6); QUAD(r, 3, 5, 6, 7, 8); QUAD(r, 4, 9, 8, 7, 6); QUAD(r, 5, 9, 8, 7, 6);
    QUAD(r, 6, kPat, kPat, kPat, kPat);
    CHECK_EQ(r.vif.reg_read(0x30), 0x99);
  }
  {  // NUM = 0 means 256, and the destination wraps in the 1024-quadword memory
    Rig r;
    std::vector<u32> s = {vc(0x01, 0, 0x0101), vc(unpack_cmd(0), 0, 0)};
    for (u32 i = 0; i < 256; ++i) s.push_back(i + 1);
    s.push_back(vc(unpack_cmd(0), 4, 1022));
    for (u32 i = 0; i < 4; ++i) s.push_back(0xA0 + i);
    r.send(s);
    CHECK_EQ(r.rd(255, 0), 256); CHECK_EQ(r.rd(256, 0), 0);
    CHECK_EQ(r.rd(1022, 3), 0xA0); CHECK_EQ(r.rd(1023, 0), 0xA1); CHECK_EQ(r.rd(0, 0), 0xA2); CHECK_EQ(r.rd(1, 0), 0xA3);
    CHECK_EQ(r.rd(2, 0), 3);
  }
}

inline void test_mpg_and_registers() {
  {  // MPG address wraps in micro memory
    Rig r;
    r.send({vc(0x4A, 2, 2047), 0x11111111, 0x22222222, 0x33333333, 0x44444444, vc(0x4A, 1, 0x0801), 0x55555555, 0x66666666});
    u32 w[4];
    std::memcpy(w, r.vif.vu1_micro() + 2047 * 8, 8);
    std::memcpy(w + 2, r.vif.vu1_micro(), 8);
    CHECK_EQ(w[0], 0x11111111); CHECK_EQ(w[1], 0x22222222); CHECK_EQ(w[2], 0x33333333); CHECK_EQ(w[3], 0x44444444);
    std::memcpy(w, r.vif.vu1_micro() + 8, 8);
    CHECK_EQ(w[0], 0x55555555); CHECK_EQ(w[1], 0x66666666);
  }
  {  // MSKPATH3, CYCLE, MARK, CODE
    Rig r;
    CHECK(!r.vif.path3_masked());
    r.send({vc(0x06, 0, 0x8000)});
    CHECK(r.vif.path3_masked());
    r.send({vc(0x06, 0, 0)});
    CHECK(!r.vif.path3_masked());
    r.send({vc(0x01, 0, 0x0203), vc(0x07, 0, 0xBEEF)});
    CHECK_EQ(r.vif.reg_read(0x40), 0x0203); CHECK_EQ(r.vif.reg_read(0x30), 0xBEEF); CHECK((r.vif.reg_read(0x00) & 0x40) != 0);
    CHECK_EQ(r.vif.reg_read(0x80), vc(0x07, 0, 0xBEEF));
    r.vif.reg_write(0x30, 0x1234);
    CHECK_EQ(r.vif.reg_read(0x30), 0x1234); CHECK((r.vif.reg_read(0x00) & 0x40) == 0);
  }
  {  // STAT.VPS follows the decoder
    Rig r;
    CHECK_EQ(r.vif.reg_read(0x00) & 3, 0);
    r.send({vc(0x01, 0, 0x0101), vc(unpack_cmd(12), 2, 0)});
    CHECK_EQ(r.vif.reg_read(0x00) & 3, 1);
    r.send({1, 2, 3, 4});
    CHECK_EQ(r.vif.reg_read(0x00) & 3, 3);
    CHECK_EQ(r.vif.reg_read(0x60), 1);
    r.send({5, 6, 7, 8});
    CHECK_EQ(r.vif.reg_read(0x00) & 3, 0);
    CHECK_EQ(r.rd(1, 3), 8);
  }
  {  // an unknown VIF code is reported loudly
    Rig r;
    bool threw = false;
    try { r.send({vc(0x0F, 0, 0)}); } catch (const ps2rt::Fault& e) { threw = std::strstr(e.what(), "VIF1") != nullptr; }
    CHECK(threw);
  }
}

// An I-bit code stalls the decoder (STAT.VIS/INT) until FBRST.STC; the data behind it queues. FBRST.RST drops the queue.
inline void test_stall() {
  Rig r;
  r.send({vc(0x01, 0, 0x0101), vc(0x00, 0, 0, true), vc(0x07, 0, 0x55), vc(unpack_cmd(0), 1, 0), 0x1234});
  CHECK_EQ(r.vif.reg_read(0x30), 0);
  CHECK_EQ(r.vif.reg_read(0x00) & 0xC00, 0xC00);
  r.vif.reg_write(0x10, 8);
  CHECK_EQ(r.vif.reg_read(0x30), 0x55); CHECK_EQ(r.rd(0, 3), 0x1234);
  CHECK_EQ(r.vif.reg_read(0x00) & 0xF00, 0);
  r.vif.reg_write(0x10, 4);                                    // STP: stall
  r.send({vc(0x07, 0, 0x66)});
  CHECK_EQ(r.vif.reg_read(0x30), 0x55); CHECK((r.vif.reg_read(0x00) & 0x100) != 0);
  r.vif.reg_write(0x10, 1);                                    // RST: queue dropped, decoder idle
  r.send({vc(0x07, 0, 0x77)});
  CHECK_EQ(r.vif.reg_read(0x30), 0x77);
  r.vif.reg_write(0x20, 1);                                    // ERR.MII: I bits are ignored
  r.send({vc(0x00, 0, 0, true), vc(0x07, 0, 0x88)});
  CHECK_EQ(r.vif.reg_read(0x30), 0x88);
}

inline void test_direct() {
  Rig r;
  std::vector<u32> s = {vc(0x50, 0, 3)};
  for (u32 i = 0; i < 12; ++i) s.push_back(0x100 + i);
  s.push_back(vc(0x51, 0, 1));
  for (u32 i = 0; i < 4; ++i) s.push_back(0x200 + i);
  s.push_back(vc(0x07, 0, 0x42));
  r.send(s);
  const std::vector<std::uint8_t> got = r.sink.all(2);
  CHECK_EQ(got.size(), 64);
  for (u32 i = 0; i < 16 && got.size() == 64; ++i) {
    u32 v; std::memcpy(&v, got.data() + 4 * i, 4);
    CHECK_EQ(v, i < 12 ? 0x100 + i : 0x200 + (i - 12));
  }
  CHECK_EQ(r.vif.reg_read(0x30), 0x42);
  for (const Sink::Rec& x : r.sink.recs) CHECK_EQ(x.path, 2);
}

}  // namespace t
