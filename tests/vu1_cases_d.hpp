// End-to-end and structural VIF1/VU1 cases: vertex transform through UNPACK + MPG + MSCAL + XGKICK, double buffering, stream splitting.
#pragma once
#include <algorithm>
#include "vu1_cases_c.hpp"

namespace t {

inline void test_transform_end_to_end() {
  Rig r;
  Prog p;
  p.add(UNOP, IADDIU(1, 0, 1));                      // 0: vi1 = 1 (first vertex)
  p.add(UNOP, IADDIU(2, 0, 4));                      // 1: vi2 = end
  for (u32 k = 0; k < 4; ++k) p.add(UNOP, LQ(XYZW, 10 + k, 0, static_cast<int>(8 + k)));   // 2..5: the matrix columns
  p.add(UNOP, LQ(XYZW, 1, 1, 0));                    // 6: loop: vf1 = vertex
  p.add(US(24, XYZW, 1, 10), LNOP);                  // 7: MULAx ACC = c0 * x
  p.add(US(9, XYZW, 1, 11), LNOP);                   // 8: MADDAy
  p.add(US(10, XYZW, 1, 12), LNOP);                  // 9: MADDAz
  p.add(U(0x0B, XYZW, 1, 13, 2), LNOP);              // 10: MADDw vf2 = ACC + c3 * w
  p.add(UNOP, SQ(XYZW, 2, 1, 0));                    // 11: store in place
  p.add(UNOP, L2f(0x32, 1, 1, 1));                   // 12: vi1++
  p.add(UNOP, BR(0x29, 2, 1, 6 - 14));               // 13: IBNE vi1, vi2 -> 6
  p.add(UNOP, LNOP);                                 // 14: delay slot
  p.add(UNOP, L2(108, 0, 0, 0), kE);                 // 15: XGKICK vi0 (address 0), E bit
  p.add(UNOP, LNOP);                                 // 16
  std::vector<u32> s = {vc(0x01, 0, 0x0101)};
  s.push_back(vc(unpack_cmd(12), 4, 0));
  const u32 tag[4] = {3 | 0x8000, 1u << 28, 5, 0};
  s.insert(s.end(), tag, tag + 4);
  const float verts[3][4] = {{1, 1, 1, 1}, {2, 0, -1, 1}, {0.5f, -2, 0.25f, 1}};
  for (const auto& v : verts) for (float f : v) s.push_back(fb(f));
  s.push_back(vc(unpack_cmd(12), 4, 8));
  const float m[4][4] = {{2, 0, 0, 0}, {0, 3, 0, 0}, {0, 0, 4, 0}, {10, 20, 30, 1}};
  for (const auto& c : m) for (float f : c) s.push_back(fb(f));
  r.send(s);
  r.upload(p);
  r.mscal(0);
  CHECK_EQ(r.sink.recs.size(), 1);
  if (r.sink.recs.size() != 1) return;
  CHECK_EQ(r.sink.recs[0].path, 1);
  CHECK_EQ(r.sink.recs[0].bytes.size(), 64);
  const float expect[3][4] = {{12, 23, 34, 1}, {14, 20, 26, 1}, {11, 14, 31, 1}};
  u32 w[16];
  std::memcpy(w, r.sink.recs[0].bytes.data(), 64);
  CHECK_EQ(w[0], 3 | 0x8000); CHECK_EQ(w[1], 1u << 28); CHECK_EQ(w[2], 5);
  for (int v = 0; v < 3; ++v) for (int k = 0; k < 4; ++k) CHECK_EQ(w[4 + 4 * v + k], fb(expect[v][k]));
}

inline void test_double_buffer() {
  Rig r;
  Prog p;
  p.add(UNOP, L2(104, 0, 1, 0));                     // 0: XTOP vi1
  p.add(UNOP, L2(105, 0, 2, 0));                     // 1: XITOP vi2
  p.add(UNOP, ISW(X, 1, 0, 0));                      // 2
  p.add(UNOP, ISW(Y, 2, 0, 0), kE);                  // 3
  p.add(UNOP, LNOP);                                 // 4: delay slot of the E bit; MSCNT resumes at 5
  p.add(UNOP, L2(104, 0, 1, 0));                     // 5
  p.add(UNOP, ISW(X, 1, 0, 1), kE);                  // 6
  p.add(UNOP, LNOP);                                 // 7
  r.upload(p);
  r.send({vc(0x01, 0, 0x0101), vc(0x03, 0, 100), vc(0x02, 0, 200), vc(0x04, 0, 0x55)});
  CHECK_EQ(r.vif.reg_read(0xC0), 100); CHECK_EQ(r.vif.reg_read(0xA0), 100); CHECK_EQ(r.vif.reg_read(0xB0), 200);
  CHECK_EQ(r.vif.reg_read(0x90), 0x55); CHECK_EQ(r.vif.reg_read(0x00) & 0x80, 0);
  r.send({vc(unpack_cmd(0), 1, 4 | 0x8000), 0xA1});                  // FLG: lands at TOPS + 4
  CHECK_EQ(r.rd(104, 0), 0xA1);
  r.mscal(0);
  CHECK_EQ(r.rd(0, 0), 100); CHECK_EQ(r.rd(0, 1), 0x55);
  CHECK_EQ(r.vif.reg_read(0xE0), 100); CHECK_EQ(r.vif.reg_read(0xD0), 0x55);
  CHECK_EQ(r.vif.reg_read(0xC0), 300); CHECK((r.vif.reg_read(0x00) & 0x80) != 0);
  r.send({vc(unpack_cmd(0), 1, 4 | 0x8000), 0xB2});
  CHECK_EQ(r.rd(304, 0), 0xB2);
  r.send({vc(0x04, 0, 0x66)});
  r.mscal(0);
  CHECK_EQ(r.rd(0, 0), 300); CHECK_EQ(r.rd(0, 1), 0x66);
  CHECK_EQ(r.vif.reg_read(0xC0), 100); CHECK_EQ(r.vif.reg_read(0x00) & 0x80, 0);
  r.send({vc(0x17, 0, 0)});                                          // MSCNT: continues after the previous program's end
  CHECK_EQ(r.rd(1, 0), 100);
  CHECK_EQ(r.vif.reg_read(0xE0), 100); CHECK_EQ(r.vif.reg_read(0xC0), 300);
  r.send({vc(0x02, 0, 50)});                                         // OFFSET resets the buffer: DBF = 0, TOPS = BASE
  CHECK_EQ(r.vif.reg_read(0xC0), 100); CHECK_EQ(r.vif.reg_read(0xB0), 50); CHECK_EQ(r.vif.reg_read(0x00) & 0x80, 0);
}

inline std::vector<std::uint8_t> snapshot(Rig& r) {
  std::vector<std::uint8_t> s(r.vif.vu1_data(), r.vif.vu1_data() + 16384);
  s.insert(s.end(), r.vif.vu1_micro(), r.vif.vu1_micro() + 16384);
  for (int path : {1, 2}) {
    const std::vector<std::uint8_t> b = r.sink.all(path);
    s.push_back(static_cast<std::uint8_t>(path));
    s.insert(s.end(), b.begin(), b.end());
  }
  for (u32 o = 0; o < 0x180; o += 0x10) {
    const u32 v = r.vif.reg_read(o);
    const std::uint8_t* b = reinterpret_cast<const std::uint8_t*>(&v);
    s.insert(s.end(), b, b + 4);
  }
  return s;
}

// A stream that exercises every state of the decoder, fed whole, split at each quadword boundary, in 3-word pieces and word by word.
inline void test_split_streams() {
  Prog p;
  p.add(UNOP, IADDIU(1, 0, 0));
  p.add(UNOP, L2(108, 0, 0, 1), kE);                 // XGKICK vi1 (q0)
  p.add(UNOP, LNOP);
  std::vector<u32> s = {vc(0x30, 0, 0), 100, 200, 300, 400, vc(0x31, 0, 0), 5, 6, 7, 8, vc(0x20, 0, 0), 0xE4, vc(0x01, 0, 0x0101)};
  s.push_back(vc(unpack_cmd(12), 2, 0));
  const u32 tag[4] = {1 | 0x8000, 2u << 26, 0, 0};   // NLOOP 1, EOP, IMAGE: one data quadword follows
  s.insert(s.end(), tag, tag + 4);
  for (u32 v : {1u, 2u, 3u, 4u}) s.push_back(v);
  s.push_back(vc(unpack_cmd(12, true), 1, 10));
  for (u32 v : {11u, 12u, 13u, 14u}) s.push_back(v);
  s.push_back(vc(unpack_cmd(10), 5, 20));
  for (u32 v : {0x04030201u, 0x08070605u, 0x0C0B0A09u, 0xFFFFFF0Du}) s.push_back(v);   // 15 bytes + pad: 4 words
  s.push_back(vc(unpack_cmd(1), 3, 30 | 0x4000));
  for (u32 v : {0x0002FFFFu, 0x00000003u}) s.push_back(v);
  s.push_back(vc(0x50, 0, 3));
  for (u32 i = 0; i < 12; ++i) s.push_back(0xD00 + i);
  s.push_back(vc(0x4A, 3, 0));
  for (u64 x : p.w) { s.push_back(static_cast<u32>(x)); s.push_back(static_cast<u32>(x >> 32)); }
  s.push_back(vc(0x14, 0, 0));
  s.push_back(vc(0x07, 0, 0x77));
  while (s.size() % 4) s.push_back(0);
  const std::uint8_t* bytes = reinterpret_cast<const std::uint8_t*>(s.data());
  const std::size_t qw = s.size() / 4;

  Rig ref;
  ref.vif.write(bytes, qw);
  const std::vector<std::uint8_t> want = snapshot(ref);
  // the reference run itself: GIF packet of 2 quadwords on path 1, 3 on path 2, the masked and unpacked data in place
  CHECK_EQ(ref.sink.all(1).size(), 32); CHECK_EQ(ref.sink.all(2).size(), 48);
  CHECK_EQ(ref.vif.reg_read(0x30), 0x77);
  CHECK_EQ(ref.rd(1, 2), 3);
  CHECK_EQ(ref.rd(10, 0), 11); CHECK_EQ(ref.rd(10, 1), 200); CHECK_EQ(ref.rd(10, 2), 5); CHECK_EQ(ref.rd(10, 3), 0);
  CHECK_EQ(ref.rd(23, 0), 10); CHECK_EQ(ref.rd(23, 2), 12); CHECK_EQ(ref.rd(24, 0), 13); CHECK_EQ(ref.rd(24, 1), 0xFFFFFFFFu); CHECK_EQ(ref.rd(24, 2), 0xFFFFFFFFu); CHECK_EQ(ref.rd(24, 3), 0);
  CHECK_EQ(ref.rd(30, 0), 0xFFFF); CHECK_EQ(ref.rd(31, 0), 2); CHECK_EQ(ref.rd(32, 0), 3);
  for (std::size_t k = 1; k < qw; ++k) {
    Rig r;
    r.vif.write(bytes, k);
    r.vif.write(bytes + 16 * k, qw - k);
    if (snapshot(r) != want) { std::printf("FAIL: stream split at quadword %zu differs\n", k); ++failures(); }
  }
  for (std::size_t chunk : {std::size_t(1), std::size_t(3)}) {
    Rig r;
    for (std::size_t i = 0; i < s.size(); i += chunk) r.vif.write_words(bytes + 4 * i, std::min(chunk, s.size() - i));
    if (snapshot(r) != want) { std::printf("FAIL: stream fed in %zu-word pieces differs\n", chunk); ++failures(); }
  }
  {
    Rig r;
    for (std::size_t i = 0; i < qw; ++i) r.vif.write(bytes + 16 * i, 1);
    if (snapshot(r) != want) { std::printf("FAIL: stream fed quadword by quadword differs\n"); ++failures(); }
  }
}

}  // namespace t
