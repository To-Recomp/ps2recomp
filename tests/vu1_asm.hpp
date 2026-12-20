// Assembler and rig for the VU1/VIF1 tests: instruction encodings per the VU User's Manual, a recording GIF sink, helpers that feed
// VIF code streams and read back VU1 data memory.
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "ps2rt/cpu.hpp"
#include "ps2rt/vif.hpp"

namespace t {

using u32 = std::uint32_t;
using u64 = std::uint64_t;

constexpr u32 X = 8, Y = 4, Z = 2, W = 1, XYZ = 14, XYZW = 15;
constexpr u32 UNOP = 0x000002FF, LNOP = 0x8000033C;
constexpr u32 kE = 0x40000000, kI = 0x80000000;

inline u32 fb(float f) { u32 b; std::memcpy(&b, &f, 4); return b; }
inline float bf(u32 b) { float f; std::memcpy(&f, &b, 4); return f; }

// Upper: function in the low 6 bits (ADDbc 0x00.., MULq 0x1C, ADD 0x28, ...). Special group: index = (fd << 2) | (low 2 bits).
inline u32 U(u32 f, u32 dest, u32 ft, u32 fs, u32 fd) { return (dest << 21) | (ft << 16) | (fs << 11) | (fd << 6) | f; }
inline u32 US(u32 idx, u32 dest, u32 ft, u32 fs) { return (dest << 21) | (ft << 16) | (fs << 11) | ((idx >> 2) << 6) | (0x3C | (idx & 3)); }

// Lower, opcode in bits 31..25.
inline u32 L(u32 op, u32 dest, u32 ft, u32 fs, int imm) { return (op << 25) | (dest << 21) | (ft << 16) | (fs << 11) | (static_cast<u32>(imm) & 0x7FF); }
inline u32 L2(u32 idx, u32 dest, u32 ft, u32 fs) { return 0x80000000u | (dest << 21) | (ft << 16) | (fs << 11) | ((idx >> 2) << 6) | (0x3C | (idx & 3)); }
inline u32 L2f(u32 f, u32 ft, u32 fs, u32 fd) { return 0x80000000u | (ft << 16) | (fs << 11) | (fd << 6) | f; }  // IADD & co
inline u32 LQ(u32 dest, u32 ft, u32 is, int imm) { return L(0x00, dest, ft, is, imm); }
inline u32 SQ(u32 dest, u32 vf, u32 it, int imm) { return L(0x01, dest, it, vf, imm); }
inline u32 ILW(u32 dest, u32 it, u32 is, int imm) { return L(0x04, dest, it, is, imm); }
inline u32 ISW(u32 dest, u32 it, u32 is, int imm) { return L(0x05, dest, it, is, imm); }
inline u32 IADDIU(u32 it, u32 is, u32 imm15) { return (0x08u << 25) | (((imm15 >> 11) & 15) << 21) | (it << 16) | (is << 11) | (imm15 & 0x7FF); }
inline u32 FLAG24(u32 op, u32 imm24) { return (op << 25) | imm24; }
inline u32 FLAG12(u32 op, u32 it, u32 imm12) { return (op << 25) | (((imm12 >> 11) & 1) << 21) | (it << 16) | (imm12 & 0x7FF); }
inline u32 BR(u32 op, u32 it, u32 is, int imm) { return L(op, 0, it, is, imm); }
// DIV/SQRT/RSQRT/EFU field helper: fsf and ftf live in the dest field.
inline u32 SF(u32 fsf, u32 ftf) { return fsf | (ftf << 2); }

struct Prog {
  std::vector<u64> w;
  void add(u32 up, u32 lo, u32 flags = 0) { w.push_back((static_cast<u64>(up | flags) << 32) | lo); }
  void nops(int n) { for (int i = 0; i < n; ++i) add(UNOP, LNOP); }
  void end() { add(UNOP, LNOP, kE); add(UNOP, LNOP); }
  u32 pc() const { return static_cast<u32>(w.size()); }
};

struct Sink : ps2rt::GifSink {
  struct Rec { int path; std::vector<std::uint8_t> bytes; };
  std::vector<Rec> recs;
  void submit(int path, const std::uint8_t* d, std::size_t qw) override { recs.push_back({path, std::vector<std::uint8_t>(d, d + qw * 16)}); }
  std::vector<std::uint8_t> all(int path) const {
    std::vector<std::uint8_t> r;
    for (const Rec& x : recs) if (x.path == path) r.insert(r.end(), x.bytes.begin(), x.bytes.end());
    return r;
  }
};

struct Rig {
  ps2rt::Memory mem;
  Sink sink;
  ps2rt::Vif1 vif{mem, sink};
  std::uint8_t* d() { return vif.vu1_data(); }
  u32 rd(u32 q, int lane) { u32 v; std::memcpy(&v, d() + q * 16 + lane * 4, 4); return v; }
  void wr(u32 q, u32 x, u32 y, u32 z, u32 w) { u32 v[4] = {x, y, z, w}; std::memcpy(d() + q * 16, v, 16); }
  void wrf(u32 q, float x, float y, float z, float w) { wr(q, fb(x), fb(y), fb(z), fb(w)); }
  void send(const std::vector<u32>& words) { vif.write_words(reinterpret_cast<const std::uint8_t*>(words.data()), words.size()); }
  void upload(const Prog& p, u32 at = 0) {
    std::vector<u32> v;
    v.push_back((0x4Au << 24) | ((p.pc() & 0xFF) << 16) | at);
    for (u64 x : p.w) { v.push_back(static_cast<u32>(x)); v.push_back(static_cast<u32>(x >> 32)); }
    send(v);
  }
  void mscal(u32 addr) { send({(0x14u << 24) | addr}); }
  void mscnt() { send({0x17u << 24}); }
  void run(const Prog& p) { upload(p); mscal(0); }
};

inline int& failures() { static int n = 0; return n; }
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++t::failures(); } } while (0)
#define CHECK_EQ(a, b) do { const unsigned long long va_ = (a), vb_ = (b); if (va_ != vb_) { std::printf("FAIL %s:%d: %s == %s (0x%llx vs 0x%llx)\n", __FILE__, __LINE__, #a, #b, va_, vb_); ++t::failures(); } } while (0)
#define CHECK_F(a, b) CHECK_EQ(static_cast<u32>(a), t::fb(static_cast<float>(b)))

}  // namespace t
