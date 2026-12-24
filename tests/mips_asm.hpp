// SPDX-License-Identifier: GPL-3.0-or-later
// A very small assembler for the test programs: the instructions they need, labels with fixups, and an ELF writer.
#pragma once

#include <cstdint>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace mips {

using u32 = std::uint32_t;
enum Reg : unsigned { zero, at, v0, v1, a0, a1, a2, a3, t0, t1, t2, t3, t4, t5, t6, t7, s0, s1, s2, s3, s4, s5, s6, s7, t8, t9, k0, k1, gp, sp, fp, ra };

class Asm {
public:
  explicit Asm(u32 base) : base_(base) {}
  u32 here() const { return base_ + 4 * static_cast<u32>(w_.size()); }
  void label(const std::string& n) { labels_[n] = here(); }
  u32 addr(const std::string& n) const {
    const auto it = labels_.find(n);
    if (it == labels_.end()) throw std::runtime_error("undefined label " + n);
    return it->second;
  }
  void emit(u32 w) { w_.push_back(w); }
  const std::vector<u32>& words() const { return w_; }

  // R, I and J formats.
  static u32 r(unsigned rs, unsigned rt, unsigned rd, unsigned sa, unsigned funct) { return (rs << 21) | (rt << 16) | (rd << 11) | (sa << 6) | funct; }
  static u32 i(unsigned op, unsigned rs, unsigned rt, int imm) { return (op << 26) | (rs << 21) | (rt << 16) | (static_cast<u32>(imm) & 0xFFFF); }

  void nop() { emit(0); }
  void addiu(unsigned rt, unsigned rs, int imm) { emit(i(9, rs, rt, imm)); }
  void slti(unsigned rt, unsigned rs, int imm) { emit(i(0xA, rs, rt, imm)); }
  void sltiu(unsigned rt, unsigned rs, int imm) { emit(i(0xB, rs, rt, imm)); }
  void ori(unsigned rt, unsigned rs, int imm) { emit(i(0xD, rs, rt, imm)); }
  void lui(unsigned rt, int imm) { emit(i(0xF, 0, rt, imm)); }
  void addu(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x21)); }
  void daddu(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x2D)); }
  void subu(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x23)); }
  void slt(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x2A)); }
  void sll(unsigned rd, unsigned rt, unsigned sa) { emit(r(0, rt, rd, sa, 0)); }
  void mult(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x18)); }  // the R5900 form with a destination
  void div(unsigned rs, unsigned rt) { emit(r(rs, rt, 0, 0, 0x1A)); }
  void mflo(unsigned rd) { emit(r(0, 0, rd, 0, 0x12)); }
  void mfhi(unsigned rd) { emit(r(0, 0, rd, 0, 0x10)); }
  void lw(unsigned rt, unsigned rs, int off) { emit(i(0x23, rs, rt, off)); }
  void sw(unsigned rt, unsigned rs, int off) { emit(i(0x2B, rs, rt, off)); }
  void sh(unsigned rt, unsigned rs, int off) { emit(i(0x29, rs, rt, off)); }
  void ld(unsigned rt, unsigned rs, int off) { emit(i(0x37, rs, rt, off)); }
  void sd(unsigned rt, unsigned rs, int off) { emit(i(0x3F, rs, rt, off)); }
  void lwl(unsigned rt, unsigned rs, int off) { emit(i(0x22, rs, rt, off)); }
  void lwr(unsigned rt, unsigned rs, int off) { emit(i(0x26, rs, rt, off)); }
  void lq(unsigned rt, unsigned rs, int off) { emit(i(0x1E, rs, rt, off)); }
  void sq(unsigned rt, unsigned rs, int off) { emit(i(0x1F, rs, rt, off)); }
  void lqc2(unsigned vt, unsigned rs, int off) { emit(i(0x36, rs, vt, off)); }
  void sqc2(unsigned vt, unsigned rs, int off) { emit(i(0x3E, rs, vt, off)); }
  void lwc1(unsigned ft, unsigned rs, int off) { emit(i(0x31, rs, ft, off)); }
  void swc1(unsigned ft, unsigned rs, int off) { emit(i(0x39, rs, ft, off)); }
  void jr(unsigned rs) { emit(r(rs, 0, 0, 0, 8)); }
  void jalr(unsigned rd, unsigned rs) { emit(r(rs, 0, rd, 0, 9)); }
  // COP1 single precision (fmt 0x10) and word (0x14).
  void mtc1(unsigned rt, unsigned fs) { emit((0x11u << 26) | (4u << 21) | (rt << 16) | (fs << 11)); }
  void mfc1(unsigned rt, unsigned fs) { emit((0x11u << 26) | (rt << 16) | (fs << 11)); }
  void fop(unsigned funct, unsigned fd, unsigned fs, unsigned ft) { emit((0x11u << 26) | (0x10u << 21) | (ft << 16) | (fs << 11) | (fd << 6) | funct); }
  void add_s(unsigned fd, unsigned fs, unsigned ft) { fop(0, fd, fs, ft); }
  void mul_s(unsigned fd, unsigned fs, unsigned ft) { fop(2, fd, fs, ft); }
  void cvt_w_s(unsigned fd, unsigned fs) { fop(0x24, fd, fs, 0); }
  // MMI (opcode 0x1C): paddw is MMI0 sa 0, pextlw is MMI0 sa 18.
  void paddw(unsigned rd, unsigned rs, unsigned rt) { emit((0x1Cu << 26) | (rs << 21) | (rt << 16) | (rd << 11) | (0u << 6) | 0x08); }
  void pextlw(unsigned rd, unsigned rs, unsigned rt) { emit((0x1Cu << 26) | (rs << 21) | (rt << 16) | (rd << 11) | (18u << 6) | 0x08); }
  // COP2 macro: vadd.dest vfd, vfs, vft.
  void vadd(unsigned dest, unsigned fd, unsigned fs, unsigned ft) { emit((0x12u << 26) | (1u << 25) | (dest << 21) | (ft << 16) | (fs << 11) | (fd << 6) | 0x28); }

  // Branches and jumps to labels, resolved by finish().
  void beq(unsigned rs, unsigned rt, const std::string& l) { branch(4, rs, rt, l); }
  void bne(unsigned rs, unsigned rt, const std::string& l) { branch(5, rs, rt, l); }
  void beql(unsigned rs, unsigned rt, const std::string& l) { branch(0x14, rs, rt, l); }
  void bnel(unsigned rs, unsigned rt, const std::string& l) { branch(0x15, rs, rt, l); }
  void j(const std::string& l) { jump(2, l); }
  void jal(const std::string& l) { jump(3, l); }
  // la rt, label: lui + addiu with the carry of the low half folded into the high half.
  void la(unsigned rt, const std::string& l) {
    fix_.push_back({w_.size(), l, Kind::Hi});
    lui(rt, 0);
    fix_.push_back({w_.size(), l, Kind::Lo});
    addiu(rt, rt, 0);
  }

  void finish() {
    for (const Fix& f : fix_) {
      const u32 a = addr(f.label);
      u32& w = w_[f.index];
      switch (f.kind) {
        case Kind::Branch: w |= static_cast<u32>((static_cast<int>(a) - static_cast<int>(base_ + 4 * f.index + 4)) >> 2) & 0xFFFF; break;
        case Kind::Jump: w |= (a >> 2) & 0x3FFFFFF; break;
        case Kind::Hi: w |= ((a + 0x8000) >> 16) & 0xFFFF; break;
        case Kind::Lo: w |= a & 0xFFFF; break;
      }
    }
    fix_.clear();
  }

private:
  enum class Kind { Branch, Jump, Hi, Lo };
  struct Fix { std::size_t index; std::string label; Kind kind; };
  void branch(unsigned op, unsigned rs, unsigned rt, const std::string& l) {
    fix_.push_back({w_.size(), l, Kind::Branch});
    emit(i(op, rs, rt, 0));
  }
  void jump(unsigned op, const std::string& l) {
    fix_.push_back({w_.size(), l, Kind::Jump});
    emit(op << 26);
  }
  u32 base_;
  std::vector<u32> w_;
  std::map<std::string, u32> labels_;
  std::vector<Fix> fix_;
};

struct Segment {
  u32 vaddr, filesz, memsz, flags;
  std::vector<std::uint8_t> data;
};

inline void put32(std::vector<std::uint8_t>& b, std::size_t at, u32 v) {
  for (int k = 0; k < 4; ++k) b[at + k] = static_cast<std::uint8_t>(v >> (8 * k));
}
inline void put16(std::vector<std::uint8_t>& b, std::size_t at, std::uint16_t v) {
  b[at] = static_cast<std::uint8_t>(v & 255);
  b[at + 1] = static_cast<std::uint8_t>(v >> 8);
}

inline std::vector<std::uint8_t> words_to_bytes(const std::vector<u32>& w) {
  std::vector<std::uint8_t> b(w.size() * 4);
  for (std::size_t k = 0; k < w.size(); ++k) put32(b, k * 4, w[k]);
  return b;
}

// ELF32, little endian, MIPS, with the R5900 e_flags.
inline std::vector<std::uint8_t> make_elf(u32 entry, const std::vector<Segment>& segs) {
  std::vector<std::uint8_t> b(52 + 32 * segs.size(), 0);
  std::memcpy(b.data(), "\x7f" "ELF", 4);
  b[4] = 1; b[5] = 1; b[6] = 1;
  put16(b, 16, 2); put16(b, 18, 8);
  put32(b, 20, 1); put32(b, 24, entry); put32(b, 28, 52); put32(b, 36, 0x20924000);
  put16(b, 40, 52); put16(b, 42, 32); put16(b, 44, static_cast<std::uint16_t>(segs.size()));
  u32 off = static_cast<u32>(b.size());
  for (std::size_t k = 0; k < segs.size(); ++k) {
    const std::size_t ph = 52 + 32 * k;
    put32(b, ph, 1); put32(b, ph + 4, off); put32(b, ph + 8, segs[k].vaddr); put32(b, ph + 12, segs[k].vaddr);
    put32(b, ph + 16, segs[k].filesz); put32(b, ph + 20, segs[k].memsz); put32(b, ph + 24, segs[k].flags);
    off += segs[k].filesz;
  }
  for (const auto& s : segs) b.insert(b.end(), s.data.begin(), s.data.end());
  return b;
}

}  // namespace mips
