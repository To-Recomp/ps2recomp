// SPDX-License-Identifier: GPL-3.0-or-later
// A very small R3000A assembler for the PlayStation 1 test programs: labels with fixups and a PS-X EXE writer.
#pragma once

#include <cstdint>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace ps1asm {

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
  void word(u32 w) { emit(w); }
  void word_label(const std::string& l) { fix_.push_back({w_.size(), l, Word}); emit(0); }

  static u32 r(unsigned rs, unsigned rt, unsigned rd, unsigned sa, unsigned funct) { return (rs << 21) | (rt << 16) | (rd << 11) | (sa << 6) | funct; }
  static u32 i(unsigned op, unsigned rs, unsigned rt, int imm) { return (op << 26) | (rs << 21) | (rt << 16) | (static_cast<u32>(imm) & 0xFFFF); }

  void nop() { emit(0); }
  // ALU
  void sll(unsigned rd, unsigned rt, unsigned sa) { emit(r(0, rt, rd, sa, 0x00)); }
  void srl(unsigned rd, unsigned rt, unsigned sa) { emit(r(0, rt, rd, sa, 0x02)); }
  void sra(unsigned rd, unsigned rt, unsigned sa) { emit(r(0, rt, rd, sa, 0x03)); }
  void sllv(unsigned rd, unsigned rt, unsigned rs) { emit(r(rs, rt, rd, 0, 0x04)); }
  void srlv(unsigned rd, unsigned rt, unsigned rs) { emit(r(rs, rt, rd, 0, 0x06)); }
  void srav(unsigned rd, unsigned rt, unsigned rs) { emit(r(rs, rt, rd, 0, 0x07)); }
  void add(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x20)); }
  void addu(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x21)); }
  void sub(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x22)); }
  void subu(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x23)); }
  void and_(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x24)); }
  void or_(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x25)); }
  void xor_(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x26)); }
  void nor(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x27)); }
  void slt(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x2A)); }
  void sltu(unsigned rd, unsigned rs, unsigned rt) { emit(r(rs, rt, rd, 0, 0x2B)); }
  void addi(unsigned rt, unsigned rs, int imm) { emit(i(0x8, rs, rt, imm)); }
  void addiu(unsigned rt, unsigned rs, int imm) { emit(i(0x9, rs, rt, imm)); }
  void slti(unsigned rt, unsigned rs, int imm) { emit(i(0xA, rs, rt, imm)); }
  void sltiu(unsigned rt, unsigned rs, int imm) { emit(i(0xB, rs, rt, imm)); }
  void andi(unsigned rt, unsigned rs, int imm) { emit(i(0xC, rs, rt, imm)); }
  void ori(unsigned rt, unsigned rs, int imm) { emit(i(0xD, rs, rt, imm)); }
  void xori(unsigned rt, unsigned rs, int imm) { emit(i(0xE, rs, rt, imm)); }
  void lui(unsigned rt, int imm) { emit(i(0xF, 0, rt, imm)); }
  void li(unsigned rt, u32 v) {  // always two instructions, so that programs stay easy to count
    lui(rt, static_cast<int>(v >> 16));
    ori(rt, rt, static_cast<int>(v & 0xFFFF));
  }
  void move(unsigned rd, unsigned rs) { addu(rd, rs, zero); }
  // Multiply / divide
  void mult(unsigned rs, unsigned rt) { emit(r(rs, rt, 0, 0, 0x18)); }
  void multu(unsigned rs, unsigned rt) { emit(r(rs, rt, 0, 0, 0x19)); }
  void div(unsigned rs, unsigned rt) { emit(r(rs, rt, 0, 0, 0x1A)); }
  void divu(unsigned rs, unsigned rt) { emit(r(rs, rt, 0, 0, 0x1B)); }
  void mfhi(unsigned rd) { emit(r(0, 0, rd, 0, 0x10)); }
  void mthi(unsigned rs) { emit(r(rs, 0, 0, 0, 0x11)); }
  void mflo(unsigned rd) { emit(r(0, 0, rd, 0, 0x12)); }
  void mtlo(unsigned rs) { emit(r(rs, 0, 0, 0, 0x13)); }
  // Memory
  void lb(unsigned rt, unsigned rs, int off) { emit(i(0x20, rs, rt, off)); }
  void lh(unsigned rt, unsigned rs, int off) { emit(i(0x21, rs, rt, off)); }
  void lwl(unsigned rt, unsigned rs, int off) { emit(i(0x22, rs, rt, off)); }
  void lw(unsigned rt, unsigned rs, int off) { emit(i(0x23, rs, rt, off)); }
  void lbu(unsigned rt, unsigned rs, int off) { emit(i(0x24, rs, rt, off)); }
  void lhu(unsigned rt, unsigned rs, int off) { emit(i(0x25, rs, rt, off)); }
  void lwr(unsigned rt, unsigned rs, int off) { emit(i(0x26, rs, rt, off)); }
  void sb(unsigned rt, unsigned rs, int off) { emit(i(0x28, rs, rt, off)); }
  void sh(unsigned rt, unsigned rs, int off) { emit(i(0x29, rs, rt, off)); }
  void swl(unsigned rt, unsigned rs, int off) { emit(i(0x2A, rs, rt, off)); }
  void sw(unsigned rt, unsigned rs, int off) { emit(i(0x2B, rs, rt, off)); }
  void swr(unsigned rt, unsigned rs, int off) { emit(i(0x2E, rs, rt, off)); }
  void lwc2(unsigned gr, unsigned rs, int off) { emit(i(0x32, rs, gr, off)); }
  void swc2(unsigned gr, unsigned rs, int off) { emit(i(0x3A, rs, gr, off)); }
  // Address of a label split for lui / a load or store: `lui_hi` + `lw_lo` reach the label.
  void lui_hi(unsigned rt, const std::string& l) { fix_.push_back({w_.size(), l, Hi}); emit(i(0xF, 0, rt, 0)); }
  void lw_lo(unsigned rt, unsigned rs, const std::string& l) { fix_.push_back({w_.size(), l, Lo}); emit(i(0x23, rs, rt, 0)); }
  void addiu_lo(unsigned rt, unsigned rs, const std::string& l) { fix_.push_back({w_.size(), l, Lo}); emit(i(0x9, rs, rt, 0)); }
  void la(unsigned rt, const std::string& l) { lui_hi(rt, l); addiu_lo(rt, rt, l); }
  // Control flow
  void j(const std::string& l) { fix_.push_back({w_.size(), l, Jump}); emit(0x08000000u); }
  void jal(const std::string& l) { fix_.push_back({w_.size(), l, Jump}); emit(0x0C000000u); }
  void jr(unsigned rs) { emit(r(rs, 0, 0, 0, 0x08)); }
  void jalr(unsigned rd, unsigned rs) { emit(r(rs, 0, rd, 0, 0x09)); }
  void beq(unsigned rs, unsigned rt, const std::string& l) { branch(4, rs, rt, l); }
  void bne(unsigned rs, unsigned rt, const std::string& l) { branch(5, rs, rt, l); }
  void blez(unsigned rs, const std::string& l) { branch(6, rs, 0, l); }
  void bgtz(unsigned rs, const std::string& l) { branch(7, rs, 0, l); }
  void bltz(unsigned rs, const std::string& l) { branch(1, rs, 0, l); }
  void bgez(unsigned rs, const std::string& l) { branch(1, rs, 1, l); }
  void bltzal(unsigned rs, const std::string& l) { branch(1, rs, 0x10, l); }
  void bgezal(unsigned rs, const std::string& l) { branch(1, rs, 0x11, l); }
  void b(const std::string& l) { beq(zero, zero, l); }
  void syscall() { emit(0x0C); }
  void brk(u32 code = 0) { emit((code << 6) | 0x0D); }
  // Coprocessors
  void mfc0(unsigned rt, unsigned rd) { emit(0x40000000u | (rt << 16) | (rd << 11)); }
  void mtc0(unsigned rt, unsigned rd) { emit(0x40800000u | (rt << 16) | (rd << 11)); }
  void rfe() { emit(0x42000010u); }
  void mfc2(unsigned rt, unsigned rd) { emit(0x48000000u | (rt << 16) | (rd << 11)); }
  void cfc2(unsigned rt, unsigned rd) { emit(0x48400000u | (rt << 16) | (rd << 11)); }
  void mtc2(unsigned rt, unsigned rd) { emit(0x48800000u | (rt << 16) | (rd << 11)); }
  void ctc2(unsigned rt, unsigned rd) { emit(0x48C00000u | (rt << 16) | (rd << 11)); }
  void cop2(u32 command) { emit(0x4A000000u | (command & 0x1FFFFFFu)); }

  // The words with every fixup applied.
  std::vector<u32> finish() const {
    std::vector<u32> out = w_;
    for (const Fix& f : fix_) {
      const u32 target = addr(f.label);
      u32& w = out[f.at];
      switch (f.kind) {
        case Branch: {
          const std::int64_t d = (static_cast<std::int64_t>(target) - static_cast<std::int64_t>(base_ + 4 * f.at + 4)) / 4;
          if (d < -32768 || d > 32767) throw std::runtime_error("branch out of range to " + f.label);
          w |= static_cast<u32>(d) & 0xFFFF;
          break;
        }
        case Jump: w |= (target >> 2) & 0x03FFFFFFu; break;
        case Hi: w |= ((target + 0x8000u) >> 16) & 0xFFFF; break;  // the low half is added sign-extended
        case Lo: w |= target & 0xFFFF; break;
        case Word: w = target; break;
      }
    }
    return out;
  }

  // A PS-X EXE: 0x800-byte header, then the text.
  std::vector<std::uint8_t> exe(u32 entry, u32 stack) const {
    const std::vector<u32> words = finish();
    std::vector<std::uint8_t> b(0x800 + words.size() * 4, 0);
    std::memcpy(b.data(), "PS-X EXE", 8);
    auto put = [&](std::size_t at, u32 v) { std::memcpy(b.data() + at, &v, 4); };
    put(0x10, entry);
    put(0x18, base_);
    put(0x1C, static_cast<u32>(words.size() * 4));
    put(0x30, stack);
    std::memcpy(b.data() + 0x800, words.data(), words.size() * 4);
    return b;
  }

private:
  enum Kind { Branch, Jump, Hi, Lo, Word };
  struct Fix { std::size_t at; std::string label; Kind kind; };
  void branch(unsigned op, unsigned rs, unsigned rt, const std::string& l) { fix_.push_back({w_.size(), l, Branch}); emit(i(op, rs, rt, 0)); }

  u32 base_;
  std::vector<u32> w_;
  std::map<std::string, u32> labels_;
  std::vector<Fix> fix_;
};

}  // namespace ps1asm
