// SPDX-License-Identifier: GPL-3.0-or-later
// The small x86-64 assembler of the VU1 back end (vu1_jit.cpp): VEX encodings for the vector instructions, REX for the integer ones.
#pragma once

#include <cstddef>
#include <initializer_list>
#include <vector>

#include "ps2rt/cpu.hpp"

namespace ps2rt::vu1::jit {

enum : int { RAX, RCX, RDX, RBX, RSP, RBP, RSI, RDI, R8, R9, R10, R11, R12, R13, R14, R15 };
enum : int { kCcB = 2, kCcAe = 3, kCcE = 4, kCcNe = 5, kCcL = 12, kCcGe = 13, kCcLe = 14, kCcG = 15 };

struct Mem {
  int base, index, scale;  // index -1: none; scale is the shift (0..3)
  s32 disp;
};
constexpr Mem mem(int base, s32 disp) { return {base, -1, 0, disp}; }
constexpr Mem memx(int base, int index, int scale, s32 disp) { return {base, index, scale, disp}; }

struct Label {
  int pos = -1;
  std::vector<int> refs;
};

class Asm {
public:
  std::vector<u8> b;

  void byte(u32 v) { b.push_back(static_cast<u8>(v)); }
  void imm32(u32 v) { for (int i = 0; i < 4; ++i) byte(v >> (8 * i)); }
  void imm64(u64 v) { imm32(static_cast<u32>(v)); imm32(static_cast<u32>(v >> 32)); }

  void modrm_mem(int reg, const Mem& m) {
    const int base = m.base & 7;
    const bool sib = m.index >= 0 || base == 4;
    int mod;
    if (m.disp == 0 && base != 5) mod = 0;
    else if (m.disp >= -128 && m.disp <= 127) mod = 1;
    else mod = 2;
    byte((mod << 6) | ((reg & 7) << 3) | (sib ? 4 : base));
    if (sib) byte((m.scale << 6) | ((m.index >= 0 ? (m.index & 7) : 4) << 3) | base);
    if (mod == 1) byte(static_cast<u32>(m.disp));
    else if (mod == 2) imm32(static_cast<u32>(m.disp));
  }
  void modrm_reg(int reg, int rm) { byte(0xC0 | ((reg & 7) << 3) | (rm & 7)); }

  // VEX prefix; reg, vvvv, x (index) and rm/base are register numbers, W is always 0 here
  void vex(int pp, int map, int L, int reg, int vvvv, int x, int rm) {
    const int r = (~reg >> 3) & 1, xx = (~x >> 3) & 1, bb = (~rm >> 3) & 1, vv = ~vvvv & 15;
    if (map == 1 && xx && bb) {
      byte(0xC5);
      byte((r << 7) | (vv << 3) | (L << 2) | pp);
    } else {
      byte(0xC4);
      byte((r << 7) | (xx << 6) | (bb << 5) | map);
      byte((vv << 3) | (L << 2) | pp);
    }
  }
  void vm(int op, int pp, int map, int L, int reg, int vvvv, const Mem& m, int ib = -1) {
    vex(pp, map, L, reg, vvvv, m.index >= 0 ? m.index : 0, m.base);
    byte(op);
    modrm_mem(reg, m);
    if (ib >= 0) byte(ib);
  }
  void vr(int op, int pp, int map, int L, int reg, int vvvv, int rm, int ib = -1) {
    vex(pp, map, L, reg, vvvv, 0, rm);
    byte(op);
    modrm_reg(reg, rm);
    if (ib >= 0) byte(ib);
  }

  // integer instructions
  void rex(bool w, int reg, int index, int base) {
    const int v = 0x40 | (w ? 8 : 0) | (((reg >> 3) & 1) << 2) | (((index >> 3) & 1) << 1) | ((base >> 3) & 1);
    if (v != 0x40) byte(v);
  }
  void gm(bool w, std::initializer_list<u8> op, int reg, const Mem& m, bool p66 = false) {
    if (p66) byte(0x66);
    rex(w, reg, m.index >= 0 ? m.index : 0, m.base);
    for (u8 o : op) byte(o);
    modrm_mem(reg, m);
  }
  void gr(bool w, std::initializer_list<u8> op, int reg, int rm) {
    rex(w, reg, 0, rm);
    for (u8 o : op) byte(o);
    modrm_reg(reg, rm);
  }
  void mov_rm32(int r, const Mem& m) { gm(false, {0x8B}, r, m); }
  void mov_mr32(const Mem& m, int r) { gm(false, {0x89}, r, m); }
  void mov_rm64(int r, const Mem& m) { gm(true, {0x8B}, r, m); }
  void mov_mr64(const Mem& m, int r) { gm(true, {0x89}, r, m); }
  void mov_mr16(const Mem& m, int r) { gm(false, {0x89}, r, m, true); }
  void mov_mi32(const Mem& m, u32 v) { gm(false, {0xC7}, 0, m); imm32(v); }
  void movzx_rm16(int r, const Mem& m) { gm(false, {0x0F, 0xB7}, r, m); }
  void movsx_rm16(int r, const Mem& m) { gm(false, {0x0F, 0xBF}, r, m); }
  void add_rm32(int r, const Mem& m) { gm(false, {0x03}, r, m); }
  void sub_rm32(int r, const Mem& m) { gm(false, {0x2B}, r, m); }
  void and_rm32(int r, const Mem& m) { gm(false, {0x23}, r, m); }
  void or_rm32(int r, const Mem& m) { gm(false, {0x0B}, r, m); }
  void sub_rm64(int r, const Mem& m) { gm(true, {0x2B}, r, m); }
  void cmp_ri64_8(int r, u32 v) { gr(true, {0x83}, 7, r); byte(v); }
  void cmp_rr32(int a, int b2) { gr(false, {0x39}, b2, a); }  // a - b2
  void movsx_rr16(int dst, int src) { gr(false, {0x0F, 0xBF}, dst, src); }
  void lea(int r, const Mem& m) { gm(true, {0x8D}, r, m); }
  void mov_rr64(int dst, int src) { gr(true, {0x89}, src, dst); }
  void mov_rr32(int dst, int src) { gr(false, {0x89}, src, dst); }
  void mov_ri64(int r, u64 v) { rex(true, 0, 0, r); byte(0xB8 + (r & 7)); imm64(v); }
  void mov_ri32(int r, u32 v) { rex(false, 0, 0, r); byte(0xB8 + (r & 7)); imm32(v); }
  void add_ri32(int r, u32 v) { gr(false, {0x81}, 0, r); imm32(v); }
  void and_ri32(int r, u32 v) { gr(false, {0x81}, 4, r); imm32(v); }
  void cmp_ri32(int r, u32 v) { gr(false, {0x81}, 7, r); imm32(v); }
  void shl_ri32(int r, int n) { gr(false, {0xC1}, 4, r); byte(static_cast<u32>(n)); }
  void add_rr32(int dst, int src) { gr(false, {0x01}, src, dst); }
  void cmp_rr64(int a, int b2) { gr(true, {0x39}, b2, a); }  // a - b2
  void cmp_mi8(const Mem& m, u32 v) { gm(false, {0x80}, 7, m); byte(v); }
  void cmp_mi32_8(const Mem& m, u32 v) { gm(false, {0x83}, 7, m); byte(v); }
  void sub_ri64(int r, u32 v) { gr(true, {0x81}, 5, r); imm32(v); }
  void add_ri64(int r, u32 v) { gr(true, {0x81}, 0, r); imm32(v); }
  void push(int r) { if (r >= 8) byte(0x41); byte(0x50 + (r & 7)); }
  void pop(int r) { if (r >= 8) byte(0x41); byte(0x58 + (r & 7)); }
  void ret() { byte(0xC3); }
  void call_rax() { gr(false, {0xFF}, 2, RAX); }
  void vzeroupper() { byte(0xC5); byte(0xF8); byte(0x77); }

  void jcc(int cc, Label& l) { byte(0x0F); byte(0x80 + static_cast<u32>(cc)); l.refs.push_back(static_cast<int>(b.size())); imm32(0); }
  void jmp(Label& l) { byte(0xE9); l.refs.push_back(static_cast<int>(b.size())); imm32(0); }
  void bind(Label& l) {
    l.pos = static_cast<int>(b.size());
    for (int r : l.refs) patch(r, l.pos - (r + 4));
    l.refs.clear();
  }
  void patch(int at, s32 v) { for (int i = 0; i < 4; ++i) b[static_cast<std::size_t>(at + i)] = static_cast<u8>(static_cast<u32>(v) >> (8 * i)); }
};

}  // namespace ps2rt::vu1::jit
