// SPDX-License-Identifier: GPL-3.0-or-later
// Semantics of the integer, MMI, load/store and COP0 instructions. Recompiled code calls these with constant register
// numbers, so each one compiles down to a few host instructions. A 32-bit result is sign extended into the low 64 bits and
// the high 64 bits of a register are kept; only the MMI, lq and COP2 instructions write all 128.
//
// Deviations from the hardware, all deliberate: add/addi/dadd/dsub/dsubi do not trap on overflow (they wrap like addu), the
// instructions that would raise an exception on unaligned data (lw, lh, ld, sw ...) access the bytes as they are, and
// cache/pref/sync/tlb* are no-ops.
#pragma once

#include <cstring>

#include "ps2rt/cpu.hpp"

namespace ps2rt {

// ---- register access ------------------------------------------------------------------------------------------------
// $zero reads as a constant: the register numbers are constants in recompiled code, so no load of r[0] is made.
inline u64 U(const Cpu& c, unsigned i) { return i ? c.r[i].d[0] : 0; }
inline s64 S(const Cpu& c, unsigned i) { return i ? c.r[i].sd[0] : 0; }
inline u32 W(const Cpu& c, unsigned i) { return i ? c.r[i].w[0] : 0; }
inline s32 SW(const Cpu& c, unsigned i) { return i ? c.r[i].sw[0] : 0; }
inline void wd(Cpu& c, unsigned rd, u64 v) { if (rd) c.r[rd].d[0] = v; }
inline void ws(Cpu& c, unsigned rd, s32 v) { if (rd) c.r[rd].sd[0] = v; }
inline void w128(Cpu& c, unsigned rd, const Reg128& v) { if (rd) c.r[rd] = v; }

// ---- ALU -----------------------------------------------------------------------------------------------------------
inline void op_add(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { ws(c, rd, static_cast<s32>(W(c, rs) + W(c, rt))); }
inline void op_addu(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { ws(c, rd, static_cast<s32>(W(c, rs) + W(c, rt))); }
inline void op_sub(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { ws(c, rd, static_cast<s32>(W(c, rs) - W(c, rt))); }
inline void op_subu(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { ws(c, rd, static_cast<s32>(W(c, rs) - W(c, rt))); }
inline void op_dadd(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, U(c, rs) + U(c, rt)); }
inline void op_daddu(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, U(c, rs) + U(c, rt)); }
inline void op_dsub(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, U(c, rs) - U(c, rt)); }
inline void op_dsubu(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, U(c, rs) - U(c, rt)); }
inline void op_and(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, U(c, rs) & U(c, rt)); }
inline void op_or(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, U(c, rs) | U(c, rt)); }
inline void op_xor(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, U(c, rs) ^ U(c, rt)); }
inline void op_nor(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, ~(U(c, rs) | U(c, rt))); }
inline void op_slt(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, S(c, rs) < S(c, rt)); }
inline void op_sltu(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { wd(c, rd, U(c, rs) < U(c, rt)); }
inline void op_movz(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { if (U(c, rt) == 0) wd(c, rd, U(c, rs)); }
inline void op_movn(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { if (U(c, rt) != 0) wd(c, rd, U(c, rs)); }

inline void op_addi(Cpu& c, unsigned rt, unsigned rs, s32 imm) { ws(c, rt, static_cast<s32>(W(c, rs) + static_cast<u32>(imm))); }
inline void op_addiu(Cpu& c, unsigned rt, unsigned rs, s32 imm) { ws(c, rt, static_cast<s32>(W(c, rs) + static_cast<u32>(imm))); }
inline void op_daddi(Cpu& c, unsigned rt, unsigned rs, s32 imm) { wd(c, rt, U(c, rs) + static_cast<u64>(static_cast<s64>(imm))); }
inline void op_daddiu(Cpu& c, unsigned rt, unsigned rs, s32 imm) { wd(c, rt, U(c, rs) + static_cast<u64>(static_cast<s64>(imm))); }
inline void op_slti(Cpu& c, unsigned rt, unsigned rs, s32 imm) { wd(c, rt, S(c, rs) < static_cast<s64>(imm)); }
inline void op_sltiu(Cpu& c, unsigned rt, unsigned rs, s32 imm) { wd(c, rt, U(c, rs) < static_cast<u64>(static_cast<s64>(imm))); }
inline void op_andi(Cpu& c, unsigned rt, unsigned rs, u32 imm) { wd(c, rt, U(c, rs) & imm); }
inline void op_ori(Cpu& c, unsigned rt, unsigned rs, u32 imm) { wd(c, rt, U(c, rs) | imm); }
inline void op_xori(Cpu& c, unsigned rt, unsigned rs, u32 imm) { wd(c, rt, U(c, rs) ^ imm); }
inline void op_lui(Cpu& c, unsigned rt, u32 imm) { ws(c, rt, static_cast<s32>(imm << 16)); }

inline void op_sll(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { ws(c, rd, static_cast<s32>(W(c, rt) << sa)); }
inline void op_srl(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { ws(c, rd, static_cast<s32>(W(c, rt) >> sa)); }
inline void op_sra(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { ws(c, rd, SW(c, rt) >> sa); }
inline void op_sllv(Cpu& c, unsigned rd, unsigned rt, unsigned rs) { ws(c, rd, static_cast<s32>(W(c, rt) << (W(c, rs) & 31))); }
inline void op_srlv(Cpu& c, unsigned rd, unsigned rt, unsigned rs) { ws(c, rd, static_cast<s32>(W(c, rt) >> (W(c, rs) & 31))); }
inline void op_srav(Cpu& c, unsigned rd, unsigned rt, unsigned rs) { ws(c, rd, SW(c, rt) >> (W(c, rs) & 31)); }
inline void op_dsll(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { wd(c, rd, U(c, rt) << sa); }
inline void op_dsrl(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { wd(c, rd, U(c, rt) >> sa); }
inline void op_dsra(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { wd(c, rd, static_cast<u64>(S(c, rt) >> sa)); }
inline void op_dsll32(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { wd(c, rd, U(c, rt) << (sa + 32)); }
inline void op_dsrl32(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { wd(c, rd, U(c, rt) >> (sa + 32)); }
inline void op_dsra32(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { wd(c, rd, static_cast<u64>(S(c, rt) >> (sa + 32))); }
inline void op_dsllv(Cpu& c, unsigned rd, unsigned rt, unsigned rs) { wd(c, rd, U(c, rt) << (U(c, rs) & 63)); }
inline void op_dsrlv(Cpu& c, unsigned rd, unsigned rt, unsigned rs) { wd(c, rd, U(c, rt) >> (U(c, rs) & 63)); }
inline void op_dsrav(Cpu& c, unsigned rd, unsigned rt, unsigned rs) { wd(c, rd, static_cast<u64>(S(c, rt) >> (U(c, rs) & 63))); }

// ---- multiply and divide: pipeline 0 is HI/LO.d[0], pipeline 1 (the *1 instructions) is d[1] --------------------------
namespace detail {
inline void set_hilo(Cpu& c, int p, s64 lo, s64 hi) { c.lo.sd[p] = lo; c.hi.sd[p] = hi; }
inline void mul(Cpu& c, int p, unsigned rd, s64 prod) {
  set_hilo(c, p, static_cast<s32>(prod), static_cast<s32>(prod >> 32));
  if (rd) c.r[rd].sd[0] = c.lo.sd[p];
}
inline void madd(Cpu& c, int p, unsigned rd, s64 prod) {
  const s64 acc = static_cast<s64>((static_cast<u64>(c.hi.w[2 * p]) << 32) | c.lo.w[2 * p]) + prod;
  mul(c, p, rd, acc);
}
inline void div_s(Cpu& c, int p, s32 a, s32 b) {
  if (b == 0) set_hilo(c, p, a < 0 ? 1 : -1, a);
  else if (a == INT32_MIN && b == -1) set_hilo(c, p, INT32_MIN, 0);
  else set_hilo(c, p, a / b, a % b);
}
inline void div_u(Cpu& c, int p, u32 a, u32 b) {
  if (b == 0) set_hilo(c, p, -1, static_cast<s32>(a));
  else set_hilo(c, p, static_cast<s32>(a / b), static_cast<s32>(a % b));
}
}  // namespace detail

inline void op_mult(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { detail::mul(c, 0, rd, static_cast<s64>(SW(c, rs)) * SW(c, rt)); }
inline void op_multu(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { detail::mul(c, 0, rd, static_cast<s64>(static_cast<u64>(W(c, rs)) * W(c, rt))); }
inline void op_mult1(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { detail::mul(c, 1, rd, static_cast<s64>(SW(c, rs)) * SW(c, rt)); }
inline void op_multu1(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { detail::mul(c, 1, rd, static_cast<s64>(static_cast<u64>(W(c, rs)) * W(c, rt))); }
inline void op_madd(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { detail::madd(c, 0, rd, static_cast<s64>(SW(c, rs)) * SW(c, rt)); }
inline void op_maddu(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { detail::madd(c, 0, rd, static_cast<s64>(static_cast<u64>(W(c, rs)) * W(c, rt))); }
inline void op_madd1(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { detail::madd(c, 1, rd, static_cast<s64>(SW(c, rs)) * SW(c, rt)); }
inline void op_maddu1(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { detail::madd(c, 1, rd, static_cast<s64>(static_cast<u64>(W(c, rs)) * W(c, rt))); }
inline void op_div(Cpu& c, unsigned rs, unsigned rt) { detail::div_s(c, 0, SW(c, rs), SW(c, rt)); }
inline void op_divu(Cpu& c, unsigned rs, unsigned rt) { detail::div_u(c, 0, W(c, rs), W(c, rt)); }
inline void op_div1(Cpu& c, unsigned rs, unsigned rt) { detail::div_s(c, 1, SW(c, rs), SW(c, rt)); }
inline void op_divu1(Cpu& c, unsigned rs, unsigned rt) { detail::div_u(c, 1, W(c, rs), W(c, rt)); }
inline void op_mfhi(Cpu& c, unsigned rd) { wd(c, rd, c.hi.d[0]); }
inline void op_mflo(Cpu& c, unsigned rd) { wd(c, rd, c.lo.d[0]); }
inline void op_mfhi1(Cpu& c, unsigned rd) { wd(c, rd, c.hi.d[1]); }
inline void op_mflo1(Cpu& c, unsigned rd) { wd(c, rd, c.lo.d[1]); }
inline void op_mthi(Cpu& c, unsigned rs) { c.hi.d[0] = U(c, rs); }
inline void op_mtlo(Cpu& c, unsigned rs) { c.lo.d[0] = U(c, rs); }
inline void op_mthi1(Cpu& c, unsigned rs) { c.hi.d[1] = U(c, rs); }
inline void op_mtlo1(Cpu& c, unsigned rs) { c.lo.d[1] = U(c, rs); }
// SA counts bytes (0..15): qfsrv shifts by 8 * SA bits.
inline void op_mfsa(Cpu& c, unsigned rd) { wd(c, rd, c.sa); }
inline void op_mtsa(Cpu& c, unsigned rs) { c.sa = W(c, rs) & 0xF; }
inline void op_mtsab(Cpu& c, unsigned rs, s32 imm) { c.sa = (W(c, rs) & 0xF) ^ (static_cast<u32>(imm) & 0xF); }
inline void op_mtsah(Cpu& c, unsigned rs, s32 imm) { c.sa = ((W(c, rs) & 0x7) ^ (static_cast<u32>(imm) & 0x7)) << 1; }

// ---- loads and stores ---------------------------------------------------------------------------------------------
inline u32 ea(const Cpu& c, unsigned rs, s32 off) { return static_cast<u32>(c.r[rs].w[0] + static_cast<u32>(off)); }
inline void op_lb(Cpu& c, unsigned rt, unsigned rs, s32 o) { wd(c, rt, static_cast<u64>(static_cast<s64>(c.mem->rd<s8>(ea(c, rs, o))))); }
inline void op_lbu(Cpu& c, unsigned rt, unsigned rs, s32 o) { wd(c, rt, c.mem->rd<u8>(ea(c, rs, o))); }
inline void op_lh(Cpu& c, unsigned rt, unsigned rs, s32 o) { wd(c, rt, static_cast<u64>(static_cast<s64>(c.mem->rd<s16>(ea(c, rs, o))))); }
inline void op_lhu(Cpu& c, unsigned rt, unsigned rs, s32 o) { wd(c, rt, c.mem->rd<u16>(ea(c, rs, o))); }
inline void op_lw(Cpu& c, unsigned rt, unsigned rs, s32 o) { wd(c, rt, static_cast<u64>(static_cast<s64>(c.mem->rd<s32>(ea(c, rs, o))))); }
inline void op_lwu(Cpu& c, unsigned rt, unsigned rs, s32 o) { wd(c, rt, c.mem->rd<u32>(ea(c, rs, o))); }
inline void op_ld(Cpu& c, unsigned rt, unsigned rs, s32 o) { wd(c, rt, c.mem->rd<u64>(ea(c, rs, o))); }
inline void op_lq(Cpu& c, unsigned rt, unsigned rs, s32 o) { const Reg128 v = c.mem->rd128(ea(c, rs, o)); w128(c, rt, v); }
inline void op_sb(Cpu& c, unsigned rt, unsigned rs, s32 o) { c.mem->wr<u8>(ea(c, rs, o), static_cast<u8>(U(c, rt))); }
inline void op_sh(Cpu& c, unsigned rt, unsigned rs, s32 o) { c.mem->wr<u16>(ea(c, rs, o), static_cast<u16>(U(c, rt))); }
inline void op_sw(Cpu& c, unsigned rt, unsigned rs, s32 o) { c.mem->wr<u32>(ea(c, rs, o), W(c, rt)); }
inline void op_sd(Cpu& c, unsigned rt, unsigned rs, s32 o) { c.mem->wr<u64>(ea(c, rs, o), U(c, rt)); }
inline void op_sq(Cpu& c, unsigned rt, unsigned rs, s32 o) { c.mem->wr128(ea(c, rs, o), c.r[rt]); }

// Unaligned accesses, little endian. The load-left/load-right pairs rebuild a word from the bytes either side of an
// alignment boundary; lwl always sign extends its result, lwr only when it loads the whole word.
inline void op_lwl(Cpu& c, unsigned rt, unsigned rs, s32 o) {
  const u32 a = ea(c, rs, o), sh = (a & 3) * 8, mem = c.mem->rd<u32>(a & ~3u);
  if (rt) c.r[rt].sd[0] = static_cast<s32>((W(c, rt) & (0x00FFFFFFu >> sh)) | (mem << (24 - sh)));
}
inline void op_lwr(Cpu& c, unsigned rt, unsigned rs, s32 o) {
  const u32 a = ea(c, rs, o), sh = (a & 3) * 8, mem = c.mem->rd<u32>(a & ~3u);
  if (!rt) return;
  if (sh == 0) c.r[rt].sd[0] = static_cast<s32>(mem);
  else c.r[rt].w[0] = (W(c, rt) & (0xFFFFFF00u << (24 - sh))) | (mem >> sh);
}
inline void op_ldl(Cpu& c, unsigned rt, unsigned rs, s32 o) {
  const u32 a = ea(c, rs, o), sh = (a & 7) * 8;
  const u64 mem = c.mem->rd<u64>(a & ~7u);
  if (rt) c.r[rt].d[0] = (U(c, rt) & (0x00FFFFFFFFFFFFFFull >> sh)) | (mem << (56 - sh));
}
inline void op_ldr(Cpu& c, unsigned rt, unsigned rs, s32 o) {
  const u32 a = ea(c, rs, o), sh = (a & 7) * 8;
  const u64 mem = c.mem->rd<u64>(a & ~7u);
  if (!rt) return;
  c.r[rt].d[0] = sh == 0 ? mem : (U(c, rt) & (0xFFFFFFFFFFFFFF00ull << (56 - sh))) | (mem >> sh);
}
inline void op_swl(Cpu& c, unsigned rt, unsigned rs, s32 o) {
  const u32 a = ea(c, rs, o), sh = (a & 3) * 8;
  const u32 mem = c.mem->rd<u32>(a & ~3u);
  c.mem->wr<u32>(a & ~3u, (W(c, rt) >> (24 - sh)) | (mem & (0xFFFFFF00u << sh)));
}
inline void op_swr(Cpu& c, unsigned rt, unsigned rs, s32 o) {
  const u32 a = ea(c, rs, o), sh = (a & 3) * 8;
  const u32 mem = c.mem->rd<u32>(a & ~3u);
  c.mem->wr<u32>(a & ~3u, (W(c, rt) << sh) | (mem & (0x00FFFFFFu >> (24 - sh))));
}
inline void op_sdl(Cpu& c, unsigned rt, unsigned rs, s32 o) {
  const u32 a = ea(c, rs, o), sh = (a & 7) * 8;
  const u64 mem = c.mem->rd<u64>(a & ~7u);
  c.mem->wr<u64>(a & ~7u, (U(c, rt) >> (56 - sh)) | (mem & (0xFFFFFFFFFFFFFF00ull << sh)));
}
inline void op_sdr(Cpu& c, unsigned rt, unsigned rs, s32 o) {
  const u32 a = ea(c, rs, o), sh = (a & 7) * 8;
  const u64 mem = c.mem->rd<u64>(a & ~7u);
  c.mem->wr<u64>(a & ~7u, (U(c, rt) << sh) | (mem & (0x00FFFFFFFFFFFFFFull >> (56 - sh))));
}

// ---- COP0 and system ----------------------------------------------------------------------------------------------
inline void op_mfc0(Cpu& c, unsigned rt, unsigned rd) { ws(c, rt, static_cast<s32>(rd == 9 ? guest_count(c) : c.cop0[rd & 31])); }
inline void op_mtc0(Cpu& c, unsigned rt, unsigned rd) { c.cop0[rd & 31] = W(c, rt); }
inline void op_ei(Cpu& c) { c.cop0[12] |= 0x10000; }   // Status.EIE
inline void op_di(Cpu& c) { c.cop0[12] &= ~0x10000u; }
// eret leaves the exception level: ERL if it is set, else EXL. The recompiled function then returns to its caller: libkernel's
// routines that run with interrupts off set ErrorEPC to $ra before eret, so the two are the same place.
inline void op_eret(Cpu& c) { c.cop0[12] &= (c.cop0[12] & 4) ? ~4u : ~2u; }
inline void op_nop(Cpu&) {}

}  // namespace ps2rt
