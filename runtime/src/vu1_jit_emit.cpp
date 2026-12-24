// SPDX-License-Identifier: GPL-3.0-or-later
// The block writer of the VU1 back end: see vu1_jit_emit.hpp and ADR 0010.
#include "vu1.hpp"

#ifdef PS2RT_VU1_SSE
#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__linux__) || defined(_WIN32))

#include "vu1_jit_emit.hpp"

namespace ps2rt::vu1::jit {

Emit::Emit(Core& c, const blk::Block& blk) : b_(blk) {
  auto off = [&](const void* p) { return static_cast<s32>(static_cast<const u8*>(p) - reinterpret_cast<const u8*>(&c)); };
  o_vf_ = off(&c.vf[0]);
  o_acc_ = off(&c.acc[0]);
  o_q_ = off(&c.q);
  o_i_ = off(&c.i);
  o_vi_ = off(&c.vi[0]);
  o_data_ = off(&c.data[0]);
  o_cycle_ = off(&c.cycle);
  o_taken_ = off(&c.taken);
  o_pc_ = off(&c.pc);
  o_ures_ = off(&c.ures[0]);
  o_umac_ = off(&c.umac);
  o_qpend_ = off(&c.q_pend);
  o_accdirty_ = off(&c.acc_dirty);
  o_fevn_ = off(&c.fev_n);
  o_fevhead_ = off(&c.fev_head);
  o_fev_ = off(&c.fev[0]);
  o_bkreg_ = off(&c.vi_bk_reg);
  o_bkold_ = off(&c.vi_bk_old);
  o_bkcycle_ = off(&c.vi_bk_cycle);
}

void Emit::build() {
  static_assert(sizeof(Core::FlagEv) == 24 && offsetof(Core::FlagEv, ready) == 0 && offsetof(Core::FlagEv, kind) == 8 && offsetof(Core::FlagEv, a) == 12, "flag event layout");
  prologue();
  for (u32 k = 0; k < b_.len; ++k) op(k);
  a_.mov_ri32(RAX, b_.len);  // every pair ran
  a_.jmp(epi_);
  for (auto& s : stubs_) {
    a_.bind(s.label);
    a_.mov_ri32(RAX, s.value);
    a_.jmp(epi_);
  }
  a_.bind(epi_);
  epilogue();
}

void Emit::store_cycle(s64 rel) {
  if (rel == 0) {
    a_.mov_mr64(mem(RBX, o_cycle_), R12);
  } else {
    a_.lea(RAX, mem(R12, static_cast<s32>(rel)));
    a_.mov_mr64(mem(RBX, o_cycle_), RAX);
  }
}

void Emit::call_fn(const void* fn) {
  a_.vzeroupper();
  a_.mov_ri64(RAX, reinterpret_cast<u64>(fn));
  a_.call_rax();
}

// fn(Core&, p) with p a pointer
void Emit::call_ptr(const void* fn, const void* p) {
  a_.mov_rr64(kArg1, RBX);
  a_.mov_ri64(kArg2, reinterpret_cast<u64>(p));
  call_fn(fn);
}

void Emit::prologue() {
  a_.push(RBX);
  a_.push(R12);
  a_.push(R13);
#ifdef _WIN32
  a_.sub_ri64(RSP, 32 + 64);
  for (int i = 0; i < 4; ++i) a_.vm(0x11, 0, 1, 0, 6 + i, 0, mem(RSP, 32 + 16 * i));  // vmovups [rsp+..], xmm6+i
#else
  a_.sub_ri64(RSP, 32);
#endif
  a_.mov_rr64(RBX, kArg1);
  a_.mov_rr64(R12, kArg2);
  a_.mov_ri64(R13, reinterpret_cast<u64>(&g_consts));
}

void Emit::epilogue() {
#ifdef _WIN32
  for (int i = 0; i < 4; ++i) a_.vm(0x10, 0, 1, 0, 6 + i, 0, mem(RSP, 32 + 16 * i));
  a_.add_ri64(RSP, 32 + 64);
#else
  a_.add_ri64(RSP, 32);
#endif
  a_.vzeroupper();
  a_.pop(R13);
  a_.pop(R12);
  a_.pop(RBX);
  a_.ret();
}

// fpu::in on four lanes (eight with y: two operands at once): exponent 0 is a signed zero, exponent 255 the largest finite value
void Emit::emit_in(int dst, int src, bool y) {
  vpand(kT1, src, K(offsetof(Consts, exp)), y);
  vpcmpeqd(kT2, kT1, K(offsetof(Consts, zero)), y);
  vpcmpeqd(kT1, kT1, K(offsetof(Consts, exp)), y);
  vpand(kT3, src, K(offsetof(Consts, sgn)), y);
  vblendv(dst, src, kT3, kT2, y);
  vpor(kT3, kT3, K(offsetof(Consts, fmax)), y);
  vblendv(dst, dst, kT3, kT1, y);
}

// the lanes of dest (bit 3 = x) of v into the quadword at m
void Emit::write_masked(const Mem& m, int v, u32 dest) {
  if ((dest & 15) == 15) {
    vstore(m, v);
    return;
  }
  vload(5, m);
  vblendps(5, 5, v, static_cast<int>(kRev[dest & 15]));
  vstore(m, 5);
}

// c.push_flag(0, mac in r8d, 0) at the cycle E + rel (the event is ready 4 cycles later)
void Emit::push_mac(s64 rel) {
  Label fast, done;
  a_.mov_rm32(RAX, mem(RBX, o_fevn_));
  a_.cmp_ri32(RAX, 16);
  a_.jcc(kCcNe, fast);
  store_cycle(rel);
  a_.mov_rr64(kArg1, RBX);
  a_.mov_rr32(kArg2, R8);
  call_fn(reinterpret_cast<const void*>(&h_push_mac));
  restore_cycle();
  a_.jmp(done);
  a_.bind(fast);
  a_.mov_rm32(RCX, mem(RBX, o_fevhead_));
  a_.add_rr32(RCX, RAX);
  a_.and_ri32(RCX, 15);
  a_.lea(RCX, memx(RCX, RCX, 1, 0));  // rcx * 3
  a_.lea(RDX, mem(R12, static_cast<s32>(rel + 4)));
  a_.mov_mr64(memx(RBX, RCX, 3, o_fev_), RDX);
  a_.mov_mi32(memx(RBX, RCX, 3, o_fev_ + 8), 0);
  a_.mov_mr32(memx(RBX, RCX, 3, o_fev_ + 12), R8);
  a_.add_ri32(RAX, 1);
  a_.mov_mr32(mem(RBX, o_fevn_), RAX);
  a_.bind(done);
}

// The data memory quadword ((vi[base] + imm) & 0x3FF) * 16 (address in rax unless base is vi0)
Mem Emit::quad_addr(unsigned base, s32 imm) {
  if (base == 0) return mem(RBX, o_data_ + static_cast<s32>((static_cast<u32>(imm) & 0x3FF) * 16));
  a_.movzx_rm16(RAX, mem(RBX, o_vi_ + 2 * static_cast<s32>(base)));
  if (imm) a_.add_ri32(RAX, static_cast<u32>(imm));
  a_.and_ri32(RAX, 0x3FF);
  a_.shl_ri32(RAX, 4);
  return memx(RBX, RAX, 0, o_data_);
}

// The FMAC instruction: the AVX2 routine of vu1_fast.cpp (fast_arith_avx2) written out. The result is left in xmm4 and, for the kinds that
// make MAC flags, the flags in r8d.
void Emit::arith(const blk::Op& o) {
  const Core::Dec& d = o.d;
  const int k = d.fk, s = d.fsrc;
  const u32 dest = d.udest;
  switch (s) {  // (operand b first: reading Q may call out, and a call clobbers the vector registers)
    case 0: vload(1, vf(d.uft)); break;
    case 1: case 2: case 3: case 4: a_.vm(0x18, 1, 2, 0, 1, 0, vf(d.uft, s - 1)); break;  // vbroadcastss
    case 5: {
      Label slow, done;
      a_.cmp_mi8(mem(RBX, o_qpend_), 0);
      a_.jcc(kCcNe, slow);
      a_.vm(0x18, 1, 2, 0, 1, 0, mem(RBX, o_q_));
      a_.jmp(done);
      a_.bind(slow);
      store_cycle(o.offu);
      a_.mov_rr64(kArg1, RBX);
      call_fn(reinterpret_cast<const void*>(&h_read_q));
      a_.vr(0x6E, 1, 1, 0, 1, 0, RAX);  // vmovd xmm1, eax
      vpshufd(1, 1, 0);
      restore_cycle();
      a_.bind(done);
      break;
    }
    default: a_.vm(0x18, 1, 2, 0, 1, 0, mem(RBX, o_i_)); break;
  }
  vload(0, vf(d.ufs));
  int ai = 0, bi = 1;
  if (!o.ac && !o.bc) {  // both operands converted in one 256-bit pass: a in the low half, b in the high half
    a_.vr(0x38, 1, 3, 1, 0, 0, 1, 1);  // vinserti128 ymm0, ymm0, xmm1, 1
    emit_in(2, 0, true);
    a_.vr(0x39, 1, 3, 1, 2, 0, 3, 1);  // vextracti128 xmm3, ymm2, 1
    ai = 2;
    bi = 3;
  } else {
    if (!o.ac) { emit_in(2, 0); ai = 2; }
    if (!o.bc) { emit_in(3, 1); bi = 3; }
  }
  if (k >= 5) {  // MAX, MINI: the winning operand's own bits
    a_.vr(0xC2, 0, 1, 0, 4, ai, bi, k == 5 ? 0x0E : 0x01);  // vcmpps: a > b (GT_OS) or a < b (LT_OS)
    vblendv(4, 1, 0, 4);                                    // where it holds from a, elsewhere from b
    return;
  }
  a_.vr(0x5A, 0, 1, 1, 4, 0, ai);  // vcvtps2pd ymm4, xmm(ai)
  a_.vr(0x5A, 0, 1, 1, 5, 0, bi);
  switch (k) {
    case 0: a_.vr(0x58, 1, 1, 1, 4, 4, 5); break;  // vaddpd
    case 1: a_.vr(0x5C, 1, 1, 1, 4, 4, 5); break;  // vsubpd
    case 2: a_.vr(0x59, 1, 1, 1, 4, 4, 5); break;  // vmulpd
    default: {
      vload(kAccD, mem(RBX, o_acc_));
      Label clean;
      a_.cmp_mi8(mem(RBX, o_accdirty_), 0);
      a_.jcc(kCcE, clean);
      emit_in(kAccD, kAccD);
      a_.bind(clean);
      a_.vr(0x5A, 0, 1, 1, kAccD, 0, kAccD);
      a_.vr(0x59, 1, 1, 1, 4, 4, 5);                       // the product
      a_.vr(k == 3 ? 0x58 : 0x5C, 1, 1, 1, 4, kAccD, 4);  // acc + p, acc - p
      break;
    }
  }
  // fpu::out on four lanes: the float bits and the overflow and underflow masks
  a_.vm(0xDB, 1, 1, 1, 5, 4, K(offsetof(Consts, abs64)));       // mag
  a_.vm(0xC2, 1, 1, 1, 6, 5, K(offsetof(Consts, maxd)), 0x1E);  // overflow: mag > max (GT_OQ)
  a_.vm(0xC2, 1, 1, 1, 7, 5, K(offsetof(Consts, mind)), 0x11);  // small: mag < 2^-126 (LT_OQ)
  a_.vm(0xC2, 1, 1, 1, 8, 5, K(offsetof(Consts, zero)), 0x04);  // mag != 0 (NEQ_UQ)
  vpand(8, 8, 7, true);                                         // underflow
  a_.vm(0x5D, 1, 1, 1, 5, 5, K(offsetof(Consts, maxd)));        // vminpd: clamp to the largest float
  a_.vr(0x73, 1, 1, 1, 2, 5, 5, 29);                            // vpsrlq ymm5, ymm5, 29
  a_.vm(0xFB, 1, 1, 1, 5, 5, K(offsetof(Consts, bias)));        // vpsubq
  vpandn(5, 7, 5, true);                                        // flush below 2^-126
  a_.vr(0x73, 1, 1, 1, 2, 4, 4, 32);                            // vpsrlq ymm4, ymm4, 32
  a_.vm(0xDB, 1, 1, 1, 4, 4, K(offsetof(Consts, sgn64)));       // the sign bit
  vpor(5, 5, 4, true);                                          // res
  vload(7, K(offsetof(Consts, rev)), true);
  a_.vr(0x36, 1, 2, 1, 6, 7, 6);                                // vpermd: the overflow mask, lanes reversed
  a_.vr(0x36, 1, 2, 1, 8, 7, 8);                                // underflow
  a_.vr(0x36, 1, 2, 1, 5, 7, 5);                                // the bits, reversed
  vpshufd(4, 5, 0x1B);                                          // the bits
  if (k <= 4) {
    vpand(7, 5, K(offsetof(Consts, abs32)));
    vpcmpeqd(7, 7, K(offsetof(Consts, zero)));
    a_.vr(0x72, 1, 1, 0, 4, 5, 5, 31);  // vpsrad xmm5, xmm5, 31 (the sign)
    a_.vr(0x6B, 1, 1, 0, 7, 7, 5);      // vpackssdw: zero, sign
    a_.vr(0x6B, 1, 1, 0, 8, 8, 6);      // underflow, overflow
    a_.vr(0x63, 1, 1, 0, 7, 7, 8);      // vpacksswb
    a_.vr(0xD7, 1, 1, 0, R8, 0, 7);     // vpmovmskb r8d, xmm7
    a_.and_ri32(R8, (dest & 15) * 0x1111u);
  }
}

// Core::vi_backup(reg) at the cycle E + rel: a branch right after an integer write still reads the old value
void Emit::vi_backup(unsigned reg, s64 rel) {
  if (!reg) return;
  const Mem bk_reg = mem(RBX, o_bkreg_), bk_old = mem(RBX, o_bkold_), bk_cycle = mem(RBX, o_bkcycle_);
  auto new_chain = [&]() {
    a_.mov_mi32(bk_reg, reg);
    a_.movzx_rm16(RAX, mem(RBX, o_vi_ + 2 * static_cast<s32>(reg)));
    a_.mov_mr16(bk_old, RAX);
  };
  auto set_cycle_now = [&]() {
    a_.lea(R9, mem(R12, static_cast<s32>(rel)));
    a_.mov_mr64(bk_cycle, R9);
  };
  if (bk_known_) {
    if (!(bk_reg_ == reg && rel - bk_rel_ < 2)) new_chain();
  } else {
    Label fresh, same;
    a_.mov_rm32(R9, bk_reg);
    a_.cmp_ri32(R9, reg);
    a_.jcc(kCcNe, fresh);
    a_.lea(R9, mem(R12, static_cast<s32>(rel)));
    a_.sub_rm64(R9, bk_cycle);
    a_.cmp_ri64_8(R9, 2);
    a_.jcc(kCcB, same);
    a_.bind(fresh);
    new_chain();
    a_.bind(same);
  }
  set_cycle_now();
  bk_known_ = true;
  bk_reg_ = reg;
  bk_rel_ = rel;
}

// Core::branch_vi(reg) at the cycle E + rel into the 32 bit register dst (zero extended)
void Emit::branch_value(unsigned reg, int dst, s64 rel) {
  const Mem cur = mem(RBX, o_vi_ + 2 * static_cast<s32>(reg));
  if (!reg) {
    a_.movzx_rm16(dst, cur);
    return;
  }
  const Mem bk_old = mem(RBX, o_bkold_);
  if (bk_known_) {
    a_.movzx_rm16(dst, (bk_reg_ == reg && rel - bk_rel_ < 2) ? bk_old : cur);
    return;
  }
  Label now, done;
  a_.mov_rm32(R9, mem(RBX, o_bkreg_));
  a_.cmp_ri32(R9, reg);
  a_.jcc(kCcNe, now);
  a_.lea(R9, mem(R12, static_cast<s32>(rel)));
  a_.sub_rm64(R9, mem(RBX, o_bkcycle_));
  a_.cmp_ri64_8(R9, 2);
  a_.jcc(kCcAe, now);
  a_.movzx_rm16(dst, bk_old);
  a_.jmp(done);
  a_.bind(now);
  a_.movzx_rm16(dst, cur);
  a_.bind(done);
}

// the lanes of dest of the quadword at m into vf[ft]
void Emit::vf_from_mem(unsigned ft, u32 dest, const Mem& m) {
  if (!ft || !dest) return;
  if (dest == 15) {
    vload(0, m);
    vstore(vf(ft), 0);
  } else {
    vload(1, vf(ft));
    vblendps(1, 1, m, static_cast<int>(kRev[dest & 15]));
    vstore(vf(ft), 1);
  }
}

// the lanes of dest of vf[fs] into the quadword at m
void Emit::mem_from_vf(const Mem& m, u32 dest, unsigned fs) {
  if (!dest) return;
  if (dest == 15) {
    vload(0, vf(fs));
    vstore(m, 0);
  } else {
    vload(0, m);
    vblendps(0, 0, vf(fs), static_cast<int>(kRev[dest & 15]));
    vstore(m, 0);
  }
}

// vi[reg] += delta
void Emit::vi_step(unsigned reg, int delta) {
  if (!reg) return;
  const Mem m = mem(RBX, o_vi_ + 2 * static_cast<s32>(reg));
  a_.movzx_rm16(RAX, m);
  a_.add_ri32(RAX, static_cast<u32>(delta));
  a_.mov_mr16(m, RAX);
}

// c.taken = target unless the branch is not taken (skip_cc: the condition code that jumps over it)
void Emit::branch_to(const blk::Op& o, int skip_cc) {
  Label skip;
  a_.jcc(skip_cc, skip);
  a_.mov_mi32(mem(RBX, o_taken_), o.target);
  a_.bind(skip);
}

// The lower halves written out inline (the others call the routine of the threaded code).
void Emit::lower_inline(const blk::Op& o) {
  if (!o.lo) return;
  const u32 dest = o.ldest;
  const s64 rel = o.off;
  switch (o.lk) {
    case blk::kLkLq: {
      if (!dest) break;
      const Mem m = quad_addr(o.lis, o.imm);
      vf_from_mem(o.lft, dest, m);
      break;
    }
    case blk::kLkSq: {
      if (!dest) break;
      const Mem m = quad_addr(o.lit, o.imm);
      mem_from_vf(m, dest, o.lfs);
      break;
    }
    case blk::kLkMove: {
      if (!dest) break;
      if (dest == 15) {
        vload(0, vf(o.lfs));
        vstore(vf(o.lft), 0);
      } else {
        vload(1, vf(o.lft));
        vblendps(1, 1, vf(o.lfs), static_cast<int>(kRev[dest & 15]));
        vstore(vf(o.lft), 1);
      }
      break;
    }
    case blk::kLkIsw: {
      if (!dest) break;
      const Mem m = quad_addr(o.lis, o.imm);
      a_.movzx_rm16(RDX, mem(RBX, o_vi_ + 2 * static_cast<s32>(o.lit)));
      a_.vr(0x6E, 1, 1, 0, 0, 0, RDX);  // vmovd xmm0, edx
      vpshufd(0, 0, 0);
      if (dest == 15) {
        vstore(m, 0);
      } else {
        vload(1, m);
        vblendps(1, 1, 0, static_cast<int>(kRev[dest & 15]));
        vstore(m, 1);
      }
      break;
    }
    case blk::kLkIlw: {
      if (!dest) break;
      Mem m = quad_addr(o.lis, o.imm);
      const int k = (dest & 1) ? 3 : ((dest & 2) ? 2 : ((dest & 4) ? 1 : 0));
      m.disp += 4 * k;
      a_.mov_rm32(RDX, m);
      a_.mov_mr16(mem(RBX, o_vi_ + 2 * static_cast<s32>(o.lit)), RDX);
      break;
    }
    case blk::kLkIaddiu: case blk::kLkIaddi: case blk::kLkIsubiu: {
      vi_backup(o.lit, rel);
      a_.movzx_rm16(RAX, mem(RBX, o_vi_ + 2 * static_cast<s32>(o.lis)));
      const s32 imm = o.lk == blk::kLkIsubiu ? -o.imm : o.imm;
      if (imm) a_.add_ri32(RAX, static_cast<u32>(imm));
      a_.mov_mr16(mem(RBX, o_vi_ + 2 * static_cast<s32>(o.lit)), RAX);
      break;
    }
    case blk::kLkIadd: case blk::kLkIsub: case blk::kLkIand: case blk::kLkIor: {
      vi_backup(o.lfd, rel);
      a_.movzx_rm16(RAX, mem(RBX, o_vi_ + 2 * static_cast<s32>(o.lis)));
      const Mem t = mem(RBX, o_vi_ + 2 * static_cast<s32>(o.lit));  // (the low 16 bits of the result do not depend on the other half of the dword)
      if (o.lk == blk::kLkIadd) a_.add_rm32(RAX, t);
      else if (o.lk == blk::kLkIsub) a_.sub_rm32(RAX, t);
      else if (o.lk == blk::kLkIand) a_.and_rm32(RAX, t);
      else a_.or_rm32(RAX, t);
      a_.mov_mr16(mem(RBX, o_vi_ + 2 * static_cast<s32>(o.lfd)), RAX);
      break;
    }
    case blk::kLkLqi: case blk::kLkLqd: {
      vi_backup(o.lis, rel);
      if (o.lk == blk::kLkLqd) vi_step(o.lis, -1);
      a_.movzx_rm16(RAX, mem(RBX, o_vi_ + 2 * static_cast<s32>(o.lis)));
      a_.and_ri32(RAX, 0x3FF);
      a_.shl_ri32(RAX, 4);
      vf_from_mem(o.lft, dest, memx(RBX, RAX, 0, o_data_));
      if (o.lk == blk::kLkLqi) vi_step(o.lis, 1);
      break;
    }
    case blk::kLkSqi: case blk::kLkSqd: {
      vi_backup(o.lit, rel);
      if (o.lk == blk::kLkSqd) vi_step(o.lit, -1);
      a_.movzx_rm16(RAX, mem(RBX, o_vi_ + 2 * static_cast<s32>(o.lit)));
      a_.and_ri32(RAX, 0x3FF);
      a_.shl_ri32(RAX, 4);
      mem_from_vf(memx(RBX, RAX, 0, o_data_), dest, o.lfs);
      if (o.lk == blk::kLkSqi) vi_step(o.lit, 1);
      break;
    }
    case blk::kLkB: a_.mov_mi32(mem(RBX, o_taken_), o.target); break;
    case blk::kLkIbeq: case blk::kLkIbne:
      branch_value(o.lit, RAX, rel);
      branch_value(o.lis, RCX, rel);
      a_.cmp_rr32(RAX, RCX);
      branch_to(o, o.lk == blk::kLkIbeq ? kCcNe : kCcE);
      break;
    case blk::kLkIbltz: case blk::kLkIbgtz: case blk::kLkIblez: case blk::kLkIbgez:
      branch_value(o.lis, RAX, rel);
      a_.movsx_rr16(RAX, RAX);
      a_.cmp_ri32(RAX, 0);
      branch_to(o, o.lk == blk::kLkIbltz ? kCcGe : o.lk == blk::kLkIbgtz ? kCcLe : o.lk == blk::kLkIblez ? kCcG : kCcL);
      break;
    default: break;
  }
}

// One pair, in the order the threaded code runs it: the upper half, the lower half, the commit of the upper result, the LOI immediate,
// and the check that a pair which may wait ended where the plan said.
void Emit::op(u32 k) {
  const blk::Op& o = b_.ops[k];
  const Core::Dec& d = o.d;
  if (o.flags & blk::kCtlBranch) {
    a_.mov_mi32(mem(RBX, o_taken_), 0xFFFFFFFFu);
    a_.mov_mi32(mem(RBX, o_pc_), b_.start + k);
  }
  const bool inl_up = o.up && d.fk >= 0;
  const bool helper_commit = (o.flags & (blk::kDyn | blk::kClipEv)) != 0;
  const bool need_commit = o.up && (o.cm != blk::kCmNone || (o.flags & (blk::kFlagEv | blk::kClipEv)));
  const bool flags = d.fk >= 0 && d.fk <= 4;
  if (inl_up) {
    arith(o);
    if (o.cmode == 1 || o.cmode == 2) {  // the routine commits itself, and queues the MAC event at the cycle of the upper half
      write_masked(o.cmode == 1 ? vf(d.ufd) : mem(RBX, o_acc_), 4, d.udest);
      if (flags) push_mac(o.offu);
    }
  } else if (o.up) {
    set_cycle(o.offu);
    call_ptr(reinterpret_cast<const void*>(o.up), &d);
  }
  const bool in_regs = inl_up && o.cmode == 0 && need_commit && !helper_commit && lower_is_inline(o);
  if (inl_up && o.cmode == 0 && need_commit && !in_regs) {  // the lower half calls out: the result waits in memory
    vstore(mem(RBX, o_ures_), 4);
    if (flags) a_.mov_mr32(mem(RBX, o_umac_), R8);
  }
  if (o.lo) {
    if (lower_is_inline(o)) {
      lower_inline(o);
    } else {
      set_cycle(o.off);
      call_ptr(reinterpret_cast<const void*>(o.lo), &o);
      bk_known_ = false;  // (a routine may have written a VI register)
      if (o.flags & blk::kDyn) cyc_ = kUnknown;
    }
  }
  if (need_commit) {
    if (helper_commit) {
      if (cyc_ != kUnknown) set_cycle(o.off);
      call_ptr(reinterpret_cast<const void*>(&h_commit), &o);
    } else {
      if (o.cm != blk::kCmNone) {
        if (!in_regs) vload(4, mem(RBX, o_ures_));
        write_masked(o.cm == blk::kCmVf ? vf(d.ufd) : mem(RBX, o_acc_), 4, d.udest);
      }
      if (o.flags & blk::kFlagEv) {
        if (!in_regs) a_.mov_rm32(R8, mem(RBX, o_umac_));
        push_mac(o.off);
      }
    }
  }
  if (o.flags & blk::kLoi) a_.mov_mi32(mem(RBX, o_i_), o.lraw);
  if (o.flags & blk::kDyn) {  // a pair that waited for Q, P or the divider: the plan's cycle is no longer the real one
    stubs_.emplace_back();
    stubs_.back().value = (k + 1) | 0x80000000u;
    a_.mov_rm64(RAX, mem(RBX, o_cycle_));
    a_.lea(RDX, mem(R12, static_cast<s32>(o.off)));
    a_.cmp_rr64(RAX, RDX);
    a_.jcc(kCcNe, stubs_.back().label);
    cyc_ = o.off;
  }
  if (o.flags & blk::kSideEnd) {  // the delay slot of a branch inside the block: left here when it was taken
    Label cont;
    a_.cmp_mi32_8(mem(RBX, o_taken_), 0);
    a_.jcc(kCcL, cont);
    a_.mov_ri32(RAX, (k + 1) | 0x40000000u);
    a_.jmp(epi_);
    a_.bind(cont);
  }
}
}  // namespace ps2rt::vu1::jit

#endif
#endif
