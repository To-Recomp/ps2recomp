// SPDX-License-Identifier: GPL-3.0-or-later
// The block writer of the VU1 back end (vu1_jit.cpp): what one pair becomes in machine code. See ADR 0010.
#pragma once

#include <cstddef>
#include <cstring>
#include <vector>

#include "ps2rt/fpu.hpp"
#include "vu1_block.hpp"
#include "vu1_jit_asm.hpp"

namespace ps2rt::vu1 {
bool avx2_cpu();  // (vu1_fast.cpp) the CPU has AVX2 and the OS saves the YMM registers
}

namespace ps2rt::vu1::jit {

#ifdef _WIN32
constexpr int kArg1 = RCX, kArg2 = RDX;
#else
constexpr int kArg1 = RDI, kArg2 = RSI;
#endif

// Constants the code addresses through r13.
struct alignas(32) Consts {
  u32 exp[8], sgn[8], fmax[8], abs32[8], zero[8];
  u64 sgn64[4], abs64[4], bias[4];
  double maxd[4], mind[4];
  u32 fwd[8], rev[8];
};

inline void splat32(u32* d, u32 v) { for (int i = 0; i < 8; ++i) d[i] = v; }
inline void splat64(u64* d, u64 v) { for (int i = 0; i < 4; ++i) d[i] = v; }
inline void splat_d(double* d, double v) { for (int i = 0; i < 4; ++i) d[i] = v; }
inline Consts make_consts() {
  Consts k;
  splat32(k.exp, 0x7F800000u);
  splat32(k.sgn, 0x80000000u);
  splat32(k.fmax, 0x7F7FFFFFu);
  splat32(k.abs32, 0x7FFFFFFFu);
  splat32(k.zero, 0);
  splat64(k.sgn64, 0x80000000ull);
  splat64(k.abs64, 0x7FFFFFFFFFFFFFFFull);
  splat64(k.bias, 896ull << 23);
  splat_d(k.maxd, 3.4028234663852886e38);
  splat_d(k.mind, 1.1754943508222875e-38);
  const u32 fwd[8] = {0, 2, 4, 6, 0, 2, 4, 6}, rev[8] = {6, 4, 2, 0, 6, 4, 2, 0};
  std::memcpy(k.fwd, fwd, sizeof fwd);
  std::memcpy(k.rev, rev, sizeof rev);
  return k;
}
inline const Consts g_consts = make_consts();
// Routines the code calls.
inline u32 h_read_q(Core& c) { return fpu::as_bits(c.read_q()); }
inline void h_push_mac(Core& c, u32 mac) { c.push_flag_slow(0, mac, 0); }
inline void h_commit(Core& c, const blk::Op& o) { blk::commit_block(c, o); }

constexpr unsigned kRev[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};  // the four bits reversed (dest has x as bit 3, vblendps as bit 0)

enum : int { kT1 = 6, kT2 = 7, kT3 = 8, kAccD = 9 };  // scratch vector registers (xmm6..9 are saved on Windows)
constexpr s64 kUnknown = -1;

// One block. Registers: rbx the Core, r12 the cycle the block was entered at (E), r13 the constants; rax, rcx, rdx, r8 scratch, r8d the
// MAC flags of the upper half in flight; xmm4 its result; the other vector registers scratch.
class Emit {
public:
  Emit(Core& c, const blk::Block& blk);
  void build();
  const std::vector<u8>& bytes() const { return a_.b; }

private:
  struct Stub {
    Label label;
    u32 value = 0;
  };

  const blk::Block& b_;
  Asm a_;
  Label epi_;
  std::vector<Stub> stubs_;
  s64 cyc_ = 0;  // c.cycle in memory is E + cyc_ (kUnknown: a routine changed it, it is read from memory)
  // the branch's view of a VI write (Core::vi_backup): what the code knows of it since its last write in this block
  bool bk_known_ = false;
  unsigned bk_reg_ = 0;
  s64 bk_rel_ = 0;
  s32 o_bkreg_, o_bkold_, o_bkcycle_;
  s32 o_vf_, o_acc_, o_q_, o_i_, o_vi_, o_data_, o_cycle_, o_taken_, o_pc_, o_ures_, o_umac_, o_qpend_, o_accdirty_, o_fevn_, o_fevhead_, o_fev_;

  Mem vf(unsigned r, int lane = 0) const { return mem(RBX, o_vf_ + static_cast<s32>(r) * 16 + lane * 4); }
  Mem K(std::size_t off) const { return mem(R13, static_cast<s32>(off)); }

  // vector instruction forms (all VEX, unaligned)
  void vload(int x, const Mem& m, bool y = false) { a_.vm(0x6F, 2, 1, y, x, 0, m); }  // vmovdqu
  void vstore(const Mem& m, int x, bool y = false) { a_.vm(0x7F, 2, 1, y, x, 0, m); }
  void vpand(int d, int s1, const Mem& m, bool y = false) { a_.vm(0xDB, 1, 1, y, d, s1, m); }
  void vpand(int d, int s1, int s2, bool y = false) { a_.vr(0xDB, 1, 1, y, d, s1, s2); }
  void vpor(int d, int s1, const Mem& m, bool y = false) { a_.vm(0xEB, 1, 1, y, d, s1, m); }
  void vpor(int d, int s1, int s2, bool y = false) { a_.vr(0xEB, 1, 1, y, d, s1, s2); }
  void vpandn(int d, int s1, int s2, bool y = false) { a_.vr(0xDF, 1, 1, y, d, s1, s2); }
  void vpcmpeqd(int d, int s1, const Mem& m, bool y = false) { a_.vm(0x76, 1, 1, y, d, s1, m); }
  void vblendv(int d, int s1, int s2, int mask, bool y = false) { a_.vr(0x4C, 1, 3, y, d, s1, s2, mask << 4); }
  void vblendps(int d, int s1, int s2, int imm) { a_.vr(0x0C, 1, 3, 0, d, s1, s2, imm); }
  void vblendps(int d, int s1, const Mem& m, int imm) { a_.vm(0x0C, 1, 3, 0, d, s1, m, imm); }
  void vpshufd(int d, int s, int imm) { a_.vr(0x70, 1, 1, 0, d, 0, s, imm); }

  void store_cycle(s64 rel);
  void set_cycle(s64 rel) {
    if (cyc_ == rel) return;
    store_cycle(rel);
    cyc_ = rel;
  }
  void restore_cycle() { if (cyc_ != kUnknown) store_cycle(cyc_); }
  void call_fn(const void* fn);
  void call_ptr(const void* fn, const void* p);
  void prologue();
  void epilogue();
  void emit_in(int dst, int src, bool y = false);
  void write_masked(const Mem& m, int v, u32 dest);
  void push_mac(s64 rel);
  Mem quad_addr(unsigned base, s32 imm);
  void arith(const blk::Op& o);
  void lower_inline(const blk::Op& o);
  void vi_backup(unsigned reg, s64 rel);
  void branch_value(unsigned reg, int dst, s64 rel);
  void vf_from_mem(unsigned ft, u32 dest, const Mem& m);
  void mem_from_vf(const Mem& m, u32 dest, unsigned fs);
  void vi_step(unsigned reg, int delta);
  void branch_to(const blk::Op& o, int skip_cc);
  static bool lower_is_inline(const blk::Op& o) { return !o.lo || o.lk != blk::kLkCall; }
  void op(u32 k);
};
}  // namespace ps2rt::vu1::jit
