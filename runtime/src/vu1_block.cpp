// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 block engine (ADR 0009). A microprogram is cut into basic blocks the first time the program counter reaches a block's first pair,
// and each block is planned once: the issue offset of every pair counting the stalls the vf register interlocks cause *inside* the block,
// specialised routines for the pairs (no decoding, no scoreboard), and the register writes still in flight when the block ends. A block
// runs when the machine at its entry cannot cause a stall the plan does not know (the registers the block reads before it writes them are
// ready in time, checked per block entry) and does what the interpreter (vu1_core.cpp) does pair by pair, with the same results, flags,
// timing and VI/Q/P pipelines: the pipelines that depend on the cycle count (flags, Q, P, the branch's view of a VI write) stay dynamic
// and see the exact cycle. Where the plan does not hold (an entry stall, an instruction that waits for Q, P or a divider result) the
// block stops at that pair, the scoreboard is brought up to date, and the interpreter continues. See docs/adr/0009.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

#include "vu1.hpp"
#include "vu1_block.hpp"
#include "vu1_jit.hpp"

#ifdef PS2RT_VU1_SSE

#include <emmintrin.h>

namespace ps2rt::vu1 {
namespace blk {

// What a lower instruction reads and writes, for the plan; mirrors the waits Core::lower makes.
LInfo lower_info(u32 raw) {
  LInfo r;
  const u32 op = raw >> 25, dest = (raw >> 21) & 0xF;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31, it = ft & 15, is = fs & 15;
  switch (op) {
    case 0x00: r.wr = static_cast<u8>(ft); r.wm = static_cast<u8>(dest); return r;
    case 0x01: r.rd1 = static_cast<u8>(fs); r.m1 = static_cast<u8>(dest); return r;
    case 0x04: r.ialu_w = static_cast<u8>(it); return r;
    case 0x05: case 0x08: case 0x09: return r;
    case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15: case 0x16: case 0x17: case 0x18: case 0x1A: case 0x1B: case 0x1C: return r;
    case 0x20: case 0x21: r.branch = true; return r;
    case 0x24: case 0x25: r.branch = true; r.vrd1 = static_cast<u8>(is); return r;
    case 0x28: case 0x29: r.branch = true; r.vrd1 = static_cast<u8>(is); r.vrd2 = static_cast<u8>(it); return r;
    case 0x2C: case 0x2D: case 0x2E: case 0x2F: r.branch = true; r.vrd1 = static_cast<u8>(is); return r;
    case 0x40: break;
    default: r.ok = false; return r;
  }
  const unsigned fd = (raw >> 6) & 31, f = raw & 63;
  switch (f) {
    case 0x30: case 0x31: case 0x32: case 0x34: case 0x35: return r;
    default: break;
  }
  if (f < 0x3C) { r.ok = false; return r; }
  const unsigned idx = (fd << 2) | (f & 3);
  const unsigned fsf = (raw >> 21) & 3, ftf = (raw >> 23) & 3;
  switch (idx) {
    case 48: r.rd1 = static_cast<u8>(fs); r.m1 = static_cast<u8>(dest); r.wr = static_cast<u8>(ft); r.wm = static_cast<u8>(dest); return r;
    case 49: r.rd1 = static_cast<u8>(fs); r.m1 = static_cast<u8>(((dest << 1) | (dest >> 3)) & 0xF); r.hz1 = 0xF; r.wr = static_cast<u8>(ft); r.wm = static_cast<u8>(dest); return r;
    case 52: case 54: r.wr = static_cast<u8>(ft); r.wm = static_cast<u8>(dest); return r;
    case 53: case 55: r.rd1 = static_cast<u8>(fs); r.m1 = static_cast<u8>(dest); return r;
    case 56: case 57: case 58:
      r.rd1 = static_cast<u8>(fs); r.m1 = static_cast<u8>(8u >> fsf); r.rd2 = static_cast<u8>(ft); r.m2 = static_cast<u8>(8u >> ftf);
      r.dyn = true;
      return r;
    case 59: r.dyn = true; return r;
    case 60: r.rd1 = static_cast<u8>(fs); r.m1 = static_cast<u8>(8u >> fsf); return r;
    case 61: r.wr = static_cast<u8>(ft); r.wm = static_cast<u8>(dest); return r;
    case 62: r.ialu_w = static_cast<u8>(it); return r;
    case 63: return r;
    case 64: case 65: r.wr = static_cast<u8>(ft); r.wm = static_cast<u8>(dest); return r;
    case 66: case 67: r.rd1 = static_cast<u8>(fs); r.m1 = static_cast<u8>(8u >> fsf); return r;
    case 100: r.wr = static_cast<u8>(ft); r.wm = static_cast<u8>(dest); return r;
    case 104: case 105: case 108: return r;
    case 123: r.dyn = true; return r;
    default: break;
  }
  if ((idx >= 112 && idx <= 118) || (idx >= 120 && idx <= 122) || (idx >= 124 && idx <= 126)) {
    unsigned lanes = 8u >> fsf;
    if (idx >= 112 && idx <= 115) lanes = 0xE;
    else if (idx == 116) lanes = 0xC;
    else if (idx == 117) lanes = 0xA;
    else if (idx == 118) lanes = 0xF;
    r.rd1 = static_cast<u8>(fs);
    r.m1 = static_cast<u8>(lanes);
    r.dyn = true;
    return r;
  }
  r.ok = false;
  return r;
}

alignas(16) const u32 kMask[16][4] = {
    {0, 0, 0, 0},     {0, 0, 0, ~0u},     {0, 0, ~0u, 0},     {0, 0, ~0u, ~0u},     {0, ~0u, 0, 0},     {0, ~0u, 0, ~0u},
    {0, ~0u, ~0u, 0}, {0, ~0u, ~0u, ~0u}, {~0u, 0, 0, 0},     {~0u, 0, 0, ~0u},     {~0u, 0, ~0u, 0},   {~0u, 0, ~0u, ~0u},
    {~0u, ~0u, 0, 0}, {~0u, ~0u, 0, ~0u}, {~0u, ~0u, ~0u, 0}, {~0u, ~0u, ~0u, ~0u}};  // by dest (bit 3 = x)

inline __m128i mask_of(u32 dest) { return _mm_load_si128(reinterpret_cast<const __m128i*>(kMask[dest & 15])); }
inline __m128i blend(__m128i m, __m128i a, __m128i b) { return _mm_or_si128(_mm_and_si128(m, a), _mm_andnot_si128(m, b)); }
inline u8* quad(Core& c, unsigned base, s32 off) { return c.data + ((static_cast<u32>(c.vi[base]) + static_cast<u32>(off)) & 0x3FF) * 16; }
inline void put_vf(Core& c, unsigned r, u32 dest, __m128i v) {
  __m128i* p = reinterpret_cast<__m128i*>(c.vf[r].w);
  _mm_store_si128(p, blend(mask_of(dest), v, _mm_load_si128(p)));
}
inline void put_mem(u8* p, u32 dest, __m128i v) {
  __m128i* q = reinterpret_cast<__m128i*>(p);
  _mm_store_si128(q, blend(mask_of(dest), v, _mm_load_si128(q)));
}
inline __m128i get_vf(const Core& c, unsigned r) { return _mm_load_si128(reinterpret_cast<const __m128i*>(c.vf[r].w)); }
inline void taken_to(Core& c, const Op& o) { c.taken = o.target; }

void lo_thunk(Core& c, const Op& o) { c.lower(o.lraw); }
void lo_lq(Core& c, const Op& o) { put_vf(c, o.lft, o.ldest, _mm_load_si128(reinterpret_cast<const __m128i*>(quad(c, o.lis, o.imm)))); }
void lo_sq(Core& c, const Op& o) { put_mem(quad(c, o.lit, o.imm), o.ldest, get_vf(c, o.lfs)); }
void lo_ilw(Core& c, const Op& o) {
  const u8* m = quad(c, o.lis, o.imm);
  const u32 dest = o.ldest;
  if (dest) {
    const int k = (dest & 1) ? 3 : ((dest & 2) ? 2 : ((dest & 4) ? 1 : 0));
    u32 v;
    std::memcpy(&v, m + 4 * k, 4);
    c.vi[o.lit] = static_cast<u16>(v);
  }
}
void lo_isw(Core& c, const Op& o) { put_mem(quad(c, o.lis, o.imm), o.ldest, _mm_set1_epi32(c.vi[o.lit])); }
void lo_iaddiu(Core& c, const Op& o) { c.vi_backup(o.lit); c.vi[o.lit] = static_cast<u16>(c.vi[o.lis] + o.imm); }
void lo_isubiu(Core& c, const Op& o) { c.vi_backup(o.lit); c.vi[o.lit] = static_cast<u16>(c.vi[o.lis] - o.imm); }
void lo_iadd(Core& c, const Op& o) { c.vi_backup(o.lfd); c.vi[o.lfd] = static_cast<u16>(c.vi[o.lis] + c.vi[o.lit]); }
void lo_isub(Core& c, const Op& o) { c.vi_backup(o.lfd); c.vi[o.lfd] = static_cast<u16>(c.vi[o.lis] - c.vi[o.lit]); }
void lo_iand(Core& c, const Op& o) { c.vi_backup(o.lfd); c.vi[o.lfd] = static_cast<u16>(c.vi[o.lis] & c.vi[o.lit]); }
void lo_ior(Core& c, const Op& o) { c.vi_backup(o.lfd); c.vi[o.lfd] = static_cast<u16>(c.vi[o.lis] | c.vi[o.lit]); }
void lo_iaddi(Core& c, const Op& o) { c.vi_backup(o.lit); c.vi[o.lit] = static_cast<u16>(c.vi[o.lis] + o.imm); }
void lo_move(Core& c, const Op& o) { put_vf(c, o.lft, o.ldest, get_vf(c, o.lfs)); }
void lo_lqi(Core& c, const Op& o) {
  c.vi_backup(o.lis);
  const __m128i m = _mm_load_si128(reinterpret_cast<const __m128i*>(c.data + (static_cast<u32>(c.vi[o.lis]) & 0x3FF) * 16));
  if (o.lft) put_vf(c, o.lft, o.ldest, m);
  if (o.lis) c.vi[o.lis] = static_cast<u16>(c.vi[o.lis] + 1);
}
void lo_lqd(Core& c, const Op& o) {
  c.vi_backup(o.lis);
  if (o.lis) c.vi[o.lis] = static_cast<u16>(c.vi[o.lis] - 1);
  const __m128i m = _mm_load_si128(reinterpret_cast<const __m128i*>(c.data + (static_cast<u32>(c.vi[o.lis]) & 0x3FF) * 16));
  if (o.lft) put_vf(c, o.lft, o.ldest, m);
}
void lo_sqi(Core& c, const Op& o) {
  c.vi_backup(o.lit);
  put_mem(c.data + (static_cast<u32>(c.vi[o.lit]) & 0x3FF) * 16, o.ldest, get_vf(c, o.lfs));
  if (o.lit) c.vi[o.lit] = static_cast<u16>(c.vi[o.lit] + 1);
}
void lo_sqd(Core& c, const Op& o) {
  c.vi_backup(o.lit);
  if (o.lit) c.vi[o.lit] = static_cast<u16>(c.vi[o.lit] - 1);
  put_mem(c.data + (static_cast<u32>(c.vi[o.lit]) & 0x3FF) * 16, o.ldest, get_vf(c, o.lfs));
}
void lo_b(Core& c, const Op& o) { taken_to(c, o); }
void lo_ibeq(Core& c, const Op& o) { if (c.branch_vi(o.lit) == c.branch_vi(o.lis)) taken_to(c, o); }
void lo_ibne(Core& c, const Op& o) { if (c.branch_vi(o.lit) != c.branch_vi(o.lis)) taken_to(c, o); }
void lo_ibltz(Core& c, const Op& o) { if (static_cast<s16>(c.branch_vi(o.lis)) < 0) taken_to(c, o); }
void lo_ibgtz(Core& c, const Op& o) { if (static_cast<s16>(c.branch_vi(o.lis)) > 0) taken_to(c, o); }
void lo_iblez(Core& c, const Op& o) { if (static_cast<s16>(c.branch_vi(o.lis)) <= 0) taken_to(c, o); }
void lo_ibgez(Core& c, const Op& o) { if (static_cast<s16>(c.branch_vi(o.lis)) >= 0) taken_to(c, o); }
void lo_fcand(Core& c, const Op& o) { c.flush_flags(); c.vi[1] = static_cast<u16>((c.clip & (o.lraw & 0xFFFFFF)) != 0); }
void lo_fcor(Core& c, const Op& o) { c.flush_flags(); c.vi[1] = static_cast<u16>(((c.clip | (o.lraw & 0xFFFFFF)) & 0xFFFFFF) == 0xFFFFFF); }
void lo_fsand(Core& c, const Op& o) { c.flush_flags(); c.vi[o.lit] = static_cast<u16>(c.status & static_cast<u32>(o.imm)); }
void lo_fsor(Core& c, const Op& o) { c.flush_flags(); c.vi[o.lit] = static_cast<u16>((c.status & 0xFFF) | static_cast<u32>(o.imm)); }
void lo_fmand(Core& c, const Op& o) { c.flush_flags(); c.vi[o.lit] = static_cast<u16>((c.mac & 0xFFFF) & c.vi[o.lis]); }
void lo_fcget(Core& c, const Op& o) { c.flush_flags(); c.vi[o.lit] = static_cast<u16>(c.clip & 0xFFF); }

// Chooses the routine of a lower instruction (null: nothing to do) and fills the operand fields.
void pick_lower(u32 raw, Op& o, const LInfo& li, u32 pc) {
  o.lraw = raw;
  const u32 op = raw >> 25;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31;
  o.lit = static_cast<u8>(ft & 15);
  o.lis = static_cast<u8>(fs & 15);
  o.lft = static_cast<u8>(ft);
  o.lfs = static_cast<u8>(fs);
  o.lfd = static_cast<u8>((raw >> 6) & 15);
  o.ldest = static_cast<u8>((raw >> 21) & 0xF);
  const s32 imm11 = static_cast<s32>(raw << 21) >> 21;
  o.imm = imm11;
  o.target = static_cast<u16>((pc + 1 + static_cast<u32>(imm11)) & 0x7FF);
  o.lo = &lo_thunk;
  switch (op) {
    case 0x00: o.lo = o.lft ? &lo_lq : nullptr; o.lk = kLkLq; return;
    case 0x01: o.lo = &lo_sq; o.lk = kLkSq; return;
    case 0x04: o.lo = o.lit ? &lo_ilw : nullptr; o.lk = kLkIlw; return;  // the result's latency is in the plan
    case 0x05: o.lo = &lo_isw; o.lk = kLkIsw; return;
    case 0x08: o.imm = static_cast<s32>(((raw >> 10) & 0x7800) | (raw & 0x7FF)); o.lo = o.lit ? &lo_iaddiu : nullptr; o.lk = kLkIaddiu; return;
    case 0x09: o.imm = static_cast<s32>(((raw >> 10) & 0x7800) | (raw & 0x7FF)); o.lo = o.lit ? &lo_isubiu : nullptr; o.lk = kLkIsubiu; return;
    case 0x12: o.lo = &lo_fcand; return;
    case 0x13: o.lo = &lo_fcor; return;
    case 0x16: o.imm = static_cast<s32>(((raw >> 10) & 0x800) | (raw & 0x7FF)); o.lo = o.lit ? &lo_fsand : &lo_thunk; return;
    case 0x17: o.imm = static_cast<s32>(((raw >> 10) & 0x800) | (raw & 0x7FF)); o.lo = o.lit ? &lo_fsor : &lo_thunk; return;
    case 0x1A: o.lo = o.lit ? &lo_fmand : &lo_thunk; return;
    case 0x1C: o.lo = o.lit ? &lo_fcget : &lo_thunk; return;
    case 0x20: o.lo = &lo_b; o.lk = kLkB; return;
    case 0x28: o.lo = &lo_ibeq; o.lk = kLkIbeq; return;
    case 0x29: o.lo = &lo_ibne; o.lk = kLkIbne; return;
    case 0x2C: o.lo = &lo_ibltz; o.lk = kLkIbltz; return;
    case 0x2D: o.lo = &lo_ibgtz; o.lk = kLkIbgtz; return;
    case 0x2E: o.lo = &lo_iblez; o.lk = kLkIblez; return;
    case 0x2F: o.lo = &lo_ibgez; o.lk = kLkIbgez; return;
    case 0x40: break;
    default: return;
  }
  const unsigned fd = (raw >> 6) & 31, f = raw & 63;
  (void)li;
  switch (f) {
    case 0x30: o.lo = o.lfd ? &lo_iadd : nullptr; o.lk = kLkIadd; return;
    case 0x31: o.lo = o.lfd ? &lo_isub : nullptr; o.lk = kLkIsub; return;
    case 0x32: o.imm = static_cast<s32>(fd << 27) >> 27; o.lo = o.lit ? &lo_iaddi : nullptr; o.lk = kLkIaddi; return;
    case 0x34: o.lo = o.lfd ? &lo_iand : nullptr; o.lk = kLkIand; return;
    case 0x35: o.lo = o.lfd ? &lo_ior : nullptr; o.lk = kLkIor; return;
    default: break;
  }
  switch ((fd << 2) | (f & 3)) {
    case 48: o.lo = o.lft ? &lo_move : nullptr; o.lk = kLkMove; return;
    case 52: o.lo = &lo_lqi; o.lk = kLkLqi; return;
    case 54: o.lo = &lo_lqd; o.lk = kLkLqd; return;
    case 53: o.lo = &lo_sqi; o.lk = kLkSqi; return;
    case 55: o.lo = &lo_sqd; o.lk = kLkSqd; return;
    default: return;
  }
}

}  // namespace blk

struct Core::BlockCache {
  std::unique_ptr<blk::Block> tab[2048];
  alignas(16) u8 shadow[kMicroBytes] = {};
  bool valid = false;
};

namespace {
using namespace blk;

// A new microprogram may have been uploaded since the last run (the VIF and the EE write micro memory directly): blocks that cover a
// changed word are dropped. 16 KiB compare per run.
void sync_code(Core& c) {
  Core::BlockCache& bc = *c.blocks;
  if (!bc.valid) {
    std::memcpy(bc.shadow, c.micro, kMicroBytes);
    bc.valid = true;
    return;
  }
  if (std::memcmp(bc.shadow, c.micro, kMicroBytes) == 0) return;
  u16 prefix[2049];
  prefix[0] = 0;
  for (u32 w = 0; w < 2048; ++w) prefix[w + 1] = static_cast<u16>(prefix[w] + (std::memcmp(bc.shadow + w * 8, c.micro + w * 8, 8) != 0));
  std::memcpy(bc.shadow, c.micro, kMicroBytes);
  for (u32 s = 0; s < 2048; ++s) {
    if (!bc.tab[s]) continue;
    const u32 end = std::min<u32>(2048, s + bc.tab[s]->cover);
    if (prefix[end] != prefix[s]) bc.tab[s].reset();
  }
  for (u32 s = 0; s < 2048; ++s)
    if (bc.tab[s]) bc.tab[s]->succ[0] = bc.tab[s]->succ[1] = nullptr;  // (a successor may be gone)
}

struct Plan {
  Op op;
  LInfo li;
  bool lower_active = false, has_up = false, e = false, branch = false;
};

// A pair the block engine can take, with what it needs to be planned; false: the interpreter runs it.
bool analyze(Core& c, u32 pcw, Plan& p) {
  u64 w;
  std::memcpy(&w, c.micro + pcw * 8, 8);
  const u32 lo = static_cast<u32>(w), hi = static_cast<u32>(w >> 32);
  Core::Dec& dc = c.dec[pcw];
  if (dc.raw != w) c.decode(dc, w);
  p = Plan();
  Op& o = p.op;
  o.d = dc;
  const bool ibit = (hi & 0x80000000u) != 0;
  if (dc.fast) {
    o.up = Core::fast_unchecked(dc);  // (the plan picks the variant that fits what it knows about the operands)
    if (!o.up) return false;
    p.has_up = true;
  } else if (!(dc.unop && !dc.ufn)) {
    return false;  // OPMULA/OPMSUB, an instruction with no lane: the interpreter's scalar routines
  }
  p.lower_active = !ibit && !dc.lnop && !dc.dropl;
  p.li = LInfo();
  if (p.lower_active) {
    p.li = lower_info(lo);
    if (!p.li.ok) return false;
    pick_lower(lo, o, p.li, pcw);
  }
  if (ibit) {
    o.flags |= kLoi;
    o.lraw = lo;
  }
  p.e = (hi & 0x40000000u) != 0;
  p.branch = p.lower_active && p.li.branch;
  if (p.e && p.branch) return false;
  if (p.li.dyn) o.flags |= kDyn;
  if (p.branch) o.flags |= kCtlBranch;
  if (p.e) o.flags |= kCtlE;
  return true;
}

std::unique_ptr<Block> translate(Core& c, u32 start) {
  std::unique_ptr<Block> b(new Block);
  b->start = start;
  int32_t wrel[32][4];
  bool seen[32][4];
  int32_t irel[16];
  bool iseen[16];
  bool clean[32][4];  // the lane holds a value fpu::in leaves alone (the result of an FMAC op of this block, or vf0): conversion can be skipped
  std::memset(wrel, 0xFF, sizeof wrel);  // -1: not written in the block
  std::memset(seen, 0, sizeof seen);
  std::memset(irel, 0xFF, sizeof irel);
  std::memset(iseen, 0, sizeof iseen);
  std::memset(clean, 0, sizeof clean);
  for (int k = 0; k < 4; ++k) clean[0][k] = true;
  u32 off = 0, pcw = start;
  u32 examined = start;  // one past the last micro memory word the decision depended on
  Plan pl, delay;
  auto add = [&](Plan& p, u32 pair) {
    Op o = p.op;
    u32 need = 0;
    std::vector<Entry> pending;  // the entry reads of the pair; their thresholds are known once the stalls are
    size_t n_upper = 0;
    auto rd = [&](unsigned r, unsigned m) {
      if (!r || !m) return;
      unsigned fresh = 0;
      for (int k = 0; k < 4; ++k) {
        if (!((m >> (3 - k)) & 1)) continue;
        if (wrel[r][k] >= 0) need = std::max<u32>(need, static_cast<u32>(wrel[r][k]));
        else if (!seen[r][k]) { seen[r][k] = true; fresh |= 8u >> k; }
      }
      if (fresh) pending.push_back(Entry{static_cast<u16>(pair), static_cast<u8>(r), static_cast<u8>(fresh), false, 0});
    };
    auto vrd = [&](unsigned r) {
      if (!r) return;
      if (irel[r] >= 0) need = std::max<u32>(need, static_cast<u32>(irel[r]));
      else if (!iseen[r]) { iseen[r] = true; pending.push_back(Entry{static_cast<u16>(pair), static_cast<u8>(r), 0, true, 0}); }
    };
    if (p.has_up) { rd(p.op.d.ufs, p.op.d.urs); rd(p.op.d.uft, p.op.d.urt); }
    off = std::max(off, need);
    o.offu = off;
    n_upper = pending.size();
    if (p.lower_active) {
      rd(p.li.rd1, p.li.m1);
      rd(p.li.rd2, p.li.m2);
      vrd(p.li.vrd1);
      vrd(p.li.vrd2);
    }
    off = std::max(off, need);
    o.off = off;
    // Everything in flight when a block starts is ready at most 3 cycles later (results are ready 4 cycles after the pair that made them,
    // which ended before the entry), so a read at 3 cycles or later never waits for the machine's state and needs no entry check.
    for (size_t i = 0; i < pending.size(); ++i) {
      Entry e = pending[i];
      e.thr = i < n_upper ? o.offu : o.off;
      if (e.thr < 3) b->entries.push_back(e);
    }
    const u32 rel = off + 4;
    auto wr = [&](unsigned r, unsigned m) {
      if (!r || !m) return;
      for (int k = 0; k < 4; ++k) if ((m >> (3 - k)) & 1) wrel[r][k] = static_cast<int32_t>(rel);
      b->writes.push_back(Write{rel, static_cast<u16>(pair), static_cast<u8>(r), static_cast<u8>(m), false});
    };
    // what the operands are known to be: the upper half reads the registers as they were before the pair
    auto lanes_clean = [&](unsigned r, unsigned m) {
      for (int k = 0; k < 4; ++k) if (((m >> (3 - k)) & 1) && !clean[r][k]) return false;
      return true;
    };
    bool ac = false, bc = false, direct = false, srcclean[4] = {false, false, false, false};
    if (p.has_up && o.d.fk >= 0) {
      const int src = o.d.fsrc;
      ac = lanes_clean(o.d.ufs, o.d.udest);
      if (src == 0) bc = lanes_clean(o.d.uft, o.d.udest);
      else if (src >= 1 && src <= 4) bc = clean[o.d.uft][src - 1];
      // The routine can commit its result itself when the lower half of the pair cannot tell (it reads no lane of the register the result goes to,
      // and does not wait: a pair that waits commits at the cycle it ended up at, see commit_block).
      int cmode = 0;
      if (avx2_active() && !(p.lower_active && p.li.dyn) && o.offu == off) {  // (the MAC event is queued at the cycle of the upper half: no split)
        if (o.d.uacc) cmode = 2;
        else if (o.d.ufd) {
          const bool hazard = p.lower_active && ((p.li.rd1 == o.d.ufd && ((p.li.hz1 ? p.li.hz1 : p.li.m1) & o.d.udest)) || (p.li.rd2 == o.d.ufd && (p.li.m2 & o.d.udest)));
          cmode = hazard ? 0 : 1;
        }
      }
      o.up = Core::fast_unchecked(o.d, (ac ? 1 : 0) | (bc ? 2 : 0), cmode);
      o.ac = ac;
      o.bc = bc;
      o.cmode = static_cast<u8>(cmode);
      direct = cmode != 0;
    }
    if (p.has_up) {
      o.cm = o.d.uacc ? kCmAcc : (o.d.ufd ? kCmVf : kCmNone);
      if (direct) o.cm = kCmNone;
      if (o.d.fk >= 0 && o.d.fk <= 4 && !direct) o.flags |= kFlagEv;  // add, sub, mul, madd, msub queue a MAC/status event; MAX/MINI do not
      if (o.d.fspec == 31) o.flags |= kClipEv;             // CLIP queues a clip flag event
    } else {
      o.offu = off;
    }
    if (o.offu != off) o.flags |= kSplit;
    if (p.lower_active && p.li.wr) for (int k = 0; k < 4; ++k) srcclean[k] = clean[o.lfs][k];
    if (p.has_up && !o.d.uacc && o.d.ufd) {
      bool v = false;
      if (o.d.fspec >= 0) v = (o.d.fspec >= 16 && o.d.fspec <= 19) || (o.d.fspec == 29 && lanes_clean(o.d.ufs, o.d.udest));  // ITOF; ABS keeps what it reads
      else if (o.d.fk >= 0) v = o.d.fk <= 4 || (ac && bc);                                                                  // add .. msub; MAX/MINI return an operand
      for (int k = 0; k < 4; ++k) if ((o.d.udest >> (3 - k)) & 1) clean[o.d.ufd][k] = v;
      wr(o.d.ufd, o.d.udest);
    }
    if (p.lower_active) {
      if (p.li.wr) for (int k = 0; k < 4; ++k) if ((p.li.wm >> (3 - k)) & 1) clean[p.li.wr][k] = o.lo == &lo_move && srcclean[k];
      wr(p.li.wr, p.li.wm);
      if (p.li.ialu_w) {
        irel[p.li.ialu_w] = static_cast<int32_t>(rel);
        b->writes.push_back(Write{rel, static_cast<u16>(pair), p.li.ialu_w, 0, true});
      }
    }
    b->ops.push_back(o);
    ++off;
  };
  for (;;) {
    if (pcw > 0x7FF) break;
    if (!analyze(c, pcw, pl)) { examined = std::max(examined, pcw + 1); break; }
    examined = std::max(examined, pcw + 1);
    if (pl.e || pl.branch) {
      // the control pair and its delay slot go together, or the interpreter takes both
      if (pcw + 1 > 0x7FF) break;
      examined = pcw + 2;
      if (!analyze(c, pcw + 1, delay) || delay.e || delay.branch) break;
      // A conditional branch forward does not end the block: it goes on with the pairs after the delay slot, and is left after the delay slot if the
      // branch is taken (the plan is the one of the pairs that follow when it is not).
      const u32 lop = pl.op.lraw >> 25;
      const bool cond = pl.branch && (lop == 0x28 || lop == 0x29 || (lop >= 0x2C && lop <= 0x2F));
      if (cond && pl.op.imm >= 2 && b->ops.size() + 2 < kMaxPairs) {
        add(pl, static_cast<u32>(b->ops.size()));
        add(delay, static_cast<u32>(b->ops.size()));
        b->ops.back().flags |= kSideEnd;
        Exit x;
        x.pairs = static_cast<u32>(b->ops.size());
        x.total = off;
        for (const Write& w : b->writes) {
          if (w.pair >= x.pairs || !(x.total < 4 || w.rel > x.total)) continue;
          x.writes.push_back(w);
          if (w.ialu) x.ialu_hi_rel = w.rel;
          else { x.mask |= 1u << w.reg; x.vf_hi_rel = w.rel; }
        }
        b->ops.back().side = static_cast<u16>(b->sides.size());
        b->sides.push_back(std::move(x));
        pcw += 2;
        continue;
      }
      b->grp = static_cast<int>(b->ops.size());
      b->ctl = pl.e ? kCtlE : kCtlBranch;
      add(pl, static_cast<u32>(b->ops.size()));
      add(delay, static_cast<u32>(b->ops.size()));
      pcw += 2;
      break;
    }
    add(pl, static_cast<u32>(b->ops.size()));
    ++pcw;
    if (b->ops.size() >= kMaxPairs) break;
  }
  b->len = static_cast<u32>(b->ops.size());
  b->total = off;
  b->cover = std::max<u32>(1, examined - start);
  if (!b->len) { b->ctl = 0; b->grp = -1; return b; }
  // what is still in flight when the block ends (anything ready by then is older than every value the scoreboard held at entry: those
  // were all written before the entry and became ready at most 3 cycles after it)
  for (const Write& w : b->writes)
    if (b->total < 4 || w.rel > b->total) {
      b->exit_writes.push_back(w);
      if (!w.ialu) b->exit_mask |= 1u << w.reg;
      if (w.ialu) b->ialu_hi_rel = w.rel;
      else b->vf_hi_rel = w.rel;
    }
  for (const Entry& e : b->entries) {
    if (e.ialu) b->ialu_entries = true;
    else b->entry_mask |= 1u << e.reg;
  }
  return b;
}

// Results still in flight at the end of a block that ran through: all later than anything the scoreboard held (see translate), so they replace it.
// The lane writes wait for a reader (Core::settle_exit); what a block's entry check looks at first is made now.
void apply_exit(Core& c, const Block& b, u64 E, int side, u32 total, u32 mask, u32 vf_hi_rel, u32 ialu_hi_rel) {
  if (c.lazy_blk && total < 4) c.settle_exit();  // (a block of 4 cycles or more outlives what the older block left in flight)
  c.lazy_blk = &b;
  c.lazy_side = side;
  c.lazy_E = E;
  if (vf_hi_rel) c.vf_hi = E + vf_hi_rel;
  if (ialu_hi_rel) c.ialu_hi = E + ialu_hi_rel;
  c.vf_pend |= mask;
}
inline void apply_exit(Core& c, const Block& b, u64 E) { apply_exit(c, b, E, -1, b.total, b.exit_mask, b.vf_hi_rel, b.ialu_hi_rel); }

// The writes of the first `pair_limit` pairs, for a block left early: some pair may have written later times already (it waited), so each time
// is taken at most.
void apply_writes(Core& c, const std::vector<Write>& ws, u64 E, u32 pair_limit) {
  for (const Write& w : ws) {
    if (w.pair >= pair_limit) break;
    const u64 t = E + w.rel;
    if (w.ialu) {
      c.ialu_ready[w.reg] = std::max(c.ialu_ready[w.reg], t);  // (a pair that waited has written its own, later, time already)
      c.ialu_hi = std::max(c.ialu_hi, t);
    } else {
      for (int k = 0; k < 4; ++k) if ((w.mask >> (3 - k)) & 1) c.vf_ready[w.reg][k] = std::max(c.vf_ready[w.reg][k], t);
      c.vf_all[w.reg] = std::max(c.vf_all[w.reg], t);
      c.vf_hi = std::max(c.vf_hi, t);
      c.vf_pend |= 1u << w.reg;
    }
  }
}

// How many pairs of the block can run on the planned timing from the machine as it is now.
u32 entry_limit(Core& c, const Block& b) {
  const u64 E = c.cycle;
  if (c.vf_hi <= E) c.vf_pend = 0;  // nothing is in flight
  const bool vf_risk = (c.vf_pend & b.entry_mask) != 0, ialu_risk = b.ialu_entries && c.ialu_hi > E;
  if (!vf_risk && !ialu_risk) return b.len;
  c.settle_exit();
  u32 limit = b.len;
  for (const Entry& e : b.entries) {
    if (e.pair >= limit) break;
    const u64 t = E + e.thr;
    if (e.ialu) {
      if (c.ialu_ready[e.reg] > t) limit = e.pair;
    } else if (((c.vf_pend >> e.reg) & 1) && c.vf_all[e.reg] > t) {
      for (int k = 0; k < 4; ++k)
        if (((e.mask >> (3 - k)) & 1) && c.vf_ready[e.reg][k] > t) { limit = e.pair; break; }
    }
  }
  return limit;
}

}  // namespace

namespace blk {
void commit_block(Core& c, const Op& o) {
  const Core::Dec& d = o.d;
  if (o.cm == kCmVf) {
    put_vf(c, d.ufd, d.udest, _mm_load_si128(reinterpret_cast<const __m128i*>(c.ures)));
    if (o.flags & kDyn) c.vf_written(d.ufd, d.udest);  // the pair may have waited: its result's time is the real cycle
  } else if (o.cm == kCmAcc) {
    __m128i* p = reinterpret_cast<__m128i*>(c.acc);
    _mm_storeu_si128(p, blend(mask_of(d.udest), _mm_load_si128(reinterpret_cast<const __m128i*>(c.ures)), _mm_loadu_si128(p)));
  }
  if (o.flags & kFlagEv) c.push_flag(0, c.umac, 0);
  if (o.flags & kClipEv) {
    c.push_flag(1, c.uclipbits, 0);
    c.uclip = false;  // (the interpreter's commit looks at it)
  }
}
}  // namespace blk

namespace {

// What follows the pairs of a block that ran to its end or was left after pair k-1 (mismatch: that pair waited): the machine's clock and
// scoreboard, the program counter, the branch delay state. Returns true when the program ended.
bool finish(Core& c, const Block& b, u64 E, u32 k, bool mismatch, u32 old_pend, int& pend, bool& e_next) {
  ++c.cycle;
  if (!mismatch && k < b.len && (b.ops[k - 1].flags & kSideEnd) && c.taken >= 0) {  // after the delay slot of a branch inside the block that was taken
    const Exit& x = b.sides[b.ops[k - 1].side];
    if (x.total < 4) c.vf_pend |= old_pend;
    apply_exit(c, b, E, static_cast<int>(b.ops[k - 1].side), x.total, x.mask, x.vf_hi_rel, x.ialu_hi_rel);
    c.pc = static_cast<u32>(c.taken) & 0x7FF;
    pend = -1;
    e_next = false;
    return false;
  }
  if (mismatch || k != b.len) c.vf_pend |= old_pend;
  const u32 mat = mismatch ? k - 1 : k;
  if (k == b.len) {
    if (mismatch) {
      c.settle_exit();
      apply_writes(c, b.exit_writes, E, mat);
    } else {
      apply_exit(c, b, E);
    }
    c.pc = (b.start + b.len) & 0x7FF;
    if ((b.ctl == kCtlBranch || (b.ops[b.len - 1].flags & kSideEnd)) && c.taken >= 0) c.pc = static_cast<u32>(c.taken) & 0x7FF;
    pend = -1;
    e_next = false;
    return b.ctl == kCtlE;
  }
  c.settle_exit();
  apply_writes(c, b.writes, E, mat);
  c.pc = (b.start + k) & 0x7FF;
  pend = -1;
  e_next = false;
  if (k >= 1 && (b.ops[k - 1].flags & kCtlBranch)) pend = c.taken;  // left between a branch and its delay slot
  else if (k >= 1 && (b.ops[k - 1].flags & kCtlE)) e_next = true;
  else if (k >= 2 && (b.ops[k - 2].flags & kCtlBranch) && c.taken >= 0) c.pc = static_cast<u32>(c.taken) & 0x7FF;  // after the delay slot of a branch that was taken
  return false;
}

// Runs the first `limit` pairs of the block as threaded code. Returns true when the program ended; `ran` is the number of pairs executed.
bool exec(Core& c, const Block& b, u32 limit, int& pend, bool& e_next, u32& ran) {
  const u64 E = c.cycle;
  const Op* ops = b.ops.data();
  u32 k = 0;
  bool mismatch = false;
  // a block of 4 cycles or more outlives everything that was in flight when it began (a result is ready 4 cycles after the write)
  const u32 old_pend = c.vf_pend;
  if (b.total >= 4 && limit == b.len) c.vf_pend = 0;
  for (; k < limit; ++k) {
    const Op& o = ops[k];
    c.cycle = E + o.offu;
    if (o.flags & kCtlBranch) {
      c.taken = -1;
      c.pc = b.start + k;
    }
    if (o.up) {
      o.up(c, o.d);
      if (o.flags & kSplit) c.cycle = E + o.off;
    }
    if (o.lo) o.lo(c, o);
    if (o.up) commit_block(c, o);
    if (o.flags & kLoi) std::memcpy(&c.i, &o.lraw, 4);  // the immediate reaches I after this pair
    if ((o.flags & kDyn) && c.cycle != E + o.off) {      // waited for Q, P or the divider: the plan's times are no longer the real ones
      ++k;
      mismatch = true;
      break;
    }
    if ((o.flags & kSideEnd) && c.taken >= 0) {          // a branch inside the block was taken: leave after its delay slot
      ++k;
      break;
    }
  }
  ran = k;
  return finish(c, b, E, k, mismatch, old_pend, pend, e_next);
}

}  // namespace

void Core::settle_exit() {
  if (!lazy_blk) return;
  const Block& b = *static_cast<const Block*>(lazy_blk);
  lazy_blk = nullptr;
  for (const Write& w : (lazy_side < 0 ? b.exit_writes : b.sides[static_cast<std::size_t>(lazy_side)].writes)) {
    const u64 t = lazy_E + w.rel;
    if (w.ialu) {
      ialu_ready[w.reg] = t;
    } else {
      u64* r = vf_ready[w.reg];
      if (w.mask & 8) r[0] = t;
      if (w.mask & 4) r[1] = t;
      if (w.mask & 2) r[2] = t;
      if (w.mask & 1) r[3] = t;
      vf_all[w.reg] = t;
    }
  }
}

void Core::run_fast(u32 start) {
  if (!blocks) blocks.reset(new BlockCache);
  sync_code(*this);
  BlockCache& bc = *blocks;
  pc = start & 0x7FF;
  vi_bk_reg = -1;
  int pend = -1;
  bool e_next = false;
  u32 n = 0;
  lazy_blk = nullptr;
  const bool use_jit = engine == Engine::Jit && jit::available() && avx2_active();
  for (;;) {
    if (n >= kMaxInstructions) {
      char buf[128];
      std::snprintf(buf, sizeof buf, "VU1: microprogram started at %u still running after %u instructions (infinite loop?) at pc %u", start & 0x7FF,
                    kMaxInstructions, pc);
      throw Fault(buf);
    }
    if (pend < 0 && !e_next) {
      std::unique_ptr<Block>& slot = bc.tab[pc];
      if (!slot) {
        slot = translate(*this, pc);
        if (use_jit && slot->len) jit::compile(*this, *slot);
      }
      const Block& b = *slot;
      if (b.len && n + b.len <= kMaxInstructions) {
        const Block* lz = lazy_side < 0 ? static_cast<const Block*>(lazy_blk) : nullptr;
        u32 limit;
        if (lz && (lz->succ[0] == &b || lz->succ[1] == &b)) {
          limit = b.len;
        } else {
          limit = entry_limit(*this, b);
          if (lz && limit == b.len && lz->total >= 4) lz->succ[lz->succ_next++ & 1] = &b;
        }
        if (limit) {
          u32 ran = 0;
          bool done;
          if (use_jit && b.fn && limit == b.len) {  // the block as machine code: all its pairs from the machine as it is
            const u64 E = cycle;
            const u32 old_pend = vf_pend;
            if (b.total >= 4) vf_pend = 0;  // (a block of 4 cycles or more outlives what was in flight)
            const u32 r = b.fn(this, E);
            ++stats.native_blocks;
            if (r >> 30 == 0) {
              ran = b.len;
              cycle = E + b.total - 1;  // (the cycle the last pair ran at)
            } else {
              ran = r & 0x3FFFFFFFu;
              if (r >> 31 == 0) cycle = E + b.ops[ran - 1].off;  // left after a taken branch inside the block (a pair that waited left the cycle it ended at)
            }
            done = finish(*this, b, E, ran, (r >> 31) != 0, old_pend, pend, e_next);
          } else {
            done = exec(*this, b, limit, pend, e_next, ran);
          }
          n += ran;
          stats.block_pairs += ran;
          ++stats.blocks;
          if (ran < b.len) ++stats.early_exits;
          if (done) break;
          continue;
        }
      }
    }
    ++n;
    ++stats.interp_pairs;
    settle_exit();
    if (step(pend, e_next)) break;
  }
  tpc = pc;
  settle_exit();
  finish_pipes();
}

}  // namespace ps2rt::vu1

#else  // no SSE2: the interpreter runs everything

namespace ps2rt::vu1 {
struct Core::BlockCache {};
void Core::settle_exit() {}
void Core::run_fast(u32 start) { run_interp(start); }
}  // namespace ps2rt::vu1

#endif
