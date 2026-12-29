// SPDX-License-Identifier: GPL-3.0-or-later
// The R3000A interpreter: the fallback for code without a generated function (overlays that were not matched, code decompressed at run
// time) and the reference the differential tests hold generated code against.
//
// It models the two pipeline hazards the architecture exposes:
//  * branch delay slot: the instruction after a branch or jump runs before the transfer takes effect;
//  * load delay slot: the destination of a load (lb..lwr, mfc0, mfc2, cfc2) keeps its old value for the next instruction and receives
//    the loaded value after it. The next instruction's own write to that register wins (the load result is dropped), a second load
//    of the same register replaces the first one's result, and lwl/lwr read the register's pending value (their pair forwards).
#include <cstdio>
#include <cstring>
#include <cstdlib>

#include "ps1rt/dispatch.hpp"
#include "ps1rt/ops.hpp"

namespace ps1rt {

std::vector<PcSnapshot>* g_pc_trace = nullptr;  // every instruction the interpreter runs (PS1RT_DIFF_FUNC)
PcRing* g_pc_ring = nullptr;
std::vector<u32>* g_pc_hist = nullptr;

void bad_code(Cpu&, u32 pc, const char* what) {
  std::fprintf(stderr, "ps1rt: %s at 0x%08x\n", what, pc);
  std::abort();
}

namespace {

struct Pend {
  u32 reg = 0, val = 0;  // reg 0: nothing pending
};

bool is_bios_entry(u32 a) {
  const u32 p = a & 0x1fffffffu;
  return p == 0xa0 || p == 0xb0 || p == 0xc0;
}

// True when the instruction word may read or write general register `reg` (over-approximated by every register field).
bool touches(u32 w, u32 reg) {
  const u32 op = w >> 26;
  if (op == 2 || op == 3) return false;
  return ((w >> 21) & 31) == reg || ((w >> 16) & 31) == reg || (op == 0 && ((w >> 11) & 31) == reg);
}

bool is_control(u32 w) {
  const u32 op = w >> 26;
  if (op == 0) return (w & 63) == 8 || (w & 63) == 9;
  return op >= 1 && op <= 7;
}

// The instructions a block holds from `pc`: up to and including the next branch or jump and its delay slot. The clock advances this many
// instructions when control enters the block, exactly as the generated code's tick() does (src/codegen_r3000.cpp, Generator::block_len).
u32 block_len(Cpu& c, u32 pc) {
  u32 n = 0;
  for (;; pc += 4) {
    ++n;
    if (is_control(rd32(c, pc))) return n + 1;
  }
}

class Interp {
public:
  explicit Interp(Cpu& cpu) : c(cpu) {}

  // Runs from `pc` until a `jr` to `ret`; `start` is a load that is still in flight when the code begins.
  // `fresh`: `pc` starts a block whose time is not charged yet (false: it was, a save state resumes after the charge).
  void run(u32 pc, u32 ret, Pend start, bool fresh = true);

private:
  Cpu& c;
  Pend cur_;   // the load the instruction being executed is the delay slot of
  Pend pend_;  // the load that instruction issued

  void wr(u32 reg, u32 v) {
    if (!reg) return;
    c.r[reg] = v;
    if (cur_.reg == reg) cur_.reg = 0;  // a write in the load's delay slot wins
  }
  void load(u32 reg, u32 v) {
    if (!reg) return;
    if (cur_.reg == reg) cur_.reg = 0;
    pend_ = {reg, v};
  }
  u32 merge_src(u32 rt) const { return cur_.reg == rt ? cur_.val : c.r[rt]; }
  void commit() {
    if (cur_.reg) c.r[cur_.reg] = cur_.val;
    cur_.reg = 0;
  }
  void commit_pend() {
    if (pend_.reg) c.r[pend_.reg] = pend_.val;
    pend_ = {};
  }

  void exec(u32 w, u32 pc);
  void step_plain(u32 w, u32 pc) {
    cur_ = pend_;
    pend_ = {};
    exec(w, pc);
    commit();
  }
};

void Interp::exec(u32 w, u32 pc) {
  const u32 op = w >> 26, rs = (w >> 21) & 31, rt = (w >> 16) & 31, rd = (w >> 11) & 31, sa = (w >> 6) & 31;
  const u32 a = c.r[rs], b = c.r[rt];
  const u32 simm = static_cast<u32>(static_cast<s32>(static_cast<s16>(w & 0xffff))), uimm = w & 0xffff;
  const u32 ea = a + simm;
  switch (op) {
    case 0x00:
      switch (w & 63) {
        case 0x00: wr(rd, b << sa); return;
        case 0x02: wr(rd, b >> sa); return;
        case 0x03: wr(rd, ops::sra(b, sa)); return;
        case 0x04: wr(rd, b << (a & 31)); return;
        case 0x06: wr(rd, b >> (a & 31)); return;
        case 0x07: wr(rd, ops::sra(b, a)); return;
        case 0x0c: commit(); if (PS1RT_UNLIKELY(g_watch != nullptr)) g_watch->pc = 0; do_syscall(c, pc); return;  // the exception handler runs after the pipeline has drained
        case 0x0d: commit(); do_break(c, pc, (w >> 6) & 0xfffff); return;
        case 0x10: wr(rd, c.hi); return;
        case 0x11: c.hi = a; return;
        case 0x12: wr(rd, c.lo); return;
        case 0x13: c.lo = a; return;
        case 0x18: ops::mult(c, a, b); return;
        case 0x19: ops::multu(c, a, b); return;
        case 0x1a: ops::divs(c, a, b); return;
        case 0x1b: ops::divu(c, a, b); return;
        case 0x20: case 0x21: wr(rd, a + b); return;  // add wraps (see ops.hpp)
        case 0x22: case 0x23: wr(rd, a - b); return;
        case 0x24: wr(rd, a & b); return;
        case 0x25: wr(rd, a | b); return;
        case 0x26: wr(rd, a ^ b); return;
        case 0x27: wr(rd, ~(a | b)); return;
        case 0x2a: wr(rd, ops::slt(a, b)); return;
        case 0x2b: wr(rd, ops::sltu(a, b)); return;
        default: break;
      }
      break;
    case 0x08: case 0x09: wr(rt, a + simm); return;
    case 0x0a: wr(rt, ops::slt(a, simm)); return;
    case 0x0b: wr(rt, ops::sltu(a, simm)); return;
    case 0x0c: wr(rt, a & uimm); return;
    case 0x0d: wr(rt, a | uimm); return;
    case 0x0e: wr(rt, a ^ uimm); return;
    case 0x0f: wr(rt, uimm << 16); return;
    case 0x10:
      if (rs == 0x00) { load(rt, ops::mfc0(c, rd)); return; }
      if (rs == 0x04) { ops::mtc0(c, rd, b); return; }
      if (rs == 0x10 && (w & 63) == 0x10) { ops::rfe(c); return; }
      break;
    case 0x12:
      if (rs & 0x10) { c.gte.command(w & 0x1ffffffu); return; }
      switch (rs) {
        case 0x00: load(rt, c.gte.mfc2(rd)); return;
        case 0x02: load(rt, c.gte.cfc2(rd)); return;
        case 0x04: c.gte.mtc2(rd, b); return;
        case 0x06: c.gte.ctc2(rd, b); return;
        default: break;
      }
      break;
    case 0x20: load(rt, ops::lb(c, ea)); return;
    case 0x21: load(rt, ops::lh(c, ea)); return;
    case 0x22: load(rt, ops::lwl(c, ea, merge_src(rt))); return;
    case 0x23: load(rt, ops::lw(c, ea)); return;
    case 0x24: load(rt, ops::lbu(c, ea)); return;
    case 0x25: load(rt, ops::lhu(c, ea)); return;
    case 0x26: load(rt, ops::lwr(c, ea, merge_src(rt))); return;
    case 0x28: ops::sb(c, ea, b); return;
    case 0x29: ops::sh(c, ea, b); return;
    case 0x2a: ops::swl(c, ea, b); return;
    case 0x2b: ops::sw(c, ea, b); return;
    case 0x2e: ops::swr(c, ea, b); return;
    case 0x32: c.gte.mtc2(rt, ops::lw(c, ea)); return;
    case 0x3a: ops::sw(c, ea, c.gte.mfc2(rt)); return;
    default: break;
  }
  bad_code(c, pc, "reserved or unsupported instruction");
}

void Interp::run(u32 pc, u32 ret, Pend start, bool fresh) {
  pend_ = start;
  for (;;) {
    if (fresh) {
      tick(c, block_len(c, pc), pc, pend_.reg, pend_.val);
      fresh = false;
    }
    if (PS1RT_UNLIKELY(g_watch != nullptr)) g_watch->pc = pc;
    if (PS1RT_UNLIKELY(g_pc_ring != nullptr)) g_pc_ring->pcs[g_pc_ring->head++ & 4095] = pc;
    if (PS1RT_UNLIKELY(g_pc_hist != nullptr)) ++(*g_pc_hist)[(pc & 0x1fffffu) >> 2];
    if (PS1RT_UNLIKELY(g_pc_trace != nullptr)) { PcSnapshot s; s.pc = pc; std::memcpy(s.r, c.r, sizeof s.r); g_pc_trace->push_back(s); }
    const u32 w = rd32(c, pc);
    const u32 op = w >> 26, rs = (w >> 21) & 31, rt = (w >> 16) & 31, rd = (w >> 11) & 31;
    if (!is_control(w)) {
      cur_ = pend_;
      pend_ = {};
      exec(w, pc);
      commit();
      pc += 4;
      continue;
    }

    // Branch or jump: decide everything from the register values as they are now, then run the delay slot, then transfer.
    const u32 a = c.r[rs], b = c.r[rt];
    const u32 branch_to = pc + 4 + (static_cast<u32>(static_cast<s32>(static_cast<s16>(w & 0xffff))) << 2);
    bool taken = false, is_call = false, reg_jump = false;
    u32 target = branch_to, link_reg = 0;
    switch (op) {
      case 0x00:
        reg_jump = true;
        taken = true;
        target = a;
        if ((w & 63) == 9) { is_call = true; link_reg = rd; }
        break;
      case 0x01: {  // bltz, bgez and the linking forms: bit 16 selects >=, bits 20..17 == 8 link
        const bool ge = rt & 1;
        taken = ge ? static_cast<s32>(a) >= 0 : static_cast<s32>(a) < 0;
        if ((rt & 0x1e) == 0x10) { is_call = true; link_reg = 31; }
        break;
      }
      case 0x02: taken = true; target = ((pc + 4) & 0xf0000000u) | ((w & 0x03ffffffu) << 2); break;
      case 0x03: taken = true; is_call = true; link_reg = 31; target = ((pc + 4) & 0xf0000000u) | ((w & 0x03ffffffu) << 2); break;
      case 0x04: taken = a == b; break;
      case 0x05: taken = a != b; break;
      case 0x06: taken = static_cast<s32>(a) <= 0; break;
      default: taken = static_cast<s32>(a) > 0; break;
    }
    const u32 link = pc + 8;
    cur_ = pend_;
    pend_ = {};
    if (is_call) wr(link_reg, link);  // bltzal/bgezal link whether or not the branch is taken
    commit();
    const u32 sw = rd32(c, pc + 4);
    if (is_control(sw)) bad_code(c, pc + 4, "branch in a delay slot");
    if (PS1RT_UNLIKELY(g_watch != nullptr)) g_watch->pc = pc + 4;
    step_plain(sw, pc + 4);

    fresh = true;
    if (!taken) {
      pc += 8;
      continue;
    }
    if (is_call) {
      // The callee's first instruction still sees the register the slot loaded; when it touches it the callee runs here, where the
      // load can be modelled; otherwise the load completes and the callee is a plain call.
      if (pend_.reg && !is_bios_entry(target) && touches(rd32(c, target), pend_.reg)) {
        const Pend p = pend_;
        pend_ = {};
        run(target, link, p);
      } else {
        commit_pend();
        if (PS1RT_UNLIKELY(g_watch != nullptr)) g_watch->pc = 0;
        call(c, target);
      }
      pc = link;
      continue;
    }
    if (reg_jump && target == ret) {
      commit_pend();
      if (PS1RT_UNLIKELY(g_watch != nullptr)) g_watch->pc = 0;
      return;
    }
    if (is_bios_entry(target)) {  // a tail jump into a BIOS function: it returns to the caller itself
      commit_pend();
      if (PS1RT_UNLIKELY(g_watch != nullptr)) g_watch->pc = 0;
      call(c, target);
      return;
    }
    pc = target;
  }
}

}  // namespace

void interpret(Cpu& c, u32 entry) { Interp(c).run(entry, c.r[31], {}); }

void interpret_resume(Cpu& c) {
  const u32 pc = c.pc;
  const Pend pend{c.pend_reg, c.pend_val};
  c.pc = c.pend_reg = c.pend_val = 0;
  Interp(c).run(pc, 0, pend, false);  // the program's own `ra` of its entry is 0: the run ends if it ever returns there
}

void call_with_load(Cpu& c, u32 target, u32 reg, u32 value) {
  if (!is_bios_entry(target) && (target & 0x1fffffffu) < 0x800000 && touches(rd32(c, target), reg)) {
    Interp(c).run(target, c.r[31], Pend{reg, value});
    return;
  }
  c.r[reg] = value;
  call(c, target);
}

}  // namespace ps1rt
