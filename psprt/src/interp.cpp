// SPDX-License-Identifier: GPL-3.0-or-later
// The interpreter: runs Allegrex code the generator did not translate (and, with Options::interpret, everything). It uses the same semantics
// as the generated code (ops.hpp), which makes it the reference for the differential check of the generator.
#include <cstdio>
#include <cstring>
#include <vector>

#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

using namespace ops;

namespace {

struct Insn {
  u32 raw;
  u32 op() const { return raw >> 26; }
  u32 rs() const { return (raw >> 21) & 31; }
  u32 rt() const { return (raw >> 16) & 31; }
  u32 rd() const { return (raw >> 11) & 31; }
  u32 sa() const { return (raw >> 6) & 31; }
  u32 fn() const { return raw & 63; }
  s32 simm() const { return static_cast<s16>(raw & 0xffff); }
  u32 uimm() const { return raw & 0xffff; }
};

enum class Kind { Plain, Branch, BranchLikely, Jump, JumpReg, Call, CallReg };

struct Step {
  Kind kind = Kind::Plain;
  bool taken = false;
  u32 target = 0;
};

// What a control transfer is, and where a branch or jump with a fixed target goes.
Kind classify(const Insn& i, u32 pc, u32& target) {
  const u32 op = i.op();
  const u32 branch_target = pc + 4 + (static_cast<u32>(i.simm()) << 2);
  switch (op) {
    case 0x00:
      if (i.fn() == 0x08) return Kind::JumpReg;
      if (i.fn() == 0x09) return Kind::CallReg;
      return Kind::Plain;
    case 0x01: {
      const u32 t = i.rt();
      if (t <= 3) { target = branch_target; return t >= 2 ? Kind::BranchLikely : Kind::Branch; }
      if (t >= 0x10 && t <= 0x13) { target = branch_target; return Kind::Call; }
      return Kind::Plain;
    }
    case 0x02: target = ((pc + 4) & 0xf0000000u) | ((i.raw & 0x03ffffffu) << 2); return Kind::Jump;
    case 0x03: target = ((pc + 4) & 0xf0000000u) | ((i.raw & 0x03ffffffu) << 2); return Kind::Call;
    case 0x04: case 0x05: case 0x06: case 0x07: target = branch_target; return Kind::Branch;
    case 0x14: case 0x15: case 0x16: case 0x17: target = branch_target; return Kind::BranchLikely;
    case 0x11: case 0x12:  // FPU and VFPU condition branches
      if (i.rs() == 8) { target = branch_target; return (i.rt() & 2) ? Kind::BranchLikely : Kind::Branch; }
      return Kind::Plain;
    default: return Kind::Plain;
  }
}

// The instructions charged to the clock when control lands at `pc`: up to and including the next branch or jump and its delay slot. The
// generated code charges the same count at the same places (docs/adr/0007).
u32 block_length(Cpu& c, u32 pc) {
  u32 n = 1;
  u32 unused = 0;
  while (classify(Insn{rd32(c, pc)}, pc, unused) == Kind::Plain && n < (1u << 20)) { ++n; pc += 4; }
  return n + 1;
}

// Executes one non-control instruction at `pc`.
void exec(Cpu& c, u32 pc, const Insn& i) {
  u32* r = c.r;
  const u32 rs = i.rs(), rt = i.rt(), rd = i.rd(), sa = i.sa();
  auto set = [&](unsigned n, u32 v) { if (n) r[n] = v; };
  const u32 ea = r[rs] + static_cast<u32>(i.simm());
  const u32 vea = r[rs] + (static_cast<u32>(i.simm()) & ~3u);  // VFPU loads and stores: the two low bits of the offset are register bits
  switch (i.op()) {
    case 0x00:
      switch (i.fn()) {
        case 0x00: set(rd, r[rt] << sa); return;
        case 0x02: set(rd, rs == 1 ? rotr(r[rt], sa) : r[rt] >> sa); return;
        case 0x03: set(rd, sra(r[rt], sa)); return;
        case 0x04: set(rd, r[rt] << (r[rs] & 31)); return;
        case 0x06: set(rd, sa == 1 ? rotr(r[rt], r[rs]) : r[rt] >> (r[rs] & 31)); return;
        case 0x07: set(rd, sra(r[rt], r[rs])); return;
        case 0x0a: if (r[rt] == 0) set(rd, r[rs]); return;
        case 0x0b: if (r[rt] != 0) set(rd, r[rs]); return;
        case 0x0c: bad_code(c, pc, "syscall");
        case 0x0d: bad_code(c, pc, "break");
        case 0x0f: return;
        case 0x10: set(rd, c.hi); return;
        case 0x11: c.hi = r[rs]; return;
        case 0x12: set(rd, c.lo); return;
        case 0x13: c.lo = r[rs]; return;
        case 0x16: set(rd, clz(r[rs])); return;
        case 0x17: set(rd, clo(r[rs])); return;
        case 0x18: mult(c, r[rs], r[rt]); return;
        case 0x19: multu(c, r[rs], r[rt]); return;
        case 0x1a: divs(c, r[rs], r[rt]); return;
        case 0x1b: divu(c, r[rs], r[rt]); return;
        case 0x1c: madd(c, r[rs], r[rt]); return;
        case 0x1d: maddu(c, r[rs], r[rt]); return;
        case 0x20: case 0x21: set(rd, r[rs] + r[rt]); return;
        case 0x22: case 0x23: set(rd, r[rs] - r[rt]); return;
        case 0x24: set(rd, r[rs] & r[rt]); return;
        case 0x25: set(rd, r[rs] | r[rt]); return;
        case 0x26: set(rd, r[rs] ^ r[rt]); return;
        case 0x27: set(rd, ~(r[rs] | r[rt])); return;
        case 0x2a: set(rd, slt(r[rs], r[rt])); return;
        case 0x2b: set(rd, sltu(r[rs], r[rt])); return;
        case 0x2c: set(rd, smax(r[rs], r[rt])); return;
        case 0x2d: set(rd, smin(r[rs], r[rt])); return;
        case 0x2e: msub(c, r[rs], r[rt]); return;
        case 0x2f: msubu(c, r[rs], r[rt]); return;
        default: break;
      }
      break;
    case 0x08: case 0x09: set(rt, r[rs] + static_cast<u32>(i.simm())); return;
    case 0x0a: set(rt, slt(r[rs], static_cast<u32>(i.simm()))); return;
    case 0x0b: set(rt, sltu(r[rs], static_cast<u32>(i.simm()))); return;
    case 0x0c: set(rt, r[rs] & i.uimm()); return;
    case 0x0d: set(rt, r[rs] | i.uimm()); return;
    case 0x0e: set(rt, r[rs] ^ i.uimm()); return;
    case 0x0f: set(rt, i.uimm() << 16); return;
    case 0x11:
      switch (rs) {
        case 0: set(rt, c.f[rd]); return;
        case 2: set(rt, cfc1(c, rd)); return;
        case 4: c.f[rd] = r[rt]; return;
        case 6: ctc1(c, rd, r[rt]); return;
        case 16: {
          const unsigned ft = rt, fs = rd, fd = sa, fn = i.fn();
          switch (fn) {
            case 0x00: fset(c, fd, fget(c, fs) + fget(c, ft)); return;
            case 0x01: fset(c, fd, fget(c, fs) - fget(c, ft)); return;
            case 0x02: fset(c, fd, fget(c, fs) * fget(c, ft)); return;
            case 0x03: fset(c, fd, fget(c, fs) / fget(c, ft)); return;
            case 0x04: sqrt_s(c, fd, fs); return;
            case 0x05: c.f[fd] = c.f[fs] & 0x7fffffffu; return;
            case 0x06: c.f[fd] = c.f[fs]; return;
            case 0x07: c.f[fd] = c.f[fs] ^ 0x80000000u; return;
            case 0x0c: round_w_s(c, fd, fs); return;
            case 0x0d: trunc_w_s(c, fd, fs); return;
            case 0x0e: ceil_w_s(c, fd, fs); return;
            case 0x0f: floor_w_s(c, fd, fs); return;
            case 0x24: cvt_w_s(c, fd, fs); return;
            default:
              if (fn >= 0x30) { c_cond_s(c, fs, ft, fn & 15); return; }
              break;
          }
          break;
        }
        case 20:
          if (i.fn() == 0x20) { cvt_s_w(c, sa, rd); return; }
          break;
        default: break;
      }
      break;
    case 0x12: case 0x32: case 0x35: case 0x36: case 0x37: case 0x34: case 0x3a: case 0x3b: case 0x3c: case 0x3d: case 0x3e: case 0x3f:
    case 0x18: case 0x19: case 0x1a: case 0x1b: {
      // VFPU
      switch (i.op()) {
        case 0x32: lv_s(c, i.raw, vea); return;
        case 0x3a: sv_s(c, i.raw, vea); return;
        case 0x36: lv_q(c, i.raw, vea); return;
        case 0x3e: sv_q(c, i.raw, vea); return;
        case 0x35: if (i.raw & 2) lvr_q(c, i.raw, vea); else lvl_q(c, i.raw, vea); return;
        case 0x3d: if (i.raw & 2) svr_q(c, i.raw, vea); else svl_q(c, i.raw, vea); return;
        case 0x12:
          if (rs == 3 && (i.raw & 0x80) == 0) { set(rt, mfv(c, i.raw)); return; }
          if (rs == 7 && (i.raw & 0x80) == 0) { mtv(c, i.raw, r[rt]); return; }
          if (rs == 3) { set(rt, mfvc(c, i.raw)); return; }
          if (rs == 7) { mtvc(c, i.raw, r[rt]); return; }
          break;
        default: vfpu(c, pc, i.raw); return;
      }
      break;
    }
    case 0x1c:
      break;
    case 0x1f:
      if (i.fn() == 0) { set(rt, ext(r[rs], sa, rd + 1)); return; }
      if (i.fn() == 4) { set(rt, ins(r[rt], r[rs], sa, rd - sa + 1)); return; }
      if (i.fn() == 0x20) {
        switch (sa) {
          case 0x02: set(rd, wsbh(r[rt])); return;
          case 0x03: set(rd, wsbw(r[rt])); return;
          case 0x10: set(rd, seb(r[rt])); return;
          case 0x14: set(rd, bitrev(r[rt])); return;
          case 0x18: set(rd, seh(r[rt])); return;
          default: break;
        }
      }
      break;
    case 0x20: set(rt, lb(c, ea)); return;
    case 0x21: set(rt, lh(c, ea)); return;
    case 0x22: set(rt, lwl(c, ea, r[rt])); return;
    case 0x23: set(rt, lw(c, ea)); return;
    case 0x24: set(rt, lbu(c, ea)); return;
    case 0x25: set(rt, lhu(c, ea)); return;
    case 0x26: set(rt, lwr(c, ea, r[rt])); return;
    case 0x28: sb(c, ea, r[rt]); return;
    case 0x29: sh(c, ea, r[rt]); return;
    case 0x2a: swl(c, ea, r[rt]); return;
    case 0x2b: sw(c, ea, r[rt]); return;
    case 0x2e: swr(c, ea, r[rt]); return;
    case 0x2f: return;  // cache
    case 0x30: set(rt, lw(c, ea)); return;       // ll
    case 0x38: sw(c, ea, r[rt]); set(rt, 1); return;  // sc
    case 0x31: c.f[rt] = rd32(c, ea); return;
    case 0x39: wr32(c, ea, c.f[rt]); return;
    case 0x33: return;  // pref
    default: break;
  }
  char msg[64];
  std::snprintf(msg, sizeof msg, "interpreter: unhandled instruction 0x%08x", i.raw);
  bad_code(c, pc, msg);
}

bool cond_of(Cpu& c, const Insn& i) {
  const u32 a = c.r[i.rs()], b = c.r[i.rt()];
  switch (i.op()) {
    case 0x04: case 0x14: return a == b;
    case 0x05: case 0x15: return a != b;
    case 0x06: case 0x16: return static_cast<s32>(a) <= 0;
    case 0x07: case 0x17: return static_cast<s32>(a) > 0;
    case 0x01:
      switch (i.rt()) {
        case 0x00: case 0x02: case 0x10: case 0x12: return static_cast<s32>(a) < 0;
        default: return static_cast<s32>(a) >= 0;
      }
    case 0x11: return (i.rt() & 1) ? c.fcc() : !c.fcc();
    case 0x12: return vfpu_branch_condition(c, i.raw);
    default: return false;
  }
}

}  // namespace

u64 g_interpreted_instructions = 0;

namespace {

// The interpreter frames of this host thread, outermost first. `direct`: the frame was entered by a call instruction of the frame below it
// (as opposed to a callback, generated code or an HLE function calling into the interpreter).
struct Frame {
  const Cpu* cpu;
  u32 ra_entry;
  bool direct;
};
thread_local std::vector<Frame> g_frames;

struct FramePush {
  FramePush(const Cpu& c, u32 ra_entry, bool direct) { g_frames.push_back({&c, ra_entry, direct}); }
  ~FramePush() { g_frames.pop_back(); }
};

// Thrown by a `jr ra` that returns past the current frame to frame `index`.
struct UnwindTo {
  std::size_t index;
};

void run(Cpu& c, u32 entry, u32 ra_entry, bool direct, u32 host_fn, bool top = false, bool landing0 = true);

inline void call_interpreted(Cpu& c, u32 target) {
  target &= 0x1fffffffu;  // as call(): one view of RAM
  if (!call_native(c, target)) run(c, target, c.r[31], true, function_start(target));
}

}  // namespace

void interpret(Cpu& c, u32 entry) { interpret_until(c, entry, c.r[31], function_start(entry)); }

void interpret_until(Cpu& c, u32 entry, u32 ra_entry, u32 host_fn) { run(c, entry, ra_entry, false, host_fn & 0x1fffffffu); }

void interpret_resume(Cpu& c, u32 ra_entry) {
  const u32 pc = c.pc;
  c.pc = 0;
  run(c, pc, ra_entry, false, 0, true, false);
}

namespace {

// `top`: no host frame of generated code stands above this run (a thread resumed from a save state): a return into generated code just goes on in the
// interpreter. `landing0`: `entry` starts a block whose time is not charged yet (false: a save state resumes after the charge).
void run(Cpu& c, u32 entry, u32 ra_entry, bool direct, u32 host_fn, bool top, bool landing0) {
  const FramePush frame(c, ra_entry, direct);
  const std::size_t self = g_frames.size() - 1;
  u32 pc = entry;
  // A return to `t`: true when it ends this frame; otherwise the code goes on at `t` (a return to somewhere else, e.g. through a rewritten return
  // address). When `t` is where an enclosing frame returns to, the frames up to it are dead and unwound.
  const auto leave = [&](u32 t) {
    if (t == ra_entry) return true;
    // Generated mode: a return into another generated function is a return into a host frame further up: end here, its owner continues it.
    if (!c.m.opt.interpret && !top)
      if (const u32 owner = function_start(t); owner && owner != host_fn) { c.xfer = t; return true; }
    for (std::size_t k = self; k > 0 && g_frames[k].direct && g_frames[k].cpu == &c; --k)
      if (g_frames[k - 1].cpu == &c && g_frames[k - 1].ra_entry == t) throw UnwindTo{k - 1};
    pc = t;
    return false;
  };
  // Control lands at the start of a block (this entry, the target of a branch or jump, the instruction after a branch, a call that returned): the
  // whole block is charged there and the devices and interrupts are served, as the generated code does.
  bool landing = landing0;
  try {
  for (;;) {
    if (c.m.quitting) throw GameQuit{};
    if (landing) {
      tick(c, block_length(c, pc), pc);
      landing = false;
    }
    ++g_interpreted_instructions;
    if (PSPRT_UNLIKELY(g_watch_hi != 0)) g_interp_pc = pc;
    const Insn i{rd32(c, pc)};
    if (PSPRT_UNLIKELY(g_pc_trace != nullptr)) {
      PcSnapshot s;
      s.pc = pc;
      std::memcpy(s.r, c.r, sizeof s.r);
      g_pc_trace->push_back(s);
    }
    const u32 op = i.op();
    u32 target = 0;
    const Kind kind = classify(i, pc, target);
    if (kind == Kind::Plain) {
      exec(c, pc, i);
      c.r[0] = 0;
      pc += 4;
      continue;
    }
    // Control transfer: evaluate, run the delay slot, then transfer.
    const Insn slot{rd32(c, pc + 4)};
    switch (kind) {
      case Kind::Branch: {
        const bool taken = cond_of(c, i);
        exec(c, pc + 4, slot);
        c.r[0] = 0;
        pc = taken ? target : pc + 8;
        break;
      }
      case Kind::BranchLikely: {
        const bool taken = cond_of(c, i);
        if (taken) { exec(c, pc + 4, slot); c.r[0] = 0; pc = target; }
        else pc += 8;
        break;
      }
      case Kind::Jump:
        exec(c, pc + 4, slot);
        c.r[0] = 0;
        if (is_import_stub(target)) {  // a tail call of an imported function: the HLE runs, then this function returns
          call_native(c, target);
          if (leave(c.r[31])) return;
          break;
        }
        pc = target;
        break;
      case Kind::JumpReg: {
        const u32 t = c.r[i.rs()];
        exec(c, pc + 4, slot);
        c.r[0] = 0;
        if (i.rs() == 31) {
          if (leave(t)) return;
        } else if (is_import_stub(t)) {
          call_native(c, t);
          if (leave(c.r[31])) return;
        } else {
          pc = t;
        }
        break;
      }
      case Kind::Call: {
        const bool taken = op == 0x03 || cond_of(c, i);
        c.r[31] = pc + 8;
        exec(c, pc + 4, slot);
        c.r[0] = 0;
        if (taken) {
          call_interpreted(c, target);
          if (PSPRT_UNLIKELY(c.xfer != 0)) {
            if (const u32 owner = function_start(c.xfer); owner && owner != host_fn && !top) return;
            pc = c.xfer; c.xfer = 0;
            break;
          }
        }
        pc += 8;
        break;
      }
      case Kind::CallReg: {
        const u32 t = c.r[i.rs()];
        if (i.rd()) c.r[i.rd()] = pc + 8;
        exec(c, pc + 4, slot);
        c.r[0] = 0;
        call_interpreted(c, t);
        if (PSPRT_UNLIKELY(c.xfer != 0)) {
          if (const u32 owner = function_start(c.xfer); owner && owner != host_fn && !top) return;
          pc = c.xfer; c.xfer = 0;
          break;
        }
        pc += 8;
        break;
      }
      default: break;
    }
    landing = true;
  }
  } catch (const UnwindTo& u) {
    if (u.index != self) throw;
  }
}

}  // namespace

}  // namespace psprt
