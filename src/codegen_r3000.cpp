// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/codegen_r3000.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <deque>
#include <set>
#include <sstream>

#include "ps2recomp/r3000.hpp"

namespace ps2recomp::r3000 {

using r5900::Flow;
using r5900::Insn;

namespace {

std::string fmt(const char* f, ...) {
  char buf[512];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof buf, f, ap);
  va_end(ap);
  return buf;
}

std::string func_name(std::uint32_t a) { return fmt("f_%08x", a); }
// The two labels of an instruction that control can land on: `L_` is where a jump or branch goes (it charges the block's time, see
// Generator::block_len), `LB_` the instruction itself, where straight-line code whose block is already charged falls in.
std::string label(std::uint32_t a) { return fmt("L_%08x", a); }
std::string body_label(std::uint32_t a) { return fmt("LB_%08x", a); }
std::string addr(std::uint32_t a) { return fmt("0x%08xu", a); }

bool is(const Insn& i, const char* name) { return std::strcmp(i.name, name) == 0; }

// Operand text: register 0 is the constant 0 (the generated code never writes it).
std::string R(unsigned n) { return n ? fmt("c.r[%u]", n) : "0u"; }
std::string W(unsigned n, const std::string& e) { return n ? fmt("c.r[%u] = ", n) + e + ";" : std::string(); }

// rs + sign-extended immediate: the effective address of a memory access, or addiu's sum.
std::string plus_imm(unsigned rs, std::int32_t imm) {
  if (!rs) return addr(static_cast<std::uint32_t>(imm));
  if (imm == 0) return R(rs);
  return imm < 0 ? fmt("%s - %uu", R(rs).c_str(), static_cast<unsigned>(-static_cast<std::int64_t>(imm))) : fmt("%s + %uu", R(rs).c_str(), static_cast<unsigned>(imm));
}

// Loads whose result arrives one instruction late: lb..lwr and the coprocessor register reads.
bool is_load(const Insn& i) {
  const std::uint32_t op = i.raw >> 26;
  if (op >= 0x20 && op <= 0x26) return true;
  if (op == 0x10) return i.rs() == 0;
  if (op == 0x12) return i.rs() == 0 || i.rs() == 2;
  return false;
}

// The general register an instruction writes (0: none). For a load it is the register the load will fill.
unsigned dest_reg(const Insn& i) {
  const std::uint32_t op = i.raw >> 26;
  switch (op) {
    case 0x00:
      switch (i.raw & 63) {
        case 0x00: case 0x02: case 0x03: case 0x04: case 0x06: case 0x07: case 0x09: case 0x10: case 0x12: case 0x20: case 0x21: case 0x22:
        case 0x23: case 0x24: case 0x25: case 0x26: case 0x27: case 0x2a: case 0x2b:
          return i.rd();
        default: return 0;
      }
    case 0x01: return (i.rt() & 0x1e) == 0x10 ? 31 : 0;
    case 0x03: return 31;
    case 0x08: case 0x09: case 0x0a: case 0x0b: case 0x0c: case 0x0d: case 0x0e: case 0x0f: return i.rt();
    default: return is_load(i) ? i.rt() : 0;
  }
}

// May the word read or write general register `reg` (every register field counts: a safe over-approximation).
bool touches(std::uint32_t w, unsigned reg) {
  const std::uint32_t op = w >> 26;
  if (op == 2 || op == 3) return false;
  return ((w >> 21) & 31) == reg || ((w >> 16) & 31) == reg || (op == 0 && ((w >> 11) & 31) == reg);
}

// The straight-line instruction `i` (not a load) as C++ statements; empty when it does nothing observable.
std::string statement(const Insn& i) {
  const unsigned rs = i.rs(), rt = i.rt(), rd = i.rd(), sa = i.sa();
  const std::string A = R(rs), B = R(rt);
  const std::uint32_t simm = static_cast<std::uint32_t>(i.simm()), uimm = i.uimm();
  const std::string ea = plus_imm(rs, i.simm());
  switch (i.raw >> 26) {
    case 0x00:
      switch (i.raw & 63) {
        case 0x00: return W(rd, fmt("%s << %u", B.c_str(), sa));
        case 0x02: return W(rd, fmt("%s >> %u", B.c_str(), sa));
        case 0x03: return W(rd, fmt("sra(%s, %u)", B.c_str(), sa));
        case 0x04: return W(rd, B + " << (" + A + " & 31u)");
        case 0x06: return W(rd, B + " >> (" + A + " & 31u)");
        case 0x07: return W(rd, "sra(" + B + ", " + A + ")");
        case 0x0c: return "do_syscall(c, " + addr(i.pc) + ");";
        case 0x0d: return "do_break(c, " + addr(i.pc) + ", " + addr((i.raw >> 6) & 0xfffff) + ");";
        case 0x10: return W(rd, "c.hi");
        case 0x11: return rs ? "c.hi = " + A + ";" : "c.hi = 0;";
        case 0x12: return W(rd, "c.lo");
        case 0x13: return rs ? "c.lo = " + A + ";" : "c.lo = 0;";
        case 0x18: return "mult(c, " + A + ", " + B + ");";
        case 0x19: return "multu(c, " + A + ", " + B + ");";
        case 0x1a: return "divs(c, " + A + ", " + B + ");";
        case 0x1b: return "divu(c, " + A + ", " + B + ");";
        case 0x20: case 0x21: return W(rd, A + " + " + B);  // add wraps (see ps1rt/ops.hpp)
        case 0x22: case 0x23: return W(rd, A + " - " + B);
        case 0x24: return W(rd, A + " & " + B);
        case 0x25: return W(rd, A + " | " + B);
        case 0x26: return W(rd, A + " ^ " + B);
        case 0x27: return W(rd, "~(" + A + " | " + B + ")");
        case 0x2a: return W(rd, "slt(" + A + ", " + B + ")");
        case 0x2b: return W(rd, "sltu(" + A + ", " + B + ")");
        default: break;
      }
      break;
    case 0x08: case 0x09: return W(rt, plus_imm(rs, i.simm()));
    case 0x0a: return W(rt, "slt(" + A + ", " + addr(simm) + ")");
    case 0x0b: return W(rt, "sltu(" + A + ", " + addr(simm) + ")");
    case 0x0c: return W(rt, A + " & " + addr(uimm));
    case 0x0d: return W(rt, A + " | " + addr(uimm));
    case 0x0e: return W(rt, A + " ^ " + addr(uimm));
    case 0x0f: return W(rt, addr(uimm << 16));
    case 0x10:
      if (rs == 0x04) return fmt("mtc0(c, %u, ", rd) + B + ");";
      if (rs == 0x10) return "rfe(c);";
      break;
    case 0x12:
      if (rs & 0x10) return fmt("c.gte.command(0x%07xu);", i.raw & 0x1ffffffu);
      if (rs == 0x04) return fmt("c.gte.mtc2(%u, ", rd) + B + ");";
      if (rs == 0x06) return fmt("c.gte.ctc2(%u, ", rd) + B + ");";
      break;
    case 0x28: return "sb(c, " + ea + ", " + B + ");";
    case 0x29: return "sh(c, " + ea + ", " + B + ");";
    case 0x2a: return "swl(c, " + ea + ", " + B + ");";
    case 0x2b: return "sw(c, " + ea + ", " + B + ");";
    case 0x2e: return "swr(c, " + ea + ", " + B + ");";
    case 0x32: return fmt("c.gte.mtc2(%u, ", rt) + "lw(c, " + ea + "));";
    case 0x3a: return "sw(c, " + ea + fmt(", c.gte.mfc2(%u));", rt);
    default: break;
  }
  return "bad_code(c, " + addr(i.pc) + ", \"unhandled instruction\");";
}

// The value a load delivers. `pend` is the register whose own load is still in flight (its value is in `ld_`): lwl/lwr merge with it.
std::string load_value(const Insn& i, unsigned pend) {
  const unsigned rs = i.rs(), rt = i.rt(), rd = i.rd();
  const std::string ea = plus_imm(rs, i.simm());
  const std::string self = pend && pend == rt ? "ld_" : R(rt);
  switch (i.raw >> 26) {
    case 0x10: return fmt("mfc0(c, %u)", rd);
    case 0x12: return i.rs() == 0 ? fmt("c.gte.mfc2(%u)", rd) : fmt("c.gte.cfc2(%u)", rd);
    case 0x20: return "lb(c, " + ea + ")";
    case 0x21: return "lh(c, " + ea + ")";
    case 0x22: return "lwl(c, " + ea + ", " + self + ")";
    case 0x23: return "lw(c, " + ea + ")";
    case 0x24: return "lbu(c, " + ea + ")";
    case 0x25: return "lhu(c, " + ea + ")";
    default: return "lwr(c, " + ea + ", " + self + ")";
  }
}

std::string condition(const Insn& i) {
  const std::string a = R(i.rs()), b = R(i.rt());
  if (is(i, "beq")) return a + " == " + b;
  if (is(i, "bne")) return a + " != " + b;
  if (is(i, "blez")) return "static_cast<s32>(" + a + ") <= 0";
  if (is(i, "bgtz")) return "static_cast<s32>(" + a + ") > 0";
  if (is(i, "bltz") || is(i, "bltzal")) return "static_cast<s32>(" + a + ") < 0";
  return "static_cast<s32>(" + a + ") >= 0";  // bgez, bgezal
}

// `text` runs the instruction; `out` is the register it leaves a pending load for (0: none; the value is then in `ld_`).
struct Stmt {
  std::string text;
  unsigned out = 0;
};

// The instruction `i` as it executes while the load of `pend` (value in `ld_`) is in flight. Reads see the old register; the loaded
// value lands afterwards, unless the instruction writes that register itself (the load is then lost, as on the hardware).
Stmt plain(const Insn& i, unsigned pend) {
  Stmt s;
  const std::string commit = pend ? fmt("c.r[%u] = ld_;", pend) : std::string();
  if (is_load(i)) {
    const unsigned rt = i.rt();
    const std::string v = load_value(i, pend);
    if (!rt) {  // the access still happens; the result goes nowhere
      s.text = "(void)" + v + ";" + (pend ? " " + commit : "");
    } else {
      s.out = rt;
      if (!pend || pend == rt) s.text = "ld_ = " + v + ";";
      else s.text = "{ const u32 v_ = " + v + "; " + commit + " ld_ = v_; }";
    }
    return s;
  }
  const std::string body = statement(i);
  const bool trap = (i.raw >> 26) == 0 && ((i.raw & 63) == 0x0c || (i.raw & 63) == 0x0d);
  if (trap) s.text = commit + (pend ? " " : "") + body;  // the exception handler sees the register file with the load retired
  else s.text = body + (pend && pend != dest_reg(i) ? (body.empty() ? "" : " ") + commit : "");
  return s;
}

struct Reach {
  std::map<std::uint32_t, Insn> insns;  // by address, slots included
  std::set<std::uint32_t> labels;       // addresses some branch or table lands on
  std::set<std::uint32_t> slots;        // addresses that are the delay slot of the instruction before
  std::set<std::uint32_t> walked;       // addresses control flow reaches as an instruction of its own (a slot may never be one)
};

class Generator {
public:
  bool dispatch_calls = false, trace_blocks = false;
  Generator(const Elf& elf, const Analysis& a, GenStats& stats) : elf_(elf), an_(a), stats_(stats) {}

  // C++ for the function starting at `entry`.
  std::string function(std::uint32_t entry) {
    const Reach r = reach(entry);
    std::set<std::uint32_t> extra;  // labels the emission itself asked for (where a copied instruction chain rejoins the code)
    for (;;) {
      const GenStats before = stats_;
      newly_.clear();
      std::string text = emit(r, entry, extra);
      if (newly_.empty()) return text;
      stats_ = before;
      extra.insert(newly_.begin(), newly_.end());
    }
  }

private:
  static bool flow_falls_through(const Insn& i) { return i.flow == Flow::Branch || i.flow == Flow::Call || i.flow == Flow::CallReg; }

  bool in_code(std::uint32_t a) const { return a >= an_.code_lo && a < an_.code_hi; }
  bool is_entry(std::uint32_t a) const { return an_.functions.count(a) != 0; }

  Insn fetch(std::uint32_t pc) const {
    std::uint32_t w = 0;
    if (!elf_.word(pc, w)) return Insn{};
    return decode(w, pc);
  }

  // `target` stays inside the function being generated unless it starts another function.
  bool local_target(std::uint32_t entry, std::uint32_t target) const { return in_code(target) && (target == entry || !is_entry(target)); }

  const std::vector<std::uint32_t>* table_for(std::uint32_t jr_pc) const {
    if (!in_code(jr_pc)) return nullptr;
    const std::uint32_t owner = an_.owner[(jr_pc - an_.code_lo) / 4];
    const auto f = an_.functions.find(owner);
    if (f == an_.functions.end()) return nullptr;
    const auto t = f->second.table_targets.find(jr_pc);
    return t == f->second.table_targets.end() ? nullptr : &t->second;
  }

  Reach reach(std::uint32_t entry) const {
    Reach r;
    std::deque<std::uint32_t> work{entry};
    auto land = [&](std::uint32_t, std::uint32_t target) {
      r.labels.insert(target);
      work.push_back(target);
    };
    while (!work.empty()) {
      std::uint32_t pc = work.front();
      work.pop_front();
      for (;;) {
        if (!in_code(pc) || r.walked.count(pc)) break;
        const Insn i = r.insns.count(pc) ? r.insns.at(pc) : fetch(pc);
        r.insns.emplace(pc, i);
        r.walked.insert(pc);
        if (!i.valid()) break;
        if (!i.has_delay_slot()) {
          if (i.falls_through()) {
            pc += 4;
            continue;
          }
          break;
        }
        if (in_code(pc + 4) && !r.insns.count(pc + 4)) {
          r.insns.emplace(pc + 4, fetch(pc + 4));
          r.slots.insert(pc + 4);
        }
        switch (i.flow) {
          case Flow::Branch:
            if (local_target(entry, i.target)) land(pc, i.target);
            pc += 8;
            continue;
          case Flow::Call:
          case Flow::CallReg:
            pc += 8;
            continue;
          case Flow::Jump:
            if (local_target(entry, i.target)) land(pc, i.target);
            break;
          case Flow::JumpReg:
            if (const auto* t = table_for(pc)) {
              for (std::uint32_t x : *t)
                if (in_code(x)) land(pc, x);
            }
            break;
          default: break;
        }
        break;
      }
      if (r.insns.size() > 400000) break;
    }
    return r;
  }

  // Instructions executed from `pc` up to and including the next control transfer and its slot: what a tick accounts for. The clock
  // advances a whole block at a time, at the moment control enters it (by a jump, a branch, a call's return or the fall-through after a
  // branch), and the devices are ticked and interrupts delivered only then. The interpreter does the same (ps1rt/src/interp.cpp), so the
  // cycle counter and the time a device access sees are identical in both engines. A label in the middle of a block does not start
  // one: a jump to it charges the rest of the block, the code falling into it from above has paid already.
  unsigned block_len(const Reach& r, std::uint32_t pc) const {
    unsigned n = 0;
    for (;;) {
      const auto it = r.insns.find(pc);
      if (it == r.insns.end() || !it->second.valid()) break;
      ++n;
      if (it->second.has_delay_slot()) {
        ++n;
        break;
      }
      if (!it->second.falls_through()) break;
      pc += 4;
    }
    return n ? n : 1;
  }

  void count(const Insn& i) {
    ++stats_.instructions;
    ++stats_.mnemonics[i.valid() ? i.name : "(invalid)"];
  }

  std::string commit(unsigned reg) const { return reg ? fmt("c.r[%u] = ld_;", reg) : std::string(); }
  void request(std::uint32_t a) {
    if (!labels_.count(a)) newly_.insert(a);
  }

  // Calls `target` (direct, so its first instruction is known) with the load of `y` in flight: the callee's first instruction must not
  // see the loaded value, so when it touches the register the run-time helper takes over.
  std::string invoke(std::uint32_t target, unsigned y) {
    const std::string callee = is_entry(target) && !dispatch_calls ? func_name(target) + "(c);" : "call(c, " + addr(target) + ");";
    if (!y) return callee;
    std::uint32_t w = 0;
    if (in_code(target) && elf_.word(target, w) && !touches(w, y)) return commit(y) + " " + callee;
    return fmt("call_with_load(c, %s, %u, ld_);", addr(target).c_str(), y);
  }
  static std::string invoke_reg(unsigned y) { return y ? fmt("call_with_load(c, t_, %u, ld_);", y) : "call(c, t_);"; }

  // Moves control to `target` once the slot has run; `y` is the load the slot left in flight.
  std::string transfer(std::uint32_t entry, std::uint32_t target, unsigned y, int depth) {
    if (local_target(entry, target)) return y ? "{ " + peel(target, y, depth, true) + " }" : "goto " + label(target) + ";";
    ++stats_.tail_calls;
    return "{ " + invoke(target, y) + " return; }";
  }

  // What follows an instruction that leaves the load of `carry` in flight, at address `next`. `fresh`: `next` starts a block (the
  // instruction before was a branch or a call), whose time is not charged yet.
  std::string continue_to(std::uint32_t next, unsigned carry, int depth, bool fresh) {
    if (!r_->insns.count(next)) return commit(carry) + " bad_code(c, " + addr(next) + ", \"execution runs off the recompiled code\");";
    if (carry) return peel(next, carry, depth, fresh);
    request(next);
    return "goto " + (fresh ? label(next) : body_label(next)) + ";";
  }

  // The tick of the block that starts at `pc` (nothing when the instruction is in the middle of a block that is already charged).
  // `y`: the register of a load still in flight (its value is in `ld_`), which a save state must carry across the block entry.
  std::string tick_text(std::uint32_t pc, unsigned y) const {
    if (y) return fmt("tick(c, %u, %s, %u, ld_); ", block_len(*r_, pc), addr(pc).c_str(), y);
    return fmt("tick(c, %u, %s); ", block_len(*r_, pc), addr(pc).c_str());
  }
  std::string charge(std::uint32_t pc, bool fresh, unsigned y = 0) const { return fresh ? tick_text(pc, y) : std::string(); }

  // The instruction at `pc` as the one executed while the load of `y` is in flight, followed (until the load has retired) by the
  // instructions after it; ends with a jump to the label of the first instruction that runs with nothing pending.
  std::string peel(std::uint32_t pc, unsigned y, int depth, bool fresh) {
    if (depth > 64) return "bad_code(c, " + addr(pc) + ", \"load delay chain too deep to recompile\");";
    const auto it = r_->insns.find(pc);
    if (it == r_->insns.end() || !it->second.valid()) return commit(y) + " bad_code(c, " + addr(pc) + ", \"execution runs off the recompiled code\");";
    const Insn& i = it->second;
    count(i);
    if (!i.has_delay_slot()) {
      const Stmt s = plain(i, y);
      // straight-line code always ends (the address only grows): only branches count towards the depth that bounds the copying
      return charge(pc, fresh, y) + s.text + " " + continue_to(pc + 4, s.out, depth, false);
    }
    const auto sit = r_->insns.find(pc + 4);
    if (sit == r_->insns.end() || !sit->second.valid() || sit->second.has_delay_slot())
      return "bad_code(c, " + addr(pc) + ", \"delay slot is not a plain instruction\");";
    count(sit->second);
    std::string text;
    const unsigned carry = control(text, i, sit->second, y, depth + 1);
    text = charge(pc, fresh, y) + text;
    if (!flow_falls_through(i)) return text;
    return text + " " + continue_to(pc + 8, carry, depth + 1, true);
  }

  // The branch or jump `i` with its delay slot `si`, executed while the load of `x` is in flight. Appends C++ that ends in a goto,
  // a return, a call, or falls out; returns the register of a load the slot leaves in flight into the fall-through path.
  unsigned control(std::string& o, const Insn& i, const Insn& si, unsigned x, int depth) {
    const unsigned d = dest_reg(i);  // the link register of a call
    const std::string cx = (x && x != d) ? commit(x) + " " : std::string();
    const Stmt sl = plain(si, 0);
    const unsigned y = sl.out;
    const std::string slot = sl.text.empty() ? std::string() : sl.text + " ";
    const std::uint32_t entry = entry_;
    switch (i.flow) {
      case Flow::Return:
        o += "  { " + cx + slot + commit(y) + " return; }\n";
        return 0;
      case Flow::Jump:
        o += "  { " + cx + slot + transfer(entry, i.target, y, depth) + " }\n";
        return 0;
      case Flow::Branch: {
        const std::string go = transfer(entry, i.target, y, depth);
        if (cx.empty() && slot.empty()) o += "  if (" + condition(i) + ") " + go + "\n";
        else o += "  { const bool t_ = " + condition(i) + "; " + cx + slot + "if (t_) " + go + " }\n";
        return y;
      }
      case Flow::Call: {
        const std::string link = "c.r[31] = " + addr(i.pc + 8) + "; ";
        if (is(i, "jal")) {
          o += "  { " + link + cx + slot + invoke(i.target, y) + " }\n";
          return 0;
        }
        // bltzal, bgezal: the link is written whether or not the call is made
        o += "  { const bool t_ = " + condition(i) + "; " + link + cx + slot + "if (t_) { " + invoke(i.target, y) + " }";
        if (y) o += " else { " + peel(i.pc + 8, y, depth, true) + " }";
        o += " }\n";
        return 0;
      }
      case Flow::CallReg:
        o += "  { const u32 t_ = " + R(i.rs()) + "; " + W(i.rd(), addr(i.pc + 8)) + (i.rd() ? " " : "") + cx + slot + invoke_reg(y) + " }\n";
        return 0;
      case Flow::JumpReg: {
        o += "  { const u32 t_ = " + R(i.rs()) + "; " + cx + slot;
        if (const auto* table = table_for(i.pc)) {
          o += "switch (t_ & 0x1fffffffu) {";
          std::set<std::uint32_t> seen;
          for (std::uint32_t x2 : *table) {
            if (!in_code(x2) || !seen.insert(x2 & 0x1fffffffu).second) continue;
            o += " case " + addr(x2 & 0x1fffffffu) + ": " + (y ? "{ " + peel(x2, y, depth, true) + " }" : "goto " + label(x2) + ";");
          }
          o += " default: break; }\n    ";
        } else {
          ++stats_.indirect_jumps;
        }
        o += invoke_reg(y) + " return; }\n";
        return 0;
      }
      default:
        o += "  bad_code(c, " + addr(i.pc) + ", \"unhandled control flow\");\n";
        return 0;
    }
  }

  std::string emit(const Reach& r, std::uint32_t entry, const std::set<std::uint32_t>& extra) {
    r_ = &r;
    entry_ = entry;
    labels_ = r.labels;
    labels_.insert(extra.begin(), extra.end());
    std::string body;
    // The instructions are emitted in address order, but a function reached by a tail call can have code below its entry (a loop whose head
    // precedes the point the tail call lands on): start at the entry.
    if (!r.insns.empty() && r.insns.begin()->first != entry && r.insns.count(entry)) {
      labels_.insert(entry);
      body += "  goto " + label(entry) + ";\n";
    }
    std::set<std::uint32_t> consumed;
    unsigned carry = 0;  // a load in flight into the instruction about to be emitted (never into a label)
    bool fresh = false;  // the previous instruction ended a block and fell through to this one
    bool falls_in = false;  // the previous instruction falls through to this one

    // After an instruction (and its slot) whose fall-through path starts at `next` with the load of `y` in flight; `fresh_next`: it
    // starts a block.
    auto after = [&](std::uint32_t next, unsigned y, bool fresh_next) {
      if (!r.insns.count(next)) {
        body += "  " + commit(y) + (y ? " " : "") + "bad_code(c, " + addr(next) + ", \"execution runs off the recompiled code\");\n";
        carry = 0;
      } else if (y && labels_.count(next)) {
        body += "  " + peel(next, y, 0, fresh_next) + "\n";  // others jump to `next`: the pending load must not leak into them
        carry = 0;
      } else {
        carry = y;
      }
    };

    for (auto it = r.insns.begin(); it != r.insns.end(); ++it) {
      const std::uint32_t pc = it->first;
      const Insn& i = it->second;
      if (consumed.count(pc)) continue;
      if (labels_.count(pc)) {
        if (falls_in && !fresh) body += "  goto " + body_label(pc) + ";\n";  // the block this instruction is in is charged already
        body += label(pc) + ":;\n" + (trace_blocks ? fmt("  trace_block(c, %s);\n", addr(pc).c_str()) : std::string());
        body += "  " + tick_text(pc, 0) + "\n";
        body += body_label(pc) + ":;\n";
      } else if (fresh) {
        body += "  " + tick_text(pc, carry) + "\n";
      }
      fresh = false;
      falls_in = false;
      count(i);
      if (i.valid() && i.has_delay_slot() && !r.walked.count(pc)) {
        // a branch in the delay slot of another: control never gets here as a branch, so its target is not part of the function
        body += "  bad_code(c, " + addr(pc) + ", \"branch in a delay slot\");\n";
        carry = 0;
        continue;
      }
      if (!i.valid()) {
        ++stats_.invalid_words;
        body += "  bad_code(c, " + addr(pc) + ", \"invalid instruction 0x" + fmt("%08x", i.raw) + "\");\n";
        carry = 0;
        continue;
      }
      if (!i.has_delay_slot()) {
        const Stmt s = plain(i, carry);
        if (!s.text.empty()) body += "  " + s.text + "\n";
        carry = 0;
        if (i.falls_through()) {
          after(pc + 4, s.out, false);
          falls_in = true;
        }
        continue;
      }
      const std::uint32_t slot_pc = pc + 4;
      const auto sit = r.insns.find(slot_pc);
      if (sit == r.insns.end() || !sit->second.valid() || sit->second.has_delay_slot()) {
        body += "  bad_code(c, " + addr(pc) + ", \"delay slot is not a plain instruction\");\n";
        carry = 0;
        continue;
      }
      count(sit->second);
      const unsigned y = control(body, i, sit->second, carry, 0);
      carry = 0;
      consumed.insert(slot_pc);
      if (labels_.count(slot_pc)) {
        // A branch that lands on the slot itself needs the slot as an instruction of its own.
        if (flow_falls_through(i)) body += "  " + continue_to(pc + 8, y, 0, true) + "\n";
        const Stmt s = plain(sit->second, 0);
        body += label(slot_pc) + ":;\n  " + tick_text(slot_pc, 0) + s.text + " " + continue_to(pc + 8, s.out, 0, false) + "\n";
        continue;
      }
      if (flow_falls_through(i)) {
        after(pc + 8, y, true);
        fresh = true;
        falls_in = true;
      }
    }
    // The function's own text: entry accounting first, then the declaration of the pending-load slot when something used it.
    std::string head = labels_.count(entry) ? std::string() : "  " + tick_text(entry, 0) + "\n";  // a label at the entry accounts for itself
    if (body.find("ld_") != std::string::npos) head += "  u32 ld_ = 0;\n  (void)ld_;\n";
    return "void " + func_name(entry) + "(Cpu& c) {\n" + head + body + "}\n";
  }

  const Elf& elf_;
  const Analysis& an_;
  GenStats& stats_;
  // State of the function being emitted.
  const Reach* r_ = nullptr;
  std::uint32_t entry_ = 0;
  std::set<std::uint32_t> labels_, newly_;
};

std::string header_text(const GenOptions& o, const std::vector<std::uint32_t>& entries) {
  std::ostringstream h;
  h << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by ps1-gen from the player's executable: do not edit, do not commit, do not distribute.\n#pragma once\n\n"
    << "#include \"ps1rt/dispatch.hpp\"\n\nnamespace " << o.ns << " {\n\n";
  for (std::uint32_t e : entries) h << "void " << func_name(e) << "(ps1rt::Cpu&);\n";
  h << "\n// Makes every recompiled function reachable through ps1rt::call and the kernel.\nvoid register_" << o.ns << "();\n\n}  // namespace " << o.ns << "\n";
  return h.str();
}

// What identifies an overlay in memory: the FNV-1a hash of the bytes of the functions (merged address ranges, in order).
struct CodeIdentity {
  std::vector<std::pair<std::uint32_t, std::uint32_t>> ranges;
  std::uint64_t hash = 0xcbf29ce484222325ull;
};

CodeIdentity code_identity(const Elf& elf, const Analysis& an) {
  CodeIdentity id;
  for (const auto& [e, f] : an.functions) {  // ordered by entry
    // A leaf guessed from a pointer without a prologue can be data that happens to decode (the engine of Tales of Phantasia holds a 110 KB
    // work buffer that does): what changes at run time must not be part of the identity.
    if (const auto o = an.origins.find(e); o != an.origins.end() && o->second == Origin::Leaf) continue;
    if (!id.ranges.empty() && e <= id.ranges.back().second) id.ranges.back().second = std::max(id.ranges.back().second, f.end);
    else id.ranges.emplace_back(e, f.end);
  }
  for (const auto& [lo, hi] : id.ranges) {
    const std::uint8_t* b = elf.span(lo, hi - lo);
    for (std::uint32_t i = 0; b && i < hi - lo; ++i) id.hash = (id.hash ^ b[i]) * 0x100000001b3ull;
  }
  return id;
}

std::string table_text(const GenOptions& o, const std::vector<std::uint32_t>& entries, const CodeIdentity& id) {
  std::ostringstream t;
  t << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by ps1-gen: do not edit, do not commit, do not distribute.\n#include \"" << o.ns << ".hpp\"\n";
  for (const auto& n : o.overlay_namespaces) t << "#include \"" << n << ".hpp\"\n";
  t << "\nnamespace " << o.ns << " {\n\nvoid register_" << o.ns << "() {\n  static const ps1rt::FuncEntry kTable[] = {\n";
  for (std::uint32_t e : entries) t << "      {" << addr(e) << ", &" << func_name(e) << "},\n";
  if (entries.empty()) t << "      {0u, nullptr},\n";
  t << "  };\n  constexpr std::size_t kCount = " << entries.size() << ";\n";
  if (o.overlay_size) {
    t << "  static const ps1rt::CodeRange kRanges[] = {\n";
    for (const auto& r : id.ranges) t << "      {" << addr(r.first) << ", " << addr(r.second) << "},\n";
    if (id.ranges.empty()) t << "      {0u, 0u},\n";
    t << "  };\n  static const ps1rt::OverlayDesc kDesc = {\"" << o.ns << "\", " << addr(o.overlay_base) << ", " << addr(o.overlay_size) << ", 0x"
      << fmt("%016llx", static_cast<unsigned long long>(id.hash)) << "ull, kTable, kCount, kRanges, " << id.ranges.size() << "};\n  ps1rt::register_overlay(kDesc);\n";
  } else {
    t << "  ps1rt::register_functions(kTable, kCount);\n";
    for (const auto& n : o.overlay_namespaces) t << "  " << n << "::register_" << n << "();\n";
  }
  t << "}\n\n}  // namespace " << o.ns << "\n";
  return t.str();
}

std::string cmake_text(const GenOptions& o, const std::vector<std::string>& sources) {
  std::ostringstream c;
  c << "# Generated by ps1-gen. Link `" << o.ns << "_recomp` into the program that runs the recompiled game; call "
    << o.ns << "::register_" << o.ns << "() before starting it.\n"
    << "add_library(" << o.ns << "_recomp STATIC\n";
  for (const auto& s : sources) c << "  ${CMAKE_CURRENT_LIST_DIR}/" << s << "\n";
  for (const auto& s : o.overlay_sources) c << "  ${CMAKE_CURRENT_LIST_DIR}/" << s << "\n";
  c << ")\ntarget_include_directories(" << o.ns << "_recomp PUBLIC ${CMAKE_CURRENT_LIST_DIR})\ntarget_link_libraries(" << o.ns
    << "_recomp PUBLIC ps1rt)\nif(MSVC)\n  target_compile_options(" << o.ns << "_recomp PRIVATE /bigobj /MP)\nendif()\n";
  return c.str();
}

}  // namespace

std::vector<GenFile> generate(const Elf& elf, const Analysis& analysis, const GenOptions& options, GenStats* stats_out) {
  GenStats stats;
  Generator g(elf, analysis, stats);
  g.dispatch_calls = options.dispatch_calls;
  g.trace_blocks = options.trace_blocks;
  std::vector<std::uint32_t> entries;
  for (const auto& f : analysis.functions) entries.push_back(f.first);
  std::sort(entries.begin(), entries.end());

  std::vector<GenFile> files;
  std::vector<std::string> sources;
  std::string body;
  std::uint32_t body_insns = 0;
  unsigned part = 0;
  auto flush = [&]() {
    if (body.empty()) return;
    const std::string name = fmt("%s_%03u.cpp", options.ns.c_str(), part++);
    GenFile f;
    f.name = name;
    f.text = "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by ps1-gen: do not edit, do not commit, do not distribute.\n#include \"" + options.ns +
             ".hpp\"\n#include \"ps1rt/ops.hpp\"\n\nusing namespace ps1rt;\nusing namespace ps1rt::ops;\n\nnamespace " + options.ns + " {\n\n" + body + "\n}  // namespace " +
             options.ns + "\n";
    files.push_back(std::move(f));
    sources.push_back(name);
    body.clear();
    body_insns = 0;
  };
  for (std::uint32_t e : entries) {
    const std::uint32_t before = stats.instructions;
    body += name_comment(options, e) + g.function(e) + "\n";
    ++stats.functions;
    body_insns += stats.instructions - before;
    if (body_insns >= options.instructions_per_file) flush();
  }
  flush();

  files.push_back({options.ns + ".hpp", header_text(options, entries)});
  files.push_back({options.ns + "_table.cpp", table_text(options, entries, code_identity(elf, analysis))});
  sources.push_back(options.ns + "_table.cpp");
  if (!options.overlay_size) files.push_back({"CMakeLists.txt", cmake_text(options, sources)});
  if (stats_out) *stats_out = stats;
  return files;
}

}  // namespace ps2recomp::r3000
