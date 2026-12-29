// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/codegen_allegrex.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <deque>
#include <set>
#include <sstream>
#include <unordered_map>

#include "ps2recomp/allegrex.hpp"

namespace ps2recomp::allegrex {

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
std::string label(std::uint32_t a) { return fmt("L_%08x", a); }       // a jump to a block: charges the rest of the block from here
std::string label_in(std::uint32_t a) { return fmt("LB_%08x", a); }  // inside the block, after its charge: straight-line code falls in here
std::string label_after(std::uint32_t a) { return fmt("LA_%08x", a); }  // the code after a branch whose delay slot is a jump target
std::string addr(std::uint32_t a) { return fmt("0x%08xu", a); }
bool is(const Insn& i, const char* name) { return std::strcmp(i.name, name) == 0; }

std::string R(unsigned n) { return n ? fmt("c.r[%u]", n) : "0u"; }
std::string W(unsigned n, const std::string& e) { return n ? fmt("c.r[%u] = ", n) + e + ";" : std::string(); }

std::string plus_imm(unsigned rs, std::int32_t imm) {
  if (!rs) return addr(static_cast<std::uint32_t>(imm));
  if (imm == 0) return R(rs);
  return imm < 0 ? fmt("%s - %uu", R(rs).c_str(), static_cast<unsigned>(-static_cast<std::int64_t>(imm))) : fmt("%s + %uu", R(rs).c_str(), static_cast<unsigned>(imm));
}

// The straight-line instruction `i` as C++ statements; empty when it does nothing observable.
std::string statement(const Insn& i) {
  const unsigned rs = i.rs(), rt = i.rt(), rd = i.rd(), sa = i.sa();
  const std::string A = R(rs), B = R(rt);
  const std::string n = i.name;
  const std::uint32_t simm = static_cast<std::uint32_t>(i.simm()), uimm = i.uimm();
  const std::string ea = plus_imm(rs, i.simm());
  const std::string raw = addr(i.raw);
  if (n == "sll") return i.raw == 0 ? std::string() : W(rd, fmt("%s << %u", B.c_str(), sa));
  if (n == "srl") return W(rd, fmt("%s >> %u", B.c_str(), sa));
  if (n == "sra") return W(rd, fmt("sra(%s, %u)", B.c_str(), sa));
  if (n == "rotr") return W(rd, fmt("rotr(%s, %u)", B.c_str(), sa));
  if (n == "sllv") return W(rd, B + " << (" + A + " & 31u)");
  if (n == "srlv") return W(rd, B + " >> (" + A + " & 31u)");
  if (n == "srav") return W(rd, "sra(" + B + ", " + A + ")");
  if (n == "rotrv") return W(rd, "rotr(" + B + ", " + A + ")");
  if (n == "movz") return rd ? "if (" + B + " == 0u) c.r[" + std::to_string(rd) + "] = " + A + ";" : std::string();
  if (n == "movn") return rd ? "if (" + B + " != 0u) c.r[" + std::to_string(rd) + "] = " + A + ";" : std::string();
  if (n == "syscall" || n == "break") return "bad_code(c, " + addr(i.pc) + ", \"" + n + "\");";
  if (n == "sync" || n == "cache" || n == "pref") return std::string();
  if (n == "mfhi") return W(rd, "c.hi");
  if (n == "mflo") return W(rd, "c.lo");
  if (n == "mthi") return "c.hi = " + A + ";";
  if (n == "mtlo") return "c.lo = " + A + ";";
  if (n == "clz") return W(rd, "clz(" + A + ")");
  if (n == "clo") return W(rd, "clo(" + A + ")");
  if (n == "mult" || n == "multu" || n == "madd" || n == "maddu" || n == "msub" || n == "msubu") return n + "(c, " + A + ", " + B + ");";
  if (n == "div") return "divs(c, " + A + ", " + B + ");";
  if (n == "divu") return "divu(c, " + A + ", " + B + ");";
  if (n == "add" || n == "addu") return W(rd, A + " + " + B);
  if (n == "sub" || n == "subu") return W(rd, A + " - " + B);
  if (n == "and") return W(rd, A + " & " + B);
  if (n == "or") return W(rd, A + " | " + B);
  if (n == "xor") return W(rd, A + " ^ " + B);
  if (n == "nor") return W(rd, "~(" + A + " | " + B + ")");
  if (n == "slt") return W(rd, "slt(" + A + ", " + B + ")");
  if (n == "sltu") return W(rd, "sltu(" + A + ", " + B + ")");
  if (n == "max") return W(rd, "smax(" + A + ", " + B + ")");
  if (n == "min") return W(rd, "smin(" + A + ", " + B + ")");
  if (n == "addi" || n == "addiu") return W(rt, plus_imm(rs, i.simm()));
  if (n == "slti") return W(rt, "slt(" + A + ", " + addr(simm) + ")");
  if (n == "sltiu") return W(rt, "sltu(" + A + ", " + addr(simm) + ")");
  if (n == "andi") return W(rt, A + " & " + addr(uimm));
  if (n == "ori") return W(rt, A + " | " + addr(uimm));
  if (n == "xori") return W(rt, A + " ^ " + addr(uimm));
  if (n == "lui") return W(rt, addr(uimm << 16));
  if (n == "ext") return W(rt, fmt("ext(%s, %u, %u)", A.c_str(), sa, rd + 1));
  if (n == "ins") return W(rt, fmt("ins(%s, %s, %u, %u)", B.c_str(), A.c_str(), sa, rd - sa + 1));
  if (n == "seb" || n == "seh" || n == "wsbh" || n == "wsbw" || n == "bitrev") return W(rd, n + "(" + B + ")");
  if (n == "lb" || n == "lh" || n == "lw" || n == "lbu" || n == "lhu") return W(rt, n + "(c, " + ea + ")");
  if (n == "ll") return W(rt, "lw(c, " + ea + ")");
  if (n == "lwl" || n == "lwr") return W(rt, n + "(c, " + ea + ", " + B + ")");
  if (n == "sb" || n == "sh" || n == "sw" || n == "swl" || n == "swr") return n + "(c, " + ea + ", " + B + ");";
  if (n == "sc") return "{ sw(c, " + ea + ", " + B + "); " + W(rt, "1u") + " }";
  if (n == "lwc1") return fmt("c.f[%u] = lw(c, ", rt) + ea + ");";
  if (n == "swc1") return "sw(c, " + ea + fmt(", c.f[%u]);", rt);
  if (n == "mfc1") return W(rt, fmt("c.f[%u]", rd));
  if (n == "mtc1") return fmt("c.f[%u] = ", rd) + B + ";";
  if (n == "cfc1") return W(rt, fmt("cfc1(c, %u)", rd));
  if (n == "ctc1") return fmt("ctc1(c, %u, ", rd) + B + ");";
  const unsigned fs = rd, ft = rt, fd = sa;
  if (n == "add.s") return fmt("fset(c, %u, fget(c, %u) + fget(c, %u));", fd, fs, ft);
  if (n == "sub.s") return fmt("fset(c, %u, fget(c, %u) - fget(c, %u));", fd, fs, ft);
  if (n == "mul.s") return fmt("fset(c, %u, fget(c, %u) * fget(c, %u));", fd, fs, ft);
  if (n == "div.s") return fmt("fset(c, %u, fget(c, %u) / fget(c, %u));", fd, fs, ft);
  if (n == "sqrt.s") return fmt("sqrt_s(c, %u, %u);", fd, fs);
  if (n == "abs.s") return fmt("c.f[%u] = c.f[%u] & 0x7fffffffu;", fd, fs);
  if (n == "mov.s") return fmt("c.f[%u] = c.f[%u];", fd, fs);
  if (n == "neg.s") return fmt("c.f[%u] = c.f[%u] ^ 0x80000000u;", fd, fs);
  if (n == "round.w.s") return fmt("round_w_s(c, %u, %u);", fd, fs);
  if (n == "trunc.w.s") return fmt("trunc_w_s(c, %u, %u);", fd, fs);
  if (n == "ceil.w.s") return fmt("ceil_w_s(c, %u, %u);", fd, fs);
  if (n == "floor.w.s") return fmt("floor_w_s(c, %u, %u);", fd, fs);
  if (n == "cvt.w.s") return fmt("cvt_w_s(c, %u, %u);", fd, fs);
  if (n == "cvt.s.w") return fmt("cvt_s_w(c, %u, %u);", fd, fs);
  if (n.compare(0, 2, "c.") == 0 && n.size() > 2) return fmt("c_cond_s(c, %u, %u, %u);", fs, ft, i.raw & 15);
  if (i.fmt == r5900::Fmt::Vfpu) {
    const std::uint32_t vea = i.simm() & ~3;
    const std::string vaddr = rs ? (vea ? fmt("%s + %uu", R(rs).c_str(), vea & 0xffff) : R(rs)) : addr(static_cast<std::uint32_t>(static_cast<std::int32_t>(i.simm() & ~3)));
    const std::string vea_s = rs ? (i.simm() & ~3 ? plus_imm(rs, i.simm() & ~3) : R(rs)) : addr(static_cast<std::uint32_t>(i.simm() & ~3));
    (void)vaddr;
    if (n == "lv.s") return "lv_s(c, " + raw + ", " + vea_s + ");";
    if (n == "sv.s") return "sv_s(c, " + raw + ", " + vea_s + ");";
    if (n == "lv.q") return "lv_q(c, " + raw + ", " + vea_s + ");";
    if (n == "sv.q" || n == "vwb.q") return "sv_q(c, " + raw + ", " + vea_s + ");";
    if (n == "lvl.q") return "lvl_q(c, " + raw + ", " + vea_s + ");";
    if (n == "lvr.q") return "lvr_q(c, " + raw + ", " + vea_s + ");";
    if (n == "svl.q") return "svl_q(c, " + raw + ", " + vea_s + ");";
    if (n == "svr.q") return "svr_q(c, " + raw + ", " + vea_s + ");";
    if (n == "mfv") return W(rt, "mfv(c, " + raw + ")");
    if (n == "mtv") return "mtv(c, " + raw + ", " + B + ");";
    if (n == "mfvc") return W(rt, "mfvc(c, " + raw + ")");
    if (n == "mtvc") return "mtvc(c, " + raw + ", " + B + ");";
    return "vfpu(c, " + addr(i.pc) + ", " + raw + ");";
  }
  return "bad_code(c, " + addr(i.pc) + ", \"unhandled instruction " + n + "\");";
}

std::string condition(const Insn& i) {
  const std::string a = R(i.rs()), b = R(i.rt());
  const std::string n = i.name;
  if (n == "beq" || n == "beql") return a + " == " + b;
  if (n == "bne" || n == "bnel") return a + " != " + b;
  if (n == "blez" || n == "blezl") return "static_cast<s32>(" + a + ") <= 0";
  if (n == "bgtz" || n == "bgtzl") return "static_cast<s32>(" + a + ") > 0";
  if (n == "bltz" || n == "bltzl" || n == "bltzal" || n == "bltzall") return "static_cast<s32>(" + a + ") < 0";
  if (n == "bgez" || n == "bgezl" || n == "bgezal" || n == "bgezall") return "static_cast<s32>(" + a + ") >= 0";
  if (n == "bc1f" || n == "bc1fl") return "!c.fcc()";
  if (n == "bc1t" || n == "bc1tl") return "c.fcc()";
  return "vfpu_branch_condition(c, " + addr(i.raw) + ")";  // bvf, bvt and their likely forms
}

struct Reach {
  std::map<std::uint32_t, Insn> insns;
  std::set<std::uint32_t> labels, slots;
};

class Generator {
public:
  bool trace_blocks = false;
  Generator(const PspModule& mod, const Analysis& a, GenStats& stats) : mod_(mod), elf_(mod.image), an_(a), stats_(stats) {
    for (std::size_t k = 0; k < mod.imports.size(); ++k) stub_index_[mod.imports[k].stub] = static_cast<unsigned>(k);
  }

  std::string function(std::uint32_t entry) {
    const Reach r = reach(entry);
    std::set<std::uint32_t> extra;
    return emit(r, entry, extra);
  }

private:
  bool in_code(std::uint32_t a) const { return a >= an_.code_lo && a < an_.code_hi; }
  bool is_entry(std::uint32_t a) const { return an_.functions.count(a) != 0; }
  bool is_stub(std::uint32_t a) const { return stub_index_.count(a) != 0; }

  Insn fetch(std::uint32_t pc) const {
    std::uint32_t w = 0;
    if (!elf_.word(pc, w)) return Insn{};
    return decode(w, pc);
  }
  bool local_target(std::uint32_t entry, std::uint32_t target) const { return in_code(target) && !is_stub(target) && (target == entry || !is_entry(target)); }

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
        if (!in_code(pc) || r.insns.count(pc)) break;
        const Insn i = fetch(pc);
        r.insns.emplace(pc, i);
        if (!i.valid()) break;
        if (!i.has_delay_slot()) {
          if (i.falls_through()) { pc += 4; continue; }
          break;
        }
        if (in_code(pc + 4) && !r.insns.count(pc + 4)) {
          r.insns.emplace(pc + 4, fetch(pc + 4));
          r.slots.insert(pc + 4);
        }
        switch (i.flow) {
          case Flow::Branch:
          case Flow::BranchLikely:
            if (local_target(entry, i.target)) land(pc, i.target);
            pc += 8;
            continue;
          case Flow::Call:
          case Flow::CallReg: pc += 8; continue;
          case Flow::Jump:
            if (local_target(entry, i.target)) land(pc, i.target);
            break;
          case Flow::JumpReg:
            if (const auto* t = table_for(pc))
              for (std::uint32_t x : *t)
                if (in_code(x)) land(pc, x);
            break;
          default: break;
        }
        break;
      }
      if (r.insns.size() > 400000) break;
    }
    return r;
  }

  // The instructions charged when control lands at `pc`: up to and including the next branch or jump and its delay slot (docs/adr/0007).
  static unsigned block_len(const Reach& r, std::uint32_t pc) {
    unsigned n = 0;
    for (;;) {
      const auto it = r.insns.find(pc);
      if (it == r.insns.end() || !it->second.valid()) break;
      ++n;
      if (it->second.has_delay_slot()) { ++n; break; }
      if (!it->second.falls_through()) break;
      pc += 4;
    }
    return n ? n : 1;
  }

  void count(const Insn& i) {
    ++stats_.instructions;
    ++stats_.mnemonics[i.valid() ? i.name : "(invalid)"];
  }

  std::string invoke(std::uint32_t target) {
    if (const auto it = stub_index_.find(target); it != stub_index_.end()) return fmt("import_call(c, %u);", it->second);
    if (is_entry(target)) return func_name(target) + "(c);";
    return "call(c, " + addr(target) + ");";
  }

  // After a call: the callee returned to an address other than the one it was called with (Cpu::xfer): continue there, or return at once when
  // another function's frame owns that address (dispatch.hpp, xfer_resume).
  std::string resume() const { return " if (PSPRT_UNLIKELY(c.xfer != 0)) { xfer_resume(c, ra0_, " + addr(entry_) + "); return; }"; }

  std::string transfer(std::uint32_t entry, std::uint32_t target) {
    if (local_target(entry, target)) return "goto " + label(target) + ";";
    ++stats_.tail_calls;
    return "{ " + invoke(target) + " return; }";
  }

  // The branch or jump `i` with its delay slot `si`.
  void control(std::string& o, const Insn& i, const Insn& si) {
    const std::string slot_text = statement(si);
    const std::string slot = slot_text.empty() ? std::string() : slot_text + " ";
    const std::uint32_t entry = entry_;
    switch (i.flow) {
      case Flow::Return:
        o += "  { " + slot + "if (PSPRT_UNLIKELY(c.r[31] != ra0_)) c.xfer = c.r[31]; return; }\n";
        return;
      case Flow::Jump:
        o += "  { " + slot + transfer(entry, i.target) + " }\n";
        return;
      case Flow::Branch: {
        const std::string go = transfer(entry, i.target);
        if (slot.empty()) o += "  if (" + condition(i) + ") " + go + "\n";
        else o += "  { const bool t_ = " + condition(i) + "; " + slot + "if (t_) " + go + " }\n";
        return;
      }
      case Flow::BranchLikely:
        o += "  if (" + condition(i) + ") { " + slot + transfer(entry, i.target) + " }\n";
        return;
      case Flow::Call: {
        const std::string link = "c.r[31] = " + addr(i.pc + 8) + "; ";
        if (is(i, "jal")) {
          o += "  { " + link + slot + invoke(i.target) + resume() + " }\n";
          return;
        }
        o += "  { const bool t_ = " + condition(i) + "; " + link + slot + "if (t_) { " + invoke(i.target) + resume() + " } }\n";  // bltzal, bgezal
        return;
      }
      case Flow::CallReg:
        o += "  { const u32 t_ = " + R(i.rs()) + "; " + W(i.rd(), addr(i.pc + 8)) + (i.rd() ? " " : "") + slot + "call(c, t_);" + resume() + " }\n";
        return;
      case Flow::JumpReg: {
        o += "  { const u32 t_ = " + R(i.rs()) + "; " + slot;
        if (const auto* table = table_for(i.pc)) {
          o += "switch (t_ & 0x1fffffffu) {";
          std::set<std::uint32_t> seen;
          for (std::uint32_t x : *table) {
            if (!in_code(x) || !seen.insert(x & 0x1fffffffu).second) continue;
            o += " case " + addr(x & 0x1fffffffu) + ": goto " + label(x) + ";";
          }
          o += " default: break; }\n    ";
        } else {
          ++stats_.indirect_jumps;
        }
        o += "call(c, t_); return; }\n";
        return;
      }
      default:
        o += "  bad_code(c, " + addr(i.pc) + ", \"unhandled control flow\");\n";
        return;
    }
  }

  std::string emit(const Reach& r, std::uint32_t entry, const std::set<std::uint32_t>& extra) {
    entry_ = entry;
    std::set<std::uint32_t> labels = r.labels;
    labels.insert(extra.begin(), extra.end());
    std::string body;
    bool entry_inside = false;  // the entry is not the lowest address: the body is entered there, after the charge of the head
    if (!r.insns.empty() && r.insns.begin()->first != entry && r.insns.count(entry)) {
      entry_inside = true;
      labels.insert(entry);
      body += "  goto " + label_in(entry) + ";\n";
    }
    // A block starts where control lands: the function entry, a jump target, the instruction after a branch, call or jump with its delay slot
    // (the return of a call, a branch not taken). Entering a block charges all of it; a jump target in the middle of straight-line code is entered
    // at `L_x` (charges the rest of the block) and straight-line code falls in at `LB_x` (already charged).
    std::set<std::uint32_t> lands, entered_in;  // entered_in: where some `goto LB_x` leads
    for (const auto& [at, ins] : r.insns) {
      if (!ins.valid() || !ins.has_delay_slot()) continue;
      lands.insert(at + 8);
      if (labels.count(at + 4)) entered_in.insert(at + 8);
    }
    for (const std::uint32_t l : labels)
      if (!lands.count(l)) entered_in.insert(l);
    if (entry_inside) entered_in.insert(entry);
    std::set<std::uint32_t> consumed;
    for (auto it = r.insns.begin(); it != r.insns.end(); ++it) {
      const std::uint32_t pc = it->first;
      const Insn& i = it->second;
      if (consumed.count(pc)) continue;
      const bool is_label = labels.count(pc) != 0, is_land = lands.count(pc) != 0;
      if (is_label && !is_land) body += "  goto " + label_in(pc) + ";\n";
      if (is_label) body += label(pc) + ":;\n";
      if (is_label || is_land) {
        body += fmt("  tick(c, %u, %s);\n", block_len(r, pc), addr(pc).c_str());
        if (entered_in.count(pc)) body += label_in(pc) + ":;\n";
        if (trace_blocks && is_label) body += fmt("  trace_block(c, %s);\n", addr(pc).c_str());
      }
      count(i);
      if (!i.valid()) {
        ++stats_.invalid_words;
        body += "  bad_code(c, " + addr(pc) + ", \"invalid instruction 0x" + fmt("%08x", i.raw) + "\");\n";
        continue;
      }
      if (!i.has_delay_slot()) {
        const std::string s = statement(i);
        if (!s.empty()) body += "  " + s + "\n";
        if (i.flow == Flow::Next && !r.insns.count(pc + 4))
          body += "  bad_code(c, " + addr(pc + 4) + ", \"execution runs off the recompiled code\");\n";
        continue;
      }
      const auto sit = r.insns.find(pc + 4);
      if (sit == r.insns.end() || !sit->second.valid() || sit->second.has_delay_slot()) {
        body += "  bad_code(c, " + addr(pc) + ", \"delay slot is not a plain instruction\");\n";
        continue;
      }
      count(sit->second);
      control(body, i, sit->second);
      consumed.insert(pc + 4);
      const bool falls = i.flow == Flow::Branch || i.flow == Flow::BranchLikely || i.flow == Flow::Call || i.flow == Flow::CallReg;
      if (labels.count(pc + 4)) {
        // A branch lands on the slot itself: it needs the slot as an instruction of its own. The straight path (a branch not taken, a call that
        // returned) skips it and is charged where it lands, after the slot; the jump into the slot charges the block from there, which runs
        // on into the instruction after the slot without another charge.
        const std::string s = statement(sit->second);
        if (falls) body += "  goto " + label_after(pc + 8) + ";\n";
        body += label(pc + 4) + ":;\n  " + fmt("tick(c, %u, %s);\n  ", block_len(r, pc + 4), addr(pc + 4).c_str()) + s + "\n";
        body += r.insns.count(pc + 8) ? "  goto " + label_in(pc + 8) + ";\n" : "  bad_code(c, " + addr(pc + 8) + ", \"execution runs off the recompiled code\");\n";
        if (falls) body += label_after(pc + 8) + ":;\n";
      }
      if (falls && !r.insns.count(pc + 8)) body += "  bad_code(c, " + addr(pc + 8) + ", \"execution runs off the recompiled code\");\n";
    }
    // The entry is charged here, whatever address the body starts at; the code jumps into the body after the charge of its own block.
    const std::string head = fmt("  tick(c, %u, %s);\n", block_len(r, entry), addr(entry).c_str());
    return "void " + func_name(entry) + "(Cpu& c) {\n  [[maybe_unused]] const u32 ra0_ = c.r[31];\n" + head + body + "}\n";
  }

  const PspModule& mod_;
  const Elf& elf_;
  const Analysis& an_;
  GenStats& stats_;
  std::uint32_t entry_ = 0;
  std::unordered_map<std::uint32_t, unsigned> stub_index_;
};

std::string header_text(const GenOptions& o, const std::vector<std::uint32_t>& entries) {
  std::ostringstream h;
  h << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by psp-gen from the player's module: do not edit, do not commit, do not distribute.\n#pragma once\n\n"
    << "#include \"psprt/dispatch.hpp\"\n\nnamespace " << o.ns << " {\n\n";
  for (std::uint32_t e : entries) h << "void " << func_name(e) << "(psprt::Cpu&);\n";
  h << "\n// Registers the module with psprt (the function table, the imports, the facts the loader checks).\nvoid register_" << o.ns << "();\n\n}  // namespace " << o.ns << "\n";
  return h.str();
}

std::uint64_t fnv1a(const std::uint8_t* p, std::size_t n) {
  std::uint64_t h = 0xcbf29ce484222325ull;
  for (std::size_t i = 0; i < n; ++i) h = (h ^ p[i]) * 0x100000001b3ull;
  return h;
}

std::string table_text(const GenOptions& o, const PspModule& m, const std::vector<std::uint32_t>& entries) {
  std::ostringstream t;
  t << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by psp-gen: do not edit, do not commit, do not distribute.\n#include \"" << o.ns << ".hpp\"\n\nnamespace " << o.ns
    << " {\n\nvoid register_" << o.ns << "() {\n  static const psprt::FuncEntry kFunctions[] = {\n";
  for (std::uint32_t e : entries) t << "      {" << addr(e) << ", &" << func_name(e) << "},\n";
  t << "  };\n  static const psprt::ImportDesc kImports[] = {\n";
  for (const PspImport& im : m.imports) t << "      {" << addr(im.stub) << ", \"" << im.library << "\", " << addr(im.nid) << ", \"" << im.name << "\"},\n";
  if (m.imports.empty()) t << "      {0u, \"\", 0u, \"\"},\n";
  const std::uint8_t* text = m.image.span(m.text_lo, m.text_hi - m.text_lo);
  const std::uint64_t hash = text ? fnv1a(text, m.text_hi - m.text_lo) : 0;
  t << "  };\n  static const psprt::ModuleDesc kModule = {\"" << m.name << "\", " << addr(m.base) << ", " << addr(m.text_lo) << ", " << addr(m.text_hi) << ", "
    << addr(m.start) << ", " << addr(m.stop) << ", " << addr(m.gp) << ", " << addr(m.start_priority) << ", " << addr(m.start_stack) << ", 0x" << fmt("%016llx", static_cast<unsigned long long>(hash))
    << "ull, kFunctions, " << entries.size() << ", kImports, " << m.imports.size() << "};\n  psprt::register_module(kModule);\n}\n\n}  // namespace " << o.ns << "\n";
  return t.str();
}

std::string cmake_text(const GenOptions& o, const std::vector<std::string>& sources) {
  std::ostringstream c;
  c << "# Generated by psp-gen. Link `" << o.ns << "_recomp` into the program that runs the recompiled game; call " << o.ns << "::register_" << o.ns
    << "() before starting it.\nadd_library(" << o.ns << "_recomp STATIC\n";
  for (const auto& s : sources) c << "  ${CMAKE_CURRENT_LIST_DIR}/" << s << "\n";
  c << ")\ntarget_include_directories(" << o.ns << "_recomp PUBLIC ${CMAKE_CURRENT_LIST_DIR})\ntarget_link_libraries(" << o.ns << "_recomp PUBLIC psprt)\n"
    << "if(MSVC)\n  target_compile_options(" << o.ns << "_recomp PRIVATE /bigobj /MP)\nendif()\n";
  return c.str();
}

}  // namespace

std::vector<GenFile> generate(const PspModule& module, const Analysis& analysis, const GenOptions& options, GenStats* stats_out) {
  GenStats stats;
  Generator g(module, analysis, stats);
  g.trace_blocks = options.trace_blocks;
  std::set<std::uint32_t> stubs;
  for (const PspImport& im : module.imports) stubs.insert(im.stub);
  std::vector<std::uint32_t> entries;
  for (const auto& f : analysis.functions)
    if (!stubs.count(f.first)) entries.push_back(f.first);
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
    f.text = "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by psp-gen: do not edit, do not commit, do not distribute.\n#include \"" + options.ns +
             ".hpp\"\n#include \"psprt/machine.hpp\"\n#include \"psprt/ops.hpp\"\n\nusing namespace psprt;\nusing namespace psprt::ops;\n\nnamespace " + options.ns + " {\n\n" + body +
             "\n}  // namespace " + options.ns + "\n";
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
  files.push_back({options.ns + "_table.cpp", table_text(options, module, entries)});
  sources.push_back(options.ns + "_table.cpp");
  files.push_back({"CMakeLists.txt", cmake_text(options, sources)});
  if (stats_out) *stats_out = stats;
  return files;
}

}  // namespace ps2recomp::allegrex
