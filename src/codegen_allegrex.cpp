// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/codegen_allegrex.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <deque>
#include <set>
#include <sstream>

#include "ps2recomp/allegrex.hpp"

namespace ps2recomp::allegrex {

using r5900::Flow;
using r5900::Insn;

namespace {

std::string fmt(const char* f, ...) {
  char b[512];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(b, sizeof b, f, ap);
  va_end(ap);
  return b;
}

std::string func_name(std::uint32_t a) { return fmt("f_%08x", a); }
std::string label(std::uint32_t a) { return fmt("L_%08x", a); }
std::string addr(std::uint32_t a) { return fmt("0x%08xu", a); }
bool is(const Insn& i, const char* name) { return std::strcmp(i.name, name) == 0; }

std::string R(unsigned n) { return n ? fmt("c.r[%u]", n) : "0u"; }
std::string W(unsigned n, const std::string& e) { return n ? fmt("c.r[%u] = ", n) + e + ";" : std::string(); }
std::string plus_imm(unsigned rs, std::int32_t imm) {
  if (imm == 0) return R(rs);
  if (rs == 0) return addr(static_cast<std::uint32_t>(imm));
  return R(rs) + " + " + addr(static_cast<std::uint32_t>(imm));
}

// The straight-line instruction `i` as C++ statements.
std::string statement(const Insn& i) {
  const unsigned rs = i.rs(), rt = i.rt(), rd = i.rd(), sa = i.sa();
  const std::string A = R(rs), B = R(rt);
  const std::uint32_t uimm = i.uimm();
  const std::string ea = plus_imm(rs, i.simm());
  const char* n = i.name;
  auto eq = [&](const char* s) { return std::strcmp(n, s) == 0; };
  if (eq("nop") || eq("sync") || eq("cache") || eq("synci") || eq("vflush") || eq("mfic") || eq("mtic")) return std::string();
  if (eq("addu") || eq("add")) return W(rd, A + " + " + B);
  if (eq("subu") || eq("sub")) return W(rd, A + " - " + B);
  if (eq("and")) return W(rd, A + " & " + B);
  if (eq("or")) return W(rd, A + " | " + B);
  if (eq("xor")) return W(rd, A + " ^ " + B);
  if (eq("nor")) return W(rd, "~(" + A + " | " + B + ")");
  if (eq("slt")) return W(rd, "slt(" + A + ", " + B + ")");
  if (eq("sltu")) return W(rd, "sltu(" + A + ", " + B + ")");
  if (eq("max")) return W(rd, "smax(" + A + ", " + B + ")");
  if (eq("min")) return W(rd, "smin(" + A + ", " + B + ")");
  if (eq("movz")) return rd ? "if (" + B + " == 0u) " + W(rd, A) : std::string();
  if (eq("movn")) return rd ? "if (" + B + " != 0u) " + W(rd, A) : std::string();
  if (eq("sll")) return W(rd, fmt("%s << %u", B.c_str(), sa));
  if (eq("srl")) return W(rd, fmt("%s >> %u", B.c_str(), sa));
  if (eq("sra")) return W(rd, fmt("sra(%s, %u)", B.c_str(), sa));
  if (eq("rotr")) return W(rd, fmt("rotr(%s, %u)", B.c_str(), sa));
  if (eq("sllv")) return W(rd, B + " << (" + A + " & 31u)");
  if (eq("srlv")) return W(rd, B + " >> (" + A + " & 31u)");
  if (eq("srav")) return W(rd, "sra(" + B + ", " + A + ")");
  if (eq("rotrv")) return W(rd, "rotr(" + B + ", " + A + ")");
  if (eq("addi") || eq("addiu")) return W(rt, plus_imm(rs, i.simm()));
  if (eq("slti")) return W(rt, "slt(" + A + ", " + addr(static_cast<std::uint32_t>(i.simm())) + ")");
  if (eq("sltiu")) return W(rt, "sltu(" + A + ", " + addr(static_cast<std::uint32_t>(i.simm())) + ")");
  if (eq("andi")) return W(rt, A + " & " + addr(uimm));
  if (eq("ori")) return W(rt, A + " | " + addr(uimm));
  if (eq("xori")) return W(rt, A + " ^ " + addr(uimm));
  if (eq("lui")) return W(rt, addr(uimm << 16));
  if (eq("lb")) return W(rt, "lb(c, " + ea + ")");
  if (eq("lbu")) return W(rt, "lbu(c, " + ea + ")");
  if (eq("lh")) return W(rt, "lh(c, " + ea + ")");
  if (eq("lhu")) return W(rt, "lhu(c, " + ea + ")");
  if (eq("lw") || eq("ll")) return W(rt, "lw(c, " + ea + ")");
  if (eq("lwl")) return W(rt, "lwl(c, " + ea + ", " + B + ")");
  if (eq("lwr")) return W(rt, "lwr(c, " + ea + ", " + B + ")");
  if (eq("sb")) return "sb(c, " + ea + ", " + B + ");";
  if (eq("sh")) return "sh(c, " + ea + ", " + B + ");";
  if (eq("sw")) return "sw(c, " + ea + ", " + B + ");";
  if (eq("swl")) return "swl(c, " + ea + ", " + B + ");";
  if (eq("swr")) return "swr(c, " + ea + ", " + B + ");";
  if (eq("sc")) return "sw(c, " + ea + ", " + B + "); " + W(rt, "1u");
  if (eq("mfhi")) return W(rd, "c.hi");
  if (eq("mflo")) return W(rd, "c.lo");
  if (eq("mthi")) return "c.hi = " + A + ";";
  if (eq("mtlo")) return "c.lo = " + A + ";";
  if (eq("mult")) return "mult(c, " + A + ", " + B + ");";
  if (eq("multu")) return "multu(c, " + A + ", " + B + ");";
  if (eq("madd")) return "madd(c, " + A + ", " + B + ");";
  if (eq("maddu")) return "maddu(c, " + A + ", " + B + ");";
  if (eq("msub")) return "msub(c, " + A + ", " + B + ");";
  if (eq("msubu")) return "msubu(c, " + A + ", " + B + ");";
  if (eq("div")) return "divs(c, " + A + ", " + B + ");";
  if (eq("divu")) return "divu(c, " + A + ", " + B + ");";
  if (eq("clz")) return W(rd, "clz(" + A + ")");
  if (eq("clo")) return W(rd, "clz(~" + A + ")");
  if (eq("seb")) return W(rd, "static_cast<u32>(static_cast<s32>(static_cast<s8>(" + B + ")))");
  if (eq("seh")) return W(rd, "static_cast<u32>(static_cast<s32>(static_cast<s16>(" + B + ")))");
  if (eq("wsbh")) return W(rd, "wsbh(" + B + ")");
  if (eq("wsbw")) return W(rd, "wsbw(" + B + ")");
  if (eq("bitrev")) return W(rd, "bitrev(" + B + ")");
  if (eq("ext")) return W(rt, fmt("(%s >> %u) & 0x%xu", A.c_str(), sa, rd >= 31 ? 0xffffffffu : ((1u << (rd + 1)) - 1)));
  if (eq("ins")) {
    const unsigned size = rd - sa + 1;
    const std::uint32_t mask = size >= 32 ? 0xffffffffu : ((1u << size) - 1);
    return W(rt, fmt("(%s & 0x%xu) | ((%s & 0x%xu) << %u)", B.c_str(), ~(mask << sa), A.c_str(), mask, sa));
  }
  if (eq("syscall")) return "do_syscall(c, " + addr(i.pc) + ");";
  if (eq("break")) return "do_break(c, " + addr(i.pc) + ");";
  // COP1
  const unsigned fs = i.rd(), ft = i.rt(), fd = i.sa();
  if (eq("mfc1")) return W(rt, fmt("c.fpr[%u]", fs));
  if (eq("mtc1")) return fmt("c.fpr[%u] = ", fs) + B + ";";
  if (eq("cfc1")) return W(rt, fmt("cfc1(c, %u)", fs));
  if (eq("ctc1")) return fmt("ctc1(c, %u, ", fs) + B + ");";
  if (eq("lwc1")) return fmt("c.fpr[%u] = lw(c, ", ft) + ea + ");";
  if (eq("swc1")) return "sw(c, " + ea + fmt(", c.fpr[%u]);", ft);
  if (eq("add.s")) return fmt("setf(c, %u, getf(c, %u) + getf(c, %u));", fd, fs, ft);
  if (eq("sub.s")) return fmt("setf(c, %u, getf(c, %u) - getf(c, %u));", fd, fs, ft);
  if (eq("mul.s")) return fmt("setf(c, %u, getf(c, %u) * getf(c, %u));", fd, fs, ft);
  if (eq("div.s")) return fmt("setf(c, %u, getf(c, %u) / getf(c, %u));", fd, fs, ft);
  if (eq("sqrt.s")) return fmt("setf(c, %u, sqrtf(getf(c, %u)));", fd, fs);
  if (eq("abs.s")) return fmt("c.fpr[%u] = c.fpr[%u] & 0x7fffffffu;", fd, fs);
  if (eq("neg.s")) return fmt("c.fpr[%u] = c.fpr[%u] ^ 0x80000000u;", fd, fs);
  if (eq("mov.s")) return fmt("c.fpr[%u] = c.fpr[%u];", fd, fs);
  if (eq("cvt.s.w")) return fmt("setf(c, %u, static_cast<float>(static_cast<s32>(c.fpr[%u])));", fd, fs);
  if (eq("cvt.w.s")) return fmt("c.fpr[%u] = cvt_w_s(c, getf(c, %u));", fd, fs);
  if (eq("trunc.w.s")) return fmt("c.fpr[%u] = w_s(getf(c, %u), 0);", fd, fs);
  if (eq("round.w.s")) return fmt("c.fpr[%u] = w_s(getf(c, %u), 1);", fd, fs);
  if (eq("ceil.w.s")) return fmt("c.fpr[%u] = w_s(getf(c, %u), 2);", fd, fs);
  if (eq("floor.w.s")) return fmt("c.fpr[%u] = w_s(getf(c, %u), 3);", fd, fs);
  if (std::strncmp(n, "c.", 2) == 0) return fmt("fcmp(c, %u, getf(c, %u), getf(c, %u));", i.raw & 15, fs, ft);
  return "bad_code(c, " + addr(i.pc) + ", \"unhandled instruction\");";
}

std::string condition(const Insn& i) {
  const std::string A = R(i.rs()), B = R(i.rt());
  const char* n = i.name;
  auto eq = [&](const char* s) { return std::strcmp(n, s) == 0; };
  if (eq("beq") || eq("beql")) return A + " == " + B;
  if (eq("bne") || eq("bnel")) return A + " != " + B;
  if (eq("blez") || eq("blezl")) return "static_cast<s32>(" + A + ") <= 0";
  if (eq("bgtz") || eq("bgtzl")) return "static_cast<s32>(" + A + ") > 0";
  if (eq("bltz") || eq("bltzl") || eq("bltzal") || eq("bltzall")) return "static_cast<s32>(" + A + ") < 0";
  if (eq("bgez") || eq("bgezl") || eq("bgezal") || eq("bgezall")) return "static_cast<s32>(" + A + ") >= 0";
  if (eq("bc1t") || eq("bc1tl")) return "fpcond(c)";
  if (eq("bc1f") || eq("bc1fl")) return "!fpcond(c)";
  return "false";
}

struct Reach {
  std::map<std::uint32_t, Insn> insns;
  std::set<std::uint32_t> labels;
  std::set<std::uint32_t> back;
};

class Generator {
public:
  bool dispatch_calls = false, trace_calls = false;
  Generator(const Elf& elf, const Analysis& a, GenStats& stats) : elf_(elf), an_(a), stats_(stats) {}

  std::string function(std::uint32_t entry) {
    const Reach r = reach(entry);
    return emit(r, entry);
  }

private:
  bool in_code(std::uint32_t a) const { return a >= an_.code_lo && a < an_.code_hi; }
  bool is_entry(std::uint32_t a) const { return an_.functions.count(a) != 0; }
  Insn fetch(std::uint32_t pc) const {
    std::uint32_t w = 0;
    if (!elf_.word(pc, w)) return Insn{};
    return decode(w, pc);
  }
  bool local_target(std::uint32_t entry, std::uint32_t target) const { return in_code(target) && (target == entry || !is_entry(target)); }
  const std::vector<std::uint32_t>* table_for(std::uint32_t jr_pc) const {
    if (!in_code(jr_pc)) return nullptr;
    const auto f = an_.functions.find(an_.owner[(jr_pc - an_.code_lo) / 4]);
    if (f == an_.functions.end()) return nullptr;
    const auto t = f->second.table_targets.find(jr_pc);
    return t == f->second.table_targets.end() ? nullptr : &t->second;
  }

  Reach reach(std::uint32_t entry) const {
    Reach r;
    std::deque<std::uint32_t> work{entry};
    auto land = [&](std::uint32_t from, std::uint32_t target) {
      r.labels.insert(target);
      if (target <= from) r.back.insert(target);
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
          if (i.falls_through()) {
            pc += 4;
            continue;
          }
          break;
        }
        if (in_code(pc + 4) && !r.insns.count(pc + 4)) r.insns.emplace(pc + 4, fetch(pc + 4));
        switch (i.flow) {
          case Flow::Branch:
          case Flow::BranchLikely:
            if (local_target(entry, i.target)) land(pc, i.target);
            pc += 8;
            continue;
          case Flow::Call:
            pc += 8;
            continue;
          case Flow::CallReg:
            pc += 8;
            continue;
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

  static unsigned block_len(const Reach& r, std::uint32_t pc) {
    unsigned n = 0;
    for (;;) {
      const auto it = r.insns.find(pc);
      if (it == r.insns.end() || !it->second.valid() || n >= 256) break;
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

  std::string invoke(std::uint32_t target) { return is_entry(target) && !dispatch_calls ? func_name(target) + "(c);" : "call(c, " + addr(target) + ");"; }

  std::string transfer(std::uint32_t entry, std::uint32_t target) {
    if (local_target(entry, target)) return "goto " + label(target) + ";";
    ++stats_.tail_calls;
    return "{ " + invoke(target) + " return; }";
  }

  // Appends the branch or jump `i` with its delay slot `si`.
  void control(std::string& o, const Insn& i, const Insn& si, std::uint32_t entry) {
    const std::string slot = statement(si);
    const std::string s = slot.empty() ? std::string() : slot + " ";
    switch (i.flow) {
      case Flow::Return:
        o += "  { " + s + "return; }\n";
        return;
      case Flow::Jump:
        o += "  { " + s + transfer(entry, i.target) + " }\n";
        return;
      case Flow::Branch: {
        const std::string go = transfer(entry, i.target);
        if (slot.empty()) o += "  if (" + condition(i) + ") " + go + "\n";
        else o += "  { const bool t_ = " + condition(i) + "; " + s + "if (t_) " + go + " }\n";
        return;
      }
      case Flow::BranchLikely:  // the slot runs only when the branch is taken
        o += "  if (" + condition(i) + ") { " + s + transfer(entry, i.target) + " }\n";
        return;
      case Flow::Call: {
        const std::string link = "c.r[31] = " + addr(i.pc + 8) + "; ";
        if (is(i, "jal")) {
          o += "  { " + link + s + invoke(i.target) + " }\n";
          return;
        }
        const bool likely = std::strcmp(i.name, "bltzall") == 0 || std::strcmp(i.name, "bgezall") == 0;
        // bltzal/bgezal: the link is written whether or not the call is made; the "likely" forms skip the slot when not taken
        if (likely) o += "  { const bool t_ = " + condition(i) + "; " + link + "if (t_) { " + s + invoke(i.target) + " } else { goto " + label(i.pc + 8) + "; } }\n";
        else o += "  { const bool t_ = " + condition(i) + "; " + link + s + "if (t_) { " + invoke(i.target) + " } }\n";
        return;
      }
      case Flow::CallReg:
        o += "  { const u32 t_ = " + R(i.rs()) + "; " + W(i.rd(), addr(i.pc + 8)) + (i.rd() ? " " : "") + s + "call(c, t_); }\n";
        return;
      case Flow::JumpReg: {
        o += "  { const u32 t_ = " + R(i.rs()) + "; " + s;
        if (const auto* table = table_for(i.pc)) {
          o += "switch (t_) {";
          std::set<std::uint32_t> seen;
          for (std::uint32_t x : *table) {
            if (!in_code(x) || !seen.insert(x).second) continue;
            o += " case " + addr(x) + ": goto " + label(x) + ";";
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

  std::string emit(const Reach& r, std::uint32_t entry) {
    r_ = &r;
    std::string body;
    std::set<std::uint32_t> consumed;
    if (!r.insns.empty() && r.insns.begin()->first != entry && r.insns.count(entry)) body += "  goto " + label(entry) + ";\n";
    std::set<std::uint32_t> labels = r.labels;
    if (!r.insns.empty() && r.insns.begin()->first != entry) labels.insert(entry);
    for (auto it = r.insns.begin(); it != r.insns.end(); ++it) {
      const std::uint32_t pc = it->first;
      const Insn& i = it->second;
      if (consumed.count(pc)) continue;
      if (labels.count(pc)) {
        body += label(pc) + ":;\n";
        if (r.back.count(pc)) body += fmt("  tick(c, %u);\n", block_len(r, pc));
      }
      count(i);
      if (!i.valid()) {
        ++stats_.invalid_words;
        body += "  bad_code(c, " + addr(pc) + ", \"invalid instruction\");\n";
        continue;
      }
      if (!i.has_delay_slot()) {
        const std::string s = statement(i);
        if (!s.empty()) body += "  " + s + "\n";
        if (i.falls_through() && !r.insns.count(pc + 4)) body += "  bad_code(c, " + addr(pc + 4) + ", \"execution runs off the recompiled code\");\n";
        continue;
      }
      const auto sit = r.insns.find(pc + 4);
      if (sit == r.insns.end() || !sit->second.valid() || sit->second.has_delay_slot()) {
        body += "  bad_code(c, " + addr(pc) + ", \"delay slot is not a plain instruction\");\n";
        continue;
      }
      count(sit->second);
      const std::uint32_t slot_pc = pc + 4;
      if (labels.count(slot_pc)) {
        // A branch lands on the slot itself: it needs the slot as an instruction of its own after this one.
        control(body, i, sit->second, entry);
        const std::string s = statement(sit->second);
        body += label(slot_pc) + ":;\n  " + s + "\n";
        if (!r.insns.count(pc + 8)) body += "  bad_code(c, " + addr(pc + 8) + ", \"execution runs off the recompiled code\");\n";
        else body += "  goto " + label(pc + 8) + ";\n";
        labels.insert(pc + 8);
        // The fall-through path continues with the slot's own label above, so the extra goto is only needed when pc+8 is not next.
        consumed.insert(slot_pc);
        continue;
      }
      control(body, i, sit->second, entry);
      consumed.insert(slot_pc);
      if (i.falls_through() && !r.insns.count(pc + 8)) body += "  bad_code(c, " + addr(pc + 8) + ", \"execution runs off the recompiled code\");\n";
    }
    std::string head = fmt("  tick(c, %u);\n", block_len(r, entry));
    if (trace_calls) head += "  trace_call(c, " + addr(entry) + ");\n";
    return "void " + func_name(entry) + "(Cpu& c) {\n" + head + body + "}\n";
  }

  const Elf& elf_;
  const Analysis& an_;
  GenStats& stats_;
  const Reach* r_ = nullptr;
};

std::string header_text(const GenOptions& o, const std::vector<std::uint32_t>& entries) {
  std::ostringstream h;
  h << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by psp-gen from the player's module: do not edit, do not commit, do not distribute.\n#pragma once\n\n"
    << "#include \"psprt/dispatch.hpp\"\n\nnamespace " << o.ns << " {\n\n";
  for (std::uint32_t e : entries) h << "void " << func_name(e) << "(psprt::Cpu&);\n";
  h << "\n// Makes every recompiled function and every import stub reachable through psprt::call.\nvoid register_" << o.ns << "();\n\n}  // namespace " << o.ns << "\n";
  return h.str();
}

std::string table_text(const GenOptions& o, const std::vector<std::uint32_t>& entries, const std::vector<ImportRef>& imports) {
  std::ostringstream t;
  t << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by psp-gen: do not edit, do not commit, do not distribute.\n#include \"" << o.ns << ".hpp\"\n";
  t << "\nnamespace " << o.ns << " {\n\nvoid register_" << o.ns << "() {\n  static const psprt::FuncEntry kTable[] = {\n";
  for (std::uint32_t e : entries) t << "      {" << addr(e) << ", &" << func_name(e) << "},\n";
  if (entries.empty()) t << "      {0u, nullptr},\n";
  t << "  };\n  psprt::register_functions(kTable, " << entries.size() << ");\n  static const psprt::ImportEntry kImports[] = {\n";
  for (const auto& im : imports) t << "      {" << addr(im.stub) << ", \"" << im.library << "\", " << addr(im.nid) << ", \"" << im.name << "\"},\n";
  if (imports.empty()) t << "      {0u, \"\", 0u, \"\"},\n";
  t << "  };\n  psprt::register_imports(kImports, " << imports.size() << ");\n}\n\n}  // namespace " << o.ns << "\n";
  return t.str();
}

std::string cmake_text(const GenOptions& o, const std::vector<std::string>& sources) {
  std::ostringstream c;
  c << "# Generated by psp-gen. Link `" << o.ns << "_recomp` into the program that runs the recompiled game; call " << o.ns << "::register_" << o.ns
    << "() before starting it.\nadd_library(" << o.ns << "_recomp STATIC\n";
  for (const auto& s : sources) c << "  ${CMAKE_CURRENT_LIST_DIR}/" << s << "\n";
  c << ")\ntarget_include_directories(" << o.ns << "_recomp PUBLIC ${CMAKE_CURRENT_LIST_DIR})\ntarget_link_libraries(" << o.ns
    << "_recomp PUBLIC psprt)\nif(MSVC)\n  target_compile_options(" << o.ns << "_recomp PRIVATE /bigobj /MP)\nendif()\n";
  return c.str();
}

}  // namespace

std::vector<GenFile> generate(const Elf& elf, const Analysis& analysis, const GenOptions& options, const std::vector<ImportRef>& imports,
                              GenStats* stats_out) {
  GenStats stats;
  Generator g(elf, analysis, stats);
  g.dispatch_calls = options.dispatch_calls;
  g.trace_calls = options.trace_blocks;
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
    files.push_back({name, "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by psp-gen: do not edit, do not commit, do not distribute.\n#include \"" + options.ns +
                               ".hpp\"\n#include \"psprt/ops.hpp\"\n\nusing namespace psprt;\nusing namespace psprt::ops;\n\nnamespace " + options.ns + " {\n\n" + body +
                               "\n}  // namespace " + options.ns + "\n"});
    sources.push_back(name);
    body.clear();
    body_insns = 0;
  };
  for (std::uint32_t e : entries) {
    const std::uint32_t before = stats.instructions;
    body += g.function(e) + "\n";
    ++stats.functions;
    body_insns += stats.instructions - before;
    if (body_insns >= options.instructions_per_file) flush();
  }
  flush();
  files.push_back({options.ns + ".hpp", header_text(options, entries)});
  files.push_back({options.ns + "_table.cpp", table_text(options, entries, imports)});
  sources.push_back(options.ns + "_table.cpp");
  files.push_back({"CMakeLists.txt", cmake_text(options, sources)});
  if (stats_out) *stats_out = stats;
  return files;
}

}  // namespace ps2recomp::allegrex
