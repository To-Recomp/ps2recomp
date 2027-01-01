// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/codegen.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <deque>
#include <set>
#include <sstream>

#include "ps2recomp/r5900.hpp"
#include <fstream>

namespace ps2recomp {

using r5900::Flow;
using r5900::Fmt;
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
std::string label(std::uint32_t a) { return fmt("L_%08x", a); }
std::string addr(std::uint32_t a) { return fmt("0x%08xu", a); }

std::string op_name(const char* mnemonic) {
  std::string s = "op_";
  for (const char* p = mnemonic; *p; ++p) s += *p == '.' ? '_' : *p;
  return s;
}

bool is(const Insn& i, const char* name) { return std::strcmp(i.name, name) == 0; }

// The straight-line instruction `i` as C++ statements; empty when it does nothing observable. Control-flow instructions are
// not handled here.
std::string statement(const Insn& i) {
  if (i.raw == 0) return "";
  const unsigned rs = i.rs(), rt = i.rt(), rd = i.rd(), sa = i.sa();
  const std::string n = op_name(i.name);
  if (is(i, "sync") || is(i, "cache") || is(i, "pref") || is(i, "tlbr") || is(i, "tlbwi") || is(i, "tlbwr") || is(i, "tlbp")) return "";
  if (is(i, "syscall")) return fmt("do_syscall(c, %s);", addr(i.pc).c_str());
  if (is(i, "break")) return fmt("do_break(c, %s, %uu);", addr(i.pc).c_str(), (i.raw >> 6) & 0xFFFFF);
  if (is(i, "eret")) return "op_eret(c); return;";  // see op_eret: the program uses eret as a return
  if (is(i, "ei") || is(i, "di")) return fmt("%s(c);", n.c_str());
  // Conditional traps compare as the hardware does and fault when the condition holds.
  struct Trap { const char* name; const char* cond; bool imm; };
  static const Trap kTraps[] = {
      {"tge", "S(c, %u) >= S(c, %u)", false},   {"tgeu", "U(c, %u) >= U(c, %u)", false}, {"tlt", "S(c, %u) < S(c, %u)", false},
      {"tltu", "U(c, %u) < U(c, %u)", false},   {"teq", "U(c, %u) == U(c, %u)", false},  {"tne", "U(c, %u) != U(c, %u)", false},
  };
  for (const Trap& t : kTraps) {
    if (is(i, t.name)) return fmt((std::string("if (") + t.cond + ") trap(c, %s);").c_str(), rs, rt, addr(i.pc).c_str());
  }
  struct TrapI { const char* name; const char* cond; };
  static const TrapI kTrapsImm[] = {
      {"tgei", "S(c, %u) >= %d"}, {"tgeiu", "U(c, %u) >= static_cast<u64>(static_cast<s64>(%d))"}, {"tlti", "S(c, %u) < %d"},
      {"tltiu", "U(c, %u) < static_cast<u64>(static_cast<s64>(%d))"}, {"teqi", "S(c, %u) == %d"}, {"tnei", "S(c, %u) != %d"},
  };
  for (const TrapI& t : kTrapsImm) {
    if (is(i, t.name)) return fmt((std::string("if (") + t.cond + ") trap(c, %s);").c_str(), rs, i.simm(), addr(i.pc).c_str());
  }
  if (is(i, "sqrt.s")) return fmt("op_sqrt_s(c, %u, %u, %u);", sa, rd, rt);  // the operand is ft
  if (is(i, "pmfhl")) return fmt("op_pmfhl(c, %u, %u);", rd, sa);
  if (is(i, "pmthl")) return fmt("op_pmthl(c, %u, %u);", rs, sa);
  switch (i.fmt) {
    case Fmt::None: return fmt("%s(c);", n.c_str());
    case Fmt::RdRsRt: return fmt("%s(c, %u, %u, %u);", n.c_str(), rd, rs, rt);
    case Fmt::RdRtSa: return fmt("%s(c, %u, %u, %u);", n.c_str(), rd, rt, sa);
    case Fmt::RdRtRs: return fmt("%s(c, %u, %u, %u);", n.c_str(), rd, rt, rs);
    case Fmt::RdRt: return fmt("%s(c, %u, %u);", n.c_str(), rd, rt);
    case Fmt::RdRs: return fmt("%s(c, %u, %u);", n.c_str(), rd, rs);
    case Fmt::Rs: return fmt("%s(c, %u);", n.c_str(), rs);
    case Fmt::Rd: return fmt("%s(c, %u);", n.c_str(), rd);
    case Fmt::RsRt:
      if (is(i, "mult") || is(i, "multu") || is(i, "mult1") || is(i, "multu1") || is(i, "madd") || is(i, "maddu") || is(i, "madd1") ||
          is(i, "maddu1")) {
        return fmt("%s(c, 0, %u, %u);", n.c_str(), rs, rt);
      }
      return fmt("%s(c, %u, %u);", n.c_str(), rs, rt);
    case Fmt::RsImm: return fmt("%s(c, %u, %d);", n.c_str(), rs, i.simm());
    case Fmt::RtRsImm: return fmt("%s(c, %u, %u, %d);", n.c_str(), rt, rs, i.simm());
    case Fmt::RtRsUimm: return fmt("%s(c, %u, %u, %uu);", n.c_str(), rt, rs, i.uimm());
    case Fmt::RtUimm: return fmt("%s(c, %u, %uu);", n.c_str(), rt, i.uimm());
    case Fmt::RtMem:
    case Fmt::FtMem:
    case Fmt::VtMem: return fmt("%s(c, %u, %u, %d);", n.c_str(), rt, rs, i.simm());
    case Fmt::RtC0:
    case Fmt::RtFs:
    case Fmt::RtVf:
    case Fmt::RtVi: return fmt("%s(c, %u, %u);", n.c_str(), rt, rd);
    case Fmt::FdFsFt: return fmt("%s(c, %u, %u, %u);", n.c_str(), sa, rd, rt);
    case Fmt::FdFs: return fmt("%s(c, %u, %u);", n.c_str(), sa, rd);
    case Fmt::FsFt: return fmt("%s(c, %u, %u);", n.c_str(), rd, rt);
    case Fmt::Vu0: return fmt("op_vu0(c, 0x%08xu);", i.raw);
    case Fmt::Hint:
    case Fmt::Code:
    case Fmt::Cop2Cmd:  // R3000A only: the PS1 back end has its own code generator
    case Fmt::Vfpu:  // Allegrex only: the PSP back end has its own code generator
    case Fmt::Bitfield:
    case Fmt::C2Mem:
    case Fmt::Target:
    case Fmt::RsRtTarget:
    case Fmt::RsTarget: break;
  }
  return fmt("bad_code(c, %s, \"no code for %s\");", addr(i.pc).c_str(), i.name);
}

// The condition under which a conditional branch is taken.
std::string condition(const Insn& i) {
  const unsigned rs = i.rs(), rt = i.rt();
  const std::string a = fmt("U(c, %u)", rs), b = fmt("U(c, %u)", rt), sa = fmt("S(c, %u)", rs);
  const char* n = i.name;
  if (!std::strcmp(n, "beq") || !std::strcmp(n, "beql")) return a + " == " + b;
  if (!std::strcmp(n, "bne") || !std::strcmp(n, "bnel")) return a + " != " + b;
  if (!std::strcmp(n, "blez") || !std::strcmp(n, "blezl")) return sa + " <= 0";
  if (!std::strcmp(n, "bgtz") || !std::strcmp(n, "bgtzl")) return sa + " > 0";
  if (!std::strncmp(n, "bltz", 4)) return sa + " < 0";
  if (!std::strncmp(n, "bgez", 4)) return sa + " >= 0";
  if (!std::strcmp(n, "bc1t") || !std::strcmp(n, "bc1tl")) return "(c.fcr31 & fpu::kC) != 0";
  if (!std::strcmp(n, "bc1f") || !std::strcmp(n, "bc1fl")) return "(c.fcr31 & fpu::kC) == 0";
  // COP0 condition (the bus/DMA wait of the kernel loops) reads as satisfied, and VU0 is never running.
  if (!std::strcmp(n, "bc0t") || !std::strcmp(n, "bc0tl")) return "true";
  if (!std::strcmp(n, "bc0f") || !std::strcmp(n, "bc0fl")) return "false";
  if (!std::strcmp(n, "bc2t") || !std::strcmp(n, "bc2tl")) return "false";
  if (!std::strcmp(n, "bc2f") || !std::strcmp(n, "bc2fl")) return "true";
  return "false";
}

struct Reach {
  std::map<std::uint32_t, Insn> insns;  // by address, slots included
  std::set<std::uint32_t> labels;       // addresses some branch or table lands on
  std::set<std::uint32_t> slots;        // addresses that are the delay slot of the instruction before
  std::set<std::uint32_t> invalid;
};

class Generator {
public:
  Generator(const Elf& elf, const Analysis& a, GenStats& stats, bool store_pc) : elf_(elf), an_(a), stats_(stats), store_pc_(store_pc) {}

  // C++ for the function starting at `entry`.
  std::string function(std::uint32_t entry) {
    Reach r = reach(entry);
    reach_ = &r;
    struct Reset { const Reach*& p; ~Reset() { p = nullptr; } } reset{reach_};
    std::ostringstream out;
    out << "void " << func_name(entry) << "(Cpu& c) {\n  poll(c);\n  c.pc_hint = " << addr(entry) << ";\n  if (trace_enabled) trace_enter(c, " << addr(entry) << ");\n";
    // Code is emitted in address order. A function whose entry is not its lowest reached address (a loop back above the
    // entry, or code of the same function placed before it) starts with a jump to the entry.
    if (!r.insns.empty() && r.insns.begin()->first != entry && r.insns.count(entry)) {
      r.labels.insert(entry);
      out << "  goto " << label(entry) << ";\n";
    }
    std::set<std::uint32_t> consumed;
    for (auto it = r.insns.begin(); it != r.insns.end(); ++it) {
      const std::uint32_t pc = it->first;
      const Insn& i = it->second;
      if (consumed.count(pc)) continue;
      if (r.labels.count(pc)) out << label(pc) << ":;\n";
      ++stats_.instructions;
      ++stats_.mnemonics[i.valid() ? i.name : "(invalid)"];
      if (!i.valid()) {
        ++stats_.invalid_words;
        out << "  bad_code(c, " << addr(pc) << ", \"invalid instruction 0x" << fmt("%08x", i.raw) << "\");\n";
        continue;
      }
      if (!i.has_delay_slot()) {
        const std::string s = stmt(i);
        if (!s.empty()) out << "  " << s << "\n";
        if (i.falls_through()) fall_off(out, r, pc + 4);
        continue;
      }
      // Branch or jump with its delay slot.
      const std::uint32_t slot_pc = pc + 4;
      const auto sit = r.insns.find(slot_pc);
      std::string slot;
      bool slot_ok = true;
      if (sit == r.insns.end() || !sit->second.valid() || sit->second.has_delay_slot()) {
        slot_ok = false;
      } else {
        slot = stmt(sit->second);
        ++stats_.instructions;
        ++stats_.mnemonics[sit->second.name];
      }
      if (!slot_ok) {
        out << "  bad_code(c, " << addr(pc) << ", \"delay slot is not a plain instruction\");\n";
        continue;
      }
      control(out, r, entry, i, slot);
      consumed.insert(slot_pc);
      // A branch that lands on the slot itself needs the slot as an instruction of its own.
      if (r.labels.count(slot_pc)) {
        out << "  goto " << label(slot_pc + 4) << ";\n" << label(slot_pc) << ":;\n";
        if (!slot.empty()) out << "  " << slot << "\n";
        if (r.insns.count(slot_pc + 4)) r.labels.insert(slot_pc + 4);  // the loop defines it in front of that instruction
        else out << label(slot_pc + 4) << ":;\n";
      }
      if (flow_falls_through(i)) fall_off(out, r, pc + 8);
    }
    out << "}\n";
    return out.str();
  }

private:
  // statement(), with the store instructions preceded by the record of their address (GenOptions::store_pc).
  std::string stmt(const Insn& i) const {
    std::string s = statement(i);
    static const char* const kStores[] = {"sb", "sh", "sw", "sd", "sq", "swl", "swr", "sdl", "sdr", "swc1", "sqc2", "sc", "scd"};
    if (store_pc_ && !s.empty())
      for (const char* n : kStores)
        if (is(i, n)) return "c.pc_hint = " + addr(i.pc) + "; " + s;
    return s;
  }
  static bool flow_falls_through(const Insn& i) {
    return i.flow == Flow::Branch || i.flow == Flow::BranchLikely || i.flow == Flow::Call || i.flow == Flow::CallReg;
  }

  bool in_code(std::uint32_t a) const { return a >= an_.code_lo && a < an_.code_hi; }
  bool is_entry(std::uint32_t a) const { return an_.functions.count(a) != 0; }

  Insn fetch(std::uint32_t pc) const {
    std::uint32_t w = 0;
    if (!elf_.word(pc, w)) return Insn{};
    return r5900::decode(w, pc);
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
    while (!work.empty()) {
      std::uint32_t pc = work.front();
      work.pop_front();
      for (;;) {
        if (!in_code(pc) || r.insns.count(pc)) break;
        const Insn i = fetch(pc);
        r.insns.emplace(pc, i);
        if (!i.valid()) {
          r.invalid.insert(pc);
          break;
        }
        if (!i.has_delay_slot()) {
          if (i.falls_through()) {
            pc += 4;
            continue;
          }
          break;
        }
        if (in_code(pc + 4) && !r.insns.count(pc + 4)) {
          const Insn d = fetch(pc + 4);
          r.insns.emplace(pc + 4, d);
          r.slots.insert(pc + 4);
        }
        switch (i.flow) {
          case Flow::Branch:
          case Flow::BranchLikely:
            if (local_target(entry, i.target)) {
              r.labels.insert(i.target);
              work.push_back(i.target);
            }
            pc += 8;
            continue;
          case Flow::Call:
          case Flow::CallReg:
            pc += 8;
            continue;
          case Flow::Jump:
            if (local_target(entry, i.target)) {
              r.labels.insert(i.target);
              work.push_back(i.target);
            }
            break;
          case Flow::JumpReg:
            if (const auto* t = table_for(pc)) {
              for (std::uint32_t x : *t) {
                if (in_code(x)) {
                  r.labels.insert(x);
                  work.push_back(x);
                }
              }
            }
            break;
          default: break;
        }
        break;
      }
      if (r.insns.size() > 400000) break;
    }
    // A label inside a pair (branch, slot) is the slot's own entry: the slot is emitted twice, which control() handles.
    return r;
  }

  void fall_off(std::ostringstream& out, const Reach& r, std::uint32_t next) {
    if (!r.insns.count(next)) out << "  bad_code(c, " << addr(next) << ", \"execution runs off the recompiled code\");\n";
  }

  // True for a backward branch whose loop (the instructions from `target` to the delay slot of `from`) can only wait: no store, no
  // call to a known function, no trap and no VU0 macro instruction, a handful of instructions. Such a loop with the same register
  // state at two consecutive passes is a fixed point until something outside it runs, so the runtime may skip the passes of the
  // rest of the time slice (spin_poll in runtime.hpp).
  bool pure_wait_loop(std::uint32_t from, std::uint32_t target) const {
    if (!reach_ || from - target > 4 * 64) return false;
    static const std::set<std::string> kStores = {"sb", "sh", "sw", "sd", "sq", "swl", "swr", "sdl", "sdr", "swc1", "sqc2", "scd", "sc"};
    for (std::uint32_t pc = target; pc <= from + 4; pc += 4) {
      const auto it = reach_->insns.find(pc);
      if (it == reach_->insns.end()) continue;  // not reached: no path through it
      const Insn& i = it->second;
      if (!i.valid()) return false;
      if (i.flow == Flow::Call || i.flow == Flow::Trap || i.flow == Flow::Eret || i.flow == Flow::JumpReg) return false;
      const std::string n = i.name;
      if (kStores.count(n) || n[0] == 'v' || n.find("c2") != std::string::npos || n == "syscall" || n == "break" || n == "cache") return false;
    }
    return true;
  }

  // The statements that move control to `target` once the slot has run.
  std::string transfer(std::uint32_t entry, std::uint32_t from, std::uint32_t target) {
    if (local_target(entry, target)) {
      const std::string go = "goto " + label(target) + ";";
      if (target > from) return go;
      if (pure_wait_loop(from, target)) return "{ c.pc_hint = " + addr(from) + "; spin_poll(c, " + addr(from) + "); " + go + " }";
      return "{ c.pc_hint = " + addr(from) + "; poll(c); " + go + " }";
    }
    if (is_entry(target)) {
      ++stats_.tail_calls;
      return "{ " + func_name(target) + "(c); return; }";
    }
    ++stats_.tail_calls;
    return "{ call(c, " + addr(target) + "); return; }";
  }

  void control(std::ostringstream& out, const Reach& r, std::uint32_t entry, const Insn& i, const std::string& slot) {
    const std::string pre = slot.empty() ? "" : slot + " ";
    const std::uint32_t link = i.pc + 8;
    switch (i.flow) {
      case Flow::Return:
        out << "  " << pre << "return;\n";
        return;
      case Flow::Jump:
        out << "  " << pre << transfer(entry, i.pc, i.target) << "\n";
        return;
      case Flow::Branch: {
        const std::string go = transfer(entry, i.pc, i.target);
        if (slot.empty()) out << "  if (" << condition(i) << ") " << go << "\n";
        else out << "  { const bool t_ = " << condition(i) << "; " << slot << " if (t_) " << go << " }\n";
        return;
      }
      case Flow::BranchLikely:
        out << "  if (" << condition(i) << ") { " << pre << transfer(entry, i.pc, i.target) << " }\n";
        return;
      case Flow::Call: {
        const bool plain = is(i, "jal");
        const std::string callee = is_entry(i.target) ? func_name(i.target) + "(c);" : "call(c, " + addr(i.target) + ");";
        if (plain) {
          out << "  c.r[31].d[0] = " << addr(link) << "; " << pre << callee << "\n";
        } else {  // bltzal, bgezal and their likely forms: the link is written either way
          const bool likely = std::strstr(i.name, "all") != nullptr;
          out << "  { const bool t_ = " << condition(i) << "; c.r[31].d[0] = " << addr(link) << "; ";
          if (likely) out << "if (t_) { " << pre << callee << " } }\n";
          else out << pre << "if (t_) { " << callee << " } }\n";
        }
        return;
      }
      case Flow::CallReg:
        out << "  { const u32 t_ = W(c, " << i.rs() << "); wd(c, " << i.rd() << ", " << addr(link) << "); " << pre << "call(c, t_); }\n";
        return;
      case Flow::JumpReg: {
        out << "  { const u32 t_ = W(c, " << i.rs() << "); " << pre;
        const auto* table = table_for(i.pc);
        if (table) {
          out << "switch (t_) {";
          std::set<std::uint32_t> seen;
          for (std::uint32_t x : *table) {
            if (!in_code(x) || !seen.insert(x).second) continue;
            out << " case " << addr(x) << ": " << (x <= i.pc ? "c.pc_hint = " + addr(i.pc) + "; poll(c); " : "") << "goto " << label(x) << ";";
          }
          out << " default: break; }\n    ";
        } else {
          ++stats_.indirect_jumps;
        }
        out << "call(c, t_); return; }\n";
        (void)r;
        return;
      }
      default:
        out << "  bad_code(c, " << addr(i.pc) << ", \"unhandled control flow\");\n";
    }
  }

  const Reach* reach_ = nullptr;  // the function being generated
  const Elf& elf_;
  const Analysis& an_;
  GenStats& stats_;
  bool store_pc_;
};

std::string header_text(const GenOptions& o, const std::vector<std::uint32_t>& entries) {
  std::ostringstream h;
  h << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by ps2-gen from the player's executable: do not edit, do not commit, do not distribute.\n#pragma once\n\n"
    << "#include \"ps2rt/runtime.hpp\"\n\nnamespace " << o.ns << " {\n\n";
  for (std::uint32_t e : entries) h << "void " << func_name(e) << "(ps2rt::Cpu&);\n";
  h << "\n// Makes every recompiled function reachable through ps2rt::call and the kernel.\nvoid register_" << o.ns << "();\n\n}  // namespace " << o.ns << "\n";
  return h.str();
}

std::string table_text(const GenOptions& o, const std::vector<std::uint32_t>& entries) {
  std::ostringstream t;
  t << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by ps2-gen: do not edit, do not commit, do not distribute.\n#include \"" << o.ns << ".hpp\"\n";
  for (const auto& n : o.overlay_namespaces) t << "#include \"" << n << ".hpp\"\n";
  t << "\nnamespace " << o.ns << " {\n\nvoid register_" << o.ns << "() {\n  static const ps2rt::FuncEntry kTable[] = {\n";
  for (std::uint32_t e : entries) t << "      {" << addr(e) << ", &" << func_name(e) << "},\n";
  t << "  };\n";
  if (o.overlay_size) {
    t << "  static const ps2rt::OverlayInfo kInfo = {\"" << o.ns << "\", " << addr(o.overlay_base) << ", " << addr(o.overlay_size) << ", 0x"
      << fmt("%016llx", static_cast<unsigned long long>(o.overlay_hash)) << "ull};\n  ps2rt::register_overlay(kInfo, kTable, sizeof kTable / sizeof kTable[0]);\n";
  } else {
    t << "  ps2rt::register_functions(kTable, sizeof kTable / sizeof kTable[0]);\n";
    for (const auto& n : o.overlay_namespaces) t << "  " << n << "::register_" << n << "();\n";
  }
  t << "}\n\n}  // namespace " << o.ns << "\n";
  return t.str();
}

const char kMainTemplate[] = R"MAIN(// SPDX-License-Identifier: GPL-3.0-or-later
// Generated by ps2-gen: do not edit, do not commit, do not distribute.
// Boots the recompiled executable on the EE kernel:
//   @NS@_run <executable.elf> [--iso FILE] [--timeout SECONDS] [--trace] [--iop-log] [--screenshot SECONDS FILE.png]
// The ELF is read only to load its segments into memory; the code that runs is the generated code. --iso is the game disc (ISO 9660)
// the program reads at run time. With --timeout the program is stopped after that many seconds and the state of its threads is
// printed (a debugging aid for programs that wait forever); --trace records the last calls so that it can print them.
#include <algorithm>
#include <cmath>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <chrono>
#include <map>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <functional>
#include <filesystem>
#include <fstream>
#include <memory>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "@NS@.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2rt/gif.hpp"
#include "ps2rt/gs.hpp"
#include "ps2rt/guest_log.hpp"
#include "ps2rt/hardware.hpp"
#include "ps2rt/input_script.hpp"
#include "ps2rt/iop.hpp"
#include "ps2rt/kernel.hpp"
#include "ps2rt/png.hpp"
#include "ps2rt/speed.hpp"
#include "ps2rt/thread_cpu.hpp"
#include "ps2rt/spu2.hpp"
#include "ps2rt/vif.hpp"
#ifdef PS2RT_SDL
#include "sdl_frontend.hpp"
#endif

namespace {

// Stops and joins the helper threads before the objects they look at go away, whichever way the run ends.
struct Helpers {
  std::atomic<bool> finished{false};
  std::vector<std::thread> threads;
  ~Helpers() {
    finished = true;
    for (auto& t : threads) {
      if (t.joinable()) t.join();
    }
  }
  void sleep_unless_finished(double seconds) {
    for (double t = 0; t < seconds && !finished; t += 0.02) std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
};

// A time on the command line: seconds, or "Nf" for N video frames (vertical blanks). With the default virtual clock these are
// seconds and frames of the program's own time, the same on every run.
double parse_time(const char* text) {
  char* end = nullptr;
  const double v = std::strtod(text, &end);
  return end && *end == 'f' ? v / 59.94 : v;
}
std::uint64_t to_ns(double seconds) { return static_cast<std::uint64_t>(seconds * 1e9); }

std::uint64_t fnv(std::uint64_t h, const std::uint8_t* p, std::size_t n) {
  for (std::size_t i = 0; i < n; ++i) h = (h ^ p[i]) * 1099511628211ull;
  return h;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fputs("usage: @NS@_run <executable.elf> [--iso FILE] [--timeout SECONDS] [--trace] [--iop-log] [--screenshot SECONDS FILE.png] [--dump-mem SECONDS ADDR BYTES FILE] [--dump-iop SECONDS ADDR BYTES FILE] [--dump-vram SECONDS PSM BP BW X Y W H FILE.png] [--press BUTTON SECONDS HOLD] [--script FILE] [--control FIFO|FILE] [--log-times] [--hash-at SECONDS] [--stop-at SECONDS] [--pause-at SECONDS] [--watch-store LO HI [bulk]] [--realtime] [--gs-sync] [--gs software|gl] [--vu-engine jit|fast|interp] [--gs-compare] [--gs-compare-at SECONDS] [--capture-gs SECONDS OPS FILE] [--capture-vu1 SECONDS RUNS FILE] [--ns-per-poll NS] [--headless] [--wav FILE] [--memcard FILE] [--scale N] [--fullscreen] [--profile] [--speed] [--peek ADDR WORDS]\n", stderr);
    return 2;
  }
  ps2rt::KernelConfig cfg;
  cfg.vblank_hz = 59.94;
  // The machine runs on guest time (reproducible: a command line gives the same run whatever the load of the host) unless
  // --realtime asks for the host's clock; a window shows the game in real time.
  bool realtime = false;
  {
    bool headless_flag = false;
    for (int i = 2; i < argc; ++i) {
      if (std::string(argv[i]) == "--realtime") realtime = true;
      if (std::string(argv[i]) == "--headless") headless_flag = true;
    }
#ifdef PS2RT_SDL
    if (!headless_flag) realtime = true;
#endif
    (void)headless_flag;
  }
  ps2rt::VirtualClock guest_clock;
  if (!realtime) {
    cfg.clock = &guest_clock;
    cfg.ns_per_poll = 10;
  }
  double timeout = 0;
  std::vector<std::pair<double, std::string>> shots;  // --screenshot SECONDS FILE.png, repeatable
  std::vector<double> hashes;                          // --hash-at SECONDS: print a hash of RAM and the GS memory (reproducibility checks)
  bool wbulk = false;                                   // ... only the writes that are not the program's own stores (DMA, disc reads)
  std::uint32_t wlo = 0, whi = 0;                      // --watch-store LO HI: report every write to these physical addresses (see Memory::watch_lo)
  double pause_at = 0;                                 // --pause-at SECONDS: hold the program still there until a control `run` lets it go
  double stop_at = 0;                                  // --stop-at SECONDS: end the run there and print the state of the machine
  struct MemDump {  // --dump-mem SECONDS ADDR BYTES FILE, repeatable: a raw copy of guest memory at a moment of the run (--dump-iop: IOP memory)
    double at;
    std::uint32_t addr, bytes;
    std::string path;
    bool iop = false;
  };
  std::vector<MemDump> dumps;
  struct VramDump {  // --dump-vram SECONDS PSM BP BW X Y W H FILE.png: a rectangle of the GS local memory as a picture
    double at;
    int psm;
    std::uint32_t bp, bw, x, y, w, h;
    std::string path;
  };
  std::vector<VramDump> vram_dumps;
  struct Press { std::string button; double at, hold; };
  std::string control_path;  // --control FILE: commands read while the program runs (a FIFO lets a driver react to what it sees)
  std::vector<Press> presses;  // --press BUTTON SECONDS HOLD: scripted pad input
  ps2rt::InputScript script;   // --script FILE (repeatable): timed press/stick lines, see ps2rt/input_script.hpp
  std::size_t trace_depth = 40;
  std::size_t trace_first = 0;  // --trace-first N: the last N functions met for the first time, in order
  int profile_thread = 0;  // --profile-thread N: where thread N spends its time
  std::uint32_t watch_mem = 0;  // --watch-mem: report every change of this word, with the code running at the time
  struct Poke { double at; std::uint32_t addr, value; };
  std::vector<Poke> pokes;  // --poke-at SEC ADDR VALUE: store a word at that time, to test a guess about the program
  std::vector<std::pair<std::uint32_t, std::uint32_t>> peeks;  // memory ranges to print when the program stops
  std::string iso;
  std::string memcard = "memcard0.ps2";  // --memcard FILE: the image of the memory card in slot 1 (created when missing), "" for none
  std::string wav_path;  // headless: the sound the machine produces, 48 kHz 16-bit stereo, kept valid while it grows
  std::string ipu_trace;
  bool iop_log = false, iop_cpu_log = false, hw_log = false, profile = false, headless = false, fullscreen = false, gs_sync = false, vu_sync = false;
  std::string gs_kind = "software";                    // --gs software|gl|auto: what draws (the software rasterizer is the reference; auto: the OpenGL backend in a window that can have a context, software otherwise)
  bool gs_compare = false;                             // --gs-compare: the OpenGL backend draws beside the software one and the two are compared
  std::vector<double> compare_at;                      // --gs-compare-at SECONDS (repeatable; also at the end of the run)
  struct CaptureReq { double at; std::uint64_t count; std::string path; };
  std::vector<CaptureReq> gs_captures, vu1_captures;   // --capture-gs / --capture-vu1 SECONDS COUNT FILE (see ps2rt/replay.hpp)
  int scale = 1;
  bool speed_log = false;  // --speed: a line with the speed of the last wall second on stderr (the summary at the end is always printed)
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--trace") ps2rt::trace_enabled = true;
    else if (a == "--speed") speed_log = true;
    else if (a == "--trace-depth" && i + 1 < argc) trace_depth = static_cast<std::size_t>(std::atoi(argv[++i]));
    else if (a == "--trace-first" && i + 1 < argc) {
      trace_first = static_cast<std::size_t>(std::atoi(argv[++i]));
      ps2rt::trace_enabled = true;
    }
    else if (a == "--iop-log") iop_log = true;
    else if (a == "--iop-cpu-log") iop_cpu_log = true;
    else if (a == "--headless") headless = true;
    else if (a == "--gs-sync") gs_sync = true;
    else if (a == "--vu-engine" && i + 1 < argc) {  // jit (machine code, the default where the CPU has AVX2), fast (block engine) or interp (the pair interpreter, the reference): same machine either way
      if (!ps2rt::set_vu1_engine(argv[++i])) {
        std::fprintf(stderr, "--vu-engine is jit, fast or interp\n");
        return 2;
      }
    }
    else if (a == "--vu-sync") vu_sync = true;  // the VU1 runs on the thread that feeds the VIF (the reference; the default is a thread of its own)
    else if (a == "--gs" && i + 1 < argc) gs_kind = argv[++i];
    else if (a == "--gs-compare") gs_compare = true;
    else if (a == "--gs-compare-at" && i + 1 < argc) { compare_at.push_back(parse_time(argv[++i])); gs_compare = true; }
    else if (a == "--capture-gs" && i + 3 < argc) { gs_captures.push_back({parse_time(argv[i + 1]), std::strtoull(argv[i + 2], nullptr, 0), argv[i + 3]}); i += 3; }
    else if (a == "--capture-vu1" && i + 3 < argc) { vu1_captures.push_back({parse_time(argv[i + 1]), std::strtoull(argv[i + 2], nullptr, 0), argv[i + 3]}); i += 3; }
    else if (a == "--realtime") realtime = true;
    else if (a == "--watch-store" && i + 2 < argc) {
      wlo = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      whi = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      if (i + 1 < argc && std::string(argv[i + 1]) == "bulk") wbulk = (++i, true);
    }
    else if (a == "--ns-per-poll" && i + 1 < argc) cfg.ns_per_poll = static_cast<std::uint32_t>(std::atoi(argv[++i]));
    else if (a == "--hash-at" && i + 1 < argc) hashes.push_back(parse_time(argv[++i]));
    else if (a == "--stop-at" && i + 1 < argc) stop_at = parse_time(argv[++i]);
    else if (a == "--pause-at" && i + 1 < argc) pause_at = parse_time(argv[++i]);
    else if (a == "--log-times") ps2rt::guest_log().show_times(true);
    else if (a == "--memcard" && i + 1 < argc) memcard = argv[++i];
    else if (a == "--fullscreen") fullscreen = true;
    else if (a == "--scale" && i + 1 < argc) scale = std::max(1, std::atoi(argv[++i]));
    else if (a == "--sys-log") cfg.trace_syscalls = true;
    else if (a == "--hw-log") hw_log = true;
    else if (a == "--ipu-trace" && i + 1 < argc) ipu_trace = argv[++i];
    else if (a == "--profile") profile = true;
    else if (a == "--watch" && i + 1 < argc) {
      ps2rt::trace_watch(static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0)));
      ps2rt::trace_enabled = true;
    }
    else if (a == "--profile-thread" && i + 1 < argc) profile_thread = std::atoi(argv[++i]);
    else if (a == "--watch-mem" && i + 1 < argc) watch_mem = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
    else if (a == "--poke-at" && i + 3 < argc) {
      Poke pk{};
      pk.at = parse_time(argv[++i]);
      pk.addr = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      pk.value = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      pokes.push_back(pk);
    }
    else if (a == "--peek" && i + 2 < argc) {
      const auto addr = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      peeks.push_back({addr, static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0))});
    }
    else if (a == "--wav" && i + 1 < argc) wav_path = argv[++i];
    else if (a == "--timeout" && i + 1 < argc) timeout = std::atof(argv[++i]);
    else if (a == "--iso" && i + 1 < argc) iso = argv[++i];
    else if (a == "--dump-vram" && i + 9 < argc) {
      VramDump d;
      d.at = parse_time(argv[++i]);
      d.psm = static_cast<int>(std::strtol(argv[++i], nullptr, 0));
      d.bp = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      d.bw = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      d.x = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      d.y = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      d.w = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      d.h = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      d.path = argv[++i];
      vram_dumps.push_back(d);
    }
    else if ((a == "--dump-mem" || a == "--dump-iop") && i + 4 < argc) {
      MemDump d;
      d.iop = a == "--dump-iop";
      ++i;
      d.at = std::strcmp(argv[i], "stop") == 0 ? -1.0 : parse_time(argv[i]);  // "stop": when the run ends, normally or on a failure (main memory only)
      if (d.iop && d.at < 0) {
        std::fprintf(stderr, "--dump-iop: \"stop\" is not supported (the IOP is gone when the run has ended)\n");
        return 2;
      }
      d.addr = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      d.bytes = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      d.path = argv[++i];
      dumps.push_back(d);
    }
    else if (a == "--screenshot" && i + 2 < argc) {
      const double at = parse_time(argv[++i]);
      shots.push_back({at, argv[++i]});
    }
    else if (a == "--control" && i + 1 < argc) control_path = argv[++i];
    else if (a == "--script" && i + 1 < argc) {
      const std::string path = argv[++i];
      std::ifstream f(path);
      if (!f) {
        std::fprintf(stderr, "--script: cannot read %s\n", path.c_str());
        return 2;
      }
      std::ostringstream text;
      text << f.rdbuf();
      std::string error;
      if (!script.parse(text.str(), error)) {
        std::fprintf(stderr, "--script %s: %s\n", path.c_str(), error.c_str());
        return 2;
      }
    }
    else if (a == "--press" && i + 3 < argc) {
      Press p;
      p.button = argv[++i];
      p.at = parse_time(argv[++i]);
      p.hold = parse_time(argv[++i]);
      presses.push_back(p);
    }
  }
  auto mem = std::make_unique<ps2rt::Memory>();
  auto stats = [&mem]() {
    std::fprintf(stderr, "%llu unmapped reads, %llu writes, the last at 0x%08x\n", static_cast<unsigned long long>(mem->unmapped_reads),
                 static_cast<unsigned long long>(mem->unmapped_writes), mem->last_unmapped);
  };
  auto dump_trace = [&trace_depth, &trace_first]() {
    if (trace_first) {
      const auto first = ps2rt::trace_first_calls();
      for (std::size_t i = first.size() > trace_first ? first.size() - trace_first : 0; i < first.size(); ++i) {
        std::fprintf(stderr, "  first 0x%08x from 0x%08x (a0 %llx a1 %llx)\n", first[i].function, first[i].ra, static_cast<unsigned long long>(first[i].a0),
                     static_cast<unsigned long long>(first[i].a1));
      }
    }
    const auto calls = ps2rt::trace_dump();
    for (std::size_t i = calls.size() > trace_depth ? calls.size() - trace_depth : 0; i < calls.size(); ++i) {
      std::fprintf(stderr, "  call 0x%08x from 0x%08x (a0 %llx a1 %llx a2 %llx)\n", calls[i].function, calls[i].ra,
                   static_cast<unsigned long long>(calls[i].a0), static_cast<unsigned long long>(calls[i].a1),
                   static_cast<unsigned long long>(calls[i].a2));
    }
  };
  auto dump_peeks = [&peeks, &mem]() {
    for (const auto& pk : peeks) {
      for (std::uint32_t i = 0; i < pk.second; ++i) {
        if (i % 8 == 0) std::fprintf(stderr, "%s0x%08x:", i ? "\n" : "", pk.first + 4 * i);
        std::fprintf(stderr, " %08x", mem->rd<std::uint32_t>(pk.first + 4 * i));
      }
      if (pk.second) std::fputc('\n', stderr);
    }
  };
  std::function<void()> dump_at_stop;  // the --dump-mem "stop" dumps, set once the machine exists
  int status = 0;
  try {
    const ps2recomp::Elf elf = ps2recomp::Elf::load(argv[1]);
    for (const auto& s : elf.segments()) {
      if (!s.data.empty()) std::memcpy(mem->ptr(s.vaddr, s.data.size()), s.data.data(), s.data.size());
    }
    @NS@::register_@NS@();
    ps2rt::Disc disc;
    if (!iso.empty() && !disc.open(iso)) throw std::runtime_error("cannot read " + iso + " as an ISO 9660 image");
    ps2rt::Kernel kernel(*mem, cfg);
    ps2rt::Iop iop(*mem, iso.empty() ? nullptr : &disc);
    ps2rt::Spu2 spu2;
    iop.set_log(iop_log);
    iop.set_spu2(&spu2);
    iop.set_memcard_path(memcard);
    iop.set_cpu_trace(iop_cpu_log);
    iop.set_cpu_enabled(true);  // the program's own IOP modules (sound, streaming) run on the emulated IOP processor
    iop.attach(kernel);
    // Speed: guest frames and guest seconds per wall second (ps2rt/speed.hpp). The window adds the pictures it shows.
    const auto wall0 = std::chrono::steady_clock::now();
    const std::atomic<std::uint64_t>* presented = nullptr;
    const auto speed_sample = [&]() {
      ps2rt::SpeedMeter::Sample s;
      s.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
      s.guest_s = static_cast<double>(kernel.now_ns()) * 1e-9;
      s.vblanks = kernel.vblanks();
      s.presented = presented ? presented->load(std::memory_order_relaxed) : 0;
      return s;
    };
    std::function<std::string()> vu_stats, gif_stats, audio_stats;  // set once the VIF and the GIF exist (audio: once there is a window)
    const auto speed_summary = [&]() {
      std::fputs(ps2rt::SpeedMeter::summary(speed_sample()).c_str(), stderr);
      const std::string audio_line = audio_stats ? audio_stats() : std::string();
      if (!audio_line.empty()) std::fprintf(stderr, "%s\n", audio_line.c_str());
      const double guest = static_cast<double>(kernel.now_ns()) * 1e-9;
      const std::string vu_line = vu_stats ? vu_stats() : std::string();
      if (!vu_line.empty()) std::fprintf(stderr, "speed: %s\n", vu_line.c_str());
      const std::string gif_line = gif_stats ? gif_stats() : std::string();
      if (!gif_line.empty()) std::fprintf(stderr, "speed: %s\n", gif_line.c_str());
      std::fprintf(stderr, "speed: CPU seconds per guest second by thread (the threads alive now): %s\n",
                   ps2rt::format_thread_cpu(ps2rt::sample_thread_cpu(), {}, guest).c_str());
    };
    ps2rt::Gs gs;
    std::unique_ptr<ps2rt::Gs> shadow_gs;
    if (gs_kind != "software" && gs_kind != "gl" && gs_kind != "auto") throw std::runtime_error("--gs is software, gl or auto");
#ifdef PS2RT_SDL
    // The window comes first when the GS is to draw on it: the OpenGL backend uses the window's context and shows the picture itself.
    std::unique_ptr<ps2rt::SdlFrontend> window;
    if (!headless) {
      ps2rt::FrontendOptions fo;
      fo.title = "@NS@";
      fo.scale = scale;
      fo.fullscreen = fullscreen;
      fo.status = [&, meter = std::make_shared<ps2rt::SpeedMeter>()]() {
        ps2rt::SpeedMeter::Rates r;
        return meter->tick(speed_sample(), &r, 1.0) ? ps2rt::SpeedMeter::title("@NS@", r) : std::string();
      };
      for (const bool opengl : {true, false}) {
        if (opengl && gs_kind == "software") continue;
        try {
          fo.opengl = opengl;
          window = std::make_unique<ps2rt::SdlFrontend>(gs, iop.pad_input(), fo);
        } catch (const std::exception& e) {
          std::fprintf(stderr, "no %swindow (%s)%s\n", opengl ? "OpenGL " : "", e.what(), opengl ? ": trying a plain one" : ": running without one");
          continue;
        }
        if (opengl && gs_kind == "auto") {
          // auto: the backend has to work on this window's context, or the window is made again without one (software GS)
          std::string why;
          auto be = ps2rt::make_gl_backend(gs.vram(), &why, window->take_gl_host());
          if (!be) {
            std::fprintf(stderr, "--gs auto: no OpenGL backend (%s): the software GS draws\n", why.c_str());
            window.reset();
            continue;
          }
          gs.set_backend(std::move(be));
        }
        break;
      }
      if (window) {
        presented = &window->presented();
        window->set_audio_source([&spu2](std::int16_t* out, std::size_t frames) { return spu2.pull(out, frames); });
        audio_stats = [&window] { return window->audio_report(); };
      }
    }
#endif
    if (gs_kind == "gl" || gs_compare) {
      std::string why;
      if (gs_kind == "gl") {
        std::unique_ptr<ps2rt::GlHost> host;
#ifdef PS2RT_SDL
        if (window) host = window->take_gl_host();  // null for a window without a context of its own
#endif
        auto be = ps2rt::make_gl_backend(gs.vram(), &why, std::move(host));
        if (!be) throw std::runtime_error("--gs gl: " + why);
        gs.set_backend(std::move(be));
      }
      if (gs_compare) {
        shadow_gs.reset(new ps2rt::Gs);
        auto be = ps2rt::make_gl_backend(shadow_gs->vram(), &why);
        if (!be) throw std::runtime_error("--gs-compare: " + why);
        shadow_gs->set_backend(std::move(be));
        gs.set_shadow(shadow_gs.get());
      }
    }
    // The GS draws on a thread of its own, behind a bounded queue, unless --gs-sync asks for it in step (the program sees the same either
    // way: the picture and the hashes are identical).
    ps2rt::Gif gif(gs, !gs_sync && std::thread::hardware_concurrency() > 1);
    ps2rt::Vif1 vif1(*mem, gif);
    if (!vu_sync) vif1.enable_async(gif);  // false (and nothing changes) when the GIF draws in step
    vu_stats = [&vif1] { return vif1.async_stats(); };
    gif_stats = [&gif] { return gif.stats(); };
    ps2rt::EeHardware hardware(*mem, kernel, iop, gs, gif, vif1);
    hardware.log = hw_log;
    if (!ipu_trace.empty()) hardware.trace_ipu(ipu_trace);
    mem->hardware = &hardware;
    struct StoreWatch {
      ps2rt::Kernel* kernel;
      unsigned reports = 0;
      bool bulk_only = false;
    } store_watch{&kernel};
    store_watch.bulk_only = wbulk;
    if (whi > wlo) {
      mem->watch_lo = wlo;
      mem->watch_user = &store_watch;
      mem->watch_fn = [](void* user, std::uint32_t addr, std::size_t bytes, std::uint64_t value, const char* by) {
        auto* w = static_cast<StoreWatch*>(user);
        if (w->bulk_only && by[0] == 's' && by[1] == 't') return;  // "store", "store128"
        if (++w->reports > 30000) return;
        std::fprintf(stderr, "[store] %.6f s: %s of %zu bytes at 0x%08x (value 0x%llx) while running 0x%08x\n", static_cast<double>(w->kernel->now_ns()) * 1e-9, by, bytes, addr,
                     static_cast<unsigned long long>(value), w->kernel->sample_pc());
        if (ps2rt::trace_enabled) {
          const auto calls = ps2rt::trace_dump();
          for (std::size_t i = calls.size() > 4 ? calls.size() - 4 : 0; i < calls.size(); ++i) std::fprintf(stderr, "         call 0x%08x from 0x%08x (a0 %llx a1 %llx a2 %llx)\n", calls[i].function, calls[i].ra, static_cast<unsigned long long>(calls[i].a0),
                                                                       static_cast<unsigned long long>(calls[i].a1), static_cast<unsigned long long>(calls[i].a2));
        }
      };
      mem->watch_hi = whi;  // last: arms the watch
    }

    Helpers helpers;
    if (speed_log) {
      helpers.threads.emplace_back([&] {
        ps2rt::SpeedMeter meter;
        std::map<std::string, double> cpu_before;
        double guest_before = 0;
        while (!helpers.finished) {
          helpers.sleep_unless_finished(1.0);
          ps2rt::SpeedMeter::Rates r;
          const ps2rt::SpeedMeter::Sample s = speed_sample();
          if (meter.tick(s, &r, 0.5)) {
            const auto cpu = ps2rt::sample_thread_cpu();
            std::fprintf(stderr, "[speed] guest %.1f s: %.1f fps, %.2fx real time, %.1f pictures shown per second; CPU per guest second: %s\n", s.guest_s, r.guest_fps, r.realtime, r.present_fps,
                         ps2rt::format_thread_cpu(cpu, cpu_before, s.guest_s - guest_before).c_str());
            cpu_before = cpu;
            guest_before = s.guest_s;
          }
        }
      });
    }
    std::map<std::uint32_t, unsigned> samples, thread_samples;
    if (profile) {
      helpers.threads.emplace_back([&] {
        while (!helpers.finished) {
          ++samples[kernel.sample_pc()];
          if (profile_thread > 0) ++thread_samples[kernel.thread_pc(profile_thread)];
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
      });
    }
    for (const Poke& pk : pokes) {
      kernel.at(to_ns(pk.at), [&, pk] { mem->wr<std::uint32_t>(pk.addr, pk.value); });
    }
    if (watch_mem) {
      helpers.threads.emplace_back([&] {
        std::uint32_t last = mem->rd<std::uint32_t>(watch_mem);
        while (!helpers.finished) {
          const std::uint32_t v = mem->rd<std::uint32_t>(watch_mem);
          if (v != last) {
            std::fprintf(stderr, "[mem] 0x%08x: %08x -> %08x while running 0x%08x\n", watch_mem, last, v, kernel.sample_pc());
            last = v;
          }
          std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
      });
    }
    if (!wav_path.empty()) {
      helpers.threads.emplace_back([&, wav_path] {
        std::FILE* f = std::fopen(wav_path.c_str(), "wb");
        if (!f) return;
        const auto le32 = [](std::uint32_t v) { return std::vector<unsigned char>{static_cast<unsigned char>(v), static_cast<unsigned char>(v >> 8), static_cast<unsigned char>(v >> 16), static_cast<unsigned char>(v >> 24)}; };
        const auto header = [&](std::uint32_t data) {
          std::fseek(f, 0, SEEK_SET);
          const auto put = [&](const std::vector<unsigned char>& b) { std::fwrite(b.data(), 1, b.size(), f); };
          std::fputs("RIFF", f); put(le32(36 + data)); std::fputs("WAVEfmt ", f); put(le32(16));
          put({1, 0, 2, 0}); put(le32(48000)); put(le32(48000 * 4)); put({4, 0, 16, 0}); std::fputs("data", f); put(le32(data));
        };
        std::uint32_t bytes = 0;
        header(0);
        std::vector<std::int16_t> buf(4800 * 2);
        while (!helpers.finished) {
          const std::size_t n = spu2.pull(buf.data(), 4800);
          if (n) {
            std::fseek(f, 0, SEEK_END);
            std::fwrite(buf.data(), 4, n, f);
            bytes += static_cast<std::uint32_t>(n * 4);
            header(bytes);
            std::fflush(f);
          } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
          }
        }
        std::fclose(f);
      });
    }
    if (timeout > 0) {
      helpers.threads.emplace_back([&] {
        helpers.sleep_unless_finished(timeout);
        if (helpers.finished) return;
        std::fprintf(stderr, "stopped after %.1f s:\n%s", timeout, kernel.describe_threads().c_str());
        speed_summary();
        dump_trace();
        stats();
        std::fputs(hardware.stats().c_str(), stderr);
        std::fputs(iop.describe().c_str(), stderr);
        dump_peeks();
        if (profile) {
          std::vector<std::pair<unsigned, std::uint32_t>> top;
          for (const auto& kv : samples) top.push_back({kv.second, kv.first});
          std::sort(top.rbegin(), top.rend());
          for (std::size_t i = 0; i < top.size() && i < 20; ++i) std::fprintf(stderr, "  %5u samples at 0x%08x\n", top[i].first, top[i].second);
        }
        if (profile_thread > 0) {
          std::vector<std::pair<unsigned, std::uint32_t>> top;
          for (const auto& kv : thread_samples) top.push_back({kv.second, kv.first});
          std::sort(top.rbegin(), top.rend());
          for (std::size_t i = 0; i < top.size() && i < 12; ++i) std::fprintf(stderr, "  thread %d: %5u samples in 0x%08x\n", profile_thread, top[i].first, top[i].second);
        }
        std::fflush(stderr);
        std::_Exit(3);
      });
    }
    // bit of the pad's 16-bit word, active low: select l3 r3 start up right down left l2 r2 l1 r1 triangle circle cross square
    const auto button_bit = [](const std::string& name) {
      static const char* const names[16] = {"select", "l3", "r3", "start", "up", "right", "down", "left", "l2", "r2", "l1", "r1", "triangle", "circle", "cross", "square"};
      for (int b = 0; b < 16; ++b) {
        if (name == names[b]) return b;
      }
      return -1;
    };
    // Holding the program still: a timeline event blocks the kernel (nothing of the EE or the IOP runs, the program's time stands) until the
    // control thread lets it go with `run`. Only the picture, the pad and the control commands go on.
    std::mutex pause_mu;
    std::condition_variable pause_cv;
    bool paused = false;
    std::uint64_t pause_gen = 0;
    const auto hold_here = [&](std::uint64_t gen) {
      std::unique_lock<std::mutex> lk(pause_mu);
      if (gen != pause_gen) return;  // a later `run` replaced this pause
      paused = true;
      pause_cv.notify_all();
      pause_cv.wait(lk, [&] { return !paused || helpers.finished; });
    };
    if (pause_at > 0) {
      std::lock_guard<std::mutex> lk(pause_mu);
      const std::uint64_t first = pause_gen;
      kernel.at(to_ns(pause_at), [&, first] { hold_here(first); });
    }
    // Plays an input script from `base_ns` of the program's time. The pad changes at every start and end of an event; only what the script
    // changed is written, so --control and a window keep the rest. Events of a script made by `play` are dropped by `clear` (`gen` is the
    // generation they were made in); the --script of the command line is never cleared.
    std::atomic<std::uint64_t> play_gen{0};
    constexpr std::uint64_t kNeverCleared = ~std::uint64_t{0};
    const auto schedule_script = [&](const std::shared_ptr<ps2rt::InputScript>& sc, std::uint64_t base_ns, std::uint64_t gen) {
      const auto held = std::make_shared<ps2rt::InputScript::Pad>();
      for (const double t : sc->times()) {
        kernel.at(base_ns + to_ns(t), [&, sc, t, held, gen] {
          if (gen != kNeverCleared && play_gen.load() != gen) return;
          const ps2rt::InputScript::Pad now = sc->at(t);
          ps2rt::PadInput& in = iop.pad_input();
          const std::uint16_t changed = static_cast<std::uint16_t>(now.buttons ^ held->buttons);
          if (changed) {
            in.buttons &= static_cast<std::uint16_t>(~changed | now.buttons);
            in.buttons |= static_cast<std::uint16_t>(changed & now.buttons);
          }
          if (now.left_x != held->left_x) in.left_x = now.left_x;
          if (now.left_y != held->left_y) in.left_y = now.left_y;
          if (now.right_x != held->right_x) in.right_x = now.right_x;
          if (now.right_y != held->right_y) in.right_y = now.right_y;
          *held = now;
        });
      }
    };
    std::uint64_t log_cursor = 0;  // `waitlog` looks at the lines printed since the last one it took
    if (!control_path.empty()) {
      // Commands, one per line, from a file or FIFO: "gstick X Y TIME" and "grstick X Y TIME" hold the left or right stick (-1 to 1) for TIME of the program's time; "press BUTTON SECONDS" holds a button for that long (wall clock; the program's time of the press is printed, to turn a route into a --script); "gpress BUTTON TIME" holds it for TIME of the program's time (seconds or "15f" frames: the same number of frames at any speed); "time" prints the program's time; "peek ADDR" prints a word of memory; "dump ADDR BYTES FILE" writes a range of it to a file; "waitlog REGEX TIMEOUT [quit]" waits for a line of the program's own text output (printf) matching REGEX, taken from the lines printed since the last waitlog, for TIMEOUT of the program's time (seconds or "900f"); on a timeout it says so and goes on, with `quit` it ends the run with status 4 (the line is split at spaces after REGEX, so write a space in REGEX as \\s or .); "wait TIME" goes on after TIME of the program's time; "quit [STATUS]" ends the run; "play FILE" starts a --script file now (its times count from this moment of the program's time); "clear" drops what `play` has still to do and lets every button and stick go;
      // "screenshot FILE.png" saves the picture on screen. A driver can look at each picture before choosing its next input.
      std::thread([&, control_path, button_bit] {
        for (;;) {
          std::FILE* in = std::fopen(control_path.c_str(), "r");
          if (!in) return;
          char line[1024];
          while (std::fgets(line, sizeof line, in)) {
            char cmd[32] = {0}, arg[900] = {0};
            double secs = 0;
            char third[64] = {0};
            const int n = std::sscanf(line, "%31s %899s %63s", cmd, arg, third);
            if (n <= 0 || cmd[0] == '#') continue;  // blank lines and comments
            if (n >= 3) secs = std::atof(third);
            const bool guest_hold = std::strcmp(cmd, "gpress") == 0;
            if (n >= 2 && (std::strcmp(cmd, "press") == 0 || guest_hold)) {
              const int bit = button_bit(arg);
              if (bit < 0) {
                std::fprintf(stderr, "control: unknown button %s\n", arg);
                continue;
              }
              const double from = static_cast<double>(kernel.now_ns()) * 1e-9;
              iop.pad_input().buttons &= static_cast<std::uint16_t>(~(1u << bit));
              if (guest_hold) {
                // `gpress BUTTON TIME`: the button is down now and let go by an event of the program's own timeline TIME later (seconds, or
                // "15f" video frames, a frame is 1/59.94 s), so the hold is the same number of frames at any speed of the host and, with
                // `pause-at`/`run`, a route typed by hand replays exactly as a --script.
                double hold = 0.2;
                if (n >= 3 && !ps2rt::InputScript::parse_time(third, hold)) hold = 0.2;
                kernel.at(kernel.now_ns() + static_cast<std::uint64_t>(hold * 1e9), [&iop, bit] { iop.pad_input().buttons |= static_cast<std::uint16_t>(1u << bit); });
                std::fprintf(stderr, "control: %s held from %.3f s to %.3f s of the program's time\n", arg, from, from + hold);
                continue;
              }
              std::this_thread::sleep_for(std::chrono::duration<double>(n >= 3 ? secs : 0.2));
              iop.pad_input().buttons |= static_cast<std::uint16_t>(1u << bit);
              std::fprintf(stderr, "control: %s held from %.3f s to %.3f s of the program's time\n", arg, from, static_cast<double>(kernel.now_ns()) * 1e-9);
            } else if (std::strcmp(cmd, "gstick") == 0 || std::strcmp(cmd, "grstick") == 0) {
              // `gstick X Y TIME` / `grstick X Y TIME`: the left / right stick held at X, Y (-1 to 1; y is down when positive, as on the pad) for TIME of the
              // program's time (seconds or "15f" frames), then back to the middle by an event of the program's own timeline, like `gpress`.
              double x = 0, y = 0, hold = 0.2;
              char tm[64] = {0};
              const bool right = cmd[1] == 'r';
              if (std::sscanf(line, "%*s %lf %lf %63s", &x, &y, tm) < 2 || (tm[0] && !ps2rt::InputScript::parse_time(tm, hold))) {
                std::fprintf(stderr, "control: usage: %s X Y TIME\n", cmd);
                continue;
              }
              const auto axis = [](double v) { return static_cast<std::uint8_t>(std::lround(128.0 + std::max(-1.0, std::min(1.0, v)) * 127.0)); };
              const double from = static_cast<double>(kernel.now_ns()) * 1e-9;
              ps2rt::PadInput& in = iop.pad_input();
              (right ? in.right_x : in.left_x) = axis(x);
              (right ? in.right_y : in.left_y) = axis(y);
              kernel.at(kernel.now_ns() + static_cast<std::uint64_t>(hold * 1e9), [&iop, right] {
                ps2rt::PadInput& p = iop.pad_input();
                (right ? p.right_x : p.left_x) = 0x80;
                (right ? p.right_y : p.left_y) = 0x80;
              });
              std::fprintf(stderr, "control: %s %.2f %.2f held from %.3f s to %.3f s of the program's time\n", right ? "rstick" : "stick", x, y, from, from + hold);
            } else if (std::strcmp(cmd, "run") == 0 && n >= 2) {
              // `run TIME`: let the program run TIME (seconds or "15f" frames of its own time) from where it stands, then hold it still
              // (see --pause-at); returns when it is held. The pause of the first `run` is the first moment the control thread sees, later
              // ones are exact, so a hand-driven route is reproducible from its log.
              double span = 0;
              if (!ps2rt::InputScript::parse_time(arg, span)) {
                std::fprintf(stderr, "control: bad time %s\n", arg);
                continue;
              }
              std::unique_lock<std::mutex> lk(pause_mu);
              const std::uint64_t target = kernel.now_ns() + static_cast<std::uint64_t>(span * 1e9);
              ++pause_gen;
              const std::uint64_t gen = pause_gen;
              kernel.at(target, [&, gen] { hold_here(gen); });
              paused = false;
              pause_cv.notify_all();
              pause_cv.wait(lk, [&] { return paused && pause_gen == gen && !helpers.finished; });
              std::fprintf(stderr, "control: held at %.3f s of the program's time\n", static_cast<double>(kernel.now_ns()) * 1e-9);
            } else if (n >= 2 && std::strcmp(cmd, "screenshot") == 0) {
              gif.flush();
              ps2rt::Gs::Frame f;
              if (gs.read_frame(f) && ps2rt::write_png(arg, f.width, f.height, f.rgba)) std::fprintf(stderr, "screenshot %dx%d written to %s at %.3f s of the program's time\n", f.width, f.height, arg, static_cast<double>(kernel.now_ns()) * 1e-9);
              else std::fprintf(stderr, "no picture to save\n");
            } else if (std::strcmp(cmd, "dump") == 0) {
              // `dump ADDR BYTES FILE`: main memory to a file (a held program shows a consistent picture; diff two dumps to find the word a move changed)
              long addr = 0, bytes = 0;
              char path[800] = {0};
              if (std::sscanf(line, "%*s %li %li %799s", &addr, &bytes, path) != 3) {
                std::fprintf(stderr, "control: usage: dump ADDR BYTES FILE\n");
                continue;
              }
              std::FILE* f = std::fopen(path, "wb");
              if (!f) {
                std::fprintf(stderr, "cannot write %s\n", path);
                continue;
              }
              try {
                std::fwrite(mem->ptr(static_cast<std::uint32_t>(addr), static_cast<std::uint32_t>(bytes)), 1, bytes, f);
                std::fprintf(stderr, "%lu bytes at 0x%08lx written to %s\n", bytes, addr, path);
              } catch (const std::exception& e) {
                std::fprintf(stderr, "cannot read 0x%08lx+%lu: %s\n", addr, bytes, e.what());
              }
              std::fclose(f);
            } else if (n >= 2 && std::strcmp(cmd, "wait") == 0) {
              // `wait TIME`: this command file goes on after TIME of the program's time (the program may be held by `run` meanwhile: its time stands)
              double span = 0;
              if (!ps2rt::InputScript::parse_time(arg, span)) {
                std::fprintf(stderr, "control: bad time %s\n", arg);
                continue;
              }
              const std::uint64_t until = kernel.now_ns() + static_cast<std::uint64_t>(span * 1e9);
              while (!helpers.finished && kernel.now_ns() < until) std::this_thread::sleep_for(std::chrono::milliseconds(2));
            } else if (std::strcmp(cmd, "quit") == 0) {
              // `quit [STATUS]`: ends the run (0 unless told) after the summary lines of --speed
              const int status = n >= 2 ? std::atoi(arg) : 0;
              std::fprintf(stderr, "control: quit %d at %.3f s of the program's time\n", status, static_cast<double>(kernel.now_ns()) * 1e-9);
              speed_summary();
              std::fflush(stderr);
              std::_Exit(status);
            } else if (std::strcmp(cmd, "waitlog") == 0) {
              char rx[800] = {0}, tmo[64] = {0}, quit[16] = {0};
              double span = 0;
              const int got = std::sscanf(line, "%*s %799s %63s %15s", rx, tmo, quit);
              if (got < 2 || !ps2rt::InputScript::parse_time(tmo, span) || (got == 3 && std::strcmp(quit, "quit") != 0)) {
                std::fprintf(stderr, "control: usage: waitlog REGEX TIMEOUT [quit]\n");
                continue;
              }
              std::regex re;
              try {
                re.assign(rx);
              } catch (const std::regex_error& e) {
                std::fprintf(stderr, "control: bad regular expression %s: %s\n", rx, e.what());
                continue;
              }
              const std::uint64_t until = kernel.now_ns() + static_cast<std::uint64_t>(span * 1e9);
              std::string hit;
              const bool ok = ps2rt::guest_log().wait(re, log_cursor, [&] { return helpers.finished || kernel.now_ns() >= until; }, hit);
              if (ok) {
                std::fprintf(stderr, "control: waitlog %s: matched at %.3f s of the program's time: %s\n", rx, static_cast<double>(kernel.now_ns()) * 1e-9, hit.c_str());
              } else {
                // the program ended (its own exit, or a stop on code it cannot run) before the line came, or the time was up
                if (helpers.finished) std::this_thread::sleep_for(std::chrono::milliseconds(300));  // let the main thread print why
                std::fprintf(stderr, "control: waitlog %s: %s (now %.3f s of the program's time)\n", rx, helpers.finished ? "the program ended first" : "no match in the time given", static_cast<double>(kernel.now_ns()) * 1e-9);
                if (got == 3 || helpers.finished) {
                  std::fflush(stdout);
                  std::fflush(stderr);
                  std::_Exit(4);
                }
              }
            } else if (n >= 2 && std::strcmp(cmd, "play") == 0) {
              std::string path = line;
              path.erase(0, path.find_first_not_of(" \t") + 4);
              path.erase(0, path.find_first_not_of(" \t"));
              while (!path.empty() && (path.back() == '\n' || path.back() == '\r' || path.back() == ' ')) path.pop_back();
              std::ifstream in(path);
              std::stringstream text;
              text << in.rdbuf();
              auto sc = std::make_shared<ps2rt::InputScript>();
              std::string err;
              if (!in || !sc->parse(text.str(), err)) {
                std::fprintf(stderr, "control: play %s: %s\n", path.c_str(), in ? err.c_str() : "cannot read it");
                continue;
              }
              schedule_script(sc, kernel.now_ns(), play_gen.load());
              std::fprintf(stderr, "control: play %s from %.3f s of the program's time\n", path.c_str(), static_cast<double>(kernel.now_ns()) * 1e-9);
            } else if (std::strcmp(cmd, "clear") == 0) {
              ++play_gen;
              ps2rt::PadInput& pi = iop.pad_input();
              pi.buttons = 0xFFFF;
              pi.left_x = pi.left_y = pi.right_x = pi.right_y = 0x80;
              std::fprintf(stderr, "control: clear at %.3f s of the program's time\n", static_cast<double>(kernel.now_ns()) * 1e-9);
            } else if (std::strcmp(cmd, "time") == 0) {
              std::fprintf(stderr, "control: time %.3f s of the program's time\n", static_cast<double>(kernel.now_ns()) * 1e-9);
            } else if (n >= 2 && std::strcmp(cmd, "peek") == 0) {
              const std::uint32_t addr = static_cast<std::uint32_t>(std::strtoul(arg, nullptr, 0));
              std::uint32_t v = 0;
              std::memcpy(&v, mem->ptr(addr, 4), 4);
              std::fprintf(stderr, "peek 0x%08x = 0x%08x\n", addr, v);
            } else {
              std::fprintf(stderr, "control: unknown command %s", line);
            }
          }
          std::fclose(in);
          if (std::filesystem::is_regular_file(control_path)) return;  // a file is one run of commands; a FIFO is read again for the next writer
        }
      }).detach();
    }
    for (const auto& press : presses) {
      if (!script.add_press(press.button, press.at, press.hold)) throw std::runtime_error("--press: unknown button " + press.button);
    }
    if (!script.empty()) schedule_script(std::make_shared<ps2rt::InputScript>(script), 0, kNeverCleared);
    for (const auto& d : vram_dumps) {
      kernel.at(to_ns(d.at), [&, d] {
        gif.flush();
        std::vector<std::uint32_t> px;
        gs.read_image(d.psm, d.bp, d.bw, d.x, d.y, d.w, d.h, px);
        if (ps2rt::write_png(d.path, static_cast<int>(d.w), static_cast<int>(d.h), px)) std::fprintf(stderr, "%ux%u of the GS memory written to %s\n", d.w, d.h, d.path.c_str());
      });
    }
    const auto write_dump = [&](const MemDump& dump) {  // at a moment of the run
      std::FILE* f = std::fopen(dump.path.c_str(), "wb");
      if (!f) {
        std::fprintf(stderr, "cannot write %s\n", dump.path.c_str());
        return;
      }
      try {
        const std::uint8_t* src = dump.iop ? iop.ram(dump.addr, dump.bytes) : mem->ptr(dump.addr, dump.bytes);
        if (!src) throw std::runtime_error("outside IOP memory");
        std::fwrite(src, 1, dump.bytes, f);
        std::fprintf(stderr, "%u bytes at 0x%08x written to %s\n", dump.bytes, dump.addr, dump.path.c_str());
      } catch (const std::exception& e) {
        std::fprintf(stderr, "cannot read 0x%08x+%u: %s\n", dump.addr, dump.bytes, e.what());
      }
      std::fclose(f);
    };
    for (const auto& dump : dumps) {
      if (dump.at < 0) continue;
      kernel.at(to_ns(dump.at), [write_dump, dump] { write_dump(dump); });
    }
    dump_at_stop = [m = mem.get(), &dumps] {  // main memory outlives the machine; the IOP does not
      for (const auto& dump : dumps) {
        if (dump.at >= 0) continue;
        if (std::FILE* f = std::fopen(dump.path.c_str(), "wb")) {
          std::fwrite(m->ptr(dump.addr, dump.bytes), 1, dump.bytes, f);
          std::fclose(f);
          std::fprintf(stderr, "%u bytes at 0x%08x written to %s\n", dump.bytes, dump.addr, dump.path.c_str());
        } else {
          std::fprintf(stderr, "cannot write %s\n", dump.path.c_str());
        }
      }
    };
    for (const auto& shot : shots) {
      const double shot_at = shot.first;
      const std::string shot_path = shot.second;
      kernel.at(to_ns(shot_at), [&, shot_at, shot_path] {
        gif.flush();
        std::fprintf(stderr, "GS: PMODE %016llx DISPFB1 %016llx DISPLAY1 %016llx DISPFB2 %016llx DISPLAY2 %016llx BGCOLOR %016llx\n",
                     static_cast<unsigned long long>(gs.priv_read(0x00)), static_cast<unsigned long long>(gs.priv_read(0x70)),
                     static_cast<unsigned long long>(gs.priv_read(0x80)), static_cast<unsigned long long>(gs.priv_read(0x90)),
                     static_cast<unsigned long long>(gs.priv_read(0xA0)), static_cast<unsigned long long>(gs.priv_read(0xE0)));
        {
          std::size_t nz = 0;
          const std::uint8_t* v = gs.vram_view();
          for (std::size_t i = 0; i < ps2rt::Gs::kVramSize; ++i) nz += v[i] != 0;
          std::fprintf(stderr, "GS: %zu of %zu bytes of VRAM are not zero\n%s", nz, ps2rt::Gs::kVramSize, gs.stats().c_str());
          std::vector<std::uint32_t> raw(1024 * 1024);
          std::memcpy(raw.data(), v, ps2rt::Gs::kVramSize);
          for (auto& p : raw) p |= 0xFF000000u;
          ps2rt::write_png(shot_path + ".vram.png", 1024, 1024, raw);
        }
        ps2rt::Gs::Frame f;
        if (gs.read_frame(f) && ps2rt::write_png(shot_path, f.width, f.height, f.rgba)) std::fprintf(stderr, "screenshot %dx%d written to %s\n", f.width, f.height, shot_path.c_str());
        else std::fprintf(stderr, "no picture to save at %.1f s\n", shot_at);
      });
    }
    for (const auto& cp : gs_captures) kernel.at(to_ns(cp.at), [&, cp] {
      gif.flush();
      std::fprintf(stderr, "[capture] GS ops from %.3f s to %s: %s\n", cp.at, cp.path.c_str(), gs.start_capture(cp.path, cp.count) ? "started" : "cannot create the file");
    });
    for (const auto& cp : vu1_captures) kernel.at(to_ns(cp.at), [&, cp] {
      std::fprintf(stderr, "[capture] VU1 runs from %.3f s to %s: %s\n", cp.at, cp.path.c_str(), vif1.start_capture(cp.path, cp.count) ? "started" : "cannot create the file");
    });
    for (const double at : compare_at) {
      kernel.at(to_ns(at), [&, at] {
        gif.flush();
        std::fprintf(stderr, "[gs-compare] %.3f s:\n%s", at, gs.compare_shadow().c_str());
      });
    }
    for (const double at : hashes) {
      kernel.at(to_ns(at), [&, at] {
        gif.flush();
        std::uint64_t ram = 14695981039346656037ull, vram = ram;
        ram = fnv(ram, mem->ram(), ps2rt::Memory::kRamSize);
        vram = fnv(vram, gs.vram_view(), ps2rt::Gs::kVramSize);
        std::fprintf(stderr, "[hash] %.3f s (guest clock %.6f s): ram %016llx gs %016llx\n", at, static_cast<double>(kernel.now_ns()) * 1e-9,
                     static_cast<unsigned long long>(ram), static_cast<unsigned long long>(vram));
      });
    }
    if (stop_at > 0) {
      kernel.at(to_ns(stop_at), [&] {
        std::fprintf(stderr, "stopped at %.3f s of the program's time:\n%s", stop_at, kernel.describe_threads().c_str());
        speed_summary();
        gif.flush();
        std::fputs(gs.stats().c_str(), stderr);
        if (gs_compare) std::fprintf(stderr, "[gs-compare] at the end:\n%s", gs.compare_shadow().c_str());
        dump_trace();
        stats();
        std::fputs(hardware.stats().c_str(), stderr);
        std::fputs(iop.describe().c_str(), stderr);
        dump_peeks();
        std::fflush(stderr);
        std::_Exit(0);
      });
    }
    const std::uint32_t entry = elf.entry();
    const auto program = [entry](ps2rt::Cpu& c) { ps2rt::call(c, entry); };
#ifdef PS2RT_SDL
    if (window) {  // the machine runs on its own thread, the main thread shows the picture and reads the controller
      std::atomic<bool> stop{false};
      std::exception_ptr failure;
      std::thread machine([&] {
        try {
          kernel.run(program);
        } catch (...) {
          failure = std::current_exception();
        }
        stop = true;
      });
      if (window->run(stop)) {  // the window was closed
        speed_summary();
        std::fflush(stderr);
        std::_Exit(0);
      }
      machine.join();
      if (failure) std::rethrow_exception(failure);
    } else {
      kernel.run(program);
    }
#else
    (void)headless;
    (void)fullscreen;
    (void)scale;
    kernel.run(program);
#endif
    speed_summary();
    std::printf("program ended, exit code %d\n", kernel.exit_code());
    if (dump_at_stop) dump_at_stop();
    dump_peeks();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "stopped: %s\n", e.what());
    dump_trace();
    if (dump_at_stop) dump_at_stop();
    dump_peeks();
    status = 1;
  }
  stats();
  return status;
}
)MAIN";

std::string main_text(const GenOptions& o) {
  std::string t = kMainTemplate;
  for (std::size_t at = t.find("@NS@"); at != std::string::npos; at = t.find("@NS@", at + o.ns.size())) t.replace(at, 4, o.ns);
  return t;
}

std::string cmake_text(const GenOptions& o, const std::vector<std::string>& sources) {
  std::ostringstream c;
  c << "# Generated by ps2-gen. Link `" << o.ns << "_recomp` into the program that runs the recompiled game.\n"
    << "add_library(" << o.ns << "_recomp STATIC\n";
  for (const auto& s : sources) c << "  ${CMAKE_CURRENT_LIST_DIR}/" << s << "\n";
  for (const auto& s : o.overlay_sources) c << "  ${CMAKE_CURRENT_LIST_DIR}/" << s << "\n";
  c << ")\ntarget_include_directories(" << o.ns << "_recomp PUBLIC ${CMAKE_CURRENT_LIST_DIR})\ntarget_link_libraries(" << o.ns
    << "_recomp PUBLIC ps2rt)\nif(MSVC)\n  target_compile_options(" << o.ns << "_recomp PRIVATE /bigobj /MP)\nendif()\n"
    << "if(TARGET ps2recomp)\n  add_executable(" << o.ns << "_run ${CMAKE_CURRENT_LIST_DIR}/" << o.ns << "_main.cpp)\n  target_link_libraries(" << o.ns
    << "_run PRIVATE " << o.ns << "_recomp ps2recomp)\n  if(COMMAND ps2rt_utf8_manifest)\n    ps2rt_utf8_manifest(" << o.ns << "_run)\n  endif()\n  if(TARGET ps2rt_sdl)\n    target_link_libraries(" << o.ns << "_run PRIVATE ps2rt_sdl)\n    target_compile_definitions(" << o.ns
    << "_run PRIVATE PS2RT_SDL=1)\n  endif()\nendif()\n";
  return c.str();
}

}  // namespace

std::vector<GenFile> generate(const Elf& elf, const Analysis& analysis, const GenOptions& options, GenStats* stats_out) {
  GenStats stats;
  Generator g(elf, analysis, stats, options.store_pc);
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
    f.text = "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by ps2-gen: do not edit, do not commit, do not distribute.\n#include \"" + options.ns +
             ".hpp\"\n\nusing namespace ps2rt;\n\nnamespace " + options.ns + " {\n\n" + body + "\n}  // namespace " + options.ns + "\n";
    files.push_back(std::move(f));
    sources.push_back(name);
    body.clear();
    body_insns = 0;
  };
  for (std::uint32_t e : entries) {
    const std::uint32_t before = stats.instructions;
    std::string text = g.function(e);
    // MSVC optimises a function of tens of thousands of statements for minutes and gigabytes: keep those unoptimised there.
    if (std::count(text.begin(), text.end(), '\n') > 8000) {
      text = "#ifdef _MSC_VER\n#pragma optimize(\"\", off)\n#endif\n" + text + "#ifdef _MSC_VER\n#pragma optimize(\"\", on)\n#endif\n";
    }
    body += text + "\n";
    ++stats.functions;
    body_insns += stats.instructions - before;
    if (body_insns >= options.instructions_per_file) flush();
  }
  flush();

  files.push_back({options.ns + ".hpp", header_text(options, entries)});
  files.push_back({options.ns + "_table.cpp", table_text(options, entries)});
  sources.push_back(options.ns + "_table.cpp");
  if (!options.overlay_size) {
    files.push_back({options.ns + "_main.cpp", main_text(options)});
    files.push_back({"CMakeLists.txt", cmake_text(options, sources)});
  }
  if (stats_out) *stats_out = stats;
  return files;
}

}  // namespace ps2recomp

namespace ps2recomp {

NameTable read_name_table(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw Error("cannot read " + path);
  NameTable out;
  std::string line;
  while (std::getline(in, line)) {
    if (const auto hash = line.find('#'); hash != std::string::npos) line.resize(hash);
    std::vector<std::string> col;
    std::size_t pos = 0;
    while (pos <= line.size()) {
      const auto tab = line.find('\t', pos);
      col.push_back(line.substr(pos, tab == std::string::npos ? std::string::npos : tab - pos));
      if (tab == std::string::npos) break;
      pos = tab + 1;
    }
    if (col.size() < 2 || col[1].empty()) continue;
    char* end = nullptr;
    std::string a = col[0], overlay;
    if (const auto colon = a.find(':'); colon != std::string::npos) {
      overlay = a.substr(0, colon);
      a = a.substr(colon + 1);
    }
    const unsigned long v = std::strtoul(a.c_str(), &end, 16);
    if (a.empty() || *end != '\0') continue;
    std::string name;
    for (char ch : col[1])
      if (ch != '\r' && ch != '\n') name += ch;  // a name is one line of a comment
    (overlay.empty() ? out.program : out.overlays[overlay])[static_cast<std::uint32_t>(v)] = name;
  }
  return out;
}

std::string name_comment(const GenOptions& o, std::uint32_t entry) {
  const auto it = o.names.find(entry);
  return it == o.names.end() ? std::string() : "// " + it->second + "\n";
}

}  // namespace ps2recomp
