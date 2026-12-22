// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/codegen_a64.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <deque>
#include <map>
#include <set>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

#include "ps2recomp/a64.hpp"

namespace ps2recomp::a64 {

namespace {

std::string fmt(const char* f, ...) {
  char buf[1024];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof buf, f, ap);
  va_end(ap);
  return buf;
}

std::string fname(std::uint32_t a) { return fmt("f_%08x", a); }
std::string lbl(std::uint32_t a) { return fmt("L_%08x", a); }

// Imports that never return: the code after a call of one is not part of the function.
bool noreturn_import(const std::string& n) {
  static const char* k[] = {"abort", "exit", "_Exit", "__cxa_pure_virtual", "_ZNSt3__122__libcpp_verbose_abortEPKcz", "_ZN2nn4diag6detail9AbortImplEPKNS_6ResultE",
                            "_ZNSt3__120__throw_system_errorEiPKc", "pthread_exit", "__stack_chk_fail"};
  for (const char* s : k)
    if (n == s) return true;
  return false;
}

// The general register an instruction writes, or -1 (pairs write two: the second is reported by gpr_dest2).
int gpr_dest(const Insn& i) {
  switch (i.op) {
    case Op::Adr: case Op::Adrp: case Op::Movz: case Op::Movn: case Op::Movk: case Op::AddSubImm: case Op::AddSubShift: case Op::AddSubExt:
    case Op::AddSubCarry: case Op::LogicImm: case Op::LogicShift: case Op::Bitfield: case Op::Extr: case Op::ShiftVar: case Op::Madd: case Op::MaddL:
    case Op::MulH: case Op::Div: case Op::CondSel: case Op::Clz: case Op::Cls: case Op::Rbit: case Op::Rev: case Op::Crc32: case Op::FMovToGen:
    case Op::FpToInt:
      return i.rd == 31 ? -1 : i.rd;
    case Op::LoadStore: case Op::LoadLit: return (i.load || i.op == Op::LoadLit) && !i.fp ? (i.rd == 31 ? -1 : i.rd) : -1;
    case Op::LoadStorePair: return i.load && !i.fp ? (i.rd == 31 ? -1 : i.rd) : -1;
    case Op::LoadStoreEx: return i.aux == 2 || i.aux == 3 ? (i.ra == 31 ? -1 : i.ra) : (i.load ? (i.rd == 31 ? -1 : i.rd) : -1);
    default: return -1;
  }
}
int gpr_dest2(const Insn& i) { return i.op == Op::LoadStorePair && i.load && !i.fp && i.ra != 31 ? i.ra : -1; }
bool writes(const Insn& i, unsigned r) { return gpr_dest(i) == static_cast<int>(r) || gpr_dest2(i) == static_cast<int>(r) || ((i.op == Op::LoadStore || i.op == Op::LoadStorePair) && i.mode >= 1 && i.mode <= 2 && i.rn == r); }

struct Func {
  std::uint32_t entry = 0;
  std::vector<std::uint32_t> addrs;                    // sorted
  std::set<std::uint32_t> labels;                      // branch targets inside the function
  std::set<std::uint32_t> dispatch;                    // targets of the register jumps of the function (the dispatcher's cases)
  bool uses_dispatch = false;
};

struct Gen {
  const Nro& n;
  const GenOptions& opt;
  std::uint32_t text;
  std::map<std::uint32_t, std::string> sym_name;
  std::map<std::uint32_t, std::uint32_t> sym_size;
  std::set<std::uint32_t> entries;
  std::map<std::uint32_t, std::uint32_t> thunk;  // PLT stub offset -> index of the imported symbol
  std::map<std::uint64_t, std::int64_t> rel_at;
  std::map<std::uint32_t, Func> funcs;
  std::vector<bool> noret;  // per symbol index
  GenStats* st;
  std::uint32_t jump_tables = 0, unresolved_jumps = 0;

  Gen(const Nro& nro, const GenOptions& o, GenStats* s) : n(nro), opt(o), text(nro.text_size), st(s) {}

  Insn at(std::uint32_t a) const { return decode(n.u32(a)); }
  bool in_text(std::uint64_t a) const { return a + 4 <= text; }

  void find_thunks() {
    std::map<std::uint64_t, std::uint32_t> slot_sym;
    for (const auto& r : n.relocs)
      if (r.kind == NroReloc::JumpSlot) slot_sym[r.offset] = r.symbol;
    for (std::uint32_t a = 0; a + 16 <= text; a += 4) {
      const Insn p = at(a);
      if (p.op != Op::Adrp || p.rd != 16) continue;
      const Insn l = at(a + 4), ad = at(a + 8), b = at(a + 12);
      if (l.op != Op::LoadStore || !l.load || l.size != 3 || l.fp || l.rn != 16 || l.rd != 17 || l.mode != 0) continue;
      if (ad.op != Op::AddSubImm || ad.sub || ad.s || ad.rd != 16 || ad.rn != 16) continue;
      if (b.op != Op::Br || b.rn != 17) continue;
      const std::uint64_t slot = ((static_cast<std::uint64_t>(a) & ~0xfffull) + static_cast<std::uint64_t>(p.imm)) + static_cast<std::uint64_t>(l.imm);
      auto it = slot_sym.find(slot);
      if (it != slot_sym.end()) thunk[a] = it->second;
    }
  }

  void collect_entries() {
    for (std::size_t k = 0; k < n.symbols.size(); ++k) {
      const NroSymbol& s = n.symbols[k];
      if (s.defined && s.function && s.value < text && (s.value & 3) == 0 && s.size >= 4) {
        entries.insert(static_cast<std::uint32_t>(s.value));
        sym_size[static_cast<std::uint32_t>(s.value)] = std::max(sym_size[static_cast<std::uint32_t>(s.value)], static_cast<std::uint32_t>(s.size));
        if (!sym_name.count(static_cast<std::uint32_t>(s.value))) sym_name[static_cast<std::uint32_t>(s.value)] = s.name;
      }
    }
    for (std::uint32_t a = 0; a + 4 <= text; a += 4) {
      const Insn i = at(a);
      if (i.op == Op::Bl) {
        const std::int64_t t = static_cast<std::int64_t>(a) + i.imm;
        if (t >= 0 && in_text(t) && !thunk.count(static_cast<std::uint32_t>(t))) entries.insert(static_cast<std::uint32_t>(t));
      }
    }
    // static functions whose address the code takes (callbacks): adrp + add / adr leading into the text, outside any sized symbol
    {
      std::map<std::uint32_t, std::uint32_t> extents;  // start -> end of the sized function symbols
      for (const auto& kv : sym_size) extents[kv.first] = kv.first + kv.second;
      auto inside = [&](std::uint32_t t) {
        auto it = extents.upper_bound(t);
        if (it == extents.begin()) return false;
        --it;
        return t > it->first && t < it->second;
      };
      auto candidate = [&](std::int64_t t) {
        if (t <= 0 || !in_text(static_cast<std::uint64_t>(t)) || (t & 3) || inside(static_cast<std::uint32_t>(t)) || thunk.count(static_cast<std::uint32_t>(t))) return;
        const Insn w = at(static_cast<std::uint32_t>(t));
        if (w.op == Op::Invalid || w.op == Op::Udf) return;
        entries.insert(static_cast<std::uint32_t>(t));
      };
      for (std::uint32_t a = 0; a + 4 <= text; a += 4) {
        const Insn i = at(a);
        if (i.op == Op::Adr) candidate(static_cast<std::int64_t>(a) + i.imm);
        if (i.op != Op::Adrp) continue;
        const std::int64_t page = (static_cast<std::int64_t>(a) & ~0xfffll) + i.imm;
        if (page < 0 || page >= static_cast<std::int64_t>(text) + 0x1000) continue;
        for (std::uint32_t k = 4; k <= 24 && a + k + 4 <= text; k += 4) {
          const Insn j = at(a + k);
          if (j.op == Op::AddSubImm && !j.sub && !j.s && j.rn == i.rd) candidate(page + j.imm);
          if (writes(j, i.rd) && !(j.op == Op::AddSubImm && j.rn == i.rd)) break;
        }
      }
    }
    for (const auto& r : n.relocs) {
      if (r.kind == NroReloc::Relative) {
        rel_at[r.offset] = r.addend;
        if (r.addend > 0 && in_text(static_cast<std::uint64_t>(r.addend)) && (r.addend & 3) == 0 && !thunk.count(static_cast<std::uint32_t>(r.addend)))
          entries.insert(static_cast<std::uint32_t>(r.addend));
      } else if (r.kind == NroReloc::Abs64 && r.symbol < n.symbols.size() && n.symbols[r.symbol].defined) {
        const std::int64_t t = static_cast<std::int64_t>(n.symbols[r.symbol].value) + r.addend;
        if (t > 0 && in_text(t) && (t & 3) == 0 && n.symbols[r.symbol].function) entries.insert(static_cast<std::uint32_t>(t));
      }
    }
    for (std::uint64_t f : n.init_array) if (f && in_text(f)) entries.insert(static_cast<std::uint32_t>(f));
    for (std::uint64_t f : n.fini_array) if (f && in_text(f)) entries.insert(static_cast<std::uint32_t>(f));
    if (n.dt_init && in_text(n.dt_init)) entries.insert(static_cast<std::uint32_t>(n.dt_init));
    if (n.dt_fini && in_text(n.dt_fini)) entries.insert(static_cast<std::uint32_t>(n.dt_fini));
    for (const auto& t : thunk) {
      entries.erase(t.first);
      const NroSymbol& s = n.symbols[t.second];
      if (s.defined && s.value < text && (s.value & 3) == 0) entries.insert(static_cast<std::uint32_t>(s.value));
    }
    noret.assign(n.symbols.size(), false);
    for (std::size_t k = 0; k < n.symbols.size(); ++k) noret[k] = noreturn_import(n.symbols[k].name);
  }

  // value of a general register as an image offset when it is built from adr / adrp + add just before `before`
  bool const_of(unsigned reg, std::uint32_t before, std::int64_t& out, int depth = 0) const {
    if (reg == 31 || depth > 4) return false;
    for (int k = 1; k <= 96 && before >= 4u * k; ++k) {
      const std::uint32_t a = before - 4u * k;
      const Insn i = at(a);
      if (!writes(i, reg)) continue;
      if (i.op == Op::Adr) { out = static_cast<std::int64_t>(a) + i.imm; return true; }
      if (i.op == Op::Adrp) { out = (static_cast<std::int64_t>(a) & ~0xfffll) + i.imm; return true; }
      if (i.op == Op::AddSubImm && !i.sub && !i.s) {
        std::int64_t base;
        if (!const_of(i.rn, a, base, depth + 1)) return false;
        out = base + i.imm;
        return true;
      }
      return false;
    }
    return false;
  }

  // The targets of `br xT` at address `a` when it is a jump table the usual compilers emit; empty when not recognised.
  std::vector<std::uint32_t> jump_table(std::uint32_t entry, std::uint32_t a, const Insn& br) const {
    std::vector<std::uint32_t> out;
    const unsigned T = br.rn;
    auto def_of = [&](unsigned reg, std::uint32_t before, std::uint32_t& at_addr, int window) -> Insn {
      for (int k = 1; k <= window && before >= 4u * k; ++k) {
        const std::uint32_t x = before - 4u * k;
        const Insn i = at(x);
        if (writes(i, reg)) { at_addr = x; return i; }
        if (i.op == Op::B || i.op == Op::Ret || i.op == Op::Br) break;  // another block's tail: stop looking
      }
      at_addr = 0;
      return Insn{};
    };
    std::uint32_t da = 0;
    const Insn d = def_of(T, a, da, 24);
    if (!da) return out;
    std::int64_t table = 0;
    unsigned idx_reg = 31, elem_size = 0;  // log2 bytes
    int sgn = 0;
    bool pointers = false;
    std::int64_t base_const = 0;
    unsigned shift_k = 0;
    std::uint32_t load_at = 0;
    if (d.op == Op::LoadStore && d.load && d.size == 3 && d.mode == 3 && !d.fp) {  // ldr xT, [table, xI, lsl #3]: absolute pointers
      if (!const_of(d.rn, da, table)) return out;
      idx_reg = d.rm;
      pointers = true;
      elem_size = 3;
      load_at = da;
    } else if (d.op == Op::AddSubShift && !d.sub && !d.s && d.shift == 0) {  // add xT, xB, xM, lsl #k
      std::uint32_t la = 0;
      const Insn ld = def_of(d.rm, da, la, 16);
      if (!la || ld.op != Op::LoadStore || !ld.load || ld.mode != 3 || ld.fp || ld.size > 2) return out;
      if (!const_of(d.rn, da, base_const)) return out;
      if (!const_of(ld.rn, la, table)) return out;
      idx_reg = ld.rm;
      elem_size = ld.size;
      sgn = ld.sgn;
      shift_k = d.amount;
      load_at = la;
    } else {
      return out;
    }
    // number of entries: from the `cmp xI, #N; b.hi/b.hs default` that guards the switch, else read until an entry is not a plausible target
    unsigned count = 0;
    for (int k = 1; k <= 40 && load_at >= 4u * k; ++k) {
      const std::uint32_t x = load_at - 4u * k;
      const Insn c = at(x);
      if (c.op == Op::AddSubImm && c.sub && c.s && c.rd == 31 && c.rn == idx_reg) {
        for (int j = 1; j <= 6; ++j) {
          const Insn b = at(x + 4u * j);
          if (b.op == Op::BCond) {
            if (b.cond == 8) { count = static_cast<unsigned>(c.imm) + 1; break; }   // hi
            if (b.cond == 2) { count = static_cast<unsigned>(c.imm); break; }       // hs
          }
        }
        if (count) break;
      }
      if (writes(c, idx_reg) && !(c.op == Op::AddSubImm && c.sub && !c.s)) break;  // the index is rebuilt: look no further (a `sub w, w, #k` keeps it)
    }
    const bool bounded = count != 0;
    if (!count) count = 512;
    const std::uint32_t ext = sym_size.count(entry) ? sym_size.at(entry) : 0;
    for (unsigned e = 0; e < count; ++e) {
      std::int64_t t;
      const std::uint64_t at_off = static_cast<std::uint64_t>(table) + (static_cast<std::uint64_t>(e) << elem_size);
      if (at_off + (1u << elem_size) > n.image.size()) break;
      if (pointers) {
        auto it = rel_at.find(at_off);
        if (it == rel_at.end()) break;
        t = it->second;
      } else {
        std::int64_t v = elem_size == 0 ? n.image[at_off] : (elem_size == 1 ? static_cast<std::int64_t>(n.u32(at_off) & 0xffff) : static_cast<std::int64_t>(n.u32(at_off)));
        if (sgn) {
          if (elem_size == 0) v = static_cast<std::int8_t>(v);
          else if (elem_size == 1) v = static_cast<std::int16_t>(v);
          else v = static_cast<std::int32_t>(v);
        }
        t = base_const + (v << shift_k);
      }
      const bool ok = t > 0 && in_text(t) && (t & 3) == 0 && (!ext || (static_cast<std::uint64_t>(t) >= entry && static_cast<std::uint64_t>(t) < static_cast<std::uint64_t>(entry) + ext));
      if (!ok) {
        if (bounded) return {};  // a guarded table must be entirely valid: otherwise the pattern was misread
        break;
      }
      out.push_back(static_cast<std::uint32_t>(t));
    }
    if (out.empty()) return out;
    // dedupe, keep order
    std::vector<std::uint32_t> u;
    std::set<std::uint32_t> seen;
    for (std::uint32_t t : out)
      if (seen.insert(t).second) u.push_back(t);
    return u;
  }

  bool internal(std::uint32_t entry, std::uint32_t t) const {
    if (t == entry) return true;
    auto it = sym_size.find(entry);
    if (it != sym_size.end()) return t >= entry && t < entry + it->second;
    return !entries.count(t) && !thunk.count(t);
  }

  void build(std::uint32_t entry, std::deque<std::uint32_t>& work) {
    Func f;
    f.entry = entry;
    std::set<std::uint32_t> seen;
    std::deque<std::uint32_t> q{entry};
    std::set<std::uint32_t> br_done;
    auto push = [&](std::uint32_t t) {
      if (in_text(t) && !seen.count(t)) q.push_back(t);
    };
    auto target_fn = [&](std::uint32_t t) {  // a branch leaving the function: the callee must exist
      if (!entries.count(t) && !thunk.count(t) && in_text(t)) {
        entries.insert(t);
        work.push_back(t);
      }
    };
    while (!q.empty()) {
      std::uint32_t a = q.front();
      q.pop_front();
      for (;;) {
        if (!in_text(a) || seen.count(a)) break;
        seen.insert(a);
        const Insn i = at(a);
        bool cont = true;
        switch (i.op) {
          case Op::Invalid: case Op::Udf: case Op::Brk: cont = false; break;
          case Op::B: {
            const std::uint32_t t = static_cast<std::uint32_t>(static_cast<std::int64_t>(a) + i.imm);
            if (thunk.count(t) || !internal(entry, t)) target_fn(t);
            else { f.labels.insert(t); push(t); }
            cont = false;
            break;
          }
          case Op::BCond: case Op::Cbz: case Op::Tbz: {
            const std::uint32_t t = static_cast<std::uint32_t>(static_cast<std::int64_t>(a) + i.imm);
            if (thunk.count(t) || !internal(entry, t)) target_fn(t);
            else { f.labels.insert(t); push(t); }
            break;
          }
          case Op::Bl: {
            const std::uint32_t t = static_cast<std::uint32_t>(static_cast<std::int64_t>(a) + i.imm);
            auto th = thunk.find(t);
            if (th != thunk.end() && noret[th->second] && !n.symbols[th->second].defined) cont = false;
            break;
          }
          case Op::Ret: cont = false; break;
          case Op::Br: {
            cont = false;
            if (!br_done.insert(a).second) break;
            const std::vector<std::uint32_t> ts = jump_table(entry, a, i);
            if (ts.empty()) {
              ++unresolved_jumps;
            } else {
              ++jump_tables;
              for (std::uint32_t t : ts) {
                f.dispatch.insert(t);
                f.labels.insert(t);
                push(t);
              }
            }
            f.uses_dispatch = true;
            break;
          }
          case Op::Blr: break;
          default: break;
        }
        if (!cont) break;
        a += 4;
      }
    }
    f.addrs.assign(seen.begin(), seen.end());
    funcs[entry] = std::move(f);
  }

  void analyse() {
    find_thunks();
    collect_entries();
    std::deque<std::uint32_t> work(entries.begin(), entries.end());
    std::set<std::uint32_t> done;
    while (!work.empty()) {
      const std::uint32_t e = work.front();
      work.pop_front();
      if (!done.insert(e).second || !in_text(e)) continue;
      build(e, work);
    }
  }

  // ---- emission ------------------------------------------------------------------------------------------------------------------------

  std::string call_target(std::uint32_t t) const {
    auto th = thunk.find(t);
    if (th != thunk.end()) {
      const NroSymbol& s = n.symbols[th->second];
      if (s.defined && s.value < text) return fname(static_cast<std::uint32_t>(s.value)) + "(c);";  // an interposable symbol the module defines itself
      return fmt("a64rt::import_call(c, %u);", th->second);
    }
    return fname(t) + "(c);";
  }

  std::string cond_expr(unsigned cond) const { return fmt("a64rt::cond(c, %u)", cond); }

  std::string emit_insn(const Func& f, std::uint32_t a, bool& falls) const {
    const std::uint32_t raw = n.u32(a);
    const Insn i = decode(raw);
    falls = true;
    auto tgt = [&](std::int64_t imm) { return static_cast<std::uint32_t>(static_cast<std::int64_t>(a) + imm); };
    auto jump_or_tail = [&](std::uint32_t t, const std::string& guard) -> std::string {
      if (thunk.count(t) || !internal(f.entry, t)) {
        const std::string call = call_target(t) + " return;";
        return guard.empty() ? call : "if (" + guard + ") { " + call + " }";
      }
      const std::string g = "goto " + lbl(t) + ";";
      return guard.empty() ? g : "if (" + guard + ") " + g;
    };
    switch (i.op) {
      case Op::Nop: return std::string();
      case Op::Invalid: falls = false; return fmt("a64rt::bad_code(c, B + 0x%xu, 0x%08xu);", a, raw);
      case Op::Udf: case Op::Brk: falls = false; return fmt("a64rt::trap(c, B + 0x%xu, 0x%08xu);", a, raw);
      case Op::Svc: return fmt("a64rt::trap(c, B + 0x%xu, 0x%08xu);", a, raw);
      case Op::B: falls = false; return jump_or_tail(tgt(i.imm), std::string());
      case Op::BCond: return jump_or_tail(tgt(i.imm), cond_expr(i.cond));
      case Op::Cbz: {
        const std::string r = i.rd == 31 ? "0" : fmt(i.sf ? "c.x[%u]" : "static_cast<a64rt::u32>(c.x[%u])", i.rd);
        return jump_or_tail(tgt(i.imm), r + (i.sub ? " != 0" : " == 0"));
      }
      case Op::Tbz: {
        const std::string r = i.rd == 31 ? "0" : fmt("((c.x[%u] >> %u) & 1)", i.rd, i.aux);
        return jump_or_tail(tgt(i.imm), r + (i.sub ? " != 0" : " == 0"));
      }
      case Op::Bl: {
        const std::uint32_t t = tgt(i.imm);
        std::string s = fmt("c.x[30] = B + 0x%xu; ", a + 4) + call_target(t);
        auto th = thunk.find(t);
        if (th != thunk.end() && noret[th->second] && !n.symbols[th->second].defined) falls = false;
        return s;
      }
      case Op::Blr: return fmt("c.x[30] = B + 0x%xu; a64rt::call_indirect(c, c.x[%u]);", a + 4, i.rn);
      case Op::Ret:
        falls = false;
        if (i.rn == 30) return "return;";
        return fmt("a64rt::call_indirect(c, c.x[%u]); return;", i.rn);
      case Op::Br: {
        falls = false;
        if (i.rn == 30) return "return;";
        return fmt("jt = c.x[%u]; goto L_jump;", i.rn);
      }
      case Op::Movz: {
        std::uint64_t v = static_cast<std::uint64_t>(i.imm) << i.amount;
        if (!i.sf) v &= 0xffffffffull;
        return i.rd == 31 ? std::string() : fmt("c.x[%u] = 0x%llxull;", i.rd, static_cast<unsigned long long>(v));
      }
      case Op::Movn: {
        std::uint64_t v = ~(static_cast<std::uint64_t>(i.imm) << i.amount);
        if (!i.sf) v &= 0xffffffffull;
        return i.rd == 31 ? std::string() : fmt("c.x[%u] = 0x%llxull;", i.rd, static_cast<unsigned long long>(v));
      }
      case Op::Adr: return i.rd == 31 ? std::string() : fmt("c.x[%u] = B + 0x%llxull;", i.rd, static_cast<unsigned long long>(static_cast<std::int64_t>(a) + i.imm));
      case Op::Adrp: return i.rd == 31 ? std::string() : fmt("c.x[%u] = B + 0x%llxull;", i.rd, static_cast<unsigned long long>((static_cast<std::int64_t>(a) & ~0xfffll) + i.imm));
      default: return fmt("a64rt::E<0x%08xu>(c, B + 0x%xu);", raw, a);
    }
  }

  std::string emit_function(const Func& f) {
    std::ostringstream o;
    const std::string comment = [&]() {
      auto it = opt.names.find(f.entry);
      if (it != opt.names.end()) return "  // " + it->second;
      auto s = sym_name.find(f.entry);
      return s != sym_name.end() ? "  // " + s->second : std::string();
    }();
    o << "void " << fname(f.entry) << "(a64rt::Cpu& c) {" << comment << "\n  const a64rt::u64 B = a64rt::g_base; (void)B;\n";
    if (f.uses_dispatch) o << "  a64rt::u64 jt = 0;\n";
    std::set<std::uint32_t> inset(f.addrs.begin(), f.addrs.end());
    for (std::uint32_t a : f.addrs) {
      if (f.labels.count(a)) o << lbl(a) << ":;\n";
      bool falls = true;
      const std::string s = emit_insn(f, a, falls);
      if (!s.empty()) o << "  " << s << "\n";
      if (st) {
        ++st->instructions;
        if (decode(n.u32(a)).op == Op::Invalid) ++st->invalid_words;
      }
      if (falls && !inset.count(a + 4)) {
        o << "  a64rt::fell_off(c, B + " << fmt("0x%xu", a + 4) << ");\n";
        break;
      }
    }
    if (f.uses_dispatch) {
      o << "L_jump:\n  switch (jt - B) {\n";
      for (std::uint32_t t : f.dispatch) o << "    case 0x" << fmt("%xu", t) << ": goto " << lbl(t) << ";\n";
      o << "    default: a64rt::call_indirect(c, jt); return;\n  }\n";
    }
    o << "}\n\n";
    if (st) ++st->functions;
    return o.str();
  }
};

std::string header_text(const GenOptions& o, const std::vector<std::uint32_t>& entries) {
  std::ostringstream h;
  h << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by a64-gen from the player's module. Do not commit or distribute.\n#pragma once\n#include \"a64rt/exec.hpp\"\n#include \"a64rt/runtime.hpp\"\n\nnamespace "
    << o.ns << " {\n";
  for (std::uint32_t e : entries) h << "void " << fname(e) << "(a64rt::Cpu&);\n";
  h << "void register_" << o.ns << "();\n}  // namespace " << o.ns << "\n";
  return h.str();
}

std::string table_text(const GenOptions& o, const Nro& n, const std::vector<std::uint32_t>& entries) {
  std::ostringstream t;
  t << "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by a64-gen. Do not commit or distribute.\n#include \"" << o.ns << ".hpp\"\n\nnamespace " << o.ns
    << " {\nstatic const a64rt::FuncEntry kFuncs[] = {\n";
  for (std::uint32_t e : entries) t << "    {0x" << fmt("%x", e) << "u, &" << fname(e) << "},\n";
  t << "};\n\nvoid register_" << o.ns << "() {\n  a64rt::register_module(kFuncs, sizeof kFuncs / sizeof kFuncs[0], 0x" << fmt("%x", n.text_size) << "u);\n}\n}  // namespace " << o.ns << "\n";
  return t.str();
}

std::string cmake_text(const GenOptions& o, const std::vector<std::string>& sources) {
  std::ostringstream c;
  c << "# Generated by a64-gen: the translation of the player's module. Do not commit or distribute.\ncmake_minimum_required(VERSION 3.20)\nproject(" << o.ns
    << "_recomp CXX)\nset(CMAKE_CXX_STANDARD 17)\nadd_library(" << o.ns << "_recomp STATIC\n";
  for (const auto& s : sources) c << "  " << s << "\n";
  c << ")\ntarget_include_directories(" << o.ns << "_recomp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})\ntarget_link_libraries(" << o.ns << "_recomp PUBLIC a64rt)\n"
    << "if(NOT MSVC)\n  target_compile_options(" << o.ns << "_recomp PRIVATE -O1 -fno-strict-aliasing -w)\nendif()\n";
  return c.str();
}

}  // namespace

std::vector<GenFile> generate(const Nro& module, const GenOptions& options, GenStats* stats) {
  Gen g(module, options, stats);
  g.analyse();
  std::vector<std::uint32_t> entries;
  for (const auto& kv : g.funcs) entries.push_back(kv.first);
  std::vector<GenFile> files;
  std::vector<std::string> sources;
  std::string body;
  std::uint32_t in_file = 0, file_no = 0;
  auto flush = [&]() {
    if (body.empty()) return;
    const std::string name = fmt("%s_%03u.cpp", options.ns.c_str(), file_no++);
    files.push_back({name, "// SPDX-License-Identifier: GPL-3.0-or-later\n// Generated by a64-gen from the player's module. Do not commit or distribute.\n#include \"" + options.ns + ".hpp\"\n\nusing namespace a64rt;\n\nnamespace " + options.ns + " {\n\n" + body +
                                  "}  // namespace " + options.ns + "\n"});
    sources.push_back(name);
    body.clear();
    in_file = 0;
  };
  for (std::uint32_t e : entries) {
    const Func& f = g.funcs.at(e);
    body += g.emit_function(f);
    in_file += static_cast<std::uint32_t>(f.addrs.size());
    if (in_file >= options.instructions_per_file) flush();
  }
  flush();
  files.push_back({options.ns + ".hpp", header_text(options, entries)});
  files.push_back({options.ns + "_table.cpp", table_text(options, module, entries)});
  sources.push_back(options.ns + "_table.cpp");
  files.push_back({"CMakeLists.txt", cmake_text(options, sources)});
  if (stats) {
    stats->indirect_jumps = g.unresolved_jumps;
    stats->tail_calls = g.jump_tables;  // reused: number of jump tables resolved
  }
  return files;
}

}  // namespace ps2recomp::a64
