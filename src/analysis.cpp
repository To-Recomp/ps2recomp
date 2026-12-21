// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/analysis.hpp"

#include <algorithm>
#include <deque>
#include <string>
#include <utility>

#include "ps2recomp/allegrex.hpp"
#include "ps2recomp/r3000.hpp"

namespace ps2recomp {

using r5900::Flow;
using r5900::Insn;

namespace {

constexpr unsigned kPrologueWindow = 6;

struct Ctx {
  const Elf& elf;
  Analysis& out;
  Isa isa;
  std::uint32_t lo, hi;
  std::vector<std::uint32_t> owner;  // per word: entry of the owning function, 0 = unreached
  std::deque<std::uint32_t> queue;
  std::vector<std::uint32_t> touched;  // words owned by the walk in progress
  std::vector<std::uint32_t> walk_invalid;
  void note_invalid(std::uint32_t a) {
    if (out.invalid_at.insert(a).second) walk_invalid.push_back(a);
  }

  Insn decode(std::uint32_t w, std::uint32_t pc) const { switch (isa) {
      case Isa::R3000: return r3000::decode(w, pc);
      case Isa::Allegrex: return allegrex::decode(w, pc);
      default: return r5900::decode(w, pc);
    }
  }

  bool in_code(std::uint32_t a) const { return a >= lo && a + 4 <= hi && (a & 3) == 0; }
  std::uint32_t& own(std::uint32_t a) { return owner[(a - lo) >> 2]; }

  bool fetch(std::uint32_t a, Insn& i) const {
    std::uint32_t w;
    if (!elf.word(a, w)) return false;
    i = decode(w, a);
    return true;
  }

  bool looks_like_function(std::uint32_t a) const {
    if (!in_code(a)) return false;
    std::uint32_t first;
    if (!elf.word(a, first) || first == 0) return false;  // padding is not a function start
    for (unsigned k = 0; k < kPrologueWindow; ++k) {
      Insn i;
      if (!fetch(a + 4 * k, i) || !i.valid()) return false;
      if ((std::string(i.name) == "addiu" || std::string(i.name) == "daddiu") && i.rt() == 29 && i.rs() == 29 &&
          i.simm() < 0) {
        return true;
      }
      if (i.flow != Flow::Next) return false;  // a leaf that branches first is not recognised
    }
    return false;
  }

  // A frameless function that only a pointer reaches: it starts right after a `jr ra` and its delay slot or after alignment
  // padding, and its first instruction is valid. Whether the rest decodes is checked when it is walked (see walk()).
  // A function ends with a `jr ra` or an unconditional `j` (a tail call) and its delay slot.
  static bool ends_function(std::uint32_t w) { return w == 0x03e00008u || (w >> 26) == 2; }

  bool is_boundary(std::uint32_t a) const {
    std::uint32_t prev, ret;
    return a >= lo + 8 && elf.word(a - 4, prev) && elf.word(a - 8, ret) && (prev == 0 || ends_function(ret));
  }

  // Leaf routines of the math and graphics libraries run to a few hundred instructions (vector and matrix code unrolled).
  static constexpr std::uint32_t kLeafWindow = 1024;

  bool looks_like_leaf(std::uint32_t a) {
    if (!in_code(a) || a < lo + 8) return false;
    std::uint32_t first, prev, ret;
    if (!elf.word(a, first) || first == 0 || !elf.word(a - 4, prev) || !elf.word(a - 8, ret)) return false;
    if (prev != 0 && !ends_function(ret)) return false;  // after alignment padding, or right after a return and its delay slot
    // Straight ahead, nothing but valid instructions that no function owns until a `jr ra`: data seldom does that.
    for (std::uint32_t p = a; p < a + 4 * kLeafWindow && in_code(p); p += 4) {
      Insn i;
      if (own(p) != 0 || !fetch(p, i) || !i.valid()) return false;
      const std::string n = i.name;
      if (n == "eret" || n == "break") return false;
      if (n == "jr" || n == "j") return true;  // a return or a tail jump ends it
    }
    return false;
  }

  void add_seed(std::uint32_t a, Origin o) {
    if (!in_code(a) || out.functions.count(a)) return;
    Function f;
    f.entry = a;
    out.functions.emplace(a, f);
    out.origins.emplace(a, o);
    queue.push_back(a);
  }

  // Jump table feeding `jr` at index `at` of a straight-line window: lw rJ,lo(rA) with rA built by lui.
  bool resolve_jump_table(std::uint32_t pc, const Insn& jr, std::vector<std::uint32_t>& targets) {
    const unsigned reg = jr.rs();
    int lw_at = -1;
    std::uint32_t base_reg = 0;
    std::int32_t off = 0;
    for (int k = 1; k <= 12; ++k) {
      Insn i;
      if (!fetch(pc - 4 * k, i) || !i.valid()) break;
      if (i.flow != Flow::Next) break;
      if (std::string(i.name) == "lw" && i.rt() == reg) {
        lw_at = k;
        base_reg = i.rs();
        off = i.simm();
        break;
      }
    }
    if (lw_at < 0) return false;
    // Walk back through the address computation: lui + addiu + addu (the index is the other addend).
    std::set<unsigned> want{base_reg};
    std::int64_t hi_part = 0, lo_part = off;
    bool have_hi = false;
    unsigned bound = 0;
    for (int k = lw_at + 1; k <= lw_at + 20; ++k) {
      Insn i;
      if (!fetch(pc - 4 * k, i) || !i.valid()) break;
      if (i.flow != Flow::Next && i.flow != Flow::Branch) break;
      const std::string n = i.name;
      if ((n == "sltiu" || n == "slti") && i.simm() > 0 && i.simm() <= 512 && bound == 0) bound = static_cast<unsigned>(i.simm());
      if (have_hi) continue;
      if (n == "lui" && want.count(i.rt())) {
        hi_part = std::int64_t(i.uimm()) << 16;
        have_hi = true;
      } else if ((n == "addiu" || n == "daddiu") && want.count(i.rt())) {
        lo_part += i.simm();
        want.erase(i.rt());
        want.insert(i.rs());
      } else if ((n == "addu" || n == "daddu") && want.count(i.rd())) {
        want.erase(i.rd());
        want.insert(i.rs());
        want.insert(i.rt());
      }
    }
    if (!have_hi) return false;
    const std::int64_t off_total = lo_part;
    const std::uint32_t table = static_cast<std::uint32_t>(hi_part + off_total);
    const unsigned limit = bound ? bound : 128;
    for (unsigned n = 0; n < limit; ++n) {
      std::uint32_t t;
      if (!elf.word(table + 4 * n, t) || !in_code(t)) {
        if (bound) return false;
        break;
      }
      targets.push_back(t);
    }
    return bound ? !targets.empty() : targets.size() >= 3;
  }

  void walk(std::uint32_t entry) {
    touched.clear();
    walk_invalid.clear();
    Function& f = out.functions.at(entry);
    std::deque<std::uint32_t> work{entry};
    std::uint32_t max_end = entry;
    while (!work.empty()) {
      std::uint32_t pc = work.front();
      work.pop_front();
      for (;;) {
        if (!in_code(pc)) break;
        std::uint32_t& o = own(pc);
        if (o != 0) break;  // owned already (by this function: loop; by another: merge or tail call)
        Insn i;
        if (!fetch(pc, i)) break;
        if (!i.valid()) {
          note_invalid(pc);
          break;
        }
        o = entry;
        touched.push_back(pc);
        ++f.instructions;
        max_end = std::max(max_end, pc + 4);
        if (!i.has_delay_slot()) {
          if (i.falls_through()) {
            pc += 4;
            continue;
          }
          break;  // eret
        }
        // delay slot
        Insn d;
        if (in_code(pc + 4) && fetch(pc + 4, d)) {
          if (d.valid() && own(pc + 4) == 0) {
            own(pc + 4) = entry;
            touched.push_back(pc + 4);
            ++f.instructions;
          } else if (!d.valid()) {
            note_invalid(pc + 4);
          }
          max_end = std::max(max_end, pc + 8);
        }
        switch (i.flow) {
          case Flow::Branch:
          case Flow::BranchLikely:
            if (in_code(i.target)) work.push_back(i.target);
            pc += 8;
            continue;
          case Flow::Call:
            f.calls.push_back(i.target);
            add_seed(i.target, Origin::DirectCall);
            pc += 8;
            continue;
          case Flow::CallReg:
            ++f.indirect_calls;
            pc += 8;
            continue;
          case Flow::Jump:
            if (in_code(i.target)) {
              // A jump into the middle of the same function is a branch; to another entry it is a tail call.
              if (out.functions.count(i.target) && i.target != entry) {
                f.tail_targets.push_back(i.target);
              } else if (i.target < entry || (i.target > max_end && is_boundary(i.target) && own(i.target) == 0)) {
                // Code runs upwards from an entry: a jump below it leaves for another function, and so does one that lands past
                // everything seen so far on the start of a run (after a return or padding).
                add_seed(i.target, Origin::DirectCall);
                f.tail_targets.push_back(i.target);
              } else {
                work.push_back(i.target);
              }
            }
            break;
          case Flow::JumpReg: {
            std::vector<std::uint32_t> t;
            if (resolve_jump_table(pc, i, t)) {
              ++f.jump_tables;
              for (std::uint32_t x : t) work.push_back(x);
              f.table_targets[pc] = std::move(t);
            } else {
              ++f.indirect_jumps;
            }
            break;
          }
          default: break;  // Return
        }
        break;
      }
    }
    f.end = max_end;
    if ((out.origins.at(entry) == Origin::Sweep || out.origins.at(entry) == Origin::Leaf) && !walk_invalid.empty()) {
      // The guess ran into data: take it back.
      for (std::uint32_t a : touched) own(a) = 0;
      for (std::uint32_t a : walk_invalid) out.invalid_at.erase(a);
      out.functions.erase(entry);
      out.origins.erase(entry);
      rejected.insert(entry);
    }
  }
  std::set<std::uint32_t> rejected;
};

}  // namespace

Analysis analyze(const Elf& elf, const AnalysisOptions& options) {
  Analysis out;
  Ctx c{elf, out, options.isa, 0, 0, {}, {}, {}, {}, {}};
  if (!elf.code_range(c.lo, c.hi)) return out;
  out.code_lo = c.lo;
  out.code_hi = c.hi;
  c.owner.assign((c.hi - c.lo) >> 2, 0);
  c.add_seed(elf.entry(), Origin::EntryPoint);
  for (std::uint32_t a : options.extra_entries) {
    if ((a & 3) == 0) c.add_seed(a, Origin::DirectCall);
  }

  auto drain = [&] {
    while (!c.queue.empty()) {
      const std::uint32_t e = c.queue.front();
      c.queue.pop_front();
      c.walk(e);
    }
  };
  drain();

  // Code ends where the code reached by calls from the entry point ends: past it, what looks like a
  // function is data that happens to decode.
  std::uint32_t reliable_hi = 0;
  for (const auto& [e, f] : out.functions) reliable_hi = std::max(reliable_hi, f.end);
  const std::uint32_t scan_hi = c.hi;  // data tables can lie anywhere in the file-backed bytes
  if (!options.whole_code_range) {
    // Code that only a table of function pointers reaches can lie past that point (static constructors, ctor/dtor lists): a run of
    // consecutive words that all point at function-looking code there is not an accident. The whole code range is open for these
    // seeds and for what they reach; the limit goes back to the end of what was found.
    constexpr unsigned kMinRun = 8;
    c.hi = scan_hi;
    std::vector<std::uint32_t> run, seeds;
    auto flush = [&] {
      if (run.size() >= kMinRun) seeds.insert(seeds.end(), run.begin(), run.end());
      run.clear();
    };
    for (std::uint32_t a = c.lo; a + 4 <= scan_hi; a += 4) {
      std::uint32_t w;
      if (c.own(a) == 0 && elf.word(a, w) && w >= reliable_hi && w < scan_hi && (w & 3) == 0 && c.own(w) == 0 && (c.looks_like_function(w) || c.looks_like_leaf(w))) {
        run.push_back(w);
      } else {
        flush();
      }
    }
    flush();
    for (std::uint32_t w : seeds) c.add_seed(w, c.looks_like_function(w) ? Origin::DataPointer : Origin::Leaf);
    drain();
    c.hi = std::min(scan_hi, reliable_hi);
  }

  // Guessed seeds, to a fixpoint: constants and data words that point at a function-looking address.
  for (int round = 0; round < 8; ++round) {
    std::set<std::uint32_t> guess_code, guess_data;
    for (std::uint32_t a = c.lo; a + 4 <= scan_hi; a += 4) {
      std::uint32_t w;
      if (!elf.word(a, w)) continue;
      if (c.own(a) == 0) {
        if (w >= c.lo && w < c.hi && (w & 3) == 0 && !out.functions.count(w) && (c.looks_like_function(w) || c.looks_like_leaf(w)) && c.own(w) == 0) {
          guess_data.insert(w);
        }
        continue;
      }
      const Insn i = c.decode(w, a);
      if (!i.valid() || std::string(i.name) != "lui") continue;
      for (unsigned k = 1; k <= 4; ++k) {
        std::uint32_t w2;
        if (!elf.word(a + 4 * k, w2)) break;
        const Insn j = c.decode(w2, a + 4 * k);
        if (!j.valid()) break;
        const std::string n = j.name;
        if ((n == "addiu" || n == "ori") && j.rs() == i.rt()) {
          const std::uint32_t v = (i.uimm() << 16) + (n == "ori" ? j.uimm() : static_cast<std::uint32_t>(j.simm()));
          if ((v & 3) == 0 && !out.functions.count(v) && (c.looks_like_function(v) || c.looks_like_leaf(v)) && c.own(v) == 0) guess_code.insert(v);
          break;
        }
      }
    }
    if (guess_code.empty() && guess_data.empty()) break;
    for (std::uint32_t a : guess_code) c.add_seed(a, c.looks_like_function(a) ? Origin::CodePointer : Origin::Leaf);
    for (std::uint32_t a : guess_data) c.add_seed(a, c.looks_like_function(a) ? Origin::DataPointer : Origin::Leaf);
    drain();
  }

  // Sweep: unreached prologues inside the span of what was found.
  if (!out.functions.empty()) {
    std::uint32_t span_lo = out.functions.begin()->first;
    std::uint32_t span_hi = 0;
    for (const auto& [e, f] : out.functions) span_hi = std::max(span_hi, f.end);
    if (options.whole_code_range) {
      span_lo = c.lo;
      span_hi = c.hi;
    }
    for (int round = 0; round < 4; ++round) {
      unsigned added = 0;
      for (std::uint32_t a = span_lo; a < span_hi; a += 4) {
        if (c.own(a) != 0 || out.functions.count(a) || c.rejected.count(a) || !(c.looks_like_function(a) || c.looks_like_leaf(a))) continue;
        // Only at the start of a run: the word before is padding or the end of something reached.
        std::uint32_t prev = 1;
        if (a >= c.lo + 4) elf.word(a - 4, prev);
        const bool boundary = prev == 0 || c.own(a - 4) != 0;
        if (!boundary) continue;
        const std::size_t n = out.functions.size();
        c.add_seed(a, Origin::Sweep);
        drain();
        added += out.functions.size() > n;
      }
      if (!added) break;
    }
  }
  for (std::uint32_t o : c.owner) out.reached_words += o != 0;
  out.owner = std::move(c.owner);
  out.invalid_words = static_cast<std::uint32_t>(out.invalid_at.size());
  return out;
}

}  // namespace ps2recomp
