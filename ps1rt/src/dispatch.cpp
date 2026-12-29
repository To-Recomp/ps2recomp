// SPDX-License-Identifier: GPL-3.0-or-later
// Indirect calls: resident function table, code overlays identified by the hash of the memory they were loaded into, BIOS entry points,
// the interpreter for everything else.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <vector>

#include "ps1rt/dispatch.hpp"
#include "ps1rt/machine.hpp"

namespace ps1rt {

std::vector<StoreRecord>* g_store_trace = nullptr;
std::vector<PcSnapshot>* g_block_trace = nullptr;
extern Machine* g_machine;

namespace {

struct Overlay {
  OverlayDesc desc;
  std::unordered_map<u32, Fn> fns;
};

std::vector<Fn>& table() {
  static std::vector<Fn> t(0x80000, nullptr);  // one slot per word of the 2 MiB of RAM
  return t;
}
std::vector<Overlay>& overlays() {
  static std::vector<Overlay> o;
  return o;
}
std::vector<std::size_t> g_active;  // the overlays whose code is in RAM now (one per slot; several slots can be loaded at once)
u32 g_lo = 0xffffffffu, g_hi = 0;  // union of the overlay windows (offsets in RAM)

void sync_window(Cpu& c) {
  c.ovl_lo = g_lo;
  c.ovl_len = g_hi > g_lo ? g_hi - g_lo : 0;
}

// The game flushes the instruction cache about once a frame, and an overlay is recognised by hashing its code (hundreds of kilobytes for
// all of them). The bytes the overlays' code ranges cover are therefore kept as they were at the last identification: an overlay is hashed
// again only when a byte of one of its ranges differs from the copy, the others keep the verdict they had. A game that writes data into the
// windows (Tales of Phantasia's field does, every frame) then costs the hash of the overlays around the changed bytes, not of all of them.
struct Watched {
  std::vector<CodeRange> ranges;  // merged, sorted: the union of every overlay's code ranges
  std::vector<u8> bytes;          // RAM in those ranges at the last identification (empty: none yet)
};
Watched g_watched;
std::vector<char> g_member;  // per overlay: its code was in RAM at the last identification
constexpr u32 kChunk = 64;

void watch_ranges(Cpu& c) {
  if (!g_watched.ranges.empty()) return;
  std::vector<CodeRange> all;
  for (const Overlay& o : overlays())
    for (std::size_t k = 0; k < o.desc.nranges; ++k)
      if ((o.desc.ranges[k].begin & 0x1fffff) + (o.desc.ranges[k].end - o.desc.ranges[k].begin) <= c.m.ram.size()) all.push_back(o.desc.ranges[k]);
  std::sort(all.begin(), all.end(), [](const CodeRange& a, const CodeRange& b) { return a.begin < b.begin; });
  for (const CodeRange& r : all) {
    if (!g_watched.ranges.empty() && r.begin <= g_watched.ranges.back().end) g_watched.ranges.back().end = std::max(g_watched.ranges.back().end, r.end);
    else g_watched.ranges.push_back(r);
  }
}

bool overlay_hash_matches(const Cpu& c, const OverlayDesc& d) {
  u64 h = 0xcbf29ce484222325ull;
  for (std::size_t k = 0; k < d.nranges; ++k) {
    const u32 lo = d.ranges[k].begin & 0x1fffff, n = d.ranges[k].end - d.ranges[k].begin;
    if (lo + n > c.m.ram.size()) return false;
    for (u32 j = 0; j < n; ++j) h = (h ^ c.m.ram[lo + j]) * 0x100000001b3ull;
  }
  return h == d.hash;
}

void identify(Cpu& c) {
  static const bool trace = std::getenv("PS1RT_TRACE_OVERLAY") != nullptr;  // debugging aid: the overlays recognised in RAM, at every FlushCache or DMA into their window
  // RAM offsets [first, second) that differ from the copy; the copy is brought up to date on the way. `everything`: no copy yet.
  std::vector<std::pair<u32, u32>> changed;
  const bool everything = g_watched.bytes.empty();
  watch_ranges(c);
  if (everything) {
    for (const CodeRange& r : g_watched.ranges) {
      const u32 lo = r.begin & 0x1fffff;
      g_watched.bytes.insert(g_watched.bytes.end(), c.m.ram.begin() + lo, c.m.ram.begin() + lo + (r.end - r.begin));
    }
    g_member.assign(overlays().size(), 0);
  } else {
    std::size_t at = 0;
    for (const CodeRange& r : g_watched.ranges) {
      const u32 lo = r.begin & 0x1fffff, n = r.end - r.begin;
      for (u32 j = 0; j < n; j += kChunk) {
        const u32 m = std::min(kChunk, n - j);
        if (std::memcmp(c.m.ram.data() + lo + j, g_watched.bytes.data() + at + j, m) == 0) continue;
        std::memcpy(g_watched.bytes.data() + at + j, c.m.ram.data() + lo + j, m);
        if (!changed.empty() && changed.back().second == lo + j) changed.back().second = lo + j + m;
        else changed.emplace_back(lo + j, lo + j + m);
      }
      at += n;
    }
    if (changed.empty()) {
      c.ovl_dirty = false;
      return;
    }
  }
  for (std::size_t i = 0; i < overlays().size(); ++i) {
    const OverlayDesc& d = overlays()[i].desc;
    bool touched = everything;
    for (std::size_t k = 0; k < d.nranges && !touched; ++k) {
      const u32 lo = d.ranges[k].begin & 0x1fffff, hi = lo + (d.ranges[k].end - d.ranges[k].begin);
      const auto it = std::upper_bound(changed.begin(), changed.end(), lo, [](u32 v, const std::pair<u32, u32>& e) { return v < e.second; });
      touched = it != changed.end() && it->first < hi;
    }
    if (!touched) continue;
    g_member[i] = overlay_hash_matches(c, d);
    if (trace && g_member[i]) std::fprintf(stderr, "[overlay] %s is in RAM (cycle %llu)\n", d.name, static_cast<unsigned long long>(c.cycles));
  }
  g_active.clear();
  for (std::size_t i = 0; i < g_member.size(); ++i)
    if (g_member[i]) g_active.push_back(i);
  c.ovl_dirty = false;
}

}  // namespace

u64 fnv1a(const u8* data, std::size_t size) {
  u64 h = 0xcbf29ce484222325ull;
  for (std::size_t i = 0; i < size; ++i) h = (h ^ data[i]) * 0x100000001b3ull;
  return h;
}

void register_functions(const FuncEntry* entries, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    const u32 p = entries[i].addr & 0x1fffffffu;
    if (p < 0x200000) table()[p >> 2] = entries[i].fn;
  }
}

void register_overlay(const OverlayDesc& d) {
  Overlay o;
  o.desc = d;
  for (std::size_t i = 0; i < d.count; ++i) o.fns.emplace(d.entries[i].addr, d.entries[i].fn);
  overlays().push_back(std::move(o));
  g_watched = {};
  g_lo = std::min(g_lo, d.base & 0x1fffffu);
  g_hi = std::max(g_hi, (d.base & 0x1fffffu) + d.size);
  if (g_machine) {
    sync_window(g_machine->cpu);
    g_machine->cpu.ovl_dirty = true;
  }
}

void reset_overlay_state(Cpu& c) {
  g_watched = {};
  g_member.clear();
  g_active.clear();
  c.ovl_dirty = true;
}

bool overlay_in_ram(Cpu& c, const char* name) {
  if (c.ovl_dirty) identify(c);
  for (const std::size_t i : g_active)
    if (std::strcmp(overlays()[i].desc.name, name) == 0) return true;
  return false;
}

namespace {

// PS1RT_DIFF_FUNC=0xADDR[,0xADDR...]: a debugging aid for code generator bugs. A call through the dispatcher into one of these resident functions runs
// twice from the same state, once as generated code and once in the interpreter; the registers and main RAM they leave are compared and the
// differences printed. The generated run's state is the one kept.
struct DiffState {
  u32 r[32], hi, lo, cop0[32];
  std::vector<u8> ram, scratch;
};

void diff_save(Cpu& c, DiffState& s) {
  std::memcpy(s.r, c.r, sizeof s.r);
  s.hi = c.hi;
  s.lo = c.lo;
  std::memcpy(s.cop0, c.cop0, sizeof s.cop0);
  s.ram = c.m.ram;
  s.scratch = c.m.scratch;
}

void diff_restore(Cpu& c, const DiffState& s) {
  std::memcpy(c.r, s.r, sizeof s.r);
  c.hi = s.hi;
  c.lo = s.lo;
  std::memcpy(c.cop0, s.cop0, sizeof s.cop0);
  std::memcpy(c.m.ram.data(), s.ram.data(), s.ram.size());
  std::memcpy(c.m.scratch.data(), s.scratch.data(), s.scratch.size());
}

bool diff_requested(u32 addr) {
  static const std::vector<u32> list = [] {
    std::vector<u32> v;
    if (const char* e = std::getenv("PS1RT_DIFF_FUNC")) {
      for (const char* p = e; *p;) {
        char* end = nullptr;
        v.push_back(static_cast<u32>(std::strtoul(p, &end, 0)));
        p = *end == ',' ? end + 1 : end;
        if (end == p - 0 && *end != ',' && *end) break;
      }
    }
    return v;
  }();
  return !list.empty() && std::find(list.begin(), list.end(), addr) != list.end();
}

void diff_run(Cpu& c, u32 addr, Fn native) {
  static int reports = 0;
  DiffState before, native_after;
  diff_save(c, before);
  const u32 a0 = c.r[4], a1 = c.r[5], a2 = c.r[6], a3 = c.r[7], ra = c.r[31];
  if (std::getenv("PS1RT_DIFF_VM")) {  // the script of the VM function at 0x80054cf0: pointer at 0x80106ac0, index at 0x80106ac4
    auto word = [&](u32 a) { u32 v; std::memcpy(&v, c.m.ram.data() + (a & 0x1fffff), 4); return v; };
    const u32 script = word(0x80106ac0), index = word(0x80106ac4);
    std::fprintf(stderr, "[diff-vm] script %08x index %u:", script, index);
    for (u32 k = 0; k < 8; ++k) {
      u16 h; std::memcpy(&h, c.m.ram.data() + ((script + 2 * (index + k)) & 0x1fffff), 2);
      std::fprintf(stderr, " %04x", h);
    }
    std::fputc('\n', stderr);
  }
  std::vector<StoreRecord> native_stores, interp_stores;
  std::vector<PcSnapshot> native_blocks, interp_pcs;
  g_store_trace = &native_stores;
  g_block_trace = &native_blocks;
  native(c);
  g_store_trace = nullptr;
  g_block_trace = nullptr;
  diff_save(c, native_after);
  diff_restore(c, before);
  g_store_trace = &interp_stores;
  g_pc_trace = &interp_pcs;
  interpret(c, addr);
  g_store_trace = nullptr;
  g_pc_trace = nullptr;
  // Each generated block entry, in order, must be an instruction the interpreter ran with the same registers; report the first that is not.
  if (!native_blocks.empty() && reports < 20) {
    std::size_t j = 0;
    for (std::size_t i = 0; i < native_blocks.size(); ++i) {
      const PcSnapshot& n = native_blocks[i];
      while (j < interp_pcs.size() && interp_pcs[j].pc != n.pc) ++j;
      if (j >= interp_pcs.size()) {
        std::fprintf(stderr, "[diff] %08x: generated block #%zu at 0x%08x is never reached by the interpreter\n", addr, i, n.pc);
        break;
      }
      bool bad = false;
      for (int k = 1; k < 32; ++k) bad |= n.r[k] != interp_pcs[j].r[k] && k != 26 && k != 27;
      if (bad) {
        std::fprintf(stderr, "[diff] %08x: at block 0x%08x (#%zu) registers differ:", addr, n.pc, i);
        for (int k = 1; k < 32; ++k)
          if (n.r[k] != interp_pcs[j].r[k]) std::fprintf(stderr, " r%d native=%08x interp=%08x;", k, n.r[k], interp_pcs[j].r[k]);
        std::fprintf(stderr, "\n[diff]   previous blocks:");
        for (std::size_t m = i > 5 ? i - 5 : 0; m < i; ++m) std::fprintf(stderr, " %08x", native_blocks[m].pc);
        std::fputc('\n', stderr);
        break;
      }
      ++j;
    }
  }
  DiffState interp_after;
  diff_save(c, interp_after);
  bool same = true;
  for (int i = 1; i < 32; ++i) {
    if (i == 26 || i == 27) continue;
    if (native_after.r[i] != interp_after.r[i] && reports < 20) {
      std::fprintf(stderr, "[diff] %08x(a0=%08x a1=%08x a2=%08x a3=%08x ra=%08x): r%d native=%08x interpreter=%08x\n", addr, a0, a1, a2, a3, ra, i, native_after.r[i], interp_after.r[i]);
      same = false;
    }
  }
  if (native_after.hi != interp_after.hi || native_after.lo != interp_after.lo) {
    std::fprintf(stderr, "[diff] %08x: hi/lo differ\n", addr);
    same = false;
  }
  unsigned shown = 0;
  for (std::size_t i = 0; i < native_after.ram.size() && shown < 8; ++i) {
    if (native_after.ram[i] != interp_after.ram[i]) {
      std::fprintf(stderr, "[diff] %08x(a0=%08x ra=%08x): RAM 0x%08x native=%02x interpreter=%02x\n", addr, a0, ra, 0x80000000u + static_cast<u32>(i), native_after.ram[i], interp_after.ram[i]);
      ++shown;
      same = false;
    }
  }
  if (!same) ++reports;
  diff_restore(c, native_after);  // keep the generated code's result
}

}  // namespace

void call(Cpu& c, u32 addr) {
  const u32 p = addr & 0x1fffffffu;
  if (p == 0xa0 || p == 0xb0 || p == 0xc0) {
    c.m.kernel.bios_call(c, p, c.r[9]);
    return;
  }
  static const bool force_interpreter = std::getenv("PS1RT_FORCE_INTERP") != nullptr;  // debugging aid: run everything in the interpreter
  // PS1RT_INTERP_RANGE=0xLO-0xHI: calls through the dispatcher into this address range run in the interpreter (to bisect a code generator bug).
  static const struct Range {
    u32 lo = 1, hi = 0;
    Range() {
      if (const char* e = std::getenv("PS1RT_INTERP_RANGE")) {
        char* end = nullptr;
        lo = static_cast<u32>(std::strtoul(e, &end, 0));
        if (*end == '-') hi = static_cast<u32>(std::strtoul(end + 1, nullptr, 0));
      }
    }
  } range;
  if ((force_interpreter || (addr >= range.lo && addr < range.hi)) && p >= 4) {
    interpret(c, addr);
    return;
  }
  if (p < 0x800000) {
    const u32 q = p & 0x1fffff;
    if (q - c.ovl_lo < c.ovl_len) {
      if (c.ovl_dirty) identify(c);
      for (const std::size_t i : g_active) {
        const Overlay& o = overlays()[i];
        if (q - (o.desc.base & 0x1fffffu) >= o.desc.size) continue;
        const auto it = o.fns.find(addr | 0x80000000u);
        if (it != o.fns.end()) {
          it->second(c);
          return;
        }
      }
    } else if (Fn f = table()[q >> 2]) {
      if (diff_requested(addr)) diff_run(c, addr, f);
      else f(c);
      return;
    }
  }
  if (p < 4) {
    std::fprintf(stderr, "ps1rt: call of address 0x%08x (a null function pointer)\n", addr);
    std::abort();
  }
  static const bool trace = std::getenv("PS1RT_TRACE_INTERP") != nullptr;  // debugging aid: code that runs in the interpreter, once per address
  if (trace) {
    static std::unordered_map<u32, bool> seen;
    if (seen.emplace(addr, true).second) std::fprintf(stderr, "[interp] call of 0x%08x (ra=%08x a0=%08x) is not generated code\n", addr, c.r[31], c.r[4]);
  }
  interpret(c, addr);
}

void do_syscall(Cpu& c, u32 pc) { c.m.kernel.syscall(c, pc); }
void do_break(Cpu& c, u32 pc, u32 code) { c.m.kernel.brk(c, pc, code); }

}  // namespace ps1rt
