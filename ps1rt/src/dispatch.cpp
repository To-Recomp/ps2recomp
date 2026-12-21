// SPDX-License-Identifier: GPL-3.0-or-later
// Indirect calls: resident function table, code overlays identified by the hash of the memory they were loaded into, BIOS entry points,
// the interpreter for everything else.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <unordered_map>
#include <vector>

#include "ps1rt/dispatch.hpp"
#include "ps1rt/machine.hpp"

namespace ps1rt {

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
int g_active = -1;
u32 g_lo = 0xffffffffu, g_hi = 0;  // union of the overlay windows (offsets in RAM)

void sync_window(Cpu& c) {
  c.ovl_lo = g_lo;
  c.ovl_len = g_hi > g_lo ? g_hi - g_lo : 0;
}

void identify(Cpu& c) {
  g_active = -1;
  for (std::size_t i = 0; i < overlays().size(); ++i) {
    const OverlayDesc& d = overlays()[i].desc;
    u64 h = 0xcbf29ce484222325ull;
    bool inside = true;
    for (std::size_t k = 0; k < d.nranges && inside; ++k) {
      const u32 lo = d.ranges[k].begin & 0x1fffff, n = d.ranges[k].end - d.ranges[k].begin;
      inside = lo + n <= c.m.ram.size();
      for (u32 j = 0; inside && j < n; ++j) h = (h ^ c.m.ram[lo + j]) * 0x100000001b3ull;
    }
    if (inside && h == d.hash) {
      g_active = static_cast<int>(i);
      break;
    }
  }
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
  g_lo = std::min(g_lo, d.base & 0x1fffffu);
  g_hi = std::max(g_hi, (d.base & 0x1fffffu) + d.size);
  if (g_machine) {
    sync_window(g_machine->cpu);
    g_machine->cpu.ovl_dirty = true;
  }
}

const char* current_overlay(Cpu& c) {
  if (c.ovl_dirty) identify(c);
  return g_active >= 0 ? overlays()[g_active].desc.name : nullptr;
}

void call(Cpu& c, u32 addr) {
  const u32 p = addr & 0x1fffffffu;
  if (p == 0xa0 || p == 0xb0 || p == 0xc0) {
    c.m.kernel.bios_call(c, p, c.r[9]);
    return;
  }
  if (p < 0x800000) {
    const u32 q = p & 0x1fffff;
    if (q - c.ovl_lo < c.ovl_len) {
      if (c.ovl_dirty) identify(c);
      if (g_active >= 0) {
        const auto& fns = overlays()[g_active].fns;
        const auto it = fns.find(addr | 0x80000000u);
        if (it != fns.end()) {
          it->second(c);
          return;
        }
      }
    } else if (Fn f = table()[q >> 2]) {
      f(c);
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
