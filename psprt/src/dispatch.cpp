// SPDX-License-Identifier: GPL-3.0-or-later
#include "psprt/dispatch.hpp"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <unordered_map>
#include <vector>

#include "psprt/kernel.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

struct ImportInfo {
  Fn fn = nullptr;
  std::string library, name;
  u32 nid = 0;
  bool warned = false, resolved = false;
};

std::vector<Fn> g_funcs;
u32 g_lo = 0xffffffffu, g_hi = 0;
std::unordered_map<u32, ImportInfo> g_imports;
std::unordered_map<std::string, Fn>& hle_table() {
  static std::unordered_map<std::string, Fn> t;
  return t;
}
const bool g_trace = std::getenv("PSPRT_TRACE_HLE") != nullptr;

}  // namespace

bool g_trace_calls = std::getenv("PSPRT_TRACE_CALLS") != nullptr;
void trace_call_slow(Cpu& c, u32 pc) { std::fprintf(stderr, "[call] %08x ra=%08x a0=%08x a1=%08x\n", pc, c.r[31], c.r[4], c.r[5]); }

void register_functions(const FuncEntry* table, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    if (table[i].addr < g_lo) g_lo = table[i].addr;
    if (table[i].addr >= g_hi) g_hi = table[i].addr + 4;
  }
  g_funcs.assign((g_hi - g_lo) / 4 + 1, nullptr);
  for (std::size_t i = 0; i < count; ++i) g_funcs[(table[i].addr - g_lo) / 4] = table[i].fn;
}

void register_hle(const char* name, Fn fn) { hle_table()[name] = fn; }

void register_imports(const ImportEntry* table, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    ImportInfo info;
    info.library = table[i].library;
    info.name = table[i].name;
    info.nid = table[i].nid;
    const auto it = hle_table().find(info.name);
    info.fn = it == hle_table().end() ? nullptr : it->second;
    g_imports[table[i].stub] = std::move(info);
  }
}

[[noreturn]] void bad_code(Cpu& c, u32 pc, const char* what) {
  std::fprintf(stderr, "psprt: %s at 0x%08x (ra=0x%08x sp=0x%08x thread %s)\n", what, pc, c.r[31], c.r[29], c.thread ? "?" : "-");
  std::fflush(stderr);
  std::_Exit(3);
}

[[noreturn]] void bad_address(Cpu& c, u32 addr, bool write) {
  std::fprintf(stderr, "psprt: %s of unmapped address 0x%08x (ra=0x%08x sp=0x%08x k0=0x%08x s0=%08x s1=%08x v0=%08x)\n", write ? "write" : "read", addr, c.r[31], c.r[29], c.r[26], c.r[16], c.r[17], c.r[2]);
  std::fflush(stderr);
  std::_Exit(3);
}

void do_syscall(Cpu& c, u32 pc) { bad_code(c, pc, "syscall instruction outside an import stub"); }
void do_break(Cpu& c, u32 pc) { bad_code(c, pc, "break instruction"); }

void call(Cpu& c, u32 addr) {
  if (addr - g_lo < g_hi - g_lo) {
    if (Fn f = g_funcs[(addr - g_lo) / 4]) {
      f(c);
      return;
    }
  }
  const auto it = g_imports.find(addr);
  if (it != g_imports.end()) {
    ImportInfo& im = it->second;
    if (!im.resolved) {  // the HLE tables are filled when the machine starts, after the imports were registered
      const auto h = hle_table().find(im.name);
      if (h != hle_table().end()) im.fn = h->second;
      im.resolved = true;
    }
    if (!im.fn) {
      if (!im.warned) {
        std::fprintf(stderr, "psprt: unimplemented import %s::%s (nid %08x), returning 0\n", im.library.c_str(), im.name.c_str(), im.nid);
        im.warned = true;
      }
      c.r[2] = 0;
    } else {
      if (g_trace) std::fprintf(stderr, "[hle] %s(%08x, %08x, %08x, %08x) ra=%08x\n", im.name.c_str(), c.r[4], c.r[5], c.r[6], c.r[7], c.r[31]);
      im.fn(c);
      if (g_trace) std::fprintf(stderr, "[hle]   -> %08x\n", c.r[2]);
    }
    tick(c, 120);
    reschedule_if_needed(c);
    return;
  }
  std::fprintf(stderr, "psprt: call to 0x%08x (ra=0x%08x): no recompiled function there\n", addr, c.r[31]);
  bad_code(c, addr, "no code");
}

void register_all_hle() {
  register_hle_kernel();
  register_hle_io();
  register_hle_system();
  register_hle_utility();
  register_hle_savedata();
  register_hle_audio();
  register_hle_atrac();
  register_hle_sas();
  register_hle_mpeg();
}

}  // namespace psprt
