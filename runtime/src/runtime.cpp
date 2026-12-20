// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/runtime.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <vector>

namespace ps2rt {

namespace {
std::vector<FuncEntry>& table() {
  static std::vector<FuncEntry> t;
  return t;
}

std::string hex8(u32 v) {
  char b[16];
  std::snprintf(b, sizeof b, "%08x", v);
  return b;
}
}  // namespace

void register_functions(const FuncEntry* entries, std::size_t count) {
  table().assign(entries, entries + count);
  std::sort(table().begin(), table().end(), [](const FuncEntry& a, const FuncEntry& b) { return a.addr < b.addr; });
}

Func find_function(u32 addr) {
  const auto& t = table();
  auto it = std::lower_bound(t.begin(), t.end(), addr, [](const FuncEntry& e, u32 a) { return e.addr < a; });
  return it != t.end() && it->addr == addr ? it->fn : nullptr;
}

void call(Cpu& c, u32 addr) {
  Func f = find_function(addr);
  if (!f) {
    c.pc_hint = addr;
    throw Fault("call to 0x" + hex8(addr) + ", which is not the start of a recompiled function");
  }
  f(c);
}

void bad_code(Cpu& c, u32 pc, const char* why) {
  c.pc_hint = pc;
  throw Fault("0x" + hex8(pc) + ": " + why);
}

void trap(Cpu& c, u32 pc) {
  c.pc_hint = pc;
  throw Fault("0x" + hex8(pc) + ": trap instruction taken");
}

void do_break(Cpu& c, u32 pc, u32 code) {
  c.pc_hint = pc;
  throw Fault("0x" + hex8(pc) + ": break " + std::to_string(code));
}

Hooks& hooks() {
  static Hooks h;
  return h;
}

void preempt_slow(Cpu& c) {
  c.budget = 4096;
  if (hooks().preempt) hooks().preempt(c);
}

u32 host_count() {
  using namespace std::chrono;
  static const steady_clock::time_point start = steady_clock::now();
  const double ns = static_cast<double>(duration_cast<nanoseconds>(steady_clock::now() - start).count());
  return static_cast<u32>(static_cast<u64>(ns * 0.294912));  // cycles at 294.912 MHz, wrapping like the 32-bit register
}

}  // namespace ps2rt
