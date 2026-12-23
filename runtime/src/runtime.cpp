// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/runtime.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <vector>

namespace ps2rt {

bool trace_enabled = false;

namespace {
constexpr std::size_t kTraceSize = 512;
TraceEntry g_trace[kTraceSize];
std::size_t g_trace_next = 0;
}  // namespace

namespace {
std::vector<u32> g_watch;
}
void trace_watch(u32 function) { g_watch.push_back(function); }

namespace {
std::vector<TraceEntry> g_first;
std::vector<bool> g_seen(1u << 24);  // one bit per word of the 32 MiB address space
std::mutex g_first_mu;
}  // namespace

std::vector<TraceEntry> trace_first_calls() {
  std::lock_guard<std::mutex> g(g_first_mu);
  return g_first;
}

void trace_enter(Cpu& c, u32 function) {
  {
    std::lock_guard<std::mutex> g(g_first_mu);
    const u32 bit = (function >> 2) & ((1u << 24) - 1);
    if (!g_seen[bit]) {
      g_seen[bit] = true;
      g_first.push_back({function, c.r[31].w[0], c.r[4].d[0], c.r[5].d[0], c.r[6].d[0]});
    }
  }
  for (u32 w : g_watch) {
    if (w == function) std::fprintf(stderr, "[watch] 0x%08x from 0x%08x (a0 %llx a1 %llx a2 %llx a3 %llx)\n", function, c.r[31].w[0], static_cast<unsigned long long>(c.r[4].d[0]), static_cast<unsigned long long>(c.r[5].d[0]), static_cast<unsigned long long>(c.r[6].d[0]), static_cast<unsigned long long>(c.r[7].d[0]));
  }
  g_trace[g_trace_next++ % kTraceSize] = {function, c.r[31].w[0], c.r[4].d[0], c.r[5].d[0], c.r[6].d[0]};
}

std::vector<TraceEntry> trace_dump() {
  std::vector<TraceEntry> out;
  const std::size_t n = std::min(g_trace_next, kTraceSize);
  for (std::size_t i = g_trace_next - n; i < g_trace_next; ++i) out.push_back(g_trace[i % kTraceSize]);
  return out;
}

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

namespace {
// Indirect calls (jalr, jr through a register, a branch out of a function) find their target here before the sorted tables are searched:
// direct mapped on the word address, filled by call(), emptied whenever the function an address stands for may change (a table is
// registered, an overlay becomes active or inactive). Only the thread that holds the kernel's baton runs recompiled code, so it needs no lock.
constexpr u32 kCallCacheSlots = 4096;
struct CallSlot {
  u32 addr;
  Func fn;
};
CallSlot g_call_cache[kCallCacheSlots];
void clear_call_cache() { std::fill(std::begin(g_call_cache), std::end(g_call_cache), CallSlot{0, nullptr}); }
}  // namespace

void register_functions(const FuncEntry* entries, std::size_t count) {
  table().assign(entries, entries + count);
  std::sort(table().begin(), table().end(), [](const FuncEntry& a, const FuncEntry& b) { return a.addr < b.addr; });
  clear_call_cache();
}

namespace {
struct Overlay {
  OverlayInfo info;
  std::vector<FuncEntry> functions;  // sorted by address
  bool active = false;
};
std::vector<Overlay>& overlays() {
  static std::vector<Overlay> o;
  return o;
}
Func lookup(const std::vector<FuncEntry>& t, u32 addr) {
  auto it = std::lower_bound(t.begin(), t.end(), addr, [](const FuncEntry& e, u32 a) { return e.addr < a; });
  return it != t.end() && it->addr == addr ? it->fn : nullptr;
}
bool inside(const OverlayInfo& i, u32 addr) { return addr >= i.base && addr - i.base < i.size; }
}  // namespace

u64 overlay_hash(const u8* data, std::size_t size) {
  u64 h = 0xcbf29ce484222325ull;
  for (std::size_t i = 0; i < size; ++i) h = (h ^ data[i]) * 0x100000001b3ull;
  return h;
}

void register_overlay(const OverlayInfo& info, const FuncEntry* entries, std::size_t count) {
  Overlay o;
  o.info = info;
  o.functions.assign(entries, entries + count);
  std::sort(o.functions.begin(), o.functions.end(), [](const FuncEntry& a, const FuncEntry& b) { return a.addr < b.addr; });
  overlays().push_back(std::move(o));
  clear_call_cache();
}

void invalidate_overlays(u32 lo, u32 hi) {
  bool changed = false;
  for (auto& o : overlays()) {
    if (o.active && lo < o.info.base + o.info.size && o.info.base < hi) { o.active = false; changed = true; }
  }
  if (changed) clear_call_cache();
}

Func find_function(u32 addr) {
  if (Func f = lookup(table(), addr)) return f;
  for (const auto& o : overlays()) {
    if (o.active && inside(o.info, addr)) return lookup(o.functions, addr);
  }
  return nullptr;
}

namespace {
// The address lies in an overlay that is not active: it becomes active when the memory holds the file its functions came from.
bool activate_overlay(Cpu& c, u32 addr) {
  for (auto& o : overlays()) {
    if (o.active || !inside(o.info, addr)) continue;
    if (overlay_hash(c.mem->ptr(o.info.base, o.info.size), o.info.size) != o.info.hash) continue;
    for (auto& other : overlays()) {
      if (&other != &o && other.info.base < o.info.base + o.info.size && o.info.base < other.info.base + other.info.size) other.active = false;
    }
    o.active = true;
    clear_call_cache();
    return true;
  }
  return false;
}
}  // namespace

namespace {
struct SpinState {
  u64 slice = ~0ull;  // the time slice the saved state belongs to
  u32 site = 0;
  bool impure = false;  // an indirect call ran since the state was saved
  int misses = 0;       // passes that changed the registers in this slice
  int budget = 0;
  alignas(16) unsigned char regs[sizeof(Cpu)];
};
thread_local SpinState spin_tl;
thread_local u64 slice_serial = 0;
}  // namespace

std::atomic<unsigned long long> spin_skipped_polls{0};

void spin_check(Cpu& c, u32 site) {
  // On unless PS2RT_SPIN=0. The state compared is everything a pass could change without a store: the integer, FPU and COP0 registers
  // and the whole of VU0.
  static const bool on = [] {
    const char* e = std::getenv("PS2RT_SPIN");
    return !(e && e[0] == '0');
  }();
  if (!on) return;
  SpinState& s = spin_tl;
  const unsigned char* base = reinterpret_cast<const unsigned char*>(&c.r);
  const std::size_t n = static_cast<std::size_t>(reinterpret_cast<const unsigned char*>(&c.mem) - base);  // r ... vu
  if (s.slice != slice_serial || s.site != site) {
    s.slice = slice_serial;
    s.site = site;
    s.impure = false;
    s.misses = 0;
    std::memcpy(s.regs, base, n);
    s.budget = c.budget;
    return;
  }
  if (s.misses > 8) return;  // not a wait: stop looking in this slice
  const int d = s.budget - c.budget;
  // Two visits are consecutive passes only when nothing else ran between them. The loop holds one poll (this one) and device reads that
  // cost kDeviceReadCost each, so d is 1 + k * kDeviceReadCost; any other poll since the last visit (a function entry or a back
  // edge: the loop was left and entered again, with stores and calls in between) makes it differ. Registers that happen to match
  // then say nothing about the loop's next pass: skipping on them charged time for passes the loop would not have made (the memory
  // hash of the scripted run differed from 387 s).
  if (!s.impure && d > 0 && (d - 1) % kDeviceReadCost == 0 && std::memcmp(s.regs, base, n) == 0) {
    const int m = c.budget / d;
    c.budget -= m * d;
    spin_skipped_polls.fetch_add(static_cast<unsigned long long>(m) * static_cast<unsigned long long>(d), std::memory_order_relaxed);
  } else {
    ++s.misses;
    std::memcpy(s.regs, base, n);
  }
  s.impure = false;
  s.budget = c.budget;
}

void call(Cpu& c, u32 addr) {
  spin_tl.impure = true;
  CallSlot& slot = g_call_cache[(addr >> 2) & (kCallCacheSlots - 1)];
  if (slot.addr == addr && slot.fn) return slot.fn(c);
  Func f = find_function(addr);
  if (!f && activate_overlay(c, addr)) f = find_function(addr);
  if (!f) {
    c.pc_hint = addr;
    throw Fault("call to 0x" + hex8(addr) + ", which is not the start of a recompiled function");
  }
  slot = {addr, f};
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

thread_local int* running_budget = nullptr;
thread_local int slice_polls = 0;

void preempt_slow(Cpu& c) {
  ++slice_serial;
  slice_polls = 4096 - c.budget;
  c.budget = 4096;
  running_budget = &c.budget;
  if (hooks().preempt) hooks().preempt(c);
}

u32 guest_count(Cpu& c) {
  u64 ns;
  if (hooks().now_ns) {
    ns = hooks().now_ns(c);
  } else {
    using namespace std::chrono;
    static const steady_clock::time_point start = steady_clock::now();
    ns = static_cast<u64>(duration_cast<nanoseconds>(steady_clock::now() - start).count());
  }
  return static_cast<u32>(static_cast<u64>(static_cast<double>(ns) * 0.294912));  // cycles at 294.912 MHz, wrapping like the 32-bit register
}

}  // namespace ps2rt
