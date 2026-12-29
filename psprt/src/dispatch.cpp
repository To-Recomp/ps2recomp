// SPDX-License-Identifier: GPL-3.0-or-later
// Indirect calls (the generated function table, import stubs, the interpreter), and the binding of imported functions to the HLE.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unordered_map>

#include "ps2recomp/psp_module.hpp"
#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

const ModuleDesc* g_module = nullptr;
std::vector<Fn> g_table;  // one slot per word of [text_lo, text_hi)
std::vector<u32> g_starts;  // the entries of the generated functions, sorted

struct Bound {
  HleFn fn = nullptr;
  std::string library, name;
  u32 nid = 0;
  u64 calls = 0;
  int prof_id = -1;  // the profiling stage of this function (PSPRT_PROFILE)
};
std::vector<Bound> g_bound;
std::unordered_map<u32, u32> g_stub_index;  // stub address -> index into g_bound
u32 g_stub_lo = 0xffffffffu, g_stub_hi = 0;      // [lo, hi] of the stub addresses (masked): a cheap test before the lookup
bool g_trace_hle = false;
u64 g_trace_from = 0;
std::vector<HleEntry>& hle_entries() {
  static std::vector<HleEntry> e;
  return e;
}

}  // namespace

u64 fnv1a(const u8* data, std::size_t size) {
  u64 h = 0xcbf29ce484222325ull;
  for (std::size_t i = 0; i < size; ++i) h = (h ^ data[i]) * 0x100000001b3ull;
  return h;
}

void register_module(const ModuleDesc& module) {
  g_module = &module;
  g_table.assign((module.text_hi - module.text_lo) / 4, nullptr);
  for (std::size_t i = 0; i < module.function_count; ++i) {
    const u32 a = module.functions[i].addr;
    if (a >= module.text_lo && a < module.text_hi) g_table[(a - module.text_lo) >> 2] = module.functions[i].fn;
  }
  g_starts.clear();
  for (std::size_t i = 0; i < module.function_count; ++i) g_starts.push_back(module.functions[i].addr & 0x1fffffffu);
  std::sort(g_starts.begin(), g_starts.end());
}

u32 function_start(u32 addr) {
  addr &= 0x1fffffffu;
  if (!g_module || addr - g_module->text_lo >= g_module->text_hi - g_module->text_lo) return 0;
  const auto it = std::upper_bound(g_starts.begin(), g_starts.end(), addr);
  return it == g_starts.begin() ? 0 : *(it - 1);
}

const ModuleDesc* registered_module() { return g_module; }

void hle_register_table(const HleEntry* entries, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) hle_entries().push_back(entries[i]);
}

const HleEntry* hle_find(const std::string& library, const std::string& name) {
  for (const HleEntry& e : hle_entries())
    if (name == e.name && library == e.library) return &e;
  for (const HleEntry& e : hle_entries())  // a function exported under several libraries
    if (name == e.name) return &e;
  return nullptr;
}

const HleEntry* hle_find_nid(const std::string& library, u32 nid) {
  for (const HleEntry& e : hle_entries())
    if (library == e.library && ps2recomp::psp_nid_of(e.name) == nid) return &e;
  return nullptr;
}

void bind_imports(Machine& m, const ModuleDesc& module) {
  (void)m;
  g_trace_hle = std::getenv("PSPRT_TRACE_HLE") != nullptr;
  if (const char* f = std::getenv("PSPRT_TRACE_FROM")) g_trace_from = std::strtoull(f, nullptr, 10);
  g_bound.assign(module.import_count, Bound{});
  g_stub_index.clear();
  g_stub_lo = 0xffffffffu;
  g_stub_hi = 0;
  unsigned missing = 0;
  for (std::size_t i = 0; i < module.import_count; ++i) {
    const ImportDesc& d = module.imports[i];
    Bound& b = g_bound[i];
    b.library = d.library;
    b.name = d.name && *d.name ? d.name : "";
    b.nid = d.nid;
    const HleEntry* e = b.name.empty() ? nullptr : hle_find(d.library, b.name);
    if (!e) e = hle_find_nid(d.library, d.nid);
    if (e) {
      b.fn = e->fn;
      if (b.name.empty()) b.name = e->name;
    } else {
      ++missing;
    }
    if (prof::g_on) b.prof_id = prof::register_hle(b.library + ":" + (b.name.empty() ? "nid" : b.name));
    g_stub_index[d.stub] = static_cast<u32>(i);
    g_stub_lo = std::min(g_stub_lo, d.stub & 0x1fffffffu);
    g_stub_hi = std::max(g_stub_hi, d.stub & 0x1fffffffu);
  }
  if (missing) {
    std::fprintf(stderr, "psprt: %u of %zu imported functions have no HLE implementation yet:", missing, module.import_count);
    for (const Bound& b : g_bound)
      if (!b.fn) std::fprintf(stderr, " %s:%s", b.library.c_str(), b.name.empty() ? "?" : b.name.c_str());
    std::fputc('\n', stderr);
  }
}

void import_call(Cpu& c, u32 index) {
  Bound& b = g_bound[index];
  ++b.calls;
  c.pc = 0;  // not at a block of the program any more: a save state cannot resume this thread there
  if (c.th) c.th->in_hle = true;
  *c.clock += 60;  // a system call costs something: busy loops that poll the kernel must advance time
  const bool trace = g_trace_hle && c.m.frames_shown >= g_trace_from;
  if (trace)
    std::fprintf(stderr, "[hle] f%llu %s:%s(%08x, %08x, %08x, %08x) ra=%08x thread %s\n", static_cast<unsigned long long>(c.m.frames_shown), b.library.c_str(), b.name.c_str(), c.r[4], c.r[5], c.r[6], c.r[7], c.r[31],
                 c.th ? c.th->name.c_str() : "?");
  if (b.fn) {
    const u32 before = PSPRT_UNLIKELY(g_watch_hi != 0) ? c.m.rd32g(g_watch_lo | 0x08000000u) : 0;  // PSPRT_WATCH: HLE writes bypass the store hook
    {
      prof::Scope stage(b.prof_id);
      b.fn(c);
    }
    if (PSPRT_UNLIKELY(g_watch_hi != 0)) {
      const u32 after = c.m.rd32g(g_watch_lo | 0x08000000u);
      if (after != before) std::fprintf(stderr, "psprt: watch: %s:%s changed 0x%08x from 0x%x to 0x%x (thread %s, frame %llu, args %08x %08x %08x %08x)\n", b.library.c_str(), b.name.c_str(), g_watch_lo, before, after, c.th ? c.th->name.c_str() : "?", static_cast<unsigned long long>(c.m.frames_shown), c.r[4], c.r[5], c.r[6], c.r[7]);
    }
  } else {
    c.m.unimplemented("import " + b.library + ":" + (b.name.empty() ? "nid" : b.name));
    c.r[2] = 0;
  }
  if (trace) std::fprintf(stderr, "[hle]   -> %08x\n", c.r[2]);
  if (PSPRT_UNLIKELY(c.m.need_resched)) c.m.preempt_check();
  if (PSPRT_UNLIKELY(*c.clock >= *c.next_event)) service(c);
  if (c.th) c.th->in_hle = false;
}

void print_hle_stats() {
  std::vector<const Bound*> v;
  for (const Bound& b : g_bound)
    if (b.calls) v.push_back(&b);
  std::sort(v.begin(), v.end(), [](const Bound* a, const Bound* b) { return a->calls > b->calls; });
  for (const Bound* b : v) std::fprintf(stderr, "  hle %-40s %10llu%s\n", (b->library + ":" + b->name).c_str(), static_cast<unsigned long long>(b->calls), b->fn ? "" : "  (not implemented)");
}

bool is_import_stub(u32 addr) {
  addr &= 0x1fffffffu;
  return addr >= g_stub_lo && addr <= g_stub_hi && g_stub_index.count(addr) != 0;
}

bool call_native(Cpu& c, u32 addr) {
  addr &= 0x1fffffffu;  // the cached, uncached and kernel views of RAM are one
  const auto stub = g_stub_index.find(addr);
  if (stub != g_stub_index.end()) {
    import_call(c, stub->second);
    return true;
  }
  if (g_module && addr - g_module->text_lo < g_module->text_hi - g_module->text_lo && !c.m.opt.interpret) {
    if (const Fn f = g_table[(addr - g_module->text_lo) >> 2]) {
      f(c);
      return true;
    }
  }
  return false;
}

void call(Cpu& c, u32 addr) {
  addr &= 0x1fffffffu;  // the cached, uncached and kernel views of RAM are one
  if (!call_native(c, addr)) interpret(c, addr);
}

void xfer_resume(Cpu& c, u32 ra0, u32 fn) {
  const u32 x = c.xfer;
  const u32 owner = function_start(x);
  if (owner && owner != (fn & 0x1fffffffu)) return;
  c.xfer = 0;
  interpret_until(c, x, ra0, fn);
}

void call_top(Cpu& c, u32 addr) {
  const u32 ra = c.r[31];
  call(c, addr);
  while (c.xfer) {
    const u32 x = c.xfer;
    c.xfer = 0;
    interpret_until(c, x, ra, 0);
  }
}

}  // namespace psprt
