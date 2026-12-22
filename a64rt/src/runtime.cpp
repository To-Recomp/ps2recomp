// SPDX-License-Identifier: GPL-3.0-or-later
#include "a64rt/runtime.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <sys/mman.h>
#endif

namespace a64rt {

u64 g_base = 0;

namespace {

std::vector<GuestFn> g_table;  // indexed by (offset >> 2)
u32 g_text = 0;
u64 g_imp_lo = 0, g_imp_hi = 0;      // the arena whose 16-byte slots stand for imports
std::vector<HostFn> g_imports;       // per dynamic symbol index
std::vector<std::string> g_import_names;

void* map_memory(std::size_t size) {
#if defined(_WIN32)
  return VirtualAlloc(nullptr, size, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
#else
  void* p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
  return p == MAP_FAILED ? nullptr : p;
#endif
}

}  // namespace

void register_module(const FuncEntry* funcs, std::size_t count, u32 text_size) {
  g_text = text_size;
  g_table.assign(text_size / 4 + 1, nullptr);
  for (std::size_t i = 0; i < count; ++i) g_table[funcs[i].off >> 2] = funcs[i].fn;
}

void import_call(Cpu& c, unsigned symbol) {
  if (symbol >= g_imports.size() || !g_imports[symbol]) {
    std::fprintf(stderr, "a64rt: call of an unresolved import %s (symbol %u)\n", symbol < g_import_names.size() ? g_import_names[symbol].c_str() : "?", symbol);
    std::abort();
  }
  g_imports[symbol](c);
}

void call_indirect(Cpu& c, u64 addr) {
  const u64 off = addr - g_base;
  if (off < g_text && (off & 3) == 0) {
    GuestFn f = g_table[off >> 2];
    if (f) {
      f(c);
      return;
    }
    std::fprintf(stderr, "a64rt: call to %#llx (image +%#llx) which is no recompiled function entry\n", static_cast<unsigned long long>(addr), static_cast<unsigned long long>(off));
    std::abort();
  }
  if (addr >= g_imp_lo && addr < g_imp_hi) {
    const unsigned sym = static_cast<unsigned>((addr - g_imp_lo) >> 4);
    import_call(c, sym);
    return;
  }
  std::fprintf(stderr, "a64rt: call to unmapped address %#llx\n", static_cast<unsigned long long>(addr));
  std::abort();
}

void bad_code(Cpu&, u64 pc, u32 raw) {
  std::fprintf(stderr, "a64rt: undecodable instruction %08x at image +%#llx\n", raw, static_cast<unsigned long long>(pc - g_base));
  std::abort();
}
void trap(Cpu&, u64 pc, u32 raw) {
  std::fprintf(stderr, "a64rt: trap instruction %08x at image +%#llx\n", raw, static_cast<unsigned long long>(pc - g_base));
  std::abort();
}
void fell_off(Cpu&, u64 pc) {
  std::fprintf(stderr, "a64rt: control ran off the end of a recompiled function at image +%#llx\n", static_cast<unsigned long long>(pc - g_base));
  std::abort();
}

namespace {

// Stand-in for an import nobody provided: the thunk table below calls it with the symbol index it stands for
HostFn unresolved_thunk() {
  return [](Cpu&) {
    std::fprintf(stderr, "a64rt: a call of an import that the host does not provide\n");
    std::abort();
  };
}

}  // namespace

std::vector<std::string> load_module(const ps2recomp::Nro& nro, const Imports& imports) {
  const std::size_t total = (static_cast<std::size_t>(nro.image_size()) + nro.bss_size + 0xfff) & ~static_cast<std::size_t>(0xfff);
  void* mem = map_memory(total);
  if (!mem) {
    std::fprintf(stderr, "a64rt: cannot map %zu bytes for the module\n", total);
    std::abort();
  }
  std::memcpy(mem, nro.image.data(), nro.image.size());
  g_base = reinterpret_cast<u64>(mem);

  // import slots: one 16-byte slot per dynamic symbol, in an arena of its own so that no real address collides with it
  const std::size_t nsym = nro.symbols.size();
  const std::size_t arena = (nsym * 16 + 0xfff) & ~static_cast<std::size_t>(0xfff);
  void* imp = map_memory(arena ? arena : 4096);
  g_imp_lo = reinterpret_cast<u64>(imp);
  g_imp_hi = g_imp_lo + arena;
  for (std::size_t k = 0; k * 16 < arena; ++k) *reinterpret_cast<u32*>(g_imp_lo + 16 * k) = 0xd65f03c0u;  // ret
  g_imports.assign(nsym, nullptr);
  g_import_names.assign(nsym, std::string());
  std::vector<std::string> missing;
  std::vector<u64> import_addr(nsym, 0);
  for (std::size_t k = 1; k < nsym; ++k) {
    const ps2recomp::NroSymbol& s = nro.symbols[k];
    if (s.defined) continue;
    g_import_names[k] = s.name;
    if (void* obj = imports.object(s.name)) {
      import_addr[k] = reinterpret_cast<u64>(obj);
    } else {
      HostFn f = imports.function(s.name);
      if (!f) {
        missing.push_back(s.name);
        f = unresolved_thunk();
      }
      g_imports[k] = f;
      import_addr[k] = g_imp_lo + 16 * k;
    }
  }
  auto word = [&](u64 off) -> u64* { return reinterpret_cast<u64*>(g_base + off); };
  for (const auto& r : nro.relocs) {
    switch (r.kind) {
      case ps2recomp::NroReloc::Relative: *word(r.offset) = g_base + static_cast<u64>(r.addend); break;
      case ps2recomp::NroReloc::Abs64: case ps2recomp::NroReloc::GlobDat: case ps2recomp::NroReloc::JumpSlot: {
        const ps2recomp::NroSymbol& s = nro.symbols[r.symbol];
        const u64 target = s.defined ? g_base + s.value : import_addr[r.symbol];
        *word(r.offset) = (r.kind == ps2recomp::NroReloc::Abs64 ? target + static_cast<u64>(r.addend) : target);
        break;
      }
    }
  }
  return missing;
}

void import_arena(u64& lo, u64& hi) {
  lo = g_imp_lo;
  hi = g_imp_hi;
}

void run_init(Cpu& c, const ps2recomp::Nro& nro) {
  for (u64 f : nro.init_array) {
    if (!f) continue;
    call_guest(c, g_base + f);
  }
}

void* alloc_stack(Cpu& c, std::size_t size) {
  void* p = map_memory(size);
  if (!p) {
    std::fprintf(stderr, "a64rt: cannot allocate a guest stack\n");
    std::abort();
  }
  c.sp = (reinterpret_cast<u64>(p) + size) & ~static_cast<u64>(15);
  return p;
}

void free_stack(void* base, std::size_t size) {
#if defined(_WIN32)
  (void)size;
  VirtualFree(base, 0, MEM_RELEASE);
#else
  munmap(base, size);
#endif
}

u64 call_guest(Cpu& c, u64 addr, u64 a0, u64 a1, u64 a2, u64 a3, u64 a4, u64 a5, u64 a6, u64 a7) {
  c.x[0] = a0; c.x[1] = a1; c.x[2] = a2; c.x[3] = a3; c.x[4] = a4; c.x[5] = a5; c.x[6] = a6; c.x[7] = a7;
  call_indirect(c, addr);
  return c.x[0];
}

}  // namespace a64rt
