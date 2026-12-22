// SPDX-License-Identifier: GPL-3.0-or-later
// Shared library for tools/a64_functest.py: the recompiled module of a game plus a64rt and a few libc imports, driven from Python so that its functions can be
// compared with the same functions run by Unicorn on the very same memory (guest memory is host memory here).
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#include "a64rt/exec.hpp"
#include "a64rt/runtime.hpp"

#if defined(_WIN32)
#define A64X_EXPORT extern "C" __declspec(dllexport)
#else
#define A64X_EXPORT extern "C"
#endif

using a64rt::Cpu;
using a64rt::u64;

namespace {

ps2recomp::Nro g_nro;
a64rt::Imports g_imports;
std::vector<std::uint8_t> g_snap;
u64 g_span = 0;
std::vector<std::string> g_missing;

double fp(const Cpu& c, unsigned n) { double d; std::memcpy(&d, &c.v[n].lo, 8); return d; }
float fs(const Cpu& c, unsigned n) { float f; const std::uint32_t b = static_cast<std::uint32_t>(c.v[n].lo); std::memcpy(&f, &b, 4); return f; }
void ret_f(Cpu& c, float f) { std::uint32_t b; std::memcpy(&b, &f, 4); c.v[0].lo = b; c.v[0].hi = 0; }
void ret_d(Cpu& c, double d) { std::memcpy(&c.v[0].lo, &d, 8); c.v[0].hi = 0; }
void* P(const Cpu& c, unsigned n) { return reinterpret_cast<void*>(c.x[n]); }

#define IMP(name, body) g_imports.add_function(name, [](Cpu& c) { body; })

void register_imports() {
  IMP("memcpy", std::memcpy(P(c, 0), P(c, 1), c.x[2]));
  IMP("memmove", std::memmove(P(c, 0), P(c, 1), c.x[2]));
  IMP("memset", std::memset(P(c, 0), static_cast<int>(c.x[1]), c.x[2]));
  IMP("memcmp", c.x[0] = static_cast<u64>(static_cast<std::int64_t>(std::memcmp(P(c, 0), P(c, 1), c.x[2]))) & 0xffffffffull);
  IMP("strlen", c.x[0] = std::strlen(static_cast<const char*>(P(c, 0))));
  IMP("strcmp", c.x[0] = static_cast<u64>(static_cast<std::int64_t>(std::strcmp(static_cast<const char*>(P(c, 0)), static_cast<const char*>(P(c, 1))))) & 0xffffffffull);
  IMP("strncmp", c.x[0] = static_cast<u64>(static_cast<std::int64_t>(std::strncmp(static_cast<const char*>(P(c, 0)), static_cast<const char*>(P(c, 1)), c.x[2]))) & 0xffffffffull);
  IMP("strchr", c.x[0] = reinterpret_cast<u64>(std::strchr(static_cast<char*>(P(c, 0)), static_cast<int>(c.x[1]))));
  IMP("strrchr", c.x[0] = reinterpret_cast<u64>(std::strrchr(static_cast<char*>(P(c, 0)), static_cast<int>(c.x[1]))));
  IMP("strcpy", c.x[0] = reinterpret_cast<u64>(std::strcpy(static_cast<char*>(P(c, 0)), static_cast<const char*>(P(c, 1)))));
  IMP("strncpy", c.x[0] = reinterpret_cast<u64>(std::strncpy(static_cast<char*>(P(c, 0)), static_cast<const char*>(P(c, 1)), c.x[2])));
  IMP("strcat", c.x[0] = reinterpret_cast<u64>(std::strcat(static_cast<char*>(P(c, 0)), static_cast<const char*>(P(c, 1)))));
  IMP("strstr", c.x[0] = reinterpret_cast<u64>(std::strstr(static_cast<char*>(P(c, 0)), static_cast<const char*>(P(c, 1)))));
  IMP("toupper", c.x[0] = static_cast<u64>(std::toupper(static_cast<int>(c.x[0]))));
  IMP("tolower", c.x[0] = static_cast<u64>(std::tolower(static_cast<int>(c.x[0]))));
  IMP("sqrtf", ret_f(c, std::sqrt(fs(c, 0))));
  IMP("sinf", ret_f(c, std::sin(fs(c, 0))));
  IMP("cosf", ret_f(c, std::cos(fs(c, 0))));
  IMP("tanf", ret_f(c, std::tan(fs(c, 0))));
  IMP("atanf", ret_f(c, std::atan(fs(c, 0))));
  IMP("acosf", ret_f(c, std::acos(fs(c, 0))));
  IMP("atan2f", ret_f(c, std::atan2(fs(c, 0), fs(c, 1))));
  IMP("powf", ret_f(c, std::pow(fs(c, 0), fs(c, 1))));
  IMP("logf", ret_f(c, std::log(fs(c, 0))));
  IMP("fmodf", ret_f(c, std::fmod(fs(c, 0), fs(c, 1))));
  IMP("__cxa_guard_acquire", { auto* g = static_cast<unsigned char*>(P(c, 0)); c.x[0] = g[0] == 0 ? 1 : 0; });
  IMP("__cxa_guard_release", static_cast<unsigned char*>(P(c, 0))[0] = 1);
  IMP("pow", ret_d(c, std::pow(fp(c, 0), fp(c, 1))));
  IMP("log", ret_d(c, std::log(fp(c, 0))));
}

}  // namespace

namespace game { void register_game(); }

A64X_EXPORT int a64x_load(const char* path, u64* out /* base, text size, image size, total mapped */) {
  try {
    g_nro = ps2recomp::Nro::load(path);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "a64x: %s\n", e.what());
    return 1;
  }
  register_imports();
  game::register_game();
  g_missing = a64rt::load_module(g_nro, g_imports);
  out[0] = a64rt::g_base;
  out[1] = g_nro.text_size;
  out[2] = g_nro.image_size();
  out[3] = (static_cast<u64>(g_nro.image_size()) + g_nro.bss_size + 0xfff) & ~0xfffull;
  g_span = out[3];
  return 0;
}

A64X_EXPORT void a64x_arena(u64* out) { a64rt::import_arena(out[0], out[1]); }
// function symbols of the module: count, then (offset, size, name) by index
A64X_EXPORT int a64x_func_count() {
  int n = 0;
  for (const auto& s : g_nro.symbols) n += s.defined && s.function && s.value < g_nro.text_size && s.size >= 8;
  return n;
}
A64X_EXPORT int a64x_func(int i, u64* off, u64* size, const char** name) {
  int n = 0;
  for (const auto& s : g_nro.symbols) {
    if (!(s.defined && s.function && s.value < g_nro.text_size && s.size >= 8)) continue;
    if (n++ == i) { *off = s.value; *size = s.size; *name = s.name.c_str(); return 1; }
  }
  return 0;
}
A64X_EXPORT int a64x_missing_count() { return static_cast<int>(g_missing.size()); }
A64X_EXPORT const char* a64x_missing(int i) { return g_missing[static_cast<std::size_t>(i)].c_str(); }
// name of the import behind symbol index k (empty when it is not an import)
A64X_EXPORT const char* a64x_symbol_name(int k) { return k >= 0 && static_cast<std::size_t>(k) < g_nro.symbols.size() ? g_nro.symbols[static_cast<std::size_t>(k)].name.c_str() : ""; }
A64X_EXPORT int a64x_has_import(const char* name) { return g_imports.function(name) != nullptr; }
A64X_EXPORT void a64x_import(const char* name, Cpu* c) { g_imports.function(name)(*c); }

A64X_EXPORT void a64x_snapshot(u64 lo, u64 size) {
  g_snap.assign(reinterpret_cast<const std::uint8_t*>(lo), reinterpret_cast<const std::uint8_t*>(lo) + size);
}
A64X_EXPORT void a64x_restore(u64 lo) { std::memcpy(reinterpret_cast<void*>(lo), g_snap.data(), g_snap.size()); }
// offset of the first byte that differs from the snapshot, or -1
A64X_EXPORT long long a64x_diff_snapshot(u64 lo) {
  const std::uint8_t* a = reinterpret_cast<const std::uint8_t*>(lo);
  for (std::size_t i = 0; i < g_snap.size(); ++i)
    if (a[i] != g_snap[i]) return static_cast<long long>(i);
  return -1;
}
// copies [lo, lo+size) into out, or compares it with out: the first differing offset or -1
A64X_EXPORT void a64x_save(u64 lo, u64 size, std::uint8_t* out) { std::memcpy(out, reinterpret_cast<const void*>(lo), size); }
A64X_EXPORT long long a64x_compare(u64 lo, u64 size, const std::uint8_t* other) {
  const std::uint8_t* a = reinterpret_cast<const std::uint8_t*>(lo);
  for (u64 i = 0; i < size; ++i)
    if (a[i] != other[i]) return static_cast<long long>(i);
  return -1;
}

A64X_EXPORT void a64x_run(Cpu* c, u64 addr) { a64rt::call_indirect(*c, addr); }

A64X_EXPORT void a64x_layout(u64* out) {
  out[0] = offsetof(Cpu, x);
  out[1] = offsetof(Cpu, sp);
  out[2] = offsetof(Cpu, v);
  out[3] = offsetof(Cpu, n);
  out[4] = offsetof(Cpu, z);
  out[5] = offsetof(Cpu, c);
  out[6] = offsetof(Cpu, vf);
  out[7] = sizeof(Cpu);
}
