// SPDX-License-Identifier: GPL-3.0-or-later
// Shared by the psprt tests: checks, a machine without a disc, and a way to call an HLE function the way the generated code does.
#pragma once
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <string>

#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

inline int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

struct Env {
  psprt::Options opt;
  psprt::Machine m;
  psprt::Cpu& c;
  explicit Env(const psprt::Options& o = psprt::Options{}) : opt(o), m(opt), c(m.any_cpu()) {
    psprt::hle_init_all();
    m.heap_lo = 0x08a00000;
    m.heap_hi = 0x0a000000;
  }
  // Puts a C string into guest memory at `addr`.
  void put_string(psprt::u32 addr, const std::string& s) { std::memcpy(m.host_ptr(addr, static_cast<psprt::u32>(s.size()) + 1), s.c_str(), s.size() + 1); }
  psprt::u32 hle(const char* library, const char* name, std::initializer_list<psprt::u32> args) {
    const psprt::HleEntry* e = psprt::hle_find(library, name);
    if (!e) {
      std::fprintf(stderr, "no HLE function %s:%s\n", library, name);
      ++g_failures;
      return 0;
    }
    unsigned i = 4;
    for (psprt::u32 a : args) c.r[i++] = a;
    e->fn(c);
    return c.r[2];
  }
};

inline int finish() {
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("all tests passed");
  return 0;
}
