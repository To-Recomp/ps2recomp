// SPDX-License-Identifier: GPL-3.0-or-later
// Runs the synthetic PSP program twice on psprt, as the generated code and in the interpreter, and checks both against the values worked out by hand
// (e2e_psp_layout.hpp) and against each other.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "e2e_psp_layout.hpp"
#include "game.hpp"
#include "psprt/machine.hpp"

using namespace e2e_psp;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

static std::vector<std::uint32_t> run(const std::string& module, bool interpret, std::uint64_t& interpreted, std::uint64_t& clock) {
  psprt::hle_init_all();
  game::register_game();
  psprt::Options o;
  o.module_file = module;
  o.interpret = interpret;
  psprt::Machine m(o);
  const std::uint64_t before = psprt::g_interpreted_instructions;
  const int status = m.run();
  CHECK(status == 0);
  interpreted = psprt::g_interpreted_instructions - before;
  clock = m.clock;
  std::vector<std::uint32_t> r(kResWords);
  std::memcpy(r.data(), m.ram.data() + (kRes - psprt::kRamBase), kResWords * 4);
  return r;
}

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  std::uint64_t gen_interp = 0, int_interp = 0, gen_clock = 0, int_clock = 0;
  const std::vector<std::uint32_t> generated = run(argv[1], false, gen_interp, gen_clock);
  const std::vector<std::uint32_t> interpreted = run(argv[1], true, int_interp, int_clock);
  CHECK(generated == interpreted);
  CHECK(gen_clock == int_clock);  // both charge the same blocks at the same places (docs/adr/0007): the whole program, threads, loops and jump targets in the middle of blocks
  CHECK(gen_interp > 0 && gen_interp < 1000000);  // every function was generated; only the code a callee returns into in the middle of a function (the second pass of the double-return epilogue, 100000 epilogues of the unwloop test) is interpreted
  CHECK(int_interp > 100);  // and the second run really interpreted
  for (const Expect& e : expectations()) {
    if (e.index == 1) { CHECK(generated[1] != 0 && !(generated[1] & 0x80000000u)); continue; }
    if (generated[e.index] != e.value) {
      std::fprintf(stderr, "result %u (%s): got 0x%08x, expected 0x%08x\n", e.index, e.what, generated[e.index], e.value);
      ++g_failures;
    }
  }
  CHECK(generated[0] != 0 && !(generated[0] & 0x80000000u));  // the semaphore
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("all tests passed");
  return 0;
}
