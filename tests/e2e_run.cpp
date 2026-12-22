// SPDX-License-Identifier: GPL-3.0-or-later
// Runs the recompiled synthetic program of the end-to-end test and checks what it left in memory.
//   e2e_run <e2e.elf>
#include <cstdio>
#include <cstring>
#include <memory>

#include "game.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2rt/runtime.hpp"

using namespace ps2rt;

static int g_failures = 0;
#define CHECK(cond)                                                                    \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);    \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fputs("usage: e2e_run <e2e.elf>\n", stderr);
    return 2;
  }
  try {
    const ps2recomp::Elf elf = ps2recomp::Elf::load(argv[1]);
    auto mem = std::make_unique<Memory>();
    Cpu cpu;
    cpu.mem = mem.get();
    for (const auto& s : elf.segments()) {
      if (!s.data.empty()) std::memcpy(mem->ptr(s.vaddr, s.data.size()), s.data.data(), s.data.size());
    }
    game::register_game();
    const Func entry = find_function(elf.entry());
    CHECK(entry != nullptr);
    if (!entry) return 1;
    entry(cpu);

    auto r = [&](u32 index) { return mem->rd<u32>(0x200000u + 4 * index); };
    CHECK(r(0) == 55);           // loop with the counter decremented in the delay slot
    CHECK(r(1) == 0xFFFFFFFFu);  // the slot ran once more when the loop ended
    CHECK(r(2) == 11);           // branch-likely: taken slot runs, skipped code and nullified slot do not
    CHECK(r(3) == 10);           // jalr with the argument in the slot
    CHECK(r(4) == 42);           // jal with the argument in the slot
    CHECK(r(5) == 100 && r(6) == 200 && r(7) == 300 && r(8) == 0xFFFFFFFFu);  // jump table and its default
    CHECK(r(9) == 7);            // (1.5 + 2.25) * 2.0 truncated
    CHECK(r(10) == 0x55443322u); // lwr + lwl at an odd address
    CHECK(r(11) == 42 && r(12) == 16);  // mult with a destination; 100 / 7 -> 14 + 2
    CHECK(r(13) == 120);         // recursive factorial of 5
    CHECK(r(14) == 16);          // tail call with the argument in the slot
    CHECK(r(15) == 10);          // a routine whose entry lies above code of its own that a branch goes back to

    float v[4];
    std::memcpy(v, mem->ptr(0x200320, 16), 16);
    CHECK(v[0] == 11.0f && v[1] == 22.0f && v[2] == 33.0f && v[3] == 44.0f);  // VU0 vadd
    u32 q[4], p[4];
    std::memcpy(q, mem->ptr(0x200420, 16), 16);
    std::memcpy(p, mem->ptr(0x200430, 16), 16);
    CHECK(q[0] == 11 && q[1] == 22 && q[2] == 33 && q[3] == 44);  // paddw
    CHECK(p[0] == 10 && p[1] == 1 && p[2] == 20 && p[3] == 2);    // pextlw
    CHECK(cpu.r[29].d[0] == 0x1000000u);  // the entry routine restored the stack pointer it set up
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("end-to-end test passed");
  return 0;
}
