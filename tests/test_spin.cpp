// spin_poll: a loop that can only wait is charged for the rest of its time slice in one step, exactly as if every pass had run.
#include <cstdio>
#include <cstdlib>

#include "ps2rt/runtime.hpp"

using namespace ps2rt;

namespace {
int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); ++g_fail; } } while (0)

volatile int g_flag = 0;
int g_slices = 0, g_polls[8] = {};
void on_preempt(Cpu&) {
  if (g_slices < 8) g_polls[g_slices] = slice_polls;
  if (++g_slices == 3) g_flag = 1;  // what the kernel does between slices: an interrupt handler releases the wait
}

// Waits for g_flag. `fast` uses spin_poll. Returns the number of passes the host really ran.
long wait_loop(Cpu& c, bool fast, int device_cost) {
  long passes = 0;
  while (!g_flag) {
    ++passes;
    if (device_cost) c.budget -= device_cost;  // a device register read inside the loop
    if (fast) spin_poll(c, 0x1000);
    else poll(c);
  }
  return passes;
}
}  // namespace

void nop_fn(Cpu&) {}

int main() {
#ifdef _WIN32
  _putenv("PS2RT_SPIN=1");
#else
  setenv("PS2RT_SPIN", "1", 1);
#endif
  hooks().preempt = on_preempt;
  static const FuncEntry table[] = {{0x100000, nop_fn}};
  register_functions(table, 1);
  for (const int cost : {0, 64}) {
    long passes[2];
    int polls[2][3];
    for (int fast = 0; fast < 2; ++fast) {
      Cpu c;
      g_flag = 0;
      g_slices = 0;
      c.budget = 4096;
      passes[fast] = wait_loop(c, fast != 0, cost);
      for (int i = 0; i < 3; ++i) polls[fast][i] = g_polls[i];
      CHECK(g_slices == 3, "slices %d", g_slices);
    }
    for (int i = 0; i < 3; ++i) CHECK(polls[0][i] == polls[1][i], "cost %d slice %d: charged %d, with the skip %d", cost, i, polls[0][i], polls[1][i]);
    CHECK(passes[1] * 10 < passes[0], "cost %d: %ld passes with the skip, %ld without", cost, passes[1], passes[0]);
  }
  // A loop whose registers change every pass is not skipped.
  {
    Cpu c;
    g_flag = 0;
    g_slices = 0;
    c.budget = 4096;
    long passes = 0;
    while (!g_flag) {
      ++passes;
      c.r[8].d[0] += 1;
      spin_poll(c, 0x2000);
    }
    CHECK(passes > 3 * 4000, "a counting loop ran %ld passes", passes);
  }
  // An indirect call inside the pass makes it impure: no skip even with equal registers.
  {
    Cpu c;
    g_flag = 0;
    g_slices = 0;
    c.budget = 4096;
    long passes = 0;
    while (!g_flag) {
      ++passes;
      call(c, 0x100000);
      spin_poll(c, 0x3000);
    }
    CHECK(passes > 3 * 4000, "a loop with calls ran %ld passes", passes);
  }
  // VU0 state is part of what a pass may change: a loop that only moves a vector register is not a wait.
  {
    Cpu c;
    g_flag = 0;
    g_slices = 0;
    c.budget = 4096;
    long passes = 0;
    while (!g_flag) {
      ++passes;
      c.vu.vf[3].f[1] += 1.0f;
      spin_poll(c, 0x4000);
    }
    CHECK(passes > 3 * 4000, "a loop that changes a VU0 register ran %ld passes", passes);
  }
  // Other code ran between two visits (a function was entered, a loop of its own went round): the registers match, but the visits are not
  // consecutive passes of one loop, so nothing may be skipped (the passes would be charged although the loop might not make them).
  {
    Cpu c;
    g_flag = 0;
    g_slices = 0;
    c.budget = 4096;
    long passes = 0;
    while (!g_flag) {
      ++passes;
      spin_poll(c, 0x5000);
      poll(c);
    }
    CHECK(passes > 3 * 2000, "a loop with another poll in it ran %ld passes", passes);
  }
  if (g_fail) return 1;
  std::printf("spin tests passed\n");
  return 0;
}
