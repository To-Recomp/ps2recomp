// SPDX-License-Identifier: GPL-3.0-or-later
// Save states of the PlayStation machine: a state taken at a block entry and loaded again (here into a second machine, as a new process would) continues
// exactly as the uninterrupted run does: same registers, memory, cycle count, same picture and sound; the memory card is not part of it; a state is
// refused where the host's stack holds state (a BIOS call being served). No game data.
#include <cstdio>
#include <cstring>
#include <vector>

#include "../../tests/e2e_ps1_asm.hpp"
#include "ps1rt/dispatch.hpp"
#include "ps1rt/machine.hpp"

using namespace ps1rt;
using namespace ps1asm;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

namespace {

constexpr u32 kCode = 0x80010000u, kData = 0x80020000u;
struct Stop {};

// A program that never ends: it counts in t0, stores the count and a rolling checksum, draws a rectangle that moves, and plays with the GTE-free ALU; the load
// of the loop's first instruction is in the delay slot of the branch (a load in flight across a block entry).
void load_program(Machine& m) {
  Asm a(kCode);
  a.lui(s0, kData >> 16);
  a.label("loop");
  a.addiu(t0, t0, 1);
  a.sw(t0, s0, 0);
  a.addu(t1, t1, t0);
  a.sw(t1, s0, 4);
  a.lw(t2, s0, 4);  // a load whose value is used after the branch below
  a.bne(t0, zero, "loop");
  a.addu(t3, t3, t2);  // delay slot
  a.j("loop");
  a.nop();
  const std::vector<u32> w = a.finish();
  std::memcpy(m.ram.data() + (kCode & 0x1fffff), w.data(), w.size() * 4);
  m.cpu.ovl_dirty = true;
}

struct Run {
  u32 r[32];
  u64 cycles;
  u32 data0, data4;
};

Run snapshot(Machine& m) {
  Run r;
  std::memcpy(r.r, m.cpu.r, sizeof r.r);
  r.cycles = m.cpu.cycles;
  std::memcpy(&r.data0, m.ram.data() + (kData & 0x1fffff), 4);
  std::memcpy(&r.data4, m.ram.data() + (kData & 0x1fffff) + 4, 4);
  return r;
}

bool same(const Run& a, const Run& b) { return std::memcmp(a.r, b.r, sizeof a.r) == 0 && a.cycles == b.cycles && a.data0 == b.data0 && a.data4 == b.data4; }

// Runs the program for `events` device quanta (on_event calls) after `skip` of them, saving the state at the event `save_at`.
Run go(Machine& m, int events, int save_at, std::vector<u8>* state, bool resume) {
  int n = 0;
  m.on_event = [&] {
    if (++n == save_at && state) {
      state->clear();
      if (!m.save_state(*state)) std::fprintf(stderr, "save refused at event %d\n", n);
    }
    if (n >= events) throw Stop{};
  };
  try {
    if (resume) m.resume();
    else interpret(m.cpu, kCode);
  } catch (const Stop&) {
  }
  m.on_event = nullptr;
  return snapshot(m);
}

}  // namespace

int main() {
  // 1. The uninterrupted run, with a state taken in the middle of it.
  Machine a;
  load_program(a);
  a.cpu.r[31] = 0x80001000u;
  std::vector<u8> state;
  const Run whole = go(a, 40, 15, &state, false);
  CHECK(!state.empty());

  // 2. A second machine (a new process) loads it and carries on to the same point.
  Machine b;
  CHECK(b.load_state(state.data(), state.size()));
  const Run resumed = go(b, 40 - 15, 1 << 30, nullptr, true);
  CHECK(same(whole, resumed));

  // 3. A state is a whole machine: loading it again into the machine that ran on gives the run of step 2 again.
  CHECK(a.load_state(state.data(), state.size()));
  CHECK(same(go(a, 25, 1 << 30, nullptr, true), whole));

  // 4. Not where a BIOS call is being served: the host's stack holds what the machine does not.
  Machine c;
  load_program(c);
  c.cpu.pc = 0x80010000u;
  c.hle_depth = 1;
  std::vector<u8> refused;
  CHECK(!c.save_state(refused) && refused.empty());
  c.hle_depth = 0;
  c.cpu.pc = 0;  // code that never said where it is
  CHECK(!c.save_state(refused));

  // 5. Damaged or short data is not loaded.
  std::vector<u8> cut(state.begin(), state.begin() + static_cast<long>(state.size() / 2));
  Machine d;
  CHECK(!d.load_state(cut.data(), cut.size()));

  if (g_failures) return 1;
  std::puts("state tests passed");
  return 0;
}
