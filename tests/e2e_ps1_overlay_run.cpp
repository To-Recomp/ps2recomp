// SPDX-License-Identifier: GPL-3.0-or-later
// End-to-end test of the overlays of a PlayStation 1 program: a code slot inside the executable (its initial image is an overlay of its
// own and none of it is resident code), a second image for the same slot, and an overlay in another window that calls into the slot.
// Several windows are in effect at once; a window whose code no longer matches any image runs in the interpreter; data inside an image
// may change without losing it.
//   ps1_overlay_e2e <e2e.exe> <slot2.bin> <eng.bin>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <vector>

#include "game.hpp"
#include "ps1rt/dispatch.hpp"
#include "ps1rt/machine.hpp"

using namespace ps1rt;

static int g_failures = 0;
#define CHECK(cond)                                                                    \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);    \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

namespace {

constexpr u32 kEntry = 0x80010000u, kSlot = 0x80010400u, kEngine = 0x80020000u, kOut = 0x80100400u;

std::vector<u8> read_file(const char* path) {
  std::ifstream in(path, std::ios::binary);
  return std::vector<u8>((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

u32 mem32(Machine& m, u32 addr) {
  u32 v;
  std::memcpy(&v, m.ram.data() + (addr & 0x1fffff), 4);
  return v;
}
void put32(Machine& m, u32 addr, u32 v) { std::memcpy(m.ram.data() + (addr & 0x1fffff), &v, 4); }

// What the program returns from the slot and from the overlay that calls it.
struct Result { u32 slot, engine; };

Result run(Machine& m, bool flush = true) {
  if (flush) m.cpu.ovl_dirty = true;  // the program flushes the instruction cache after it loads code (FlushCache)
  m.cpu.r[29] = 0x801fff00u;
  m.cpu.r[31] = 0x80001000u;
  call(m.cpu, kEntry);
  return {mem32(m, kOut), mem32(m, kOut + 4)};
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 4) {
    std::fputs("usage: ps1_overlay_e2e <e2e.exe> <slot2.bin> <eng.bin>\n", stderr);
    return 2;
  }
  const std::vector<u8> exe = read_file(argv[1]), slot2 = read_file(argv[2]), eng = read_file(argv[3]);
  CHECK(exe.size() > 0x800 && !slot2.empty() && !eng.empty());

  Machine m;
  u32 size;
  std::memcpy(&size, exe.data() + 0x1c, 4);
  std::memcpy(m.ram.data() + (kEntry & 0x1fffff), exe.data() + 0x800, size);
  std::memcpy(m.ram.data() + (kEngine & 0x1fffff), eng.data(), eng.size());
  m.kernel.boot(0x801fff00u, 0);
  game::register_game();

  // Both windows are in effect at once: the slot holds its initial image, the engine overlay calls into it.
  Result r = run(m);
  CHECK(r.slot == 1 && r.engine == 101);
  CHECK(overlay_in_ram(m.cpu, "ov_slot0") && overlay_in_ram(m.cpu, "ov_eng") && !overlay_in_ram(m.cpu, "ov_slot2"));

  // The game loads another image over the slot.
  std::memcpy(m.ram.data() + (kSlot & 0x1fffff), slot2.data(), slot2.size());
  r = run(m);
  CHECK(r.slot == 2 && r.engine == 102);
  CHECK(!overlay_in_ram(m.cpu, "ov_slot0") && overlay_in_ram(m.cpu, "ov_slot2") && overlay_in_ram(m.cpu, "ov_eng"));

  // Data inside the image changes while the game runs: still the same overlay.
  put32(m, kSlot + 0xfc, 0x55aa55aa);
  r = run(m);
  CHECK(r.slot == 2 && r.engine == 102 && overlay_in_ram(m.cpu, "ov_slot2"));

  // Code that matches no image (patched by the game): neither slot overlay is in effect, the interpreter runs what RAM holds, and the
  // other window keeps its overlay.
  put32(m, kSlot + 8, 0x24020007u);  // addiu v0, zero, 7 in place of the returned 2
  r = run(m);
  CHECK(r.slot == 7 && r.engine == 107);
  CHECK(!overlay_in_ram(m.cpu, "ov_slot0") && !overlay_in_ram(m.cpu, "ov_slot2") && overlay_in_ram(m.cpu, "ov_eng"));

  // The initial image comes back (a second load): its overlay is in effect again.
  std::memcpy(m.ram.data() + (kSlot & 0x1fffff), exe.data() + 0x800 + (kSlot - kEntry), 0x100);
  r = run(m);
  CHECK(r.slot == 1 && r.engine == 101 && overlay_in_ram(m.cpu, "ov_slot0"));

  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("ps1 overlay end-to-end test passed");
  return 0;
}
