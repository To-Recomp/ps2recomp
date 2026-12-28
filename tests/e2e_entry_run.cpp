// SPDX-License-Identifier: GPL-3.0-or-later
// A function seeded with --entry is translated and registered: calling it by address runs it.
//   e2e_entry_run <e2e.elf>
#include <cstdio>
#include <cstring>
#include <memory>

#include "game.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2rt/runtime.hpp"

using namespace ps2rt;

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fputs("usage: e2e_entry_run <e2e.elf>\n", stderr);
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
    const Func handler = find_function(0x100010);
    if (!handler) {
      std::fputs("0x100010 was not translated\n", stderr);
      return 1;
    }
    handler(cpu);
    if (cpu.r[2].d[0] != 0x12345678u) {
      std::fprintf(stderr, "v0 = 0x%llx, expected 0x12345678\n", static_cast<unsigned long long>(cpu.r[2].d[0]));
      return 1;
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  std::puts("entry test passed");
  return 0;
}
