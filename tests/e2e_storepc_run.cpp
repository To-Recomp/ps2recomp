// SPDX-License-Identifier: GPL-3.0-or-later
// A program generated with --store-pc records the address of each store instruction before it runs, so that a store watch can name the
// instruction (not only the last function entered). The test sees the stores through a Hardware object, which reads Cpu::pc_hint.
//   e2e_storepc_run <e2e.elf>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "game.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2rt/runtime.hpp"

using namespace ps2rt;

namespace {
struct Spy : Hardware {
  const Cpu* cpu = nullptr;
  std::vector<u32> pcs;
  void write(u32, unsigned, u64) override { pcs.push_back(cpu->pc_hint); }
  u64 read(u32, unsigned) override { return 0; }
};
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fputs("usage: e2e_storepc_run <e2e.elf>\n", stderr);
    return 2;
  }
  try {
    const ps2recomp::Elf elf = ps2recomp::Elf::load(argv[1]);
    auto mem = std::make_unique<Memory>();
    Spy spy;
    Cpu cpu;
    cpu.mem = mem.get();
    spy.cpu = &cpu;
    mem->hardware = &spy;
    for (const auto& s : elf.segments()) {
      if (!s.data.empty()) std::memcpy(mem->ptr(s.vaddr, s.data.size()), s.data.data(), s.data.size());
    }
    game::register_game();
    const Func entry = find_function(elf.entry());
    if (!entry) return 1;
    entry(cpu);
    const std::vector<u32> want = {0x100008, 0x10000c, 0x100010, 0x100018};
    if (spy.pcs != want) {
      std::fprintf(stderr, "store addresses seen: %zu, first 0x%x (expected 4: sw, sh, swc1, sw in the delay slot)\n", spy.pcs.size(), spy.pcs.empty() ? 0u : spy.pcs[0]);
      return 1;
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  std::puts("store-pc test passed");
  return 0;
}
