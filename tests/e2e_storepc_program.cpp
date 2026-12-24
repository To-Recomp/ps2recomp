// SPDX-License-Identifier: GPL-3.0-or-later
// Writes the executable of the store-pc test: one routine that stores to an address outside RAM (so that the test's Hardware object sees
// the store) with sw, sh, swc1 and sw in a delay slot. ps2-gen translates it with --store-pc; e2e_storepc_run.cpp runs it.
//   e2e_storepc_program <out.elf>
#include <cstdio>
#include <filesystem>
#include <fstream>

#include "mips_asm.hpp"

using namespace mips;

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fputs("usage: e2e_storepc_program <out.elf>\n", stderr);
    return 2;
  }
  Asm a(0x100000);
  a.label("_start");
  a.lui(s0, 0x1234);        // 0x100000
  a.addiu(v0, zero, 5);     // 0x100004
  a.sw(v0, s0, 0);          // 0x100008
  a.sh(v0, s0, 4);          // 0x10000c
  a.swc1(0, s0, 8);         // 0x100010
  a.jr(ra);                 // 0x100014
  a.sw(v0, s0, 12);         // 0x100018, the delay slot
  a.finish();
  const auto text = words_to_bytes(a.words());
  std::vector<Segment> segs;
  segs.push_back({0x100000, static_cast<u32>(text.size()), static_cast<u32>(text.size()), 5, text});
  const auto elf = make_elf(a.addr("_start"), segs);
  const std::filesystem::path out = argv[1];
  if (out.has_parent_path()) std::filesystem::create_directories(out.parent_path());
  std::ofstream o(out, std::ios::binary);
  o.write(reinterpret_cast<const char*>(elf.data()), static_cast<std::streamsize>(elf.size()));
  if (!o) {
    std::fprintf(stderr, "cannot write %s\n", out.string().c_str());
    return 1;
  }
  return 0;
}
