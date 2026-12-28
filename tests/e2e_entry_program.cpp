// SPDX-License-Identifier: GPL-3.0-or-later
// Writes the executable of the entry test: `_start` returns at once; after it, with a gap of padding, a leaf routine without a prologue
// that nothing calls (what an interrupt handler registered by address looks like). ps2-gen translates it only when told with --entry;
// e2e_entry_run.cpp runs it.
//   e2e_entry_program <out.elf>
#include <cstdio>
#include <filesystem>
#include <fstream>

#include "mips_asm.hpp"

using namespace mips;

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fputs("usage: e2e_entry_program <out.elf>\n", stderr);
    return 2;
  }
  Asm a(0x100000);
  a.label("_start");
  a.jr(ra);                 // 0x100000
  a.nop();                  // 0x100004
  a.nop();                  // 0x100008
  a.nop();                  // 0x10000c
  a.label("handler");
  a.lui(v0, 0x1234);        // 0x100010
  a.ori(v0, v0, 0x5678);    // 0x100014
  a.jr(ra);                 // 0x100018
  a.nop();                  // 0x10001c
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
