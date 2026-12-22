// SPDX-License-Identifier: GPL-3.0-or-later
// a64-dis MODULE.nro [--text] [--invalid]: decodes the text segment of a plain NRO; prints how many instructions decode, and with --text
// every instruction (address, word, assembler text) for comparison with another disassembler.
#include <cstdio>
#include <cstring>
#include <map>

#include "ps2recomp/a64.hpp"
#include "ps2recomp/nro.hpp"

using namespace ps2recomp;

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: a64-dis MODULE.nro [--text] [--invalid]\n");
    return 2;
  }
  bool text = false, invalid = false;
  for (int k = 2; k < argc; ++k) {
    if (!std::strcmp(argv[k], "--text")) text = true;
    else if (!std::strcmp(argv[k], "--invalid")) invalid = true;
  }
  try {
    const Nro n = Nro::load(argv[1]);
    std::map<int, unsigned> count;
    unsigned bad = 0, total = 0;
    for (std::uint32_t a = 0; a + 4 <= n.text_size; a += 4) {
      const std::uint32_t raw = n.u32(a);
      const a64::Insn i = a64::decode(raw);
      ++total;
      ++count[static_cast<int>(i.op)];
      if (i.op == a64::Op::Invalid) {
        ++bad;
        if (invalid) std::printf("%08x: %08x\n", a, raw);
      }
      if (text) std::printf("%x:%08x:%s\n", a, raw, a64::disassemble(i, a).c_str());
    }
    std::fprintf(stderr, "%u instructions, %u not decoded, %zu relocations, %zu symbols, %zu init functions\n", total, bad, n.relocs.size(), n.symbols.size(), n.init_array.size());
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "a64-dis: %s\n", e.what());
    return 1;
  }
}
