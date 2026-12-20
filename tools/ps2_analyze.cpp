// SPDX-License-Identifier: GPL-3.0-or-later
// ps2-analyze: inspect a PlayStation 2 executable.
//   ps2-analyze info <elf>                      segments and entry point
//   ps2-analyze disasm <elf> <start> [count]    R5900 disassembly
//   ps2-analyze functions <elf> [--list]        function discovery statistics (and the list)
//   ps2-analyze sdk <elf>                       SDK functions identified by syscall number and library strings
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2recomp/r5900.hpp"
#include "ps2recomp/sdk.hpp"

using namespace ps2recomp;

static const char* origin_name(Origin o) {
  switch (o) {
    case Origin::EntryPoint: return "entry";
    case Origin::DirectCall: return "call";
    case Origin::CodePointer: return "code-pointer";
    case Origin::DataPointer: return "data-pointer";
    case Origin::JumpTable: return "jump-table";
    case Origin::Sweep: return "sweep";
    case Origin::Leaf: return "leaf-pointer";
  }
  return "?";
}

int main(int argc, char** argv) {
  try {
    if (argc < 3) {
      std::fputs("usage: ps2-analyze info <elf> | disasm <elf> <start> [count] | functions <elf> [--list]\n", stderr);
      return 2;
    }
    const std::string cmd = argv[1];
    const Elf elf = Elf::load(argv[2]);
    if (cmd == "info") {
      std::printf("entry 0x%08x, flags 0x%08x\n", elf.entry(), elf.flags());
      for (const auto& s : elf.segments()) {
        std::printf("segment 0x%08x size 0x%x flags %c%c%c\n", s.vaddr, s.mem_size, s.flags & 4 ? 'r' : '-',
                    s.flags & 2 ? 'w' : '-', s.flags & 1 ? 'x' : '-');
      }
      return 0;
    }
    if (cmd == "disasm" && argc >= 4) {
      std::uint32_t pc = static_cast<std::uint32_t>(std::strtoul(argv[3], nullptr, 0));
      const unsigned n = argc >= 5 ? static_cast<unsigned>(std::strtoul(argv[4], nullptr, 0)) : 32;
      for (unsigned k = 0; k < n; ++k, pc += 4) {
        std::uint32_t w;
        if (!elf.word(pc, w)) break;
        std::printf("%08x:  %08x  %s\n", pc, w, r5900::disassemble(r5900::decode(w, pc)).c_str());
      }
      return 0;
    }
    if (cmd == "functions") {
      const bool list = argc >= 4 && std::strcmp(argv[3], "--list") == 0;
      const bool gaps = argc >= 4 && std::strcmp(argv[3], "--gaps") == 0;
      const Analysis a = analyze(elf);
      unsigned by_origin[8] = {}, indirect = 0, tables = 0, icalls = 0;
      for (const auto& [e, f] : a.functions) {
        ++by_origin[static_cast<int>(a.origins.at(e))];
        indirect += f.indirect_jumps;
        tables += f.jump_tables;
        icalls += f.indirect_calls;
        if (list) {
          std::printf("%08x-%08x %5u insns  %-12s calls %zu\n", f.entry, f.end, f.instructions, origin_name(a.origins.at(e)),
                      f.calls.size());
        }
      }
      const std::uint32_t words = (a.code_hi - a.code_lo) / 4;
      std::printf("code 0x%08x-0x%08x (%u words)\n", a.code_lo, a.code_hi, words);
      std::printf("functions: %zu (entry %u, call %u, code pointer %u, data pointer %u, sweep %u, leaf pointer %u)\n",
                  a.functions.size(), by_origin[0], by_origin[1], by_origin[2], by_origin[3], by_origin[5], by_origin[6]);
      std::printf("reached instructions: %u (%.1f%% of the segment; the rest is data or unreached)\n", a.reached_words,
                  100.0 * a.reached_words / words);
      std::printf("jump tables resolved: %u, unresolved indirect jumps: %u, indirect calls: %u\n", tables, indirect, icalls);
      if (gaps) {  // runs of unreached words that decode as instructions, longest first
        struct Run { std::uint32_t at, len; };
        std::vector<Run> runs;
        for (std::uint32_t k = 0; k < a.owner.size();) {
          std::uint32_t w;
          const std::uint32_t at = a.code_lo + 4 * k;
          if (a.owner[k] == 0 && elf.word(at, w) && r5900::decode(w, at).valid()) {
            std::uint32_t n = k;
            while (n < a.owner.size() && a.owner[n] == 0 && elf.word(a.code_lo + 4 * n, w) && r5900::decode(w, a.code_lo + 4 * n).valid()) ++n;
            runs.push_back({at, n - k});
            k = n;
          } else {
            ++k;
          }
        }
        std::sort(runs.begin(), runs.end(), [](const Run& x, const Run& y) { return x.len > y.len; });
        for (const auto& r : runs) std::printf("gap 0x%08x %u words\n", r.at, r.len);
      }
      std::printf("invalid words reached by control flow: %u\n", a.invalid_words);
      for (std::uint32_t at : a.invalid_at) std::printf("  invalid at 0x%08x\n", at);
      return 0;
    }
    if (cmd == "sdk") {
      const Analysis a = analyze(elf);
      const auto fns = identify_sdk(elf, a);
      std::map<std::string, unsigned> named, unnamed;
      for (const auto& f : fns) {
        std::printf("%08x  %-6s %-28s %s\n", f.address, f.library.c_str(), f.name.empty() ? "-" : f.name.c_str(), f.reason.c_str());
        ++(f.name.empty() ? unnamed : named)[f.library];
      }
      std::printf("\n%zu SDK functions\n", fns.size());
      for (const char* lib : {"kernel", "sif", "stdio", "dma", "graph", "pad", "mtap", "mc", "cdvd", "vu0", "libc", "fileio", "iopheap", "loadfile", "rpc", "sdk"}) {
        if (named[lib] || unnamed[lib]) std::printf("  %-7s %u named, %u library only\n", lib, named[lib], unnamed[lib]);
      }
      return 0;
    }
    std::fputs("unknown command\n", stderr);
    return 2;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
