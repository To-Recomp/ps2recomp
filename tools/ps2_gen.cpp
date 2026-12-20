// SPDX-License-Identifier: GPL-3.0-or-later
// ps2-gen: turns a PlayStation 2 executable into C++ that runs on the ps2rt library.
//   ps2-gen <executable.elf> <out-dir> [--namespace NAME] [--per-file N] [--stats]
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/codegen.hpp"
#include "ps2recomp/elf.hpp"

using namespace ps2recomp;

int main(int argc, char** argv) {
  try {
    if (argc < 3) {
      std::fputs("usage: ps2-gen <executable.elf> <out-dir> [--namespace NAME] [--per-file N] [--stats]\n", stderr);
      return 2;
    }
    GenOptions opt;
    bool stats = false;
    for (int i = 3; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--namespace" && i + 1 < argc) opt.ns = argv[++i];
      else if (a == "--per-file" && i + 1 < argc) opt.instructions_per_file = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
      else if (a == "--stats") stats = true;
      else {
        std::fprintf(stderr, "unknown argument: %s\n", a.c_str());
        return 2;
      }
    }
    const Elf elf = Elf::load(argv[1]);
    const Analysis an = analyze(elf);
    GenStats st;
    const std::vector<GenFile> files = generate(elf, an, opt, &st);
    const std::filesystem::path out = argv[2];
    std::filesystem::create_directories(out);
    for (const GenFile& f : files) {
      {  // leave a file alone when it already holds the same text, so that a build does not recompile it
        std::ifstream existing(out / f.name, std::ios::binary);
        if (existing) {
          const std::string old((std::istreambuf_iterator<char>(existing)), std::istreambuf_iterator<char>());
          if (old == f.text) continue;
        }
      }
      std::ofstream o(out / f.name, std::ios::binary);  // binary: the same bytes on every platform
      o.write(f.text.data(), static_cast<std::streamsize>(f.text.size()));
      if (!o) throw Error("cannot write " + (out / f.name).string());
    }
    std::printf("%u functions, %u instructions in %zu files; %u tail calls, %u indirect jumps, %u invalid words\n", st.functions,
                st.instructions, files.size(), st.tail_calls, st.indirect_jumps, st.invalid_words);
    if (stats) {
      for (const auto& m : st.mnemonics) std::printf("%8u  %s\n", m.second, m.first.c_str());
    }
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
