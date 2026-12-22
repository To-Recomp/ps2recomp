// SPDX-License-Identifier: GPL-3.0-or-later
// a64-gen: turns a plain AArch64 NRO module (a Nintendo Switch plugin) into C++ that runs on the a64rt library.
//   a64-gen <module.nro> <out-dir> [--namespace NAME] [--per-file N] [--stats] [--names FILE]
// <out-dir>/CMakeLists.txt defines the static library `<ns>_recomp` (default namespace "game") that links a64rt.
// The output is the translation of the player's module: never commit or distribute it.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include "ps2recomp/codegen_a64.hpp"

using namespace ps2recomp;

namespace {
void write_if_changed(const std::filesystem::path& p, const std::string& text) {
  {
    std::ifstream existing(p, std::ios::binary);
    if (existing) {
      const std::string old((std::istreambuf_iterator<char>(existing)), std::istreambuf_iterator<char>());
      if (old == text) return;
    }
  }
  std::ofstream o(p, std::ios::binary);
  o.write(text.data(), static_cast<std::streamsize>(text.size()));
  if (!o) throw Error("cannot write " + p.string());
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 3) {
      std::fputs("usage: a64-gen <module.nro> <out-dir> [--namespace NAME] [--per-file N] [--stats] [--names FILE]\n", stderr);
      return 2;
    }
    GenOptions opt;
    opt.instructions_per_file = 40000;
    bool stats = false;
    for (int i = 3; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--namespace" && i + 1 < argc) opt.ns = argv[++i];
      else if (a == "--per-file" && i + 1 < argc) opt.instructions_per_file = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
      else if (a == "--stats") stats = true;
      else if (a == "--names" && i + 1 < argc) opt.names = read_name_table(argv[++i]).program;
      else {
        std::fprintf(stderr, "unknown argument: %s\n", a.c_str());
        return 2;
      }
    }
    const Nro nro = Nro::load(argv[1]);
    GenStats gs;
    const auto files = a64::generate(nro, opt, &gs);
    const std::filesystem::path out = argv[2];
    std::filesystem::create_directories(out);
    for (const auto& f : files) write_if_changed(out / f.name, f.text);
    std::printf("%u functions, %u instructions, %u jump tables resolved, %u register jumps unresolved, %u undecodable words, %zu files\n", gs.functions, gs.instructions,
                gs.tail_calls, gs.indirect_jumps, gs.invalid_words, files.size());
    (void)stats;
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "a64-gen: %s\n", e.what());
    return 1;
  }
}
