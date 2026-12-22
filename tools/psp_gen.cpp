// SPDX-License-Identifier: GPL-3.0-or-later
// psp-gen: turns a plain PSP module (PRX or ELF) into C++ that runs on the psprt library.
//   psp-gen <module.prx> <out-dir> [--namespace NAME] [--per-file N] [--stats] [--trace-blocks] [--base 0xADDR]
//   psp-gen - <out-dir> --iso GAME.iso --config GAME.cfg
// The second form reads the module named in the config from the player's UMD image. Config lines (`#` starts a comment):
//   module PATH              the plain PRX / ELF on the disc (e.g. PSP_GAME/SYSDIR/BOOT.BIN); never an encrypted ~PSP file
//   base 0xADDR              where the relocatable module is placed (default 0x08804000, where the kernel puts the first user module)
// --names FILE adds a `// name` comment above each listed function: lines `ADDRESS<TAB>NAME` (hex address, as tools/match_names.py writes them).
// <out-dir>/CMakeLists.txt defines the static library `<ns>_recomp` (default namespace "game") that links psprt.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/codegen_allegrex.hpp"
#include "ps2recomp/psp_module.hpp"
#include "ps2rt/disc.hpp"

using namespace ps2recomp;

namespace {

std::vector<std::uint8_t> read_file(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw Error("cannot read " + path);
  return std::vector<std::uint8_t>((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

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
      std::fputs("usage: psp-gen <module.prx> <out-dir> [--namespace NAME] [--per-file N] [--stats] [--trace-blocks] [--base 0xADDR] [--names FILE]\n"
                 "       psp-gen - <out-dir> --iso GAME.iso --config GAME.cfg\n", stderr);
      return 2;
    }
    GenOptions opt;
    bool stats = false;
    std::uint32_t base = 0x08804000;
    std::string iso_path, config_path, module_path;
    for (int i = 3; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--namespace" && i + 1 < argc) opt.ns = argv[++i];
      else if (a == "--per-file" && i + 1 < argc) opt.instructions_per_file = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
      else if (a == "--stats") stats = true;
      else if (a == "--trace-blocks") opt.trace_blocks = true;
      else if (a == "--base" && i + 1 < argc) base = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      else if (a == "--iso" && i + 1 < argc) iso_path = argv[++i];
      else if (a == "--config" && i + 1 < argc) config_path = argv[++i];
      else if (a == "--names" && i + 1 < argc) opt.names = read_name_table(argv[++i]).program;
      else {
        std::fprintf(stderr, "unknown argument: %s\n", a.c_str());
        return 2;
      }
    }
    std::vector<std::uint8_t> bytes;
    if (!iso_path.empty() || !config_path.empty()) {
      if (iso_path.empty() || config_path.empty()) throw Error("--iso and --config go together");
      ps2rt::Disc disc;
      if (!disc.open(iso_path)) throw Error("cannot read " + iso_path + " as an ISO 9660 image");
      std::ifstream cfg(config_path);
      if (!cfg) throw Error("cannot read " + config_path);
      std::string line;
      while (std::getline(cfg, line)) {
        if (const auto hash = line.find('#'); hash != std::string::npos) line.resize(hash);
        std::istringstream ls(line);
        std::string kind;
        if (!(ls >> kind)) continue;
        if (kind == "module") {
          ls >> module_path;
          if (module_path.empty()) throw Error("bad module line in " + config_path);
        } else if (kind == "base") {
          std::string v;
          ls >> v;
          base = static_cast<std::uint32_t>(std::strtoul(v.c_str(), nullptr, 0));
        } else {
          throw Error("unknown line in " + config_path + ": " + line);
        }
      }
      if (module_path.empty()) throw Error(config_path + " names no module (module PATH)");
      if (!disc.read_file(module_path, bytes)) throw Error("the disc has no " + module_path);
    } else {
      bytes = read_file(argv[1]);
    }
    const std::filesystem::path out = argv[2];
    const PspModule module = load_psp_module(bytes, base);
    AnalysisOptions ao;
    ao.isa = Isa::Allegrex;
    if (module.stop) ao.extra_entries.push_back(module.stop);
    for (const PspExport& e : module.exports)
      if (!e.variable && e.address) ao.extra_entries.push_back(e.address);
    const Analysis an = analyze(module.image, ao);
    GenStats st;
    const std::vector<GenFile> files = allegrex::generate(module, an, opt, &st);
    std::filesystem::create_directories(out);
    for (const GenFile& f : files) write_if_changed(out / f.name, f.text);
    std::printf("module %s: %u functions, %u instructions in %zu files; %u tail calls, %u indirect jumps, %u invalid words\n", module.name.c_str(), st.functions,
                st.instructions, files.size(), st.tail_calls, st.indirect_jumps, st.invalid_words);
    if (stats)
      for (const auto& m : st.mnemonics) std::printf("%8u  %s\n", m.second, m.first.c_str());
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
