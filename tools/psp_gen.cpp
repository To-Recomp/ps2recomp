// SPDX-License-Identifier: GPL-3.0-or-later
// psp-gen: turns a PSP module (a plain PRX such as BOOT.BIN) into C++ that runs on the psprt library.
//   psp-gen <module.prx | -> <out-dir> [--iso GAME.iso [--file PSP_GAME/SYSDIR/BOOT.BIN]] [--base 0x08804000] [--namespace NAME]
//           [--per-file N] [--stats] [--dispatch-calls]
// With `-` the module is read from the disc image (default file PSP_GAME/SYSDIR/BOOT.BIN). Import stubs are not translated: the table
// the generator writes maps each stub to its (library, NID) for the HLE of psprt. <out-dir>/CMakeLists.txt defines `<ns>_recomp`.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/codegen_allegrex.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2recomp/psp_module.hpp"
#include "ps2rt/disc.hpp"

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
      std::fputs("usage: psp-gen <module.prx | -> <out-dir> [--iso GAME.iso [--file PATH]] [--base 0xADDR] [--namespace NAME] [--per-file N] [--stats] [--dispatch-calls] [--trace-calls]\n", stderr);
      return 2;
    }
    GenOptions opt;
    bool stats = false;
    std::uint32_t base = 0x08804000;
    std::string iso_path, file = "PSP_GAME/SYSDIR/BOOT.BIN";
    for (int i = 3; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--namespace" && i + 1 < argc) opt.ns = argv[++i];
      else if (a == "--per-file" && i + 1 < argc) opt.instructions_per_file = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
      else if (a == "--stats") stats = true;
      else if (a == "--dispatch-calls") opt.dispatch_calls = true;
      else if (a == "--trace-calls") opt.trace_blocks = true;
      else if (a == "--base" && i + 1 < argc) base = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
      else if (a == "--iso" && i + 1 < argc) iso_path = argv[++i];
      else if (a == "--file" && i + 1 < argc) file = argv[++i];
      else { std::fprintf(stderr, "unknown argument: %s\n", a.c_str()); return 2; }
    }
    std::vector<std::uint8_t> bytes;
    if (std::string(argv[1]) == "-") {
      ps2rt::Disc disc;
      if (iso_path.empty() || !disc.open(iso_path)) throw Error("cannot read the disc image (--iso)");
      if (!disc.read_file(file, bytes)) throw Error(file + " is not on the disc");
    } else {
      std::ifstream in(argv[1], std::ios::binary);
      if (!in) throw Error(std::string("cannot read ") + argv[1]);
      bytes.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }
    const Elf elf = Elf::from_prx(bytes, base);
    const psp::ModuleInfo mod = psp::read_module(elf);
    AnalysisOptions ao{Isa::Allegrex};
    ao.extra_entries.push_back(elf.entry());
    Analysis an = analyze(elf, ao);
    // Import stubs are no code to translate; calls to them reach the HLE through the import table.
    std::vector<allegrex::ImportRef> imports;
    for (const auto& im : mod.imports) {
      imports.push_back({im.stub, im.library, im.nid, im.name ? im.name : ""});
      for (std::uint32_t a = im.stub; a < im.stub + 8; a += 4) an.functions.erase(a);
    }
    GenStats gs;
    const auto files = allegrex::generate(elf, an, opt, imports, &gs);
    const std::filesystem::path out(argv[2]);
    std::filesystem::create_directories(out);
    for (const auto& f : files) write_if_changed(out / f.name, f.text);
    std::printf("%u functions, %u instructions in %zu files; %u tail calls, %u indirect jumps, %u invalid words, %zu imports\n", gs.functions, gs.instructions,
                files.size(), gs.tail_calls, gs.indirect_jumps, gs.invalid_words, imports.size());
    if (stats)
      for (const auto& [m, n] : gs.mnemonics) std::printf("  %-10s %u\n", m.c_str(), n);
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "psp-gen: %s\n", e.what());
    return 1;
  }
}
