// SPDX-License-Identifier: GPL-3.0-or-later
// ps1-gen: turns a PlayStation 1 executable into C++ that runs on the ps1rt library.
//   ps1-gen <executable.exe> <out-dir> [--namespace NAME] [--per-file N] [--stats] [--dispatch-calls] [--trace-blocks] [--base 0xADDR] [--overlay NAME=FILE[@ADDRESS]]... [--slot NAME=0xLO-0xHI]...
//   ps1-gen - <out-dir> --iso GAME.cue --config GAME.cfg
// --names FILE adds a `// name` comment above each function listed in FILE: lines `ADDRESS<TAB>NAME`, or `OVERLAY:ADDRESS<TAB>NAME` for an overlay.
// The second form reads the executable and the overlays named in the config from the player's disc image. Config lines (`#` starts a
// comment):
//   exe NAME                 the PS-X EXE on the disc (also written to <out-dir>/NAME for the runner)
//   base 0xADDR              the load address of the overlays that follow (overridden by an address on the overlay line)
//   overlay NAME PATH [0xADDR]   a code file the game loads at run time (see ps1rt::register_overlay)
//   overlay_file NAME HOSTFILE 0xADDR   the same, read from a file of the host (relative to the config's directory): code that the game
//                            keeps compressed on the disc, unpacked by the player's own tooling before generation
//   slot NAME 0xLO 0xHI      [LO, HI) of the executable is a code slot: the game loads other code over it at run time. What the executable holds
//                            there is the initial image, generated as the overlay NAME; none of it is resident code (calls into it are dispatched)
// An overlay has no header: its load address must be given (`base`, the optional address, or --base for all that have none).
// <out-dir>/CMakeLists.txt defines the static library `<ns>_recomp` (default namespace "game") that links ps1rt.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/codegen_r3000.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2rt/disc.hpp"

using namespace ps2recomp;

namespace {

struct Slot {
  std::string name;
  std::uint32_t lo = 0, hi = 0;
};

struct OverlaySource {
  std::string name;
  std::vector<std::uint8_t> bytes;
  std::uint32_t base = 0;
  bool have_base = false;
};

std::vector<std::uint8_t> read_file(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw Error("cannot read " + path);
  return std::vector<std::uint8_t>((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

void write_if_changed(const std::filesystem::path& p, const std::string& text) {
  {  // leave a file alone when it already holds the same text, so that a build does not recompile it
    std::ifstream existing(p, std::ios::binary);
    if (existing) {
      const std::string old((std::istreambuf_iterator<char>(existing)), std::istreambuf_iterator<char>());
      if (old == text) return;
    }
  }
  std::ofstream o(p, std::ios::binary);  // binary: the same bytes on every platform
  o.write(text.data(), static_cast<std::streamsize>(text.size()));
  if (!o) throw Error("cannot write " + p.string());
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 3) {
      std::fputs("usage: ps1-gen <executable.exe> <out-dir> [--namespace NAME] [--per-file N] [--stats] [--dispatch-calls] [--trace-blocks] [--base 0xADDR] [--overlay NAME=FILE[@ADDRESS]]... [--slot NAME=LO-HI]... [--names FILE]\n"
                 "       ps1-gen - <out-dir> --iso GAME.cue --config GAME.cfg\n", stderr);
      return 2;
    }
    GenOptions opt;
    bool stats = false, have_default_base = false;
    std::uint32_t default_base = 0;
    std::vector<std::string> overlay_args, slot_args;
    std::string iso_path, config_path, names_path;
    for (int i = 3; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--namespace" && i + 1 < argc) opt.ns = argv[++i];
      else if (a == "--per-file" && i + 1 < argc) opt.instructions_per_file = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
      else if (a == "--stats") stats = true;
      else if (a == "--dispatch-calls") opt.dispatch_calls = true;
      else if (a == "--trace-blocks") opt.trace_blocks = true;
      else if (a == "--base" && i + 1 < argc) { default_base = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0)); have_default_base = true; }
      else if (a == "--overlay" && i + 1 < argc) overlay_args.push_back(argv[++i]);
      else if (a == "--slot" && i + 1 < argc) slot_args.push_back(argv[++i]);
      else if (a == "--iso" && i + 1 < argc) iso_path = argv[++i];
      else if (a == "--config" && i + 1 < argc) config_path = argv[++i];
      else if (a == "--names" && i + 1 < argc) names_path = argv[++i];
      else {
        std::fprintf(stderr, "unknown argument: %s\n", a.c_str());
        return 2;
      }
    }
    const std::filesystem::path out = argv[2];
    std::vector<OverlaySource> overlays;
    std::vector<std::uint8_t> exe_bytes;
    std::string exe_name;
    std::vector<Slot> slots;
    if (!iso_path.empty() || !config_path.empty()) {
      if (iso_path.empty() || config_path.empty()) throw Error("--iso and --config go together");
      ps2rt::Disc disc;
      if (!disc.open(iso_path)) throw Error("cannot read " + iso_path + " as an ISO 9660 image");
      const std::filesystem::path config_dir = std::filesystem::path(config_path).parent_path();
      std::ifstream cfg(config_path);
      if (!cfg) throw Error("cannot read " + config_path);
      std::string line;
      std::uint32_t base = default_base;
      bool have_base = have_default_base;
      while (std::getline(cfg, line)) {
        if (const auto hash = line.find('#'); hash != std::string::npos) line.resize(hash);
        std::istringstream ls(line);
        std::string kind;
        if (!(ls >> kind)) continue;
        if (kind == "exe") {
          ls >> exe_name;
          if (exe_name.empty()) throw Error("bad exe line in " + config_path + ": " + line);
          if (!disc.read_file(exe_name, exe_bytes)) throw Error("the disc has no " + exe_name);
        } else if (kind == "base") {
          std::string v;
          ls >> v;
          if (v.empty()) throw Error("bad base line in " + config_path + ": " + line);
          base = static_cast<std::uint32_t>(std::strtoul(v.c_str(), nullptr, 0));
          have_base = true;
        } else if (kind == "overlay") {
          OverlaySource o;
          std::string path, at;
          ls >> o.name >> path >> at;
          if (o.name.empty() || path.empty()) throw Error("bad overlay line in " + config_path + ": " + line);
          if (!disc.read_file(path, o.bytes)) throw Error("the disc has no " + path);
          o.base = at.empty() ? base : static_cast<std::uint32_t>(std::strtoul(at.c_str(), nullptr, 0));
          o.have_base = !at.empty() || have_base;
          overlays.push_back(std::move(o));
        } else if (kind == "overlay_file") {
          OverlaySource o;
          std::string path, at;
          ls >> o.name >> path >> at;
          if (o.name.empty() || path.empty() || at.empty()) throw Error("bad overlay_file line in " + config_path + ": " + line);
          o.bytes = read_file((config_dir / path).string());
          o.base = static_cast<std::uint32_t>(std::strtoul(at.c_str(), nullptr, 0));
          o.have_base = true;
          overlays.push_back(std::move(o));
        } else if (kind == "slot") {
          Slot sl;
          std::string lo, hi;
          ls >> sl.name >> lo >> hi;
          if (sl.name.empty() || lo.empty() || hi.empty()) throw Error("bad slot line in " + config_path + ": " + line);
          sl.lo = static_cast<std::uint32_t>(std::strtoul(lo.c_str(), nullptr, 0));
          sl.hi = static_cast<std::uint32_t>(std::strtoul(hi.c_str(), nullptr, 0));
          if (sl.hi <= sl.lo) throw Error("empty slot in " + config_path + ": " + line);
          slots.push_back(std::move(sl));
        } else {
          throw Error("unknown line in " + config_path + ": " + line);
        }
      }
      if (exe_bytes.empty()) throw Error(config_path + " names no executable (exe NAME)");
      std::filesystem::create_directories(out);
      std::ofstream(out / exe_name, std::ios::binary).write(reinterpret_cast<const char*>(exe_bytes.data()), static_cast<std::streamsize>(exe_bytes.size()));
    } else {
      exe_bytes = read_file(argv[1]);
    }
    for (const std::string& arg : slot_args) {  // NAME=LO-HI, as the config's `slot` line
      const std::size_t eq = arg.find('='), dash = arg.find('-', eq == std::string::npos ? 0 : eq);
      if (eq == std::string::npos || eq == 0 || dash == std::string::npos) throw Error("--slot expects NAME=0xLO-0xHI: " + arg);
      Slot sl;
      sl.name = arg.substr(0, eq);
      sl.lo = static_cast<std::uint32_t>(std::strtoul(arg.substr(eq + 1, dash - eq - 1).c_str(), nullptr, 0));
      sl.hi = static_cast<std::uint32_t>(std::strtoul(arg.c_str() + dash + 1, nullptr, 0));
      if (sl.hi <= sl.lo) throw Error("empty slot: " + arg);
      slots.push_back(std::move(sl));
    }
    for (const std::string& arg : overlay_args) {
      const std::size_t eq = arg.find('=');
      if (eq == std::string::npos || eq == 0) throw Error("--overlay expects NAME=FILE[@ADDRESS]: " + arg);
      OverlaySource o;
      o.name = arg.substr(0, eq);
      std::string path = arg.substr(eq + 1);
      const std::size_t at = path.rfind('@');
      if (at != std::string::npos) {
        o.base = static_cast<std::uint32_t>(std::strtoul(path.c_str() + at + 1, nullptr, 0));
        o.have_base = true;
        path.resize(at);
      } else if (have_default_base) {
        o.base = default_base;
        o.have_base = true;
      }
      o.bytes = read_file(path);
      overlays.push_back(std::move(o));
    }

    const Elf exe = Elf::from_psx(exe_bytes);
    std::filesystem::create_directories(out);
    for (const Slot& sl : slots) {  // the executable's own bytes in a slot are its first overlay
      const std::uint8_t* b = exe.span(sl.lo, sl.hi - sl.lo);
      if (!b) throw Error("slot " + sl.name + " is not inside the executable");
      OverlaySource o;
      o.name = sl.name;
      o.bytes.assign(b, b + (sl.hi - sl.lo));
      o.base = sl.lo;
      o.have_base = true;
      overlays.push_back(std::move(o));
    }
    std::vector<GenFile> files;
    GenStats st;
    AnalysisOptions ao;
    ao.isa = Isa::R3000;
    Analysis an = analyze(exe, ao);

    // Every image calls into the others at addresses its own analysis cannot know are functions: the targets of direct calls and jumps
    // anywhere are entry points of whatever image lies there (a slot's code is entered after its leading words, for one). Two rounds
    // so that the calls found in one overlay seed the others. Several overlays share a window, so a target only seeds the images where
    // it starts with a stack-frame prologue (a function without one is run by the interpreter).
    std::set<std::uint32_t> seeds;
    auto collect = [&](const Analysis& a) {
      for (const auto& [entry, f] : a.functions) {
        seeds.insert(f.calls.begin(), f.calls.end());
        seeds.insert(f.tail_targets.begin(), f.tail_targets.end());
      }
    };
    collect(an);
    std::vector<Elf> images;
    std::vector<Analysis> analyses(overlays.size());
    for (OverlaySource& o : overlays) {
      if (!o.have_base) throw Error("overlay " + o.name + " has no load address: give `base 0xADDR`, NAME PATH 0xADDR or --base");
      if (o.bytes.empty()) throw Error("overlay " + o.name + " is empty");
      if (o.base < 0x20000000u) o.base |= 0x80000000u;  // KSEG0 form, as the dispatcher looks overlay functions up
      images.push_back(Elf::from_raw(o.base, o.bytes, o.base, static_cast<std::uint32_t>(o.bytes.size())));
    }
    for (int round = 0; round < 2; ++round) {
      for (std::size_t i = 0; i < overlays.size(); ++i) {
        AnalysisOptions oa;
        oa.isa = Isa::R3000;
        oa.whole_code_range = true;
        for (const std::uint32_t t : seeds) {  // the overlays that share a window each see all calls into it: keep what starts like a function here
          std::uint32_t w = 0;
          if (images[i].word(t, w) && (w >> 16) == 0x27bd && (w & 0x8000)) oa.extra_entries.push_back(t);  // addiu sp, sp, -N
        }
        analyses[i] = analyze(images[i], oa);
        collect(analyses[i]);
      }
    }
    NameTable names;
    if (!names_path.empty()) names = read_name_table(names_path);
    for (std::size_t i = 0; i < overlays.size(); ++i) {
      const OverlaySource& o = overlays[i];
      GenOptions oo;
      oo.ns = "ov_" + o.name;
      oo.instructions_per_file = opt.instructions_per_file;
      oo.dispatch_calls = opt.dispatch_calls;
      oo.trace_blocks = opt.trace_blocks;
      if (const auto it = names.overlays.find(o.name); it != names.overlays.end()) oo.names = it->second;
      oo.overlay_base = o.base;
      oo.overlay_size = static_cast<std::uint32_t>(o.bytes.size());
      GenStats os;
      for (GenFile& f : r3000::generate(images[i], analyses[i], oo, &os)) {
        if (f.name.size() > 4 && f.name.compare(f.name.size() - 4, 4, ".cpp") == 0) opt.overlay_sources.push_back(f.name);
        files.push_back(std::move(f));
      }
      opt.overlay_namespaces.push_back(oo.ns);
      std::printf("overlay %s at 0x%08x, %zu bytes: %u functions, %u instructions\n", o.name.c_str(), o.base, o.bytes.size(), os.functions, os.instructions);
    }
    for (const Slot& sl : slots) {
      for (auto it = an.functions.lower_bound(sl.lo); it != an.functions.end() && it->first < sl.hi;) it = an.functions.erase(it);
    }
    if (!names_path.empty()) opt.names = names.program;
    for (GenFile& f : r3000::generate(exe, an, opt, &st)) files.push_back(std::move(f));
    for (const GenFile& f : files) write_if_changed(out / f.name, f.text);
    std::printf("%u functions, %u instructions in %zu files; %u tail calls, %u indirect jumps, %u invalid words\n", st.functions, st.instructions, files.size(),
                st.tail_calls, st.indirect_jumps, st.invalid_words);
    if (stats) {
      for (const auto& m : st.mnemonics) std::printf("%8u  %s\n", m.second, m.first.c_str());
    }
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
