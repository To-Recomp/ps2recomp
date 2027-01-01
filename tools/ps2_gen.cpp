// SPDX-License-Identifier: GPL-3.0-or-later
// ps2-gen: turns a PlayStation 2 executable into C++ that runs on the ps2rt library.
//   ps2-gen <executable.elf> <out-dir> [--namespace NAME] [--per-file N] [--stats] [--store-pc] [--overlay NAME=FILE[@ADDRESS]]... [--patch NAME=ADDRESS:WORD]... [--entry ADDRESS]...
//   ps2-gen - <out-dir> --iso GAME.ISO --config GAME.cfg
// reads the executable and the overlays named in the config (lines `exe NAME` and `overlay NAME PATH [offset=N] [size=N] [base=ADDRESS]`,
// `|` enters a CVM archive, `#` starts a comment) from the player's disc image; the executable is also written to <out-dir>/NAME for
// the runner. `offset` and `size` take an overlay out of an archive file that holds many (the part of PATH from byte `offset`, `size`
// bytes long); `base` is its load address when the file has no header that says it.
// Two more config lines: `patch exe ADDRESS WORD`, and `entry ADDRESS` (same as --entry): a function of the executable that nothing
// calls and no prologue gives away, such as an interrupt handler registered by address.
// An overlay is a code image the program loads at run time (see ps2rt::register_overlay). A file that starts with the "MWo3" header
// (Metrowerks-style overlays: load address at offset 8, code from offset 0x80) needs no address.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/codegen.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2rt/disc.hpp"

using namespace ps2recomp;

namespace {
// The hash stored with an overlay: the same function ps2rt::overlay_hash computes over the memory the overlay was loaded into.
std::uint64_t fnv1a(const std::uint8_t* data, std::size_t size) {
  std::uint64_t h = 0xcbf29ce484222325ull;
  for (std::size_t i = 0; i < size; ++i) h = (h ^ data[i]) * 0x100000001b3ull;
  return h;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 3) {
      std::fputs("usage: ps2-gen <executable.elf> <out-dir> [--namespace NAME] [--per-file N] [--stats] [--store-pc] [--overlay NAME=FILE[@ADDRESS]]... [--patch NAME=ADDRESS:WORD]... [--entry ADDRESS]...\n", stderr);
      return 2;
    }
    GenOptions opt;
    bool stats = false;
    std::vector<std::string> overlay_args;
    // Instruction replacements for the recompiled code: NAME is `exe` or an overlay's name.
    struct Patch {
      std::string target;
      std::uint32_t addr = 0, word = 0;
    };
    std::vector<Patch> patches;
    std::vector<std::uint32_t> entries;  // function entries the analysis cannot find (handlers registered by address)
    auto add_entry = [&entries](const std::string& addr) {
      char* end = nullptr;
      const unsigned long v = std::strtoul(addr.c_str(), &end, 0);
      if (addr.empty() || *end != 0 || (v & 3) != 0 || v > 0xffffffffu) throw Error("bad entry address: " + addr);
      entries.push_back(static_cast<std::uint32_t>(v));
    };
    auto add_patch = [&patches](const std::string& target, const std::string& addr, const std::string& word) {
      if (target.empty() || addr.empty() || word.empty()) throw Error("a patch needs a target, an address and a word");
      Patch p;
      p.target = target;
      p.addr = static_cast<std::uint32_t>(std::strtoul(addr.c_str(), nullptr, 0));
      p.word = static_cast<std::uint32_t>(std::strtoul(word.c_str(), nullptr, 0));
      patches.push_back(p);
    };
    std::string iso_path, config_path;
    for (int i = 3; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--namespace" && i + 1 < argc) opt.ns = argv[++i];
      else if (a == "--per-file" && i + 1 < argc) opt.instructions_per_file = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
      else if (a == "--stats") stats = true;
      else if (a == "--store-pc") opt.store_pc = true;
      else if (a == "--overlay" && i + 1 < argc) overlay_args.push_back(argv[++i]);
      else if (a == "--patch" && i + 1 < argc) {
        const std::string arg = argv[++i];
        const std::size_t eq = arg.find('='), colon = arg.find(':', eq == std::string::npos ? 0 : eq);
        if (eq == std::string::npos || colon == std::string::npos) throw Error("--patch expects NAME=ADDRESS:WORD: " + arg);
        add_patch(arg.substr(0, eq), arg.substr(eq + 1, colon - eq - 1), arg.substr(colon + 1));
      }
      else if (a == "--entry" && i + 1 < argc) add_entry(argv[++i]);
      else if (a == "--iso" && i + 1 < argc) iso_path = argv[++i];
      else if (a == "--config" && i + 1 < argc) config_path = argv[++i];
      else {
        std::fprintf(stderr, "unknown argument: %s\n", a.c_str());
        return 2;
      }
    }
    // The executable and overlays come from files, or from the disc image when --iso and --config are given.
    struct OverlaySource {
      std::string name, file, disc_path;
      std::uint64_t offset = 0;
      std::uint32_t size = 0;  // 0: the whole file
      bool have_base = false;
      std::uint32_t base = 0;
    };
    std::vector<OverlaySource> sources;
    std::vector<std::uint8_t> exe_bytes;
    std::string exe_name;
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
        if (kind == "exe") {
          ls >> exe_name;
          if (!disc.read_file(exe_name, exe_bytes)) throw Error("the disc has no " + exe_name);
        } else if (kind == "patch") {
          std::string target, addr, word;
          ls >> target >> addr >> word;
          add_patch(target, addr, word);
        } else if (kind == "entry") {
          std::string addr;
          ls >> addr;
          add_entry(addr);
        } else if (kind == "overlay") {
          OverlaySource o;
          ls >> o.name >> o.disc_path;
          if (o.name.empty() || o.disc_path.empty()) throw Error("bad overlay line in " + config_path + ": " + line);
          for (std::string kv; ls >> kv;) {
            const std::size_t eq = kv.find('=');
            const std::string key = kv.substr(0, eq), value = eq == std::string::npos ? "" : kv.substr(eq + 1);
            if (value.empty()) throw Error("bad overlay option in " + config_path + ": " + kv);
            const std::uint64_t v = std::strtoull(value.c_str(), nullptr, 0);
            if (key == "offset") o.offset = v;
            else if (key == "size") o.size = static_cast<std::uint32_t>(v);
            else if (key == "base") { o.base = static_cast<std::uint32_t>(v); o.have_base = true; }
            else throw Error("unknown overlay option in " + config_path + ": " + kv);
          }
          if (o.offset && !o.size) throw Error("overlay " + o.name + ": offset needs a size");
          sources.push_back(o);
        } else {
          throw Error("unknown line in " + config_path + ": " + line);
        }
      }
      if (exe_bytes.empty()) throw Error(config_path + " names no executable (exe NAME)");
      std::filesystem::create_directories(argv[2]);
      std::ofstream(std::filesystem::path(argv[2]) / exe_name, std::ios::binary).write(reinterpret_cast<const char*>(exe_bytes.data()), static_cast<std::streamsize>(exe_bytes.size()));
      for (const auto& o : sources) {
        std::vector<std::uint8_t> b;
        if (o.size) {
          if (!disc.read_range(o.disc_path, o.offset, o.size, b)) throw Error("overlay " + o.name + ": " + o.disc_path + " has no such range");
        } else if (!disc.read_file(o.disc_path, b)) {
          throw Error("the disc has no " + o.disc_path);
        }
        const std::filesystem::path f = std::filesystem::path(argv[2]) / ("overlay_" + o.name + ".bin");
        std::ofstream(f, std::ios::binary).write(reinterpret_cast<const char*>(b.data()), static_cast<std::streamsize>(b.size()));
        char at[16] = "";
        if (o.have_base) std::snprintf(at, sizeof at, "@0x%x", o.base);
        overlay_args.push_back(o.name + "=" + f.string() + at);
      }
    }
    Elf elf = exe_bytes.empty() ? Elf::load(argv[1]) : Elf::parse(exe_bytes);
    for (const Patch& p : patches) {
      if (p.target == "exe" && !elf.patch_word(p.addr, p.word)) throw Error("patch outside the executable's code: 0x" + std::to_string(p.addr));
    }
    std::vector<GenFile> files;
    GenStats st;
    AnalysisOptions exe_options;  // what the overlays call in the executable, which the executable's own code may never call
    exe_options.extra_entries = entries;
    for (const std::string& arg : overlay_args) {
      const std::size_t eq = arg.find('=');
      if (eq == std::string::npos || eq == 0) throw Error("--overlay expects NAME=FILE[@ADDRESS]: " + arg);
      const std::string name = arg.substr(0, eq);
      std::string path = arg.substr(eq + 1);
      std::uint32_t base = 0;
      bool have_base = false;
      const std::size_t at = path.rfind('@');
      if (at != std::string::npos) {
        base = static_cast<std::uint32_t>(std::strtoul(path.c_str() + at + 1, nullptr, 0));
        path.resize(at);
        have_base = true;
      }
      std::ifstream in(path, std::ios::binary);
      if (!in) throw Error("cannot read overlay " + path);
      const std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      std::uint32_t entry = 0, text = static_cast<std::uint32_t>(bytes.size());
      Elf::Mwo3 mwo3;
      if (Elf::parse_mwo3(bytes, mwo3)) {
        if (!have_base) base = mwo3.base;
        text = mwo3.code_size;  // size of the code, header included, up to the last constructor thunk; the data follows it
        entry = base + 0x80;
      } else {
        if (!have_base) throw Error("overlay " + name + " has no known load address: use NAME=FILE@ADDRESS");
        entry = base;
      }
      Elf image = Elf::from_raw(base, bytes, entry, text);
      for (const Patch& p : patches) {
        if (p.target == name && !image.patch_word(p.addr, p.word)) throw Error("patch outside overlay " + name + ": 0x" + std::to_string(p.addr));
      }
      AnalysisOptions ao;
      ao.whole_code_range = true;
      ao.extra_entries = mwo3.ctors;
      const Analysis oa = analyze(image, ao);
      for (const auto& [entry_addr, fn] : oa.functions) {
        for (const std::vector<std::uint32_t>* targets : {&fn.calls, &fn.tail_targets}) {
          for (std::uint32_t t : *targets) {
            if (t < base || t >= base + bytes.size()) exe_options.extra_entries.push_back(t);
          }
        }
      }
      GenOptions oo;
      oo.ns = "ov_" + name;
      oo.instructions_per_file = opt.instructions_per_file;
      oo.store_pc = opt.store_pc;
      oo.overlay_base = base;
      oo.overlay_size = static_cast<std::uint32_t>(bytes.size());
      oo.overlay_hash = fnv1a(bytes.data(), bytes.size());
      GenStats os;
      std::vector<GenFile> of = generate(image, oa, oo, &os);
      for (GenFile& f : of) {
        const std::string& fn = f.name;
        if (fn.size() > 4 && fn.compare(fn.size() - 4, 4, ".cpp") == 0) opt.overlay_sources.push_back(fn);
        files.push_back(std::move(f));
      }
      opt.overlay_namespaces.push_back(oo.ns);
      std::printf("overlay %s at 0x%08x, %zu bytes: %u functions, %u instructions\n", name.c_str(), base, bytes.size(), os.functions, os.instructions);
    }
    const Analysis an = analyze(elf, exe_options);
    {
      std::vector<GenFile> main_files = generate(elf, an, opt, &st);
      for (GenFile& f : main_files) files.push_back(std::move(f));
    }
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
