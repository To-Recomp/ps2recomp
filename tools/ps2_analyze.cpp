// SPDX-License-Identifier: GPL-3.0-or-later
// ps2-analyze: inspect a PlayStation 2 executable (ELF, R5900) or a PlayStation 1 one (PS-X EXE, R3000A).
//   <exe> is a file, or "image.cue#SLPS_030.50" / "image.bin#NAME" / "image.iso#NAME": the file NAME read from the disc image.
//   ps2-analyze info <elf>                      segments and entry point
//   ps2-analyze disasm <elf> <start> [count]    R5900 disassembly
//   ps2-analyze functions <elf> [--list]        function discovery statistics (and the list)
//   ps2-analyze ls <image.cue|bin|iso>          every file of the disc with its sector and size
//   ps2-analyze overlay <image#FILE> [--base 0xADDR] [--list]   functions of a PS1 overlay (a code file the game loads at run time);
//                                               without --base the load address is the one most `jal` targets agree on
//   ps2-analyze bios <exe>                      PS1 BIOS call stubs (A0/B0/C0 tables) by function number
//   ps2-analyze psp-info <prx>                  PSP module: segments, relocations applied, module info, imports with NID names, exports
//   (a PSP PRX is detected by its ELF type; --base 0xADDR sets the load address, default 0x08804000; disasm/functions then use Allegrex)
//   ps2-analyze sdk <elf>                       SDK functions identified by syscall number and library strings
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/allegrex.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2recomp/psp_module.hpp"
#include "ps2recomp/r3000.hpp"
#include "ps2recomp/r5900.hpp"
#include "ps2rt/disc.hpp"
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

// The executable named by `spec` (see the header): a file or a file of a disc image. `psx` tells a PS-X EXE.
static std::uint32_t g_psp_base = 0x08804000;

static Elf load_exe(const std::string& spec, bool& psx, bool& psp) {
  std::vector<std::uint8_t> bytes;
  const auto hash = spec.find('#');
  if (hash != std::string::npos) {
    ps2rt::Disc disc;
    if (!disc.open(spec.substr(0, hash))) throw Error("cannot read " + spec.substr(0, hash) + " as an ISO 9660 image");
    if (!disc.read_file(spec.substr(hash + 1), bytes)) throw Error(spec.substr(hash + 1) + " is not on the disc");
  } else {
    std::FILE* f = std::fopen(spec.c_str(), "rb");
    if (!f) throw Error("cannot open " + spec);
    std::uint8_t buf[65536];
    for (std::size_t n; (n = std::fread(buf, 1, sizeof buf, f)) > 0;) bytes.insert(bytes.end(), buf, buf + n);
    std::fclose(f);
  }
  psx = bytes.size() >= 8 && std::memcmp(bytes.data(), "PS-X EXE", 8) == 0;
  psp = bytes.size() >= 20 && std::memcmp(bytes.data(), "\x7f" "ELF", 4) == 0 && bytes[16] == 0xa0 && bytes[17] == 0xff;
  if (bytes.size() >= 4 && std::memcmp(bytes.data(), "~PSP", 4) == 0) psp = true;  // from_prx refuses it with a clear message
  return psx ? Elf::from_psx(bytes) : psp ? Elf::from_prx(bytes, g_psp_base) : Elf::parse(bytes);
}

int main(int argc, char** argv) {
  try {
    if (argc < 3) {
      std::fputs("usage: ps2-analyze info <elf> | disasm <elf> <start> [count] | functions <elf> [--list]\n", stderr);
      return 2;
    }
    const std::string cmd = argv[1];
    if (cmd == "ls") {
      ps2rt::Disc disc;
      if (!disc.open(argv[2])) throw Error(std::string("cannot read ") + argv[2] + " as an ISO 9660 image");
      std::vector<std::pair<std::string, ps2rt::Disc::Entry>> tree;
      disc.list_tree("", tree);
      for (const auto& [name, e] : tree) std::printf("%8u %10u  %s%s\n", e.lsn, e.size, name.c_str(), e.directory ? "/" : "");
      return 0;
    }
    if (cmd == "overlay") {
      std::string base_arg;
      bool list = false;
      for (int k = 3; k < argc; ++k) {
        if (std::strcmp(argv[k], "--base") == 0 && k + 1 < argc) base_arg = argv[++k];
        else if (std::strcmp(argv[k], "--list") == 0) list = true;
      }
      const std::string spec = argv[2];
      const auto hash = spec.find('#');
      if (hash == std::string::npos) throw Error("overlay needs image#FILE");
      ps2rt::Disc disc;
      std::vector<std::uint8_t> bytes;
      if (!disc.open(spec.substr(0, hash))) throw Error("cannot read " + spec.substr(0, hash) + " as an ISO 9660 image");
      if (!disc.read_file(spec.substr(hash + 1), bytes)) throw Error(spec.substr(hash + 1) + " is not on the disc");
      bytes.resize(bytes.size() & ~3u);
      const std::uint32_t size = static_cast<std::uint32_t>(bytes.size());
      auto word = [&](std::uint32_t at) { return static_cast<std::uint32_t>(bytes[at] | (bytes[at + 1] << 8) | (bytes[at + 2] << 16) | (static_cast<std::uint32_t>(bytes[at + 3]) << 24)); };
      // Every jal target t and every `addiu sp,sp,-N` at file offset k suggest the base t - k; the right one collects most of the
      // targets, since compiled functions open with a stack frame. The base need not be aligned.
      std::uint32_t base = base_arg.empty() ? 0 : static_cast<std::uint32_t>(std::strtoul(base_arg.c_str(), nullptr, 0));
      if (base_arg.empty()) {
        std::set<std::uint32_t> targets;
        std::vector<std::uint32_t> frames;
        for (std::uint32_t at = 0; at < size; at += 4) {
          const std::uint32_t w = word(at);
          if ((w >> 26) == 3) targets.insert(0x80000000u | ((w & 0x03FFFFFFu) << 2));
          if ((w >> 16) == 0x27bd && (w & 0x8000)) frames.push_back(at);
        }
        std::map<std::uint32_t, unsigned> votes;
        for (std::uint32_t t : targets)
          for (std::uint32_t k : frames)
            if (t >= 0x80010000u + k && t - k + size <= 0x80200000u) ++votes[t - k];
        unsigned best = 0, second = 0;
        for (const auto& [b, v] : votes) {
          if (v > best) { second = best; best = v; base = b; } else if (v > second) second = v;
        }
        if (best < 8 || best < 2 * second) throw Error("no load address stands out (" + std::to_string(best) + " votes against " + std::to_string(second) + "); give --base");
        std::printf("base 0x%08x (%u jal targets agree)\n", base, best);
      }
      const Elf elf = Elf::from_raw(base, bytes, base, size);
      AnalysisOptions o{Isa::R3000};
      o.whole_code_range = true;
      const Analysis a = analyze(elf, o);
      for (const auto& [e, f] : a.functions) {
        if (list) std::printf("%08x-%08x %5u insns  calls %zu\n", f.entry, f.end, f.instructions, f.calls.size());
      }
      std::printf("code 0x%08x-0x%08x, functions %zu, reached %.1f%%, invalid words %u\n", a.code_lo, a.code_hi, a.functions.size(),
                  100.0 * a.reached_words / ((a.code_hi - a.code_lo) / 4), a.invalid_words);
      return 0;
    }
    for (int k = 3; k + 1 < argc; ++k)
      if (std::strcmp(argv[k], "--base") == 0) g_psp_base = static_cast<std::uint32_t>(std::strtoul(argv[k + 1], nullptr, 0));
    bool psx = false, psp = false;
    const Elf elf = load_exe(argv[2], psx, psp);
    const AnalysisOptions opts{psx ? Isa::R3000 : psp ? Isa::Allegrex : Isa::R5900};
    auto decode = [&](std::uint32_t w, std::uint32_t pc) {
      return psx ? r3000::decode(w, pc) : psp ? allegrex::decode(w, pc) : r5900::decode(w, pc);
    };
    if (cmd == "psp-info") {
      if (!psp) throw Error("not a PSP PRX");
      std::printf("entry 0x%08x, flags 0x%08x\n", elf.entry(), elf.flags());
      for (const auto& sg : elf.segments())
        std::printf("segment 0x%08x size 0x%x file 0x%x flags %c%c%c\n", sg.vaddr, sg.mem_size, sg.file_size, sg.flags & 4 ? 'r' : '-', sg.flags & 2 ? 'w' : '-', sg.flags & 1 ? 'x' : '-');
      static const char* kinds[] = {"none", "16", "32", "rel32", "26", "hi16", "lo16", "gprel16"};
      for (const auto& [t, n] : elf.relocation_counts()) std::printf("relocations type %u (%s): %u\n", t, t < 8 ? kinds[t] : "?", n);
      const psp::ModuleInfo m = psp::read_module(elf);
      std::printf("module \"%s\" attributes 0x%04x version 0x%04x gp 0x%08x info at 0x%08x\n", m.name.c_str(), m.attributes, m.version, m.gp, m.address);
      std::map<std::string, std::vector<const psp::Import*>> by_lib;
      for (const auto& i : m.imports) by_lib[i.library].push_back(&i);
      unsigned unknown = 0;
      for (const auto& [lib, v] : by_lib) {
        unsigned miss = 0;
        for (auto* i : v) miss += i->name == nullptr;
        unknown += miss;
        std::printf("import %s: %zu functions, %u without a name\n", lib.c_str(), v.size(), miss);
        for (auto* i : v) std::printf("  %08x  %08x  %s\n", i->stub, i->nid, i->name ? i->name : "?");
      }
      std::printf("imports %zu in %zu libraries (%u unnamed), variables %zu\n", m.imports.size(), by_lib.size(), unknown, m.import_variables.size());
      for (const auto& x : m.exports) std::printf("export %s %08x -> %08x%s\n", x.library.empty() ? "(module)" : x.library.c_str(), x.nid, x.address, x.is_variable ? " (variable)" : "");
      return 0;
    }
    if (cmd == "info") {
      if (psx) std::printf("PS-X EXE, R3000A, entry 0x%08x\n", elf.entry());
      else std::printf("entry 0x%08x, flags 0x%08x\n", elf.entry(), elf.flags());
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
        std::printf("%08x:  %08x  %s\n", pc, w, r5900::disassemble(decode(w, pc)).c_str());
      }
      return 0;
    }
    if (cmd == "functions") {
      const bool list = argc >= 4 && std::strcmp(argv[3], "--list") == 0;
      const bool gaps = argc >= 4 && std::strcmp(argv[3], "--gaps") == 0;
      const Analysis a = analyze(elf, opts);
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
          if (a.owner[k] == 0 && elf.word(at, w) && decode(w, at).valid()) {
            std::uint32_t n = k;
            while (n < a.owner.size() && a.owner[n] == 0 && elf.word(a.code_lo + 4 * n, w) && decode(w, a.code_lo + 4 * n).valid()) ++n;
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
    if (cmd == "bios" && psx) {
      // The kernel's three call tables: `addiu t2,zero,0xA0|0xB0|0xC0; jr t2; addiu t1,zero,N` (delay slot), N = function number.
      unsigned found = 0;
      for (const auto& seg : elf.segments()) {
        for (std::uint32_t at = seg.vaddr; at + 12 <= seg.vaddr + seg.mem_size; at += 4) {
          std::uint32_t a, b, c;
          if (!elf.word(at, a) || !elf.word(at + 4, b) || !elf.word(at + 8, c)) continue;
          const r5900::Insn t2 = decode(a, at), jr = decode(b, at + 4), t1 = decode(c, at + 8);
          if (t2.valid() && jr.valid() && t1.valid() && std::strcmp(t2.name, "addiu") == 0 && t2.rt() == 10 && t2.rs() == 0 &&
              (t2.simm() == 0xA0 || t2.simm() == 0xB0 || t2.simm() == 0xC0) && std::strcmp(jr.name, "jr") == 0 && jr.rs() == 10 &&
              std::strcmp(t1.name, "addiu") == 0 && t1.rt() == 9 && t1.rs() == 0) {
            std::printf("%08x  %02X(0x%02x)\n", at, t2.simm(), t1.simm() & 0xFF);
            ++found;
          }
        }
      }
      std::printf("%u BIOS call stubs\n", found);
      return 0;
    }
    if (cmd == "sdk" && !psx) {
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
