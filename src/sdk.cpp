// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/sdk.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <map>
#include <set>

namespace ps2recomp {

namespace {

struct SyscallEntry {
  int number;
  const char* name;
};

const SyscallEntry kSyscalls[] = {
#include "syscall_table.inc"
};

bool printable(std::uint8_t c) { return (c >= 0x20 && c < 0x7f) || c == '\n' || c == '\t' || c == '\r'; }

// The ASCII string that starts exactly at `addr` (the byte before is NUL), 4 to 255 characters.
bool string_at(const Elf& elf, std::uint32_t addr, std::string& out) {
  const std::uint8_t* p = elf.span(addr, 1);
  if (!p) return false;
  const std::uint8_t* before = elf.span(addr - 1, 1);
  if (before && *before != 0) return false;
  std::size_t n = 0;
  while (n < 256) {
    const std::uint8_t* c = elf.span(addr + static_cast<std::uint32_t>(n), 1);
    if (!c) return false;
    if (*c == 0) break;
    if (!printable(*c)) return false;
    ++n;
  }
  if (n < 4 || n >= 256) return false;
  while (n > 0 && std::isspace(p[n - 1])) --n;  // messages end in a newline
  out.assign(reinterpret_cast<const char*>(p), n);
  return n >= 4;
}

struct LibraryMarker {
  const char* prefix;
  const char* library;
};

// Prefixes of strings that only a given SDK library contains.
const LibraryMarker kMarkers[] = {
    {"libdma", "dma"},  {"libpad", "pad"},    {"libvu0", "vu0"},       {"Libcdvd", "cdvd"}, {"SceCd", "cdvd"},
    {"sceMc", "mc"},    {"sceMtap", "mtap"},  {"SceSifrpc", "sif"},    {"SceStdio", "stdio"}, {"SceKernel", "libc"},
};

// Prefixes of the SDK function names themselves (only used on names a function prints about itself).
const LibraryMarker kNamePrefixes[] = {
    {"sceGs", "graph"}, {"sceGif", "graph"}, {"sceDma", "dma"},   {"sceVu0", "vu0"},  {"sceCd", "cdvd"},
    {"scePad", "pad"},  {"sceSif", "sif"},   {"sceMc", "mc"},     {"sceMtap", "mtap"}, {"sceOpen", "stdio"},
};

const char* library_of_name(const std::string& n) {
  for (const auto& m : kNamePrefixes) {
    if (n.compare(0, std::strlen(m.prefix), m.prefix) == 0) return m.library;
  }
  return nullptr;
}

const char* library_of(const std::string& s) {
  for (const auto& m : kMarkers) {
    if (s.compare(0, std::strlen(m.prefix), m.prefix) == 0) return m.library;
  }
  return nullptr;
}

// `sceXxx:` at the start of the string: the SDK function prints its own name before an error message.
bool self_name(const std::string& s, std::string& name) {
  if (s.compare(0, 3, "sce") != 0 || s.size() < 5 || !std::isupper(static_cast<unsigned char>(s[3]))) return false;
  std::size_t n = 3;
  while (n < s.size() && (std::isalnum(static_cast<unsigned char>(s[n])) || s[n] == '_')) ++n;
  if (n >= s.size() || s[n] != ':') return false;
  name = s.substr(0, n);
  return true;
}

bool writes_reg(const r5900::Insn& i, unsigned reg) {
  switch (i.fmt) {
    case r5900::Fmt::RdRsRt:
    case r5900::Fmt::RdRtSa:
    case r5900::Fmt::RdRtRs:
    case r5900::Fmt::RdRt:
    case r5900::Fmt::RdRs:
    case r5900::Fmt::Rd:
      return i.rd() == reg;
    case r5900::Fmt::RtRsImm:
    case r5900::Fmt::RtRsUimm:
    case r5900::Fmt::RtUimm:
    case r5900::Fmt::RtC0:
    case r5900::Fmt::RtFs:
    case r5900::Fmt::RtVf:
    case r5900::Fmt::RtVi:
      return i.rt() == reg;
    case r5900::Fmt::RtMem:
      return i.name[0] == 'l' && i.rt() == reg;
    default:
      return false;
  }
}

}  // namespace

const char* syscall_name(int number, unsigned index) {
  for (const auto& e : kSyscalls) {
    if (e.number == number) {
      if (index == 0) return e.name;
      --index;
    }
  }
  return nullptr;
}

std::vector<SdkFunction> identify_sdk(const Elf& elf, const Analysis& a) {
  std::vector<SdkFunction> out;
  std::set<std::uint32_t> taken;  // addresses already described

  // 1. Syscall wrappers.
  std::map<int, unsigned> seen;
  for (std::uint32_t at = a.code_lo; at + 16 <= a.code_hi; at += 4) {
    std::uint32_t w[4];
    bool ok = true;
    for (int k = 0; k < 4; ++k) ok = ok && elf.word(at + 4 * k, w[k]);
    if (!ok || (w[0] >> 16) != 0x2403 /* addiu v1,zero,N */ || w[1] != 0x0000000c || w[2] != 0x03e00008 || w[3] != 0) continue;
    const int nr = static_cast<std::int16_t>(w[0] & 0xFFFF);
    SdkFunction f;
    f.address = at;
    f.library = "kernel";
    const unsigned index = seen[nr]++;
    const char* name = syscall_name(nr, index);
    if (!name) name = syscall_name(nr, 0);  // another copy of the same wrapper
    if (name) f.name = name;
    f.reason = "syscall " + std::to_string(nr);
    out.push_back(std::move(f));
    taken.insert(at);
  }

  // 2. Strings: which function loads which string (lui + addiu/ori inside one straight-line window).
  struct Ref {
    std::string text;
    std::set<std::uint32_t> functions;
  };
  std::map<std::uint32_t, Ref> strings;  // by string address
  const std::uint32_t words = static_cast<std::uint32_t>(a.owner.size());
  for (std::uint32_t k = 0; k < words; ++k) {
    if (a.owner[k] == 0) continue;
    std::uint32_t w;
    const std::uint32_t pc = a.code_lo + 4 * k;
    if (!elf.word(pc, w)) continue;
    const r5900::Insn lui = r5900::decode(w, pc);
    if (!lui.valid() || std::strcmp(lui.name, "lui") != 0) continue;
    const unsigned reg = lui.rt();
    const std::uint32_t hi = lui.uimm() << 16;
    bool stop_after_next = false;  // a branch ends the window after its delay slot
    for (std::uint32_t j = k + 1; j < words && j <= k + 8; ++j) {
      if (a.owner[j] != a.owner[k]) break;
      std::uint32_t wj;
      const std::uint32_t pj = a.code_lo + 4 * j;
      if (!elf.word(pj, wj)) break;
      const r5900::Insn n = r5900::decode(wj, pj);
      if (!n.valid()) break;
      const bool is_add = std::strcmp(n.name, "addiu") == 0, is_or = std::strcmp(n.name, "ori") == 0;
      if ((is_add || is_or) && n.rs() == reg) {
        const std::uint32_t addr = hi + (is_add ? static_cast<std::uint32_t>(n.simm()) : n.uimm());
        std::string text;
        if (string_at(elf, addr, text)) {
          Ref& r = strings[addr];
          r.text = text;
          r.functions.insert(a.owner[k]);
        }
      }
      if (writes_reg(n, reg)) break;
      if (stop_after_next) break;
      if (n.flow != r5900::Flow::Next) stop_after_next = true;
    }
  }

  // 3. Name or tag each function from its strings.
  struct Evidence {
    std::string name, library, reason;
  };
  std::map<std::uint32_t, Evidence> by_function;
  for (const auto& [addr, ref] : strings) {
    std::string name;
    const bool named = self_name(ref.text, name);
    const char* lib = library_of(ref.text);
    if (!named && !lib) continue;
    for (std::uint32_t fn : ref.functions) {
      Evidence& e = by_function[fn];
      const std::string quoted = "string \"" + ref.text.substr(0, 48) + "\"";
      if (named && ref.functions.size() == 1 && e.name.empty()) {
        e.name = name;
        e.reason = quoted;
      } else if (e.reason.empty()) {
        e.reason = named ? quoted + " (shared by " + std::to_string(ref.functions.size()) + " functions)" : quoted;
      }
      if (lib && e.library.empty()) e.library = lib;
      if (named && e.library.empty()) {
        const char* l = library_of_name(name);
        if (l) e.library = l;
      }
    }
  }
  for (auto& [fn, e] : by_function) {
    if (taken.count(fn)) continue;
    SdkFunction f;
    f.address = fn;
    f.name = e.name;
    f.library = e.library.empty() ? "sdk" : e.library;
    f.reason = e.reason;
    out.push_back(std::move(f));
  }

  std::sort(out.begin(), out.end(), [](const SdkFunction& x, const SdkFunction& y) { return x.address < y.address; });
  return out;
}

}  // namespace ps2recomp
