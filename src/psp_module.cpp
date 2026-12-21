// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/psp_module.hpp"

#include <algorithm>
#include <cstring>

namespace ps2recomp::psp {

namespace {

struct NidEntry {
  const char* library;
  std::uint32_t nid;
  const char* name;
};

const NidEntry kNids[] = {
#include "psp_nids.inc"
};

std::string c_string(const Elf& e, std::uint32_t addr, std::size_t max) {
  std::string s;
  for (std::size_t i = 0; i < max; ++i) {
    const std::uint8_t* p = e.span(addr + static_cast<std::uint32_t>(i), 1);
    if (!p) throw Error("string outside the module image");
    if (*p == 0) break;
    s.push_back(static_cast<char>(*p));
  }
  return s;
}

std::uint32_t need_word(const Elf& e, std::uint32_t addr) {
  std::uint32_t w = 0;
  if (!e.word(addr, w)) throw Error("module structure outside the image");
  return w;
}

std::uint16_t need_half(const Elf& e, std::uint32_t addr) {
  const std::uint8_t* p = e.span(addr, 2);
  if (!p) throw Error("module structure outside the image");
  return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}

}  // namespace

const char* nid_name(const std::string& library, std::uint32_t nid) {
  for (const NidEntry& n : kNids)
    if (n.nid == nid && library == n.library) return n.name;
  return nullptr;
}

ModuleInfo read_module(const Elf& elf) {
  ModuleInfo m;
  m.address = elf.module_info();
  if (!m.address) throw Error("module has no module info");
  const std::uint32_t a = m.address;
  m.attributes = need_half(elf, a);
  m.version = need_half(elf, a + 2);
  m.name = c_string(elf, a + 4, 27);
  m.gp = need_word(elf, a + 0x20);
  m.ent_top = need_word(elf, a + 0x24);
  m.ent_end = need_word(elf, a + 0x28);
  m.stub_top = need_word(elf, a + 0x2c);
  m.stub_end = need_word(elf, a + 0x30);

  // Imports: library stub entries.
  for (std::uint32_t p = m.stub_top; p < m.stub_end;) {
    const std::uint32_t name_ptr = need_word(elf, p);
    const std::uint8_t* hdr = elf.span(p + 8, 4);
    if (!hdr) throw Error("import entry outside the image");
    const unsigned entry_words = hdr[0], var_count = hdr[1], func_count = hdr[2] | (hdr[3] << 8);
    const std::uint32_t nid_table = need_word(elf, p + 12), stub_table = need_word(elf, p + 16);
    const std::string lib = name_ptr ? c_string(elf, name_ptr, 64) : std::string();
    for (unsigned i = 0; i < func_count; ++i) {
      Import im;
      im.library = lib;
      im.nid = need_word(elf, nid_table + 4 * i);
      im.stub = stub_table + 8 * i;
      im.name = nid_name(lib, im.nid);
      m.imports.push_back(im);
    }
    for (unsigned i = 0; i < var_count; ++i) m.import_variables.push_back(need_word(elf, stub_table + 8 * func_count + 8 * i));
    if (entry_words < 5) throw Error("import entry too small");
    p += 4u * entry_words;
  }

  // Exports: library entry tables (name ptr, version, attribute, entry len, var count, func count, export table).
  for (std::uint32_t p = m.ent_top; p < m.ent_end;) {
    const std::uint32_t name_ptr = need_word(elf, p);
    const std::uint8_t* hdr = elf.span(p + 8, 4);
    if (!hdr) throw Error("export entry outside the image");
    const unsigned entry_words = hdr[0], var_count = hdr[1], func_count = hdr[2] | (hdr[3] << 8);
    const std::uint32_t table = need_word(elf, p + 12);
    const std::string lib = name_ptr ? c_string(elf, name_ptr, 64) : std::string();
    for (unsigned i = 0; i < func_count + var_count; ++i) {
      Export x;
      x.library = lib;
      x.nid = need_word(elf, table + 4 * i);
      x.address = need_word(elf, table + 4 * (func_count + var_count) + 4 * i);
      x.is_variable = i >= func_count;
      m.exports.push_back(x);
    }
    if (entry_words < 4) throw Error("export entry too small");
    p += 4u * entry_words;
  }
  return m;
}

}  // namespace ps2recomp::psp
