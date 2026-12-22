// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/psp_module.hpp"

#include <algorithm>
#include <cstring>

namespace ps2recomp {

namespace {

constexpr std::uint32_t kPspRel = 0x700000a0;     // PSP relocation table: Elf32_Rel, r_info = type | offset segment << 8 | address segment << 16
constexpr std::uint32_t kPspRelPacked1 = 0x700000a1;
constexpr std::uint32_t kPspRelPacked2 = 0x700000a2;
constexpr std::uint32_t kMaxMem = 32u << 20;
constexpr std::uint16_t kEtPrx = 0xffa0;

struct NidRow {
  const char* lib;
  std::uint32_t nid;
  const char* name;
};
const NidRow kNids[] = {
#include "psp_nids.inc"
};

std::uint32_t le32(const std::uint8_t* p) {
  return static_cast<std::uint32_t>(p[0] | (p[1] << 8) | (p[2] << 16) | (static_cast<std::uint32_t>(p[3]) << 24));
}
std::uint16_t le16(const std::uint8_t* p) { return static_cast<std::uint16_t>(p[0] | (p[1] << 8)); }
void put32(std::uint8_t* p, std::uint32_t v) {
  for (unsigned i = 0; i < 4; ++i) p[i] = static_cast<std::uint8_t>(v >> (8 * i));
}

struct Table {
  std::uint32_t off, size;
};

// SHA-1 (only for NID computation: the first four bytes of the digest of a function name).
std::uint32_t sha1_first_word(const std::string& s) {
  std::uint32_t h[5] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u};
  std::vector<std::uint8_t> m(s.begin(), s.end());
  const std::uint64_t bits = std::uint64_t(m.size()) * 8;
  m.push_back(0x80);
  while (m.size() % 64 != 56) m.push_back(0);
  for (int i = 7; i >= 0; --i) m.push_back(static_cast<std::uint8_t>(bits >> (8 * i)));
  auto rol = [](std::uint32_t x, unsigned n) { return (x << n) | (x >> (32 - n)); };
  for (std::size_t o = 0; o < m.size(); o += 64) {
    std::uint32_t w[80];
    for (int i = 0; i < 16; ++i) w[i] = (std::uint32_t(m[o + 4 * i]) << 24) | (std::uint32_t(m[o + 4 * i + 1]) << 16) | (std::uint32_t(m[o + 4 * i + 2]) << 8) | m[o + 4 * i + 3];
    for (int i = 16; i < 80; ++i) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    std::uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; ++i) {
      std::uint32_t f, k;
      if (i < 20) { f = (b & c) | (~b & d); k = 0x5A827999u; }
      else if (i < 40) { f = b ^ c ^ d; k = 0x6ED9EBA1u; }
      else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDCu; }
      else { f = b ^ c ^ d; k = 0xCA62C1D6u; }
      const std::uint32_t t = rol(a, 5) + f + e + k + w[i];
      e = d; d = c; c = rol(b, 30); b = a; a = t;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
  }
  // digest bytes 0..3 are h[0] big endian; the NID reads them little endian
  return ((h[0] >> 24) & 0xff) | (((h[0] >> 16) & 0xff) << 8) | (((h[0] >> 8) & 0xff) << 16) | ((h[0] & 0xff) << 24);
}

}  // namespace

std::uint32_t psp_nid_of(const std::string& name) { return sha1_first_word(name); }

const char* psp_nid_name(const std::string& library, std::uint32_t nid) {
  const NidRow* lo = std::begin(kNids);
  const NidRow* hi = std::end(kNids);
  const NidRow* it = std::lower_bound(lo, hi, 0, [&](const NidRow& r, int) {
    const int c = std::strcmp(r.lib, library.c_str());
    return c < 0 || (c == 0 && r.nid < nid);
  });
  if (it != hi && it->nid == nid && library == it->lib) return it->name;
  return nullptr;
}

PspModule load_psp_module(const std::vector<std::uint8_t>& b, std::uint32_t base) {
  if (b.size() >= 4 && std::memcmp(b.data(), "~PSP", 4) == 0) throw Error("encrypted ~PSP module: only a plain PRX or ELF is supported (decrypt it with a third-party tool)");
  if (b.size() < 52 || std::memcmp(b.data(), "\x7f" "ELF", 4) != 0) throw Error("not an ELF file");
  if (b[4] != 1 || b[5] != 1) throw Error("not a 32-bit little-endian ELF");
  const std::uint16_t type = le16(&b[16]);
  if (type != kEtPrx && type != 2) throw Error("not a PSP module (e_type is neither PRX 0xffa0 nor ET_EXEC)");
  if (le16(&b[18]) != 8) throw Error("not a MIPS ELF (e_machine != EM_MIPS)");
  PspModule m;
  m.relocatable = type == kEtPrx;
  m.base = m.relocatable ? base : 0;
  const std::uint32_t flags = le32(&b[36]);
  const std::uint32_t phoff = le32(&b[28]), shoff = le32(&b[32]);
  const unsigned phentsize = le16(&b[42]), phnum = le16(&b[44]), shentsize = le16(&b[46]), shnum = le16(&b[48]), shstrndx = le16(&b[50]);
  if (phnum == 0 || phentsize < 32) throw Error("bad program header table");
  if (std::uint64_t(phoff) + std::uint64_t(phnum) * phentsize > b.size()) throw Error("program headers out of range");

  std::vector<Segment> loads;
  std::vector<Table> tables;
  std::uint32_t first_off = 0, first_paddr = 0, first_vaddr = 0;
  for (unsigned i = 0; i < phnum; ++i) {
    const std::uint8_t* ph = &b[phoff + std::size_t(i) * phentsize];
    const std::uint32_t pt = le32(ph), off = le32(ph + 4), vaddr = le32(ph + 8), paddr = le32(ph + 12), filesz = le32(ph + 16), memsz = le32(ph + 20);
    if (pt == kPspRelPacked1 || pt == kPspRelPacked2) throw Error("compressed PSP relocation format is not supported");
    if (pt == kPspRel) {
      if (std::uint64_t(off) + filesz > b.size()) throw Error("relocation table out of range");
      tables.push_back({off, filesz});
      continue;
    }
    if (pt != 1) continue;
    if (filesz > memsz || memsz > kMaxMem) throw Error("unusable segment size");
    if (std::uint64_t(off) + filesz > b.size()) throw Error("segment data out of range");
    const std::uint64_t at = std::uint64_t(vaddr) + m.base;
    if (at + memsz > 0x100000000ull) throw Error("segment wraps the address space");
    Segment s;
    s.vaddr = static_cast<std::uint32_t>(at);
    s.mem_size = memsz;
    s.file_size = filesz;
    s.flags = le32(ph + 24);
    s.data.assign(b.begin() + off, b.begin() + off + filesz);
    s.data.resize(memsz, 0);
    if (loads.empty()) { first_off = off; first_paddr = paddr; first_vaddr = vaddr; }
    loads.push_back(std::move(s));
  }
  if (loads.empty()) throw Error("no loadable segment");

  // Section headers: names, and the relocation tables when the program headers carry none.
  std::uint32_t section_info = 0;
  if (shoff != 0 && shnum != 0) {
    if (shentsize < 40 || std::uint64_t(shoff) + std::uint64_t(shnum) * shentsize > b.size()) throw Error("section headers out of range");
    auto sec = [&](unsigned i) { return &b[shoff + std::size_t(i) * shentsize]; };
    const std::uint8_t* str = shstrndx < shnum ? sec(shstrndx) : nullptr;
    const std::uint32_t str_off = str ? le32(str + 16) : 0, str_size = str ? le32(str + 20) : 0;
    const bool section_relocs = tables.empty();
    if (str && std::uint64_t(str_off) + str_size > b.size()) throw Error("section name table out of range");
    for (unsigned i = 0; i < shnum; ++i) {
      const std::uint8_t* sh = sec(i);
      const std::uint32_t st = le32(sh + 4), addr = le32(sh + 12), off = le32(sh + 16), size = le32(sh + 20);
      if (st == kPspRelPacked1 || st == kPspRelPacked2) throw Error("compressed PSP relocation format is not supported");
      if (st == kPspRel && section_relocs && size) {
        if (std::uint64_t(off) + size > b.size()) throw Error("relocation section out of range");
        tables.push_back({off, size});
      }
      const std::uint32_t nm = le32(sh);
      if (!str || nm >= str_size) continue;
      const char* n = reinterpret_cast<const char*>(&b[str_off + nm]);
      const std::size_t avail = str_size - nm;
      auto is = [&](const char* want) { const std::size_t l = std::strlen(want); return avail > l && std::strncmp(n, want, l + 1) == 0; };
      if (is(".rodata.sceModuleInfo")) section_info = addr;
      else if (is(".text")) { m.text_lo = addr + m.base; m.text_hi = addr + size + m.base; }
      else if (avail > 13 && std::strncmp(n, ".sceStub.text", 13) == 0) {  // one section, or one per library (".sceStub.text.<library>"): their union
        const std::uint32_t lo = addr + m.base, hi = addr + size + m.base;
        m.stub_lo = m.stub_hi == 0 ? lo : std::min(m.stub_lo, lo);
        m.stub_hi = std::max(m.stub_hi, hi);
      }
    }
  }

  // Module info address.
  if (!m.relocatable) {
    m.info_addr = first_paddr & 0x7fffffffu;
    if (section_info) m.info_addr = section_info;
  } else if (section_info) {
    m.info_addr = section_info + m.base;
  } else if (first_paddr >= first_off) {
    m.info_addr = m.base + first_vaddr + (first_paddr - first_off);
  }

  // Relocations.
  if (m.relocatable) {
    for (const Table& t : tables) {
      if (t.size % 8) throw Error("relocation table size is not a multiple of 8");
      std::vector<std::pair<unsigned, std::uint32_t>> pending;  // HI16 words waiting for a LO16: segment, offset
      for (std::uint32_t k = 0; k < t.size; k += 8) {
        const std::uint32_t roff = le32(&b[t.off + k]), info = le32(&b[t.off + k + 4]);
        const unsigned rtype = info & 0xff, os = (info >> 8) & 0xff, as = (info >> 16) & 0xff;
        if (rtype == 0) continue;
        if (os >= loads.size() || as >= loads.size()) throw Error("relocation names a segment that does not exist");
        Segment& seg = loads[os];
        const std::uint32_t to = loads[as].vaddr;
        if (roff > seg.file_size || seg.file_size - roff < 4) throw Error("relocation outside the file-backed bytes of its segment");
        std::uint8_t* p = &seg.data[roff];
        const std::uint32_t w = le32(p);
        switch (rtype) {
          case 2: put32(p, w + to); break;  // R_MIPS_32
          case 4: put32(p, (w & 0xfc000000u) | ((((w & 0x03ffffffu) << 2) + to) >> 2 & 0x03ffffffu)); break;  // R_MIPS_26
          case 5: pending.emplace_back(os, roff); break;  // R_MIPS_HI16: finished by the next LO16
          case 6: {  // R_MIPS_LO16
            const std::int32_t lo = static_cast<std::int16_t>(w & 0xffff);
            if (pending.empty()) ++m.unpaired_lo16;
            for (const auto& [hs, ho] : pending) {
              std::uint8_t* hp = &loads[hs].data[ho];
              const std::uint32_t hw = le32(hp);
              const std::uint32_t full = ((hw & 0xffff) << 16) + static_cast<std::uint32_t>(lo) + to;
              put32(hp, (hw & 0xffff0000u) | (((full + 0x8000u) >> 16) & 0xffff));
            }
            pending.clear();
            put32(p, (w & 0xffff0000u) | ((static_cast<std::uint32_t>(lo) + to) & 0xffff));
            break;
          }
          default: throw Error("unsupported PSP relocation type " + std::to_string(rtype));
        }
        ++m.relocations[rtype];
      }
      if (!pending.empty()) throw Error("R_MIPS_HI16 relocation without its R_MIPS_LO16");
    }
  }
  if (m.text_hi == 0) {  // no section table: the first segment's file bytes
    m.text_lo = loads[0].vaddr;
    m.text_hi = loads[0].vaddr + loads[0].file_size;
  }
  m.image = Elf::from_segments(0, flags, std::move(loads));

  // Module info, exports, imports (all pointers are absolute now).
  auto word = [&](std::uint32_t a) {
    std::uint32_t v = 0;
    if (!m.image.word(a, v)) throw Error("module structure points outside the image");
    return v;
  };
  auto cstr = [&](std::uint32_t a) {
    std::string s;
    for (unsigned n = 0; n < 256; ++n) {
      const std::uint8_t* p = m.image.span(a + n, 1);
      if (!p) throw Error("string outside the image");
      if (!*p) break;
      s.push_back(static_cast<char>(*p));
    }
    return s;
  };
  if (m.info_addr == 0) throw Error("module has no module info");
  const std::uint8_t* mi = m.image.span(m.info_addr, 0x34);
  if (!mi) throw Error("module info outside the image");
  m.attributes = le16(mi);
  m.version_minor = mi[2];
  m.version_major = mi[3];
  m.name.assign(reinterpret_cast<const char*>(mi + 4), strnlen(reinterpret_cast<const char*>(mi + 4), 27));
  m.gp = le32(mi + 0x20);
  std::uint32_t ent_top = le32(mi + 0x24), ent_end = le32(mi + 0x28), stub_top = le32(mi + 0x2c), stub_end = le32(mi + 0x30);

  for (std::uint32_t a = ent_top; a < ent_end;) {
    const std::uint32_t name = word(a);
    const std::uint8_t* e = m.image.span(a, 16);
    if (!e) throw Error("export entry outside the image");
    const unsigned elen = e[8], evars = e[9], efuncs = le16(e + 10);
    const std::uint32_t table = le32(e + 12);
    const std::string lib = name ? cstr(name) : std::string();
    const unsigned total = efuncs + evars;
    for (unsigned i = 0; i < total; ++i) {
      PspExport x;
      x.library = lib;
      x.variable = i >= efuncs;
      x.nid = word(table + 4 * i);
      x.address = word(table + 4 * total + 4 * i);
      const char* nm = psp_nid_name(lib.empty() ? "syslib" : lib, x.nid);
      if (nm) x.name = nm;
      m.exports.push_back(std::move(x));
    }
    if (elen < 4) throw Error("bad export entry length");
    a += elen * 4;
  }
  for (const PspExport& x : m.exports) {
    if (!x.library.empty()) continue;
    if (x.nid == 0xD632ACDBu) m.start = x.address;
    else if (x.nid == 0xCEE8593Cu) m.stop = x.address;
    else if (x.nid == 0x0F7C276Cu && x.variable) {  // module_start_thread_parameter: size, priority, stack size, attributes
      std::uint32_t v[4] = {};
      for (unsigned i = 0; i < 4; ++i) m.image.word(x.address + 4 * i, v[i]);
      m.start_priority = v[1];
      m.start_stack = v[2];
      m.start_attr = v[3];
    }
  }
  m.image = Elf::from_segments(m.start, flags, std::vector<Segment>(m.image.segments()));

  for (std::uint32_t a = stub_top; a < stub_end;) {
    const std::uint8_t* e = m.image.span(a, 20);
    if (!e) throw Error("import entry outside the image");
    const std::uint32_t name = le32(e);
    const unsigned elen = e[8], vcount = e[9], fcount = le16(e + 10);
    const std::uint32_t nids = le32(e + 12), stubs = le32(e + 16);
    if (elen < 5) throw Error("bad import entry length");
    const std::string lib = cstr(name);
    for (unsigned i = 0; i < fcount; ++i) {
      PspImport im;
      im.library = lib;
      im.nid = word(nids + 4 * i);
      im.stub = stubs + 8 * i;
      if (const char* nm = psp_nid_name(lib, im.nid)) im.name = nm;
      m.imports.push_back(std::move(im));
    }
    if (vcount && elen >= 7) {
      const std::uint32_t vnids = word(a + 20), vslots = word(a + 24);
      for (unsigned i = 0; i < vcount; ++i) {
        PspVariableImport v;
        v.library = lib;
        v.nid = word(vnids + 4 * i);
        v.slot = word(vslots + 8 * i);
        if (const char* nm = psp_nid_name(lib, v.nid)) v.name = nm;
        m.variable_imports.push_back(std::move(v));
      }
    }
    a += elen * 4;
  }
  return m;
}

}  // namespace ps2recomp
