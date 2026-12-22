// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/nro.hpp"

#include <cstring>
#include <fstream>
#include <iterator>
#include <map>

namespace ps2recomp {

namespace {

std::uint32_t rd32(const std::vector<std::uint8_t>& b, std::uint64_t o) {
  if (o + 4 > b.size()) throw Error("NRO: read past the end of the file");
  std::uint32_t v;
  std::memcpy(&v, b.data() + o, 4);
  return v;
}
std::uint64_t rd64(const std::vector<std::uint8_t>& b, std::uint64_t o) {
  if (o + 8 > b.size()) throw Error("NRO: read past the end of the file");
  std::uint64_t v;
  std::memcpy(&v, b.data() + o, 8);
  return v;
}

enum : std::uint64_t {
  DT_NULL = 0, DT_PLTRELSZ = 2, DT_HASH = 4, DT_STRTAB = 5, DT_SYMTAB = 6, DT_RELA = 7, DT_RELASZ = 8, DT_STRSZ = 10, DT_SYMENT = 11,
  DT_INIT = 12, DT_FINI = 13, DT_JMPREL = 23, DT_INIT_ARRAY = 25, DT_FINI_ARRAY = 26, DT_INIT_ARRAYSZ = 27, DT_FINI_ARRAYSZ = 28,
  DT_RELRSZ = 35, DT_RELR = 36, DT_GNU_HASH = 0x6ffffef5,
};
enum : std::uint32_t { R_ABS64 = 257, R_GLOB_DAT = 1025, R_JUMP_SLOT = 1026, R_RELATIVE = 1027 };

}  // namespace

std::uint32_t Nro::u32(std::uint64_t off) const {
  if (off + 4 > image.size()) throw Error("NRO: offset outside the image");
  std::uint32_t v;
  std::memcpy(&v, image.data() + off, 4);
  return v;
}
std::uint64_t Nro::u64(std::uint64_t off) const {
  if (off + 8 > image.size()) throw Error("NRO: offset outside the image");
  std::uint64_t v;
  std::memcpy(&v, image.data() + off, 8);
  return v;
}

const NroSymbol* Nro::find(const std::string& name) const {
  for (const auto& s : symbols)
    if (s.defined && s.name == name) return &s;
  return nullptr;
}

Nro Nro::load(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) throw Error("cannot open " + path);
  std::vector<std::uint8_t> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  return parse(d);
}

Nro Nro::parse(const std::vector<std::uint8_t>& file) {
  if (file.size() < 0x70 || std::memcmp(file.data() + 0x10, "NRO0", 4) != 0) throw Error("not an NRO (the plain file is needed)");
  Nro n;
  std::uint32_t seg[3][2];
  for (int k = 0; k < 3; ++k) {
    seg[k][0] = rd32(file, 0x20 + 8 * k);
    seg[k][1] = rd32(file, 0x24 + 8 * k);
    if (static_cast<std::uint64_t>(seg[k][0]) + seg[k][1] > file.size()) throw Error("NRO: a segment is cut short");
  }
  if (seg[0][0] != 0 || seg[1][0] != seg[0][1] || seg[2][0] != seg[1][0] + seg[1][1]) throw Error("NRO: segments are not contiguous");
  n.text_size = seg[0][1];
  n.rodata_offset = seg[1][0];
  n.rodata_size = seg[1][1];
  n.data_offset = seg[2][0];
  n.data_size = seg[2][1];
  n.bss_size = rd32(file, 0x38);
  static const char* hex = "0123456789abcdef";
  for (int i = 0; i < 32; ++i) {
    n.build_id += hex[file[0x40 + i] >> 4];
    n.build_id += hex[file[0x40 + i] & 15];
  }
  n.image.assign(file.begin(), file.begin() + n.image_size());

  // MOD0: the offset is the word at 4 of the (branch) header, checked; else searched
  std::uint32_t m = rd32(file, 4);
  if (m + 8 > n.image.size() || std::memcmp(n.image.data() + m, "MOD0", 4) != 0) {
    m = 0;
    for (std::uint32_t o = 8; o + 8 <= n.image.size() && o < 0x1000; o += 4)
      if (std::memcmp(n.image.data() + o, "MOD0", 4) == 0) { m = o; break; }
    if (!m) throw Error("NRO: no MOD0 header");
  }
  n.mod0 = m;
  const std::int64_t dyn_off = static_cast<std::int32_t>(rd32(n.image, m + 4));
  std::uint64_t pos = m + dyn_off;
  std::map<std::uint64_t, std::uint64_t> tags;
  for (;;) {
    const std::uint64_t t = rd64(n.image, pos), v = rd64(n.image, pos + 8);
    pos += 16;
    if (t == DT_NULL) break;
    tags.emplace(t, v);
  }
  auto tag = [&](std::uint64_t t, std::uint64_t def = 0) { auto it = tags.find(t); return it == tags.end() ? def : it->second; };

  const std::uint64_t symtab = tag(DT_SYMTAB), strtab = tag(DT_STRTAB), strsz = tag(DT_STRSZ);
  if (!symtab || !strtab || tag(DT_SYMENT, 24) != 24) throw Error("NRO: no dynamic symbol table");
  std::uint64_t nsym = 0;
  if (tags.count(DT_HASH)) nsym = rd32(n.image, tag(DT_HASH) + 4);
  else if (strtab > symtab) nsym = (strtab - symtab) / 24;
  else throw Error("NRO: cannot size the symbol table");
  n.symbols.resize(nsym);
  for (std::uint64_t i = 1; i < nsym; ++i) {
    const std::uint64_t o = symtab + 24 * i;
    if (o + 24 > n.image.size()) { n.symbols.resize(i); break; }
    NroSymbol& s = n.symbols[i];
    const std::uint32_t name_off = rd32(n.image, o);
    const std::uint8_t info = n.image[o + 4];
    std::uint16_t shndx;
    std::memcpy(&shndx, n.image.data() + o + 6, 2);
    s.value = rd64(n.image, o + 8);
    s.size = rd64(n.image, o + 16);
    s.function = (info & 15) == 2;
    s.object = (info & 15) == 1;
    s.defined = shndx != 0;
    if (!strsz || name_off < strsz) {
      std::uint64_t e = strtab + name_off;
      while (e < n.image.size() && n.image[e]) ++e;
      if (strtab + name_off <= n.image.size()) s.name.assign(reinterpret_cast<const char*>(n.image.data()) + strtab + name_off, e - (strtab + name_off));
    }
  }

  auto rela = [&](std::uint64_t off, std::uint64_t size) {
    for (std::uint64_t i = 0; i + 24 <= size; i += 24) {
      const std::uint64_t o = rd64(n.image, off + i), info = rd64(n.image, off + i + 8);
      const std::int64_t add = static_cast<std::int64_t>(rd64(n.image, off + i + 16));
      NroReloc r;
      r.offset = o;
      r.addend = add;
      r.symbol = static_cast<std::uint32_t>(info >> 32);
      switch (static_cast<std::uint32_t>(info)) {
        case R_RELATIVE: r.kind = NroReloc::Relative; break;
        case R_ABS64: r.kind = NroReloc::Abs64; break;
        case R_GLOB_DAT: r.kind = NroReloc::GlobDat; break;
        case R_JUMP_SLOT: r.kind = NroReloc::JumpSlot; break;
        default: throw Error("NRO: unsupported relocation type " + std::to_string(static_cast<std::uint32_t>(info)));
      }
      if (r.kind != NroReloc::Relative && r.symbol >= n.symbols.size()) throw Error("NRO: relocation names a symbol out of range");
      n.relocs.push_back(r);
    }
  };
  if (tags.count(DT_RELA)) rela(tag(DT_RELA), tag(DT_RELASZ));
  if (tags.count(DT_JMPREL)) rela(tag(DT_JMPREL), tag(DT_PLTRELSZ));
  // RELR: compact R_AARCH64_RELATIVE: an even entry is an address, an odd one a bitmap of the 63 words that follow it
  if (tags.count(DT_RELR)) {
    const std::uint64_t off = tag(DT_RELR), size = tag(DT_RELRSZ);
    std::uint64_t where = 0;
    for (std::uint64_t i = 0; i + 8 <= size; i += 8) {
      const std::uint64_t e = rd64(n.image, off + i);
      if ((e & 1) == 0) {
        NroReloc r;
        r.offset = e;
        r.addend = static_cast<std::int64_t>(n.u64(e));  // RELR has no addend: the word holds it
        n.relocs.push_back(r);
        where = e + 8;
      } else {
        std::uint64_t bm = e >> 1;
        for (unsigned b = 0; bm; ++b, bm >>= 1)
          if (bm & 1) {
            NroReloc r;
            r.offset = where + 8ull * b;
            r.addend = static_cast<std::int64_t>(n.u64(r.offset));
            n.relocs.push_back(r);
          }
        where += 8ull * 63;
      }
    }
  }
  n.dt_init = tag(DT_INIT);
  n.dt_fini = tag(DT_FINI);
  n.init_array_offset = tag(DT_INIT_ARRAY);
  n.fini_array_offset = tag(DT_FINI_ARRAY);
  // the array words are relocated pointers: with no symbol they are the addend of the relocation at their address
  std::map<std::uint64_t, std::int64_t> rel_at;
  for (const auto& r : n.relocs)
    if (r.kind == NroReloc::Relative) rel_at[r.offset] = r.addend;
  auto arr = [&](std::uint64_t off, std::uint64_t size, std::vector<std::uint64_t>& out) {
    for (std::uint64_t i = 0; i + 8 <= size; i += 8) {
      auto it = rel_at.find(off + i);
      out.push_back(it != rel_at.end() ? static_cast<std::uint64_t>(it->second) : n.u64(off + i));
    }
  };
  if (n.init_array_offset) arr(n.init_array_offset, tag(DT_INIT_ARRAYSZ), n.init_array);
  if (n.fini_array_offset) arr(n.fini_array_offset, tag(DT_FINI_ARRAYSZ), n.fini_array);
  return n;
}

Elf Nro::as_elf() const {
  std::vector<Segment> segs;
  auto add = [&](std::uint32_t va, std::uint32_t size, std::uint32_t mem, std::uint32_t flags) {
    Segment s;
    s.vaddr = va;
    s.mem_size = mem;
    s.file_size = size;
    s.flags = flags;
    s.data.assign(image.begin() + va, image.begin() + va + size);
    s.data.resize(mem, 0);
    segs.push_back(std::move(s));
  };
  add(0, text_size, text_size, 5);
  add(rodata_offset, rodata_size, rodata_size, 4);
  add(data_offset, data_size, data_size, 6);
  return Elf::from_segments(0, 0, std::move(segs));
}

}  // namespace ps2recomp
