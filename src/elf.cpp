// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/elf.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>

namespace ps2recomp {

namespace {

std::uint32_t le32(const std::uint8_t* p) {
  return std::uint32_t(p[0]) | (std::uint32_t(p[1]) << 8) | (std::uint32_t(p[2]) << 16) | (std::uint32_t(p[3]) << 24);
}
std::uint16_t le16(const std::uint8_t* p) { return static_cast<std::uint16_t>(p[0] | (p[1] << 8)); }

constexpr std::uint32_t kMaxMem = 128u << 20;  // the EE has 32 MiB; refuse absurd sizes

}  // namespace

Elf Elf::parse(const std::vector<std::uint8_t>& b) {
  if (b.size() < 52 || std::memcmp(b.data(), "\x7f" "ELF", 4) != 0) throw Error("not an ELF file");
  if (b[4] != 1 || b[5] != 1) throw Error("not a 32-bit little-endian ELF");
  if (le16(&b[16]) != 2) throw Error("not an executable ELF (e_type != ET_EXEC)");
  if (le16(&b[18]) != 8) throw Error("not a MIPS ELF (e_machine != EM_MIPS)");
  Elf e;
  e.entry_ = le32(&b[24]);
  e.flags_ = le32(&b[36]);
  const std::uint32_t phoff = le32(&b[28]);
  const std::uint16_t phentsize = le16(&b[42]);
  const std::uint16_t phnum = le16(&b[44]);
  if (phentsize < 32) throw Error("bad program header size");
  if (std::uint64_t(phoff) + std::uint64_t(phnum) * phentsize > b.size()) throw Error("program headers out of range");

  for (unsigned i = 0; i < phnum; ++i) {
    const std::uint8_t* ph = &b[phoff + std::size_t(i) * phentsize];
    if (le32(ph) != 1) continue;  // PT_LOAD
    const std::uint32_t off = le32(ph + 4), vaddr = le32(ph + 8), filesz = le32(ph + 16), memsz = le32(ph + 20);
    if (memsz == 0) continue;
    if (filesz > memsz) throw Error("segment file size exceeds its memory size");
    if (memsz > kMaxMem) throw Error("segment too large");
    if (std::uint64_t(off) + filesz > b.size()) throw Error("segment data out of range");
    if (std::uint64_t(vaddr) + memsz > 0x100000000ull) throw Error("segment wraps the address space");
    Segment s;
    s.vaddr = vaddr;
    s.mem_size = memsz;
    s.file_size = filesz;
    s.flags = le32(ph + 24);
    s.data.assign(b.begin() + off, b.begin() + off + filesz);
    s.data.resize(memsz, 0);
    e.segments_.push_back(std::move(s));
  }
  std::sort(e.segments_.begin(), e.segments_.end(), [](const Segment& a, const Segment& c) { return a.vaddr < c.vaddr; });
  for (std::size_t i = 1; i < e.segments_.size();) {
    Segment& p = e.segments_[i - 1];
    Segment& n = e.segments_[i];
    const std::uint64_t p_end = std::uint64_t(p.vaddr) + p.mem_size;
    if (p_end > n.vaddr) {
      if (p.file_size != 0 || n.file_size != 0) throw Error("overlapping segments");
      const std::uint64_t end = std::max<std::uint64_t>(p_end, std::uint64_t(n.vaddr) + n.mem_size);
      p.mem_size = static_cast<std::uint32_t>(end - p.vaddr);
      p.flags |= n.flags;
      p.data.assign(p.mem_size, 0);
      e.segments_.erase(e.segments_.begin() + static_cast<std::ptrdiff_t>(i));
    } else {
      ++i;
    }
  }
  if (e.segments_.empty()) throw Error("no loadable segment");
  return e;
}

Elf Elf::load(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw Error("cannot open " + path);
  std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  return parse(bytes);
}

const Segment* Elf::find(std::uint32_t addr) const {
  for (const auto& s : segments_) {
    if (addr >= s.vaddr && addr - s.vaddr < s.mem_size) return &s;
  }
  return nullptr;
}

const std::uint8_t* Elf::span(std::uint32_t addr, std::size_t len) const {
  const Segment* s = find(addr);
  if (!s) return nullptr;
  const std::uint64_t off = addr - s->vaddr;
  if (off + len > s->file_size) return nullptr;
  return s->data.data() + off;
}

bool Elf::word(std::uint32_t addr, std::uint32_t& out) const {
  const Segment* s = find(addr);
  if (!s || (addr & 3) || addr - s->vaddr + 4 > s->mem_size) return false;
  out = le32(&s->data[addr - s->vaddr]);
  return true;
}

bool Elf::patch_word(std::uint32_t addr, std::uint32_t value) {
  for (auto& s : segments_) {
    if (addr < s.vaddr || (addr & 3) || addr - s.vaddr + 4 > s.file_size) continue;
    for (unsigned i = 0; i < 4; ++i) s.data[addr - s.vaddr + i] = static_cast<std::uint8_t>(value >> (8 * i));
    return true;
  }
  return false;
}

bool Elf::code_range(std::uint32_t& lo, std::uint32_t& hi) const {
  bool any = false;
  for (const auto& s : segments_) {
    if (!(s.flags & 1) || s.file_size == 0) continue;
    if (!any || s.vaddr < lo) lo = s.vaddr;
    if (!any || s.vaddr + s.file_size > hi) hi = s.vaddr + s.file_size;
    any = true;
  }
  return any;
}

}  // namespace ps2recomp

namespace ps2recomp {

Elf Elf::from_psx(const std::vector<std::uint8_t>& bytes) {
  constexpr std::size_t kHeader = 0x800;
  if (bytes.size() < kHeader || std::memcmp(bytes.data(), "PS-X EXE", 8) != 0) throw Error("not a PS-X EXE");
  auto le32 = [&](std::size_t at) {
    return static_cast<std::uint32_t>(bytes[at] | (bytes[at + 1] << 8) | (bytes[at + 2] << 16) | (static_cast<std::uint32_t>(bytes[at + 3]) << 24));
  };
  const std::uint32_t entry = le32(0x10), vaddr = le32(0x18), size = le32(0x1C);
  if (size == 0 || size > 0x200000u || size > bytes.size() - kHeader) throw Error("PS-X EXE: text size does not fit the file");
  if ((size & 3) || (vaddr & 3) || vaddr < 0x80000000u || vaddr + size > 0x80200000u) throw Error("PS-X EXE: text outside the 2 MiB of main RAM");
  return from_raw(vaddr, std::vector<std::uint8_t>(bytes.begin() + kHeader, bytes.begin() + kHeader + size), entry, size);
}

Elf Elf::from_raw(std::uint32_t vaddr, const std::vector<std::uint8_t>& bytes, std::uint32_t entry, std::uint32_t text_size) {
  if (bytes.empty() || bytes.size() > 0x10000000u) throw Error("overlay image has an unusable size");
  Elf e;
  e.entry_ = entry;
  e.flags_ = 0x20924000;
  const std::uint32_t size = static_cast<std::uint32_t>(bytes.size());
  text_size = std::min(text_size, size) & ~3u;
  auto add = [&](std::uint32_t from, std::uint32_t to, std::uint32_t flags) {
    if (to <= from) return;
    Segment s;
    s.vaddr = vaddr + from;
    s.mem_size = to - from;
    s.file_size = s.mem_size;
    s.flags = flags;
    s.data.assign(bytes.begin() + from, bytes.begin() + to);
    e.segments_.push_back(std::move(s));
  };
  add(0, text_size, 5);  // PF_R | PF_X
  add(text_size, size, 6);  // PF_R | PF_W
  return e;
}

}  // namespace ps2recomp

namespace ps2recomp {

namespace {

constexpr std::uint32_t kPspRel = 0x700000a0;     // PSP relocation table: Elf32_Rel with segment indexes in r_info
constexpr std::uint32_t kPspRelPacked = 0x700000a1;  // the compressed form (variable-length opcodes)
constexpr std::uint32_t kMaxPspMem = 64u << 20;

}  // namespace

Elf Elf::from_prx(const std::vector<std::uint8_t>& b, std::uint32_t base) {
  if (b.size() >= 4 && std::memcmp(b.data(), "~PSP", 4) == 0) throw Error("encrypted ~PSP module: only plain PRX/ELF files are supported");
  if (b.size() < 52 || std::memcmp(b.data(), "\x7f" "ELF", 4) != 0) throw Error("not an ELF file");
  if (b[4] != 1 || b[5] != 1) throw Error("not a 32-bit little-endian ELF");
  const std::uint16_t type = le16(&b[16]);
  if (type != 0xffa0 && type != 2) throw Error("not a PSP module (e_type is neither PRX 0xffa0 nor ET_EXEC)");
  if (le16(&b[18]) != 8) throw Error("not a MIPS ELF (e_machine != EM_MIPS)");
  const bool prx = type == 0xffa0;
  Elf e;
  e.entry_ = le32(&b[24]) + (prx ? base : 0);
  e.flags_ = le32(&b[36]);
  const std::uint32_t phoff = le32(&b[28]), shoff = le32(&b[32]);
  const std::uint16_t phentsize = le16(&b[42]), phnum = le16(&b[44]), shentsize = le16(&b[46]), shnum = le16(&b[48]), shstrndx = le16(&b[50]);
  if (phentsize < 32) throw Error("bad program header size");
  if (std::uint64_t(phoff) + std::uint64_t(phnum) * phentsize > b.size()) throw Error("program headers out of range");

  // Segments in the order of their program headers (relocations name them by that index, empty ones included).
  std::vector<Segment> loads;
  std::vector<std::pair<std::uint32_t, std::uint32_t>> tables;  // relocation tables: file offset, size
  std::uint32_t first_off = 0, first_paddr = 0, first_vaddr = 0;
  bool have_first = false;
  for (unsigned i = 0; i < phnum; ++i) {
    const std::uint8_t* ph = &b[phoff + std::size_t(i) * phentsize];
    const std::uint32_t pt = le32(ph);
    const std::uint32_t off = le32(ph + 4), vaddr = le32(ph + 8), paddr = le32(ph + 12), filesz = le32(ph + 16), memsz = le32(ph + 20);
    if (pt == kPspRelPacked) throw Error("PSP relocation format 0x700000a1 (compressed) is not supported");
    if (pt == kPspRel) {
      if (std::uint64_t(off) + filesz > b.size()) throw Error("relocation table out of range");
      tables.emplace_back(off, filesz);
      continue;
    }
    if (pt != 1) continue;  // PT_LOAD
    if (filesz > memsz) throw Error("segment file size exceeds its memory size");
    if (memsz > kMaxPspMem) throw Error("segment too large");
    if (std::uint64_t(off) + filesz > b.size()) throw Error("segment data out of range");
    const std::uint64_t at = std::uint64_t(vaddr) + (prx ? base : 0);
    if (at + memsz > 0x100000000ull) throw Error("segment wraps the address space");
    Segment s;
    s.vaddr = static_cast<std::uint32_t>(at);
    s.mem_size = memsz;
    s.file_size = filesz;
    s.flags = le32(ph + 24);
    s.data.assign(b.begin() + off, b.begin() + off + filesz);
    s.data.resize(memsz, 0);
    if (!have_first) {
      have_first = true;
      first_off = off;
      first_paddr = paddr;
      first_vaddr = vaddr;
    }
    loads.push_back(std::move(s));
  }
  if (!have_first) throw Error("no loadable segment");

  // Section headers: the relocation tables when the program headers carry none, and the module info section by name.
  std::uint32_t section_info = 0;
  const bool tables_from_segments = !tables.empty();
  if (shoff != 0 && shnum != 0) {
    if (shentsize < 40 || std::uint64_t(shoff) + std::uint64_t(shnum) * shentsize > b.size()) throw Error("section headers out of range");
    auto sec = [&](unsigned i) { return &b[shoff + std::size_t(i) * shentsize]; };
    const std::uint8_t* str = shstrndx < shnum ? sec(shstrndx) : nullptr;
    const std::uint32_t str_off = str ? le32(str + 16) : 0, str_size = str ? le32(str + 20) : 0;
    for (unsigned i = 0; i < shnum; ++i) {
      const std::uint8_t* sh = sec(i);
      const std::uint32_t st = le32(sh + 4), off = le32(sh + 16), size = le32(sh + 20);
      if (st == kPspRelPacked) throw Error("PSP relocation format 0x700000a1 (compressed) is not supported");
      if (st == kPspRel && !tables_from_segments) {
        if (std::uint64_t(off) + size > b.size()) throw Error("relocation section out of range");
        tables.emplace_back(off, size);
      }
      const std::uint32_t nm = le32(sh);
      if (str && nm < str_size && std::uint64_t(str_off) + str_size <= b.size()) {
        const char* n = reinterpret_cast<const char*>(&b[str_off + nm]);
        if (std::strncmp(n, ".rodata.sceModuleInfo", std::min<std::size_t>(str_size - nm, 22)) == 0) section_info = le32(sh + 12);
      }
    }
  }
  if (!prx) {
    // Absolute addresses: no relocation. p_paddr of the first segment is the address of the module info.
    e.module_info_ = first_paddr & 0x7fffffffu;
    if (section_info) e.module_info_ = section_info;
  } else {
    // For a PRX, p_paddr is the file offset of the module info, which lies in the first segment.
    if (first_paddr >= first_off) e.module_info_ = base + first_vaddr + (first_paddr - first_off);
    if (section_info && e.module_info_ != base + section_info) {
      if (e.module_info_ == 0 || first_paddr < first_off) e.module_info_ = base + section_info;
      else throw Error("module info address of the program header and of .rodata.sceModuleInfo disagree");
    }
    for (const auto& [off, size] : tables) {
      if (size % 8) throw Error("relocation table size is not a multiple of 8");
      std::vector<std::pair<Segment*, std::uint32_t>> pending;  // HI16 words waiting for their LO16: segment, offset
      for (std::uint32_t k = 0; k < size; k += 8) {
        const std::uint32_t roff = le32(&b[off + k]), info = le32(&b[off + k + 4]);
        const unsigned rtype = info & 0xff, os = (info >> 8) & 0xff, as = (info >> 16) & 0xff;
        if (rtype == 0) continue;
        if (os >= loads.size() || as >= loads.size()) throw Error("relocation names a segment that does not exist");
        Segment& seg = loads[os];
        const std::uint32_t to = loads[as].vaddr;
        if (roff > seg.file_size || seg.file_size - roff < 4) throw Error("relocation outside the file-backed bytes of its segment");
        std::uint8_t* p = &seg.data[roff];
        std::uint32_t w = le32(p);
        auto put = [](std::uint8_t* q, std::uint32_t v) { for (unsigned i = 0; i < 4; ++i) q[i] = static_cast<std::uint8_t>(v >> (8 * i)); };
        switch (rtype) {
          case 2:  // R_MIPS_32
            put(p, w + to);
            break;
          case 4:  // R_MIPS_26
            put(p, (w & 0xfc000000u) | ((((w & 0x03ffffffu) << 2) + to) >> 2 & 0x03ffffffu));
            break;
          case 5:  // R_MIPS_HI16: finished by the next LO16
            pending.emplace_back(&seg, roff);
            break;
          case 6: {  // R_MIPS_LO16
            const std::int32_t lo = static_cast<std::int16_t>(w & 0xffff);
            for (const auto& [hs, ho] : pending) {
              const std::uint32_t hw = le32(&hs->data[ho]);
              const std::uint32_t full = ((hw & 0xffff) << 16) + static_cast<std::uint32_t>(lo) + to;
              put(&hs->data[ho], (hw & 0xffff0000u) | (((full + 0x8000u) >> 16) & 0xffff));
              w = le32(p);  // the HI16 may be this very word's neighbour only; reread keeps the aliasing case right
              put(p, (w & 0xffff0000u) | (full & 0xffff));
            }
            if (pending.empty()) put(p, (w & 0xffff0000u) | ((static_cast<std::uint32_t>(lo) + to) & 0xffff));
            pending.clear();
            break;
          }
          default:
            throw Error("unsupported PSP relocation type " + std::to_string(rtype) + " (R_MIPS_16=1, REL32=3, GPREL16=7 and others are not handled)");
        }
        ++e.relocations_[rtype];
      }
      if (!pending.empty()) throw Error("R_MIPS_HI16 relocation without its R_MIPS_LO16");
    }
  }

  for (auto& s : loads) {
    if (s.mem_size != 0) e.segments_.push_back(std::move(s));
  }
  std::sort(e.segments_.begin(), e.segments_.end(), [](const Segment& a, const Segment& c) { return a.vaddr < c.vaddr; });
  for (std::size_t i = 1; i < e.segments_.size(); ++i) {
    if (std::uint64_t(e.segments_[i - 1].vaddr) + e.segments_[i - 1].mem_size > e.segments_[i].vaddr) throw Error("overlapping segments");
  }
  if (e.segments_.empty()) throw Error("no loadable segment");
  return e;
}

}  // namespace ps2recomp
