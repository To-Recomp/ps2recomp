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

bool Elf::parse_mwo3(const std::vector<std::uint8_t>& bytes, Mwo3& out) {
  if (bytes.size() <= 0x80 || std::memcmp(bytes.data(), "MWo3", 4) != 0) return false;
  auto le32 = [&](std::size_t at) {
    return static_cast<std::uint32_t>(bytes[at] | (bytes[at + 1] << 8) | (bytes[at + 2] << 16) | (static_cast<std::uint32_t>(bytes[at + 3]) << 24));
  };
  out = Mwo3{};
  out.base = le32(8);
  out.code_size = le32(12);
  const std::uint32_t size = static_cast<std::uint32_t>(bytes.size());
  const std::uint32_t lo = le32(24), hi = le32(28);
  if (lo < out.base || hi > out.base + size || lo >= hi || ((lo | hi) & 3)) return true;
  for (std::uint32_t p = lo; p < hi; p += 4) {
    const std::uint32_t t = le32(p - out.base);
    if (t >= out.base + 0x80 && t < out.base + size && (t & 3) == 0) out.ctors.push_back(t);
  }
  // Behind the code: the thunks are laid out one after the other, so the last one ends a thunk's stride (the smallest distance between
  // two) after its start.
  std::vector<std::uint32_t> sorted = out.ctors;
  std::sort(sorted.begin(), sorted.end());
  sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());
  std::uint32_t stride = 0x40;
  for (std::size_t i = 1; i < sorted.size(); ++i) stride = i == 1 ? sorted[1] - sorted[0] : std::min(stride, sorted[i] - sorted[i - 1]);
  if (!sorted.empty() && sorted.back() - out.base >= out.code_size) out.code_size = std::min(size, sorted.back() + stride - out.base);
  return true;
}

Elf Elf::from_segments(std::uint32_t entry, std::uint32_t flags, std::vector<Segment> segments) {
  Elf e;
  e.entry_ = entry;
  e.flags_ = flags;
  e.segments_ = std::move(segments);
  std::sort(e.segments_.begin(), e.segments_.end(), [](const Segment& a, const Segment& b) { return a.vaddr < b.vaddr; });
  for (std::size_t i = 1; i < e.segments_.size(); ++i) {
    if (std::uint64_t(e.segments_[i - 1].vaddr) + e.segments_[i - 1].mem_size > e.segments_[i].vaddr) throw Error("overlapping segments");
  }
  if (e.segments_.empty()) throw Error("no loadable segment");
  return e;
}

}  // namespace ps2recomp
