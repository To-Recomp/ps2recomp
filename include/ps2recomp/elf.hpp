// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace ps2recomp {

class Error : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

struct Segment {
  std::uint32_t vaddr = 0;
  std::uint32_t mem_size = 0;
  std::uint32_t file_size = 0;
  std::uint32_t flags = 0;  // PF_X = 1, PF_W = 2, PF_R = 4
  std::vector<std::uint8_t> data;  // file bytes, zero-extended to mem_size
};

// A PlayStation 2 executable: ELF32, little endian, MIPS (EE, R5900). Parsed with bounds checks; a
// malformed file throws Error. Only PT_LOAD segments are kept; overlapping segments that carry no file
// data (the linker's several views of .bss) are merged into one.
class Elf {
public:
  static Elf parse(const std::vector<std::uint8_t>& bytes);
  static Elf load(const std::string& path);
  // A PlayStation 1 executable ("PS-X EXE"): 0x800-byte header, then the text loaded at the address in the header. The whole text is
  // one executable segment (the format does not separate code from data); the entry is the header's initial pc. Throws Error on a
  // wrong magic or a size the file does not hold.
  static Elf from_psx(const std::vector<std::uint8_t>& bytes);
  // A PlayStation Portable module: a plain (not encrypted) PRX (ELF32 LE, e_machine MIPS, e_type 0xffa0, relocatable) or an ELF with
  // absolute addresses (ET_EXEC; no relocation then). A PRX is placed at `base` (the PSP's user modules start at 0x08804000) and the
  // PSP relocation tables (sections or program headers of type 0x700000a0) are applied as the kernel does: R_MIPS_32, R_MIPS_26, and
  // HI16/LO16 with the carry of the low half's sign. Throws Error on an encrypted ("~PSP") file, on the compressed relocation format
  // (0x700000a1) and on any relocation type it does not handle.
  static Elf from_prx(const std::vector<std::uint8_t>& bytes, std::uint32_t base = 0x08804000);
  // A code image without an ELF around it (an overlay): one readable, executable segment at `vaddr`.
  // The first `text_size` bytes are code, the rest is data.
  static Elf from_raw(std::uint32_t vaddr, const std::vector<std::uint8_t>& bytes, std::uint32_t entry, std::uint32_t text_size);

  std::uint32_t entry() const { return entry_; }
  std::uint32_t flags() const { return flags_; }  // e_flags; the R5900 sets 0x20924000 (MIPS III, "5900")
  const std::vector<Segment>& segments() const { return segments_; }
  // PSP modules: the address of the module info structure (0 when unknown), and how many relocations of each MIPS type were applied.
  std::uint32_t module_info() const { return module_info_; }
  const std::map<unsigned, std::uint32_t>& relocation_counts() const { return relocations_; }

  // The segment containing `addr`, or nullptr.
  const Segment* find(std::uint32_t addr) const;
  // Little-endian word at `addr` (4-byte aligned, inside a segment); false when unmapped.
  bool word(std::uint32_t addr, std::uint32_t& out) const;
  // Replaces the instruction word at `addr` (4-byte aligned, inside a file-backed part of a segment); false when there is none. Only the
  // recompiled code changes: the program's memory at run time is whatever the file holds.
  bool patch_word(std::uint32_t addr, std::uint32_t value);
  // `len` bytes at `addr` when they lie inside one segment's file-backed bytes, else nullptr.
  const std::uint8_t* span(std::uint32_t addr, std::size_t len) const;
  // [lo, hi) of the lowest and highest address of executable, file-backed bytes (not .bss: it holds no code
  // at load time).
  bool code_range(std::uint32_t& lo, std::uint32_t& hi) const;

private:
  std::uint32_t entry_ = 0, flags_ = 0, module_info_ = 0;
  std::map<unsigned, std::uint32_t> relocations_;
  std::vector<Segment> segments_;
};

}  // namespace ps2recomp
