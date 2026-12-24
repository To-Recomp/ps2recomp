// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstddef>
#include <cstdint>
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
  // An image assembled by a loader (a PSP module placed in memory): the segments as given, sorted, which must not overlap.
  static Elf from_segments(std::uint32_t entry, std::uint32_t flags, std::vector<Segment> segments);
  // A code image without an ELF around it (an overlay): one readable, executable segment at `vaddr`.
  // The first `text_size` bytes are code, the rest is data.
  static Elf from_raw(std::uint32_t vaddr, const std::vector<std::uint8_t>& bytes, std::uint32_t entry, std::uint32_t text_size);

  // The header of a Metrowerks-style overlay ("MWo3": version, load address at offset 8, size of the code at 12, the static constructor
  // list [start, end) at 24 and 28; the code starts at offset 0x80). `code_size` is where the analysis has to look for code: the
  // header's size, and further when a constructor points at code behind it (the constructor thunks of the Tales of the Abyss battle
  // overlay lie after the text, among its data: `ctors` are those entries, seeds for the analysis). False when `bytes` is no such image.
  struct Mwo3 {
    std::uint32_t base = 0, code_size = 0;
    std::vector<std::uint32_t> ctors;
  };
  static bool parse_mwo3(const std::vector<std::uint8_t>& bytes, Mwo3& out);

  std::uint32_t entry() const { return entry_; }
  std::uint32_t flags() const { return flags_; }  // e_flags; the R5900 sets 0x20924000 (MIPS III, "5900")
  const std::vector<Segment>& segments() const { return segments_; }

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
  std::uint32_t entry_ = 0, flags_ = 0;
  std::vector<Segment> segments_;
};

}  // namespace ps2recomp
