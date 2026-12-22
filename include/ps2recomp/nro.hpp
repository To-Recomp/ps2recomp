// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "ps2recomp/elf.hpp"

namespace ps2recomp {

// A Nintendo Switch relocatable module ("NRO0": text, rodata and data laid out contiguously, file offset = memory offset) with the facts
// recompilation needs, read from its MOD0 header and dynamic section. The module must be the plain file (an NRO is not encrypted; the
// decryption of a whole title is outside this repository).
struct NroSymbol {
  std::string name;
  std::uint64_t value = 0;  // offset in the image (0 for an import)
  std::uint64_t size = 0;
  bool function = false, object = false, defined = false;
};

// A dynamic relocation: the 64-bit word at `offset` receives (image base +) addend, or the address of the symbol `symbol` + addend.
struct NroReloc {
  enum Kind : std::uint8_t { Relative, Abs64, GlobDat, JumpSlot } kind = Relative;
  std::uint64_t offset = 0;
  std::int64_t addend = 0;
  std::uint32_t symbol = 0;  // index in Nro::symbols (Abs64, GlobDat, JumpSlot)
};

struct Nro {
  std::vector<std::uint8_t> image;  // text, rodata, data (not the bss)
  std::uint32_t text_size = 0, rodata_offset = 0, rodata_size = 0, data_offset = 0, data_size = 0, bss_size = 0;
  std::uint32_t image_size() const { return data_offset + data_size; }  // up to the end of the data segment
  std::uint32_t mod0 = 0;
  std::string build_id;  // hex of the 32 bytes at 0x40
  std::vector<NroSymbol> symbols;   // dynamic symbols, index 0 is the null symbol
  std::vector<NroReloc> relocs;
  std::vector<std::uint64_t> init_array, fini_array;  // image offsets of the functions (the array's words are relocations: read after applying them)
  std::uint64_t init_array_offset = 0, fini_array_offset = 0;
  std::uint64_t dt_init = 0, dt_fini = 0;

  // Parses the file; throws Error on a malformed module (bounds are checked everywhere).
  static Nro parse(const std::vector<std::uint8_t>& file);
  static Nro load(const std::string& path);
  std::uint32_t u32(std::uint64_t off) const;
  std::uint64_t u64(std::uint64_t off) const;
  const NroSymbol* find(const std::string& name) const;  // a defined symbol
  // The module as one segment list, base 0, for the analysis (text executable, the rest data; the bss is a zero-filled data segment).
  Elf as_elf() const;
};

}  // namespace ps2recomp
