// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "ps2recomp/elf.hpp"

namespace ps2recomp {

// One function a module imports: the kernel patches its 8-byte stub (`jr ra; nop`, made `jr ra; syscall n` at load) to reach the exporting library.
struct PspImport {
  std::string library;
  std::uint32_t nid = 0;
  std::uint32_t stub = 0;  // address of the stub in the loaded image
  std::string name;        // from the NID database, empty when the NID is unknown
};

struct PspVariableImport {
  std::string library;
  std::uint32_t nid = 0;
  std::uint32_t slot = 0;
  std::string name;
};

struct PspExport {
  std::string library;  // empty: the module's own "syslib" exports (module_start, module_info ...)
  std::uint32_t nid = 0;
  std::uint32_t address = 0;
  bool variable = false;
  std::string name;
};

// A PlayStation Portable user module (a plain PRX, or an ELF with absolute addresses), placed in memory with its relocations applied.
struct PspModule {
  Elf image;                        // the loaded, relocated image; entry() is module_start (0 when the module exports none)
  bool relocatable = false;
  std::uint32_t base = 0;           // where a relocatable module was placed
  std::string name;                 // module name from the SceModuleInfo
  std::uint16_t attributes = 0;
  std::uint8_t version_minor = 0, version_major = 0;
  std::uint32_t info_addr = 0, gp = 0;
  std::uint32_t text_lo = 0, text_hi = 0;      // .text, when the section table names it (else the first segment's file bytes)
  std::uint32_t stub_lo = 0, stub_hi = 0;      // the import stub area (.sceStub.text), [lo, hi)
  std::uint32_t start = 0, stop = 0;           // module_start / module_stop (exported functions)
  std::uint32_t start_priority = 0, start_stack = 0, start_attr = 0;  // module_start_thread_parameter, 0 when absent
  std::vector<PspImport> imports;
  std::vector<PspVariableImport> variable_imports;
  std::vector<PspExport> exports;
  std::map<unsigned, std::uint32_t> relocations;  // applied, by MIPS relocation type
  std::uint32_t unpaired_lo16 = 0;                // LO16 relocations that had no pending HI16 (counted, handled as plain low halves)
};

// Loads a plain PSP module. A relocatable PRX (ELF type 0xffa0) is placed at `base` (user modules start at 0x08804000); the relocation tables
// (section or program header type 0x700000a0, Elf32_Rel with the segment indexes in r_info) are applied as the kernel does: R_MIPS_32, R_MIPS_26
// and R_MIPS_HI16 with the following R_MIPS_LO16 (the high half rounds for the sign of the low half). Throws Error on an encrypted "~PSP"
// file (never decrypted here), on the compressed relocation formats (0x700000a1/0x700000a2) and on any other relocation type.
PspModule load_psp_module(const std::vector<std::uint8_t>& bytes, std::uint32_t base = 0x08804000);

// Name of a function by library and NID (the NID database of tools/gen_psp_nids.py), or nullptr.
const char* psp_nid_name(const std::string& library, std::uint32_t nid);
// NID of a function name: the first four bytes of its SHA-1, little endian.
std::uint32_t psp_nid_of(const std::string& name);

}  // namespace ps2recomp
