// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "ps2recomp/elf.hpp"

namespace ps2recomp::psp {

// One function a module imports: the library's NID of it and the 8-byte stub the program calls (`jr ra; nop` in the file, the kernel
// turns it into a system call or a jump when the module is linked).
struct Import {
  std::string library;
  std::uint32_t nid = 0;
  std::uint32_t stub = 0;       // address of the stub
  const char* name = nullptr;   // from the NID table; nullptr when the NID is not known
};

struct Export {
  std::string library;  // empty: the module's own exports
  std::uint32_t nid = 0;
  std::uint32_t address = 0;
  bool is_variable = false;
};

struct ModuleInfo {
  std::uint32_t address = 0;  // where the structure lives
  std::uint16_t attributes = 0, version = 0;
  std::string name;
  std::uint32_t gp = 0, ent_top = 0, ent_end = 0, stub_top = 0, stub_end = 0;
  std::vector<Import> imports;
  std::vector<std::uint32_t> import_variables;  // addresses of imported variable slots (rare)
  std::vector<Export> exports;
};

// Reads the module info, the import stubs and the exports of a loaded (relocated) PSP module. Throws Error on a structure that does not
// fit the image.
ModuleInfo read_module(const Elf& elf);

// The function name of NID `nid` in `library`, or nullptr.
const char* nid_name(const std::string& library, std::uint32_t nid);

}  // namespace ps2recomp::psp
