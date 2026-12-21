// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Calls between recompiled functions that are not direct C++ calls: function pointers, returns through a register, import stubs.
#include <cstddef>

#include "psprt/cpu.hpp"

namespace psprt {

using Fn = void (*)(Cpu&);

struct FuncEntry {
  u32 addr;
  Fn fn;
};

// An import stub of the module and the HLE function it stands for.
struct ImportEntry {
  u32 stub;
  const char* library;
  u32 nid;
  const char* name;
};

void register_functions(const FuncEntry* table, std::size_t count);
void register_imports(const ImportEntry* table, std::size_t count);

// HLE functions: read arguments from $a0..$a3 (r[4..7], then the stack), return in $v0 (r[2]) / $v1.
void register_hle(const char* name, Fn fn);

// Runs the code at `addr` until it returns: a recompiled function, an import (HLE), or a fault.
void call(Cpu& c, u32 addr);

}  // namespace psprt
