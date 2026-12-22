// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

#include "a64rt/cpu.hpp"
#include "ps2recomp/nro.hpp"

namespace a64rt {

// ---- what generated code uses ---------------------------------------------------------------------------------------------------------
extern u64 g_base;  // host address of image offset 0 (page aligned): guest pointers are host pointers

using GuestFn = void (*)(Cpu&);
struct FuncEntry {
  u32 off;
  GuestFn fn;
};
// Called by register_<ns>(): the recompiled functions of the module and the size of its text.
void register_module(const FuncEntry* funcs, std::size_t count, u32 text_size);

void import_call(Cpu& c, unsigned symbol);  // a call through the PLT: `symbol` is the index of the imported symbol in the module's dynamic symbol table
void call_indirect(Cpu& c, u64 addr);       // blr / br to an address held in a register: a recompiled function or an import
[[noreturn]] void bad_code(Cpu& c, u64 pc, u32 raw);   // an undecodable word was reached
[[noreturn]] void trap(Cpu& c, u64 pc, u32 raw);       // udf / brk / svc
[[noreturn]] void fell_off(Cpu& c, u64 pc);            // control ran past the end of a recompiled function

// ---- host side ----------------------------------------------------------------------------------------------------------------------------
// An import is a host function with the guest's calling convention: arguments in x0..x7 / v0..v7 and on the stack at c.sp, result in x0 / v0.
using HostFn = void (*)(Cpu&);

class Imports {
public:
  void add_function(const std::string& name, HostFn fn) { fns_[name] = fn; }
  // An imported object (a vtable, `stdout`, a guard variable): the guest gets the address of `storage`, which must outlive the module.
  void add_object(const std::string& name, void* storage) { objs_[name] = storage; }
  HostFn function(const std::string& name) const { auto it = fns_.find(name); return it == fns_.end() ? nullptr : it->second; }
  void* object(const std::string& name) const { auto it = objs_.find(name); return it == objs_.end() ? nullptr : it->second; }

private:
  std::unordered_map<std::string, HostFn> fns_;
  std::unordered_map<std::string, void*> objs_;
};

// Maps the module's image (text, rodata, data, bss) in host memory, applies its relocations (imports resolve through `imports`: a name nobody
// provides becomes a function that stops the program naming it when called) and sets g_base. Returns the names that were not provided.
std::vector<std::string> load_module(const ps2recomp::Nro& nro, const Imports& imports);
// The address range whose 16-byte slots stand for imports (slot k: dynamic symbol k); each slot holds a `ret`, so an emulator can run it and observe the entry.
void import_arena(u64& lo, u64& hi);
// Runs the module's init array on `c`.
void run_init(Cpu& c, const ps2recomp::Nro& nro);

// A guest stack of `size` bytes (leaked on purpose by the caller or freed with free_stack); sets c.sp to its top (16-byte aligned).
void* alloc_stack(Cpu& c, std::size_t size);
void free_stack(void* base, std::size_t size);

// Calls a guest function (recompiled, or an import address) from host code with up to eight integer arguments; returns x0.
u64 call_guest(Cpu& c, u64 addr, u64 a0 = 0, u64 a1 = 0, u64 a2 = 0, u64 a3 = 0, u64 a4 = 0, u64 a5 = 0, u64 a6 = 0, u64 a7 = 0);

}  // namespace a64rt
