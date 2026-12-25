// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Memory watchpoints on main RAM: who reads or writes an address. The loads and stores of the generated code and of the interpreter
// (ops.hpp) report to the installed Watch; DMA and the kernel's memory routines report the ranges they wrote. Costs one pointer test per
// access while no Watch is installed (g_watch == nullptr).
#include <functional>
#include <vector>

#include "ps1rt/types.hpp"

namespace ps1rt {

struct Cpu;

struct WatchHit {
  bool write;      // else a read
  bool external;   // a write by a device (DMA) or the kernel's memory routines: no instruction, no old value
  u32 addr;        // first byte of the access (of the overlap with the watched range, for an external write)
  u32 size;        // bytes: 1, 2, 4 (an unaligned swl/swr/lwl/lwr reports the bytes it touches); the overlap length when external
  u32 old_value;   // a write: the bytes before it (little endian, `size` bytes, at most 4)
  u32 value;       // the bytes read, written, or (external) the first four bytes now in memory
  u32 pc;          // the interpreted instruction; 0 when the access came from generated code (run with --interpret to get it)
  u32 ra, sp;
};

class Watch {
 public:
  // Watches [addr, addr + len) of main RAM (any mirror). `changes_only`: a write is reported only when it changes the bytes.
  void add(u32 addr, u32 len, bool reads, bool writes, bool changes_only = false);
  bool empty() const { return ranges_.empty(); }

  std::function<void(Cpu&, const WatchHit&)> on_hit;
  bool enabled = true;
  u32 pc = 0;  // maintained by the interpreter around each instruction; 0 while generated code or a device runs

  void read(Cpu& c, u32 addr, u32 size);
  void write(Cpu& c, u32 addr, u32 size, u32 value);
  void external_write(Cpu& c, u32 addr, u32 len);

 private:
  struct Range { u32 lo, hi; bool reads, writes, changes_only; };  // RAM offsets, [lo, hi)
  std::vector<Range> ranges_;
};

extern Watch* g_watch;

}  // namespace ps1rt
