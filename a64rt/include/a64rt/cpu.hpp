// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

namespace a64rt {

using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using i32 = std::int32_t;
using i64 = std::int64_t;

// A 128-bit vector register: the scalar FP registers b/h/s/d/q are its low 1/2/4/8/16 bytes (little endian).
struct V {
  u64 lo = 0, hi = 0;
};

// The register state of one guest thread. The layout is fixed (the differential tests read it from outside): see offsets in a64rt_test.cpp.
// Guest pointers are host pointers: the module is mapped at a host address and relocated there, and recompiled code dereferences x registers
// directly (this is why only 64-bit hosts can run it).
struct Cpu {
  u64 x[32] = {};  // x[31] is never read or written: the zero register reads 0, stores to it are dropped
  u64 sp = 0;
  V v[32];
  u8 n = 0, z = 0, c = 0, vf = 0;  // PSTATE.NZCV, one byte each
  u8 pad_[4] = {};
  u64 ex_addr = 0, ex_val = 0;  // the exclusive monitor: address and value seen by the last load-exclusive (0 address = open)
  u32 ex_size = 0;
  u32 fpcr = 0;
  void* user = nullptr;  // the thread / runtime this Cpu belongs to
};

}  // namespace a64rt
