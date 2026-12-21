// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The Allegrex's user-visible state and the PSP memory map seen by recompiled code.
//
//   0x00010000  scratchpad, 16 KiB
//   0x04000000  VRAM, 2 MiB (mirrored up to 0x04800000)
//   0x08000000  main RAM, 32 MiB (the first 8 MiB belong to the kernel; user modules start at 0x08804000)
// Bits 29-31 of an address select cached / uncached / kernel views of the same memory and are ignored.
#include <cstring>

#include "psprt/types.hpp"

namespace psprt {

constexpr u32 kRamBase = 0x08000000, kRamSize = 0x02000000;
constexpr u32 kVramBase = 0x04000000, kVramSize = 0x00200000;
constexpr u32 kScratchBase = 0x00010000, kScratchSize = 0x4000;

struct Thread;
struct Machine;

struct Cpu {
  u32 r[32] = {};
  u32 hi = 0, lo = 0;
  u32 fpr[32] = {};  // single-precision registers as bit patterns
  u32 fcr31 = 0;     // bit 23: condition flag; bits 0-1: rounding mode
  u8* ram = nullptr;
  u8* vram = nullptr;
  u8* scratch = nullptr;
  Machine* m = nullptr;
  Thread* thread = nullptr;
};

[[noreturn]] void bad_address(Cpu& c, u32 addr, bool write);

namespace detail {

template <typename T>
inline T load(const u8* p) {
  T v;
  std::memcpy(&v, p, sizeof v);
  return v;
}
template <typename T>
inline void store(u8* p, T v) {
  std::memcpy(p, &v, sizeof v);
}

// Host pointer for `len` bytes at the PSP address `a`, or nullptr when the range is not backed by memory.
inline u8* host(Cpu& c, u32 a, u32 len) {
  const u32 p = a & 0x3fffffffu;
  if (p >= kRamBase && p - kRamBase < kRamSize && len <= kRamSize - (p - kRamBase)) return c.ram + (p - kRamBase);
  if (p >= kVramBase && p - kVramBase < 0x00800000u) {
    const u32 off = (p - kVramBase) & (kVramSize - 1);
    return len <= kVramSize - off ? c.vram + off : nullptr;
  }
  if (p >= kScratchBase && p - kScratchBase < kScratchSize && len <= kScratchSize - (p - kScratchBase)) return c.scratch + (p - kScratchBase);
  return nullptr;
}

}  // namespace detail

inline u32 rd8(Cpu& c, u32 a) {
  const u8* p = detail::host(c, a, 1);
  if (__builtin_expect(!p, 0)) bad_address(c, a, false);
  return *p;
}
inline u32 rd16(Cpu& c, u32 a) {
  const u8* p = detail::host(c, a, 2);
  if (__builtin_expect(!p, 0)) bad_address(c, a, false);
  return detail::load<u16>(p);
}
inline u32 rd32(Cpu& c, u32 a) {
  const u8* p = detail::host(c, a, 4);
  if (__builtin_expect(!p, 0)) bad_address(c, a, false);
  return detail::load<u32>(p);
}
inline void wr8(Cpu& c, u32 a, u32 v) {
  u8* p = detail::host(c, a, 1);
  if (__builtin_expect(!p, 0)) bad_address(c, a, true);
  *p = static_cast<u8>(v);
}
inline void wr16(Cpu& c, u32 a, u32 v) {
  u8* p = detail::host(c, a, 2);
  if (__builtin_expect(!p, 0)) bad_address(c, a, true);
  detail::store<u16>(p, static_cast<u16>(v));
}
inline void wr32(Cpu& c, u32 a, u32 v) {
  u8* p = detail::host(c, a, 4);
  if (__builtin_expect(!p, 0)) bad_address(c, a, true);
  detail::store<u32>(p, v);
}

// Pointer for HLE code: `len` bytes at a guest address, or nullptr.
inline u8* guest_ptr(Cpu& c, u32 a, u32 len = 1) { return a ? detail::host(c, a, len) : nullptr; }

}  // namespace psprt
