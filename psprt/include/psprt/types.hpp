// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

#if defined(_MSC_VER) && !defined(__clang__)
#include <intrin.h>
#include <stdlib.h>
#define PSPRT_LIKELY(x) (x)
#define PSPRT_UNLIKELY(x) (x)
#else
#define PSPRT_LIKELY(x) __builtin_expect(!!(x), 1)
#define PSPRT_UNLIKELY(x) __builtin_expect(!!(x), 0)
#endif

#if defined(_MSC_VER) && !defined(__clang__)
#define PSPRT_FORCE_INLINE __forceinline
#else
#define PSPRT_FORCE_INLINE inline __attribute__((always_inline))
#endif

namespace psprt {

using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using s8 = std::int8_t;
using s16 = std::int16_t;
using s32 = std::int32_t;
using s64 = std::int64_t;

// Count of leading zero bits of a non-zero word, and byte swap: portable spellings of the GCC builtins.
inline u32 clz_nonzero(u32 a) {
#if defined(_MSC_VER) && !defined(__clang__)
  unsigned long i;
  _BitScanReverse(&i, a);
  return 31u - static_cast<u32>(i);
#else
  return static_cast<u32>(__builtin_clz(a));
#endif
}
inline u32 bswap32(u32 a) {
#if defined(_MSC_VER) && !defined(__clang__)
  return _byteswap_ulong(a);
#else
  return __builtin_bswap32(a);
#endif
}

}  // namespace psprt
