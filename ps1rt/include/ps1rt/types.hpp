// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cstdint>

namespace ps1rt {
using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using s8 = std::int8_t;
using s16 = std::int16_t;
using s32 = std::int32_t;
using s64 = std::int64_t;

constexpr u32 kCpuHz = 33868800;        // R3000A clock
constexpr u32 kCyclesPerFrame60 = 564480;  // 33868800 / 60 (NTSC); the GPU owns exact video timing
}  // namespace ps1rt
