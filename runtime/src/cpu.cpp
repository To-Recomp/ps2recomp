// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/cpu.hpp"
#include "ps2rt/runtime.hpp"

#include <cstdio>

namespace ps2rt {

static std::string hex(u32 v) {
  char b[16];
  std::snprintf(b, sizeof b, "%08x", v);
  return b;
}

Reg128 Hardware::read128(u32 addr) {
  Reg128 v;
  v.d[0] = read(addr, 8);
  v.d[1] = read(addr + 8, 8);
  return v;
}

void Hardware::write128(u32 addr, const Reg128& v) {
  write(addr, 8, v.d[0]);
  write(addr + 8, 8, v.d[1]);
}

u64 Hardware::read(u32 addr, unsigned bytes) {
  throw Fault("read of " + std::to_string(bytes) + " bytes from unmapped address 0x" + hex(addr));
}
void Hardware::write(u32 addr, unsigned bytes, u64) {
  throw Fault("write of " + std::to_string(bytes) + " bytes to unmapped address 0x" + hex(addr));
}

Memory::Memory() : ram_(kRamSize, 0) {
  std::memset(scratch_, 0, sizeof scratch_);
  std::memset(vu0_data_, 0, sizeof vu0_data_);
}

// 0x30000000..0x31FFFFFF is RAM again, uncached and accelerated: the game writes its display lists through it.
static bool is_accelerated_ram(u32 addr) { return (addr & 0xFE000000u) == 0x30000000u; }

static bool in_vu0_data(u32 addr, unsigned bytes) {
  const u32 p = addr & 0x1FFFFFFFu;
  return p >= 0x11004000u && p + bytes <= 0x11005000u;
}

u64 Memory::slow_read(u32 addr, unsigned bytes) {
  if (is_accelerated_ram(addr)) {
    u64 v = 0;
    std::memcpy(&v, ram_.data() + (addr & 0x01FFFFFFu), bytes);
    return v;
  }
  if (in_vu0_data(addr, bytes)) {
    u64 v = 0;
    std::memcpy(&v, vu0_data_ + (addr & 0xFFF), bytes);
    return v;
  }
  if ((addr & 0xFFFFC000u) == 0x70000000u && (addr & (kScratchSize - 1)) + bytes <= kScratchSize) {
    u64 v = 0;
    std::memcpy(&v, scratch_ + (addr & (kScratchSize - 1)), bytes);
    return v;
  }
  if (!hardware) {
    if (strict) throw Fault("read from unmapped address 0x" + hex(addr));
    ++unmapped_reads;
    last_unmapped = addr;
    return 0;
  }
  if (running_budget) *running_budget -= 64;  // a device poll: let the kernel finish the device's work soon
  return hardware->read(addr & 0x1FFFFFFFu, bytes);
}

void Memory::slow_write(u32 addr, unsigned bytes, u64 value) {
  if (is_accelerated_ram(addr)) {
    std::memcpy(ram_.data() + (addr & 0x01FFFFFFu), &value, bytes);
    return;
  }
  if (in_vu0_data(addr, bytes)) {
    std::memcpy(vu0_data_ + (addr & 0xFFF), &value, bytes);
    return;
  }
  if ((addr & 0xFFFFC000u) == 0x70000000u && (addr & (kScratchSize - 1)) + bytes <= kScratchSize) {
    std::memcpy(scratch_ + (addr & (kScratchSize - 1)), &value, bytes);
    return;
  }
  if (!hardware) {
    if (strict) throw Fault("write to unmapped address 0x" + hex(addr));
    ++unmapped_writes;
    last_unmapped = addr;
    return;
  }
  hardware->write(addr & 0x1FFFFFFFu, bytes, value);
}

Reg128 Memory::rd128(u32 addr) {
  addr &= ~15u;
  if (is_accelerated_ram(addr)) addr &= 0x01FFFFFFu;
  const u32 p = addr & 0x1FFFFFFFu;
  Reg128 v;
  if (p <= kRamSize - 16) {
    std::memcpy(&v, ram_.data() + p, 16);
  } else if ((addr & 0xFFFFC000u) == 0x70000000u) {
    std::memcpy(&v, scratch_ + (addr & (kScratchSize - 1)), 16);
  } else if (in_vu0_data(addr, 16)) {
    std::memcpy(&v, vu0_data_ + (addr & 0xFFF), 16);
  } else {
    if (!hardware) {
      if (strict) throw Fault("read from unmapped address 0x" + hex(addr));
      ++unmapped_reads;
      last_unmapped = addr;
      std::memset(&v, 0, sizeof v);
      return v;
    }
    v = hardware->read128(p);
  }
  return v;
}

void Memory::wr128(u32 addr, const Reg128& v) {
  addr &= ~15u;
#ifdef PS2RT_STORE_WATCH
  if (watch_hi) note_write(addr, 16, v.d[0], "store128");
#endif
  if (is_accelerated_ram(addr)) addr &= 0x01FFFFFFu;
  const u32 p = addr & 0x1FFFFFFFu;
  if (p <= kRamSize - 16) {
    std::memcpy(ram_.data() + p, &v, 16);
  } else if ((addr & 0xFFFFC000u) == 0x70000000u) {
    std::memcpy(scratch_ + (addr & (kScratchSize - 1)), &v, 16);
  } else if (in_vu0_data(addr, 16)) {
    std::memcpy(vu0_data_ + (addr & 0xFFF), &v, 16);
  } else {
    if (!hardware) {
      if (strict) throw Fault("write to unmapped address 0x" + hex(addr));
      ++unmapped_writes;
      last_unmapped = addr;
      return;
    }
    hardware->write128(p, v);
  }
}

u8* Memory::ptr(u32 addr, std::size_t len) {
  if (is_accelerated_ram(addr)) addr &= 0x01FFFFFFu;
  const u32 p = addr & 0x1FFFFFFFu;
  if (len <= kRamSize && p <= kRamSize - len) return ram_.data() + p;
  if ((addr & 0xFFFFC000u) == 0x70000000u && len <= kScratchSize && (addr & (kScratchSize - 1)) <= kScratchSize - len) {
    return scratch_ + (addr & (kScratchSize - 1));
  }
  if (in_vu0_data(addr, 0) && len <= 4096 && (addr & 0xFFF) <= 4096 - len) return vu0_data_ + (addr & 0xFFF);
  throw Fault("range of " + std::to_string(len) + " bytes at 0x" + hex(addr) + " is not plain memory");
}

Vu0::Vu0() {
  std::memset(vf, 0, sizeof vf);
  std::memset(vi, 0, sizeof vi);
  std::memset(acc, 0, sizeof acc);
  vf[0].f[3] = 1.0f;  // vf0 is (0, 0, 0, 1)
}

Cpu::Cpu() {
  std::memset(r, 0, sizeof r);
  std::memset(&hi, 0, sizeof hi);
  std::memset(&lo, 0, sizeof lo);
  std::memset(f, 0, sizeof f);
  cop0[15] = 0x2E20;  // PRId of the Emotion Engine
}

}  // namespace ps2rt
