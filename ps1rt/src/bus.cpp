// SPDX-License-Identifier: GPL-3.0-or-later
// Everything the CPU reaches that is not main RAM or the scratchpad: the hardware register window, the BIOS ROM, expansion regions.
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "ps1rt/machine.hpp"

namespace ps1rt {

namespace {
constexpr u32 kIoBase = 0x1f801000, kIoEnd = 0x1f803000;
constexpr u32 kRomBase = 0x1fc00000, kRomSize = 0x80000;

u32 mask_for(unsigned size) { return size >= 4 ? 0xffffffffu : (1u << (8 * size)) - 1; }
}  // namespace

u32 bus_read(Cpu& c, u32 addr, unsigned size) {
  Machine& m = c.m;
  const u32 p = addr & 0x1fffffffu;
  if (p >= kIoBase && p < kIoEnd) return m.io_read(p, size);
  if (p >= kRomBase && p < kRomBase + kRomSize) {
    u32 v = 0;
    std::memcpy(&v, m.rom.data() + (p - kRomBase), size);
    return v;
  }
  return 0;  // expansion 1, unmapped, cache control
}

void bus_write(Cpu& c, u32 addr, unsigned size, u32 value) {
  Machine& m = c.m;
  const u32 p = addr & 0x1fffffffu;
  if (p >= kIoBase && p < kIoEnd) m.io_write(p, size, value);
  // BIOS ROM, expansion, cache control (0xfffe0130): writes are ignored.
}

static const char* io_device_name(u32 a) {
  return a >= 0x1f801800 && a < 0x1f801804 ? "cdrom" : a >= 0x1f801810 && a < 0x1f801818 ? "gpu" : a >= 0x1f801c00 ? "spu" : a >= 0x1f801080 && a < 0x1f801100 ? "dma"
       : a >= 0x1f801040 && a < 0x1f801060 ? "sio" : a >= 0x1f801070 && a < 0x1f801080 ? "irq" : a >= 0x1f801100 && a < 0x1f801130 ? "timer" : a >= 0x1f801820 && a < 0x1f801828 ? "mdec" : "";
}
static bool io_traced(const char* device);

u32 Machine::io_read(u32 a, unsigned size) {
  static const bool any = std::getenv("PS1RT_TRACE_IO") != nullptr;
  if (any) {
    const char* dev = io_device_name(a);
    if (*dev && io_traced(dev)) {
      const u32 v = io_read_untraced(a, size);
      std::fprintf(stderr, "[io] %-5s r%u %08x -> %08x  (cycle %llu)\n", dev, size, a, v, static_cast<unsigned long long>(cpu.cycles));
      return v;
    }
  }
  return io_read_untraced(a, size);
}

u32 Machine::io_read_untraced(u32 a, unsigned size) {
  if (a < 0x1f801040) {  // memory control 1: stored by the game, read back as written
    u32 v = 0;
    std::memcpy(&v, io_regs_ + (a - kIoBase), size);
    return v;
  }
  if (a < 0x1f801060) return sio.read(a - 0x1f801040, size);
  if (a < 0x1f801070) {
    u32 v = 0;
    std::memcpy(&v, io_regs_ + (a - kIoBase), size);  // RAM_SIZE and friends
    return v;
  }
  if (a < 0x1f801080) {
    const u32 v = (a & ~3u) == 0x1f801070 ? i_stat : i_mask;
    return (v >> (8 * (a & 3))) & mask_for(size);
  }
  if (a < 0x1f801100) return dma.read(a - 0x1f801080, size);
  if (a < 0x1f801130) return timers.read(a - 0x1f801100, size);
  if (a >= 0x1f801800 && a < 0x1f801804) return cdrom.read(a - 0x1f801800, size);
  if (a >= 0x1f801810 && a < 0x1f801818) return gpu.read(a - 0x1f801810, size);
  if (a >= 0x1f801820 && a < 0x1f801828) return mdec.read(a - 0x1f801820, size);
  if (a >= 0x1f801c00 && a < 0x1f802000) return spu.read(a - 0x1f801c00, size);
  return 0;
}

// PS1RT_TRACE_IO=cdrom,gpu,spu,dma,sio,irq,timer,mdec prints the register accesses of those devices to stderr (a debugging aid).
static bool io_traced(const char* device) {
  static const char* env = std::getenv("PS1RT_TRACE_IO");
  return env && std::strstr(env, device);
}

void Machine::io_write(u32 a, unsigned size, u32 value) {
  static const bool any = std::getenv("PS1RT_TRACE_IO") != nullptr;
  if (any) {
    const char* dev = io_device_name(a);
    if (*dev && io_traced(dev)) std::fprintf(stderr, "[io] %-5s w%u %08x <- %08x  (cycle %llu)\n", dev, size, a, value, static_cast<unsigned long long>(cpu.cycles));
  }
  if (a < 0x1f801040) {
    std::memcpy(io_regs_ + (a - kIoBase), &value, size);
  } else if (a < 0x1f801060) {
    sio.write(a - 0x1f801040, size, value);
  } else if (a < 0x1f801070) {
    std::memcpy(io_regs_ + (a - kIoBase), &value, size);
  } else if (a < 0x1f801080) {
    // I_STAT: writing 0 to a bit acknowledges it; I_MASK: plain register. Sub-word writes act on their byte lanes.
    const unsigned shift = 8 * (a & 3);
    const u32 lane = mask_for(size) << shift, v = value << shift;
    if ((a & ~3u) == 0x1f801070) i_stat &= ~lane | v;
    else i_mask = (i_mask & ~lane) | (v & lane);
    i_mask &= 0x7ff;
  } else if (a < 0x1f801100) {
    dma.write(a - 0x1f801080, size, value);
  } else if (a < 0x1f801130) {
    timers.write(a - 0x1f801100, size, value);
  } else if (a >= 0x1f801800 && a < 0x1f801804) {
    cdrom.write(a - 0x1f801800, size, value);
  } else if (a >= 0x1f801810 && a < 0x1f801818) {
    gpu.write(a - 0x1f801810, size, value);
  } else if (a >= 0x1f801820 && a < 0x1f801828) {
    mdec.write(a - 0x1f801820, size, value);
  } else if (a >= 0x1f801c00 && a < 0x1f802000) {
    spu.write(a - 0x1f801c00, size, value);
  }
}

}  // namespace ps1rt
