// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps1rt/watch.hpp"

#include <cstring>

#include "ps1rt/cpu.hpp"

namespace ps1rt {

Watch* g_watch = nullptr;

namespace {
constexpr u32 kRamMask = 0x1fffffu;
bool in_ram(u32 a) { return (a & 0x1fffffffu) < 0x800000u; }
u32 bytes_at(const Cpu& c, u32 ram_off, u32 size) {
  u32 v = 0;
  std::memcpy(&v, c.ram + (ram_off & kRamMask), size > 4 ? 4 : size);  // little endian host
  return v;
}
}  // namespace

void Watch::add(u32 addr, u32 len, bool reads, bool writes, bool changes_only) {
  const u32 lo = addr & kRamMask;
  ranges_.push_back({lo, lo + (len ? len : 1), reads, writes, changes_only});
}

void Watch::read(Cpu& c, u32 addr, u32 size) {
  if (!enabled || !on_hit || !in_ram(addr)) return;
  const u32 lo = addr & kRamMask, hi = lo + size;
  for (const Range& r : ranges_) {
    if (!r.reads || hi <= r.lo || lo >= r.hi) continue;
    on_hit(c, WatchHit{false, false, addr, size, 0, bytes_at(c, lo, size), pc, c.r[31], c.r[29]});
    return;  // one report per access, however many ranges it touches
  }
}

void Watch::write(Cpu& c, u32 addr, u32 size, u32 value) {
  if (!enabled || !on_hit || !in_ram(addr) || (c.cop0[12] & Cpu::kSrIsolateCache)) return;
  const u32 lo = addr & kRamMask, hi = lo + size;
  const u32 old = bytes_at(c, lo, size);
  const u32 mask = size >= 4 ? 0xffffffffu : (1u << (8 * size)) - 1;
  for (const Range& r : ranges_) {
    if (!r.writes || hi <= r.lo || lo >= r.hi) continue;
    if (r.changes_only && old == (value & mask)) continue;
    on_hit(c, WatchHit{true, false, addr, size, old, value & mask, pc, c.r[31], c.r[29]});
    return;
  }
}

void Watch::external_write(Cpu& c, u32 addr, u32 len) {
  if (!enabled || !on_hit) return;
  const u32 lo = addr & kRamMask, hi = lo + len;
  for (const Range& r : ranges_) {
    if (!r.writes || hi <= r.lo || lo >= r.hi) continue;
    const u32 from = lo > r.lo ? lo : r.lo, to = hi < r.hi ? hi : r.hi;
    on_hit(c, WatchHit{true, true, 0x80000000u | from, to - from, 0, bytes_at(c, from, to - from), 0, c.r[31], c.r[29]});
    return;
  }
}

}  // namespace ps1rt
