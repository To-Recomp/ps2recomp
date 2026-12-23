// SPDX-License-Identifier: GPL-3.0-or-later
// Emotion Engine state seen by recompiled code: 128-bit registers, the memory map, the FPU and the VU0 macro unit.
// The host is assumed little endian, like the EE.
#pragma once

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace ps2rt {

using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using s8 = std::int8_t;
using s16 = std::int16_t;
using s32 = std::int32_t;
using s64 = std::int64_t;

union alignas(16) Reg128 {
  u64 d[2];
  s64 sd[2];
  u32 w[4];
  s32 sw[4];
  u16 h[8];
  s16 sh[8];
  u8 b[16];
  s8 sb[16];
  float f[4];
};
static_assert(sizeof(Reg128) == 16);

// Raised for an access to unmapped memory and for an instruction the runtime cannot run (a trap, `break` outside the
// kernel's hands, an unimplemented opcode). Recompiled code never catches it.
class Fault : public std::runtime_error {
public:
  explicit Fault(const std::string& what) : std::runtime_error(what) {}
};

// Devices behind the memory map: everything outside main RAM and the scratchpad (0x10000000 hardware registers, the GS
// at 0x12000000, the IOP-visible windows ...). The default implementation faults.
class Hardware {
public:
  virtual ~Hardware() = default;
  virtual u64 read(u32 addr, unsigned bytes);
  virtual void write(u32 addr, unsigned bytes, u64 value);
  // Quadword accesses (lq/sq): FIFOs such as the GIF's take them whole. The default is two 64-bit accesses.
  virtual Reg128 read128(u32 addr);
  virtual void write128(u32 addr, const Reg128& value);
};

class Memory {
public:
  static constexpr u32 kRamSize = 32u << 20;
  static constexpr u32 kScratchSize = 16u << 10;

  Memory();
  Hardware* hardware = nullptr;  // not owned
  // Without a Hardware object, an access outside RAM, scratchpad and VU0 memory returns zero or is dropped and is counted, as
  // on the real bus where nothing answers; with `strict` set it faults instead (tests, debugging).
  bool strict = false;
  u64 unmapped_reads = 0, unmapped_writes = 0;
  u32 last_unmapped = 0;

  // `addr` is a virtual address: KSEG0/KSEG1 (0x80000000, 0xA0000000) alias physical memory, 0x70000000 is the scratchpad.
  template <class T>
  T rd(u32 addr) {
    const u32 p = addr & 0x1FFFFFFFu;
    if (p <= kRamSize - sizeof(T)) {
      T v;
      std::memcpy(&v, ram_.data() + p, sizeof(T));
      return v;
    }
    return static_cast<T>(slow_read(addr, sizeof(T)));
  }
  template <class T>
  void wr(u32 addr, T v) {
#ifdef PS2RT_STORE_WATCH
    if (watch_hi) note_write(addr, sizeof(T), static_cast<u64>(v), "store");
#endif
    const u32 p = addr & 0x1FFFFFFFu;
    if (p <= kRamSize - sizeof(T)) {
      std::memcpy(ram_.data() + p, &v, sizeof(T));
      return;
    }
    slow_write(addr, sizeof(T), static_cast<u64>(v));
  }
  // The low four address bits are ignored, like lq/sq. RAM is the inline path; everything else is rd128_slow/wr128_slow.
  Reg128 rd128(u32 addr) {
    addr &= ~15u;
    const u32 p = addr & 0x1FFFFFFFu;
    if (p <= kRamSize - 16) {
      Reg128 v;
      std::memcpy(&v, ram_.data() + p, 16);
      return v;
    }
    return rd128_slow(addr);
  }
  void wr128(u32 addr, const Reg128& v) {
    addr &= ~15u;
#ifdef PS2RT_STORE_WATCH
    if (watch_hi) note_write(addr, 16, v.d[0], "store128");
#endif
    const u32 p = addr & 0x1FFFFFFFu;
    if (p <= kRamSize - 16) {
      std::memcpy(ram_.data() + p, &v, 16);
      return;
    }
    wr128_slow(addr, v);
  }

  // Store watch, a debugging aid: writes to the physical range [watch_lo, watch_hi) are reported to `watch_fn` (value 0 for bulk
  // writes). Bulk writers (DMA, disc and IOP transfers) report through wptr()/note_write(); stores of the program are reported only
  // when the runtime is built with PS2RT_STORE_WATCH, which costs a compare per store.
  u32 watch_lo = 0, watch_hi = 0;
  void (*watch_fn)(void* user, u32 addr, std::size_t bytes, u64 value, const char* by) = nullptr;
  void* watch_user = nullptr;
  void note_write(u32 addr, std::size_t bytes, u64 value, const char* by) {
    const u32 p = addr & 0x1FFFFFFFu;
    if (watch_hi && watch_fn && p < watch_hi && p + bytes > watch_lo) watch_fn(watch_user, addr, bytes, value, by);
  }
  // ptr() for a range that is about to be written by `by` (a DMA channel, a transfer from the IOP).
  u8* wptr(u32 addr, std::size_t len, const char* by) {
    if (watch_hi) note_write(addr, len, 0, by);
    return ptr(addr, len);
  }

  // Host pointer to `len` bytes of RAM or scratchpad at `addr` (a bulk access for the kernel and DMA); throws Fault when
  // the range leaves them.
  u8* ptr(u32 addr, std::size_t len);

  u8* ram() { return ram_.data(); }
  // VU0 data memory (4 KiB). The EE sees it at 0x11004000; macro-mode vlqi/vsqi/vilwr/viswr address it by quadword.
  u8* vu0_data() { return vu0_data_; }

private:
  u64 slow_read(u32 addr, unsigned bytes);
  void slow_write(u32 addr, unsigned bytes, u64 value);
  Reg128 rd128_slow(u32 addr);
  void wr128_slow(u32 addr, const Reg128& v);
  std::vector<u8> ram_;
  u8 scratch_[kScratchSize];
  u8 vu0_data_[4096];
};

// COP0 Count: the EE cycle counter (294.912 MHz) derived from the guest clock (the kernel's; the host's before one runs).
struct Cpu;
u32 guest_count(Cpu& c);

// VU0 in macro mode: 32 vector registers, 16 integer registers, the accumulator and the control registers.
struct Vu0 {
  Reg128 vf[32];
  u16 vi[16];
  float acc[4];
  float q = 0, p = 0, i = 0;
  u32 r = 0x3F800000;  // the random-number register
  u32 mac = 0, status = 0, clip = 0;
  u32 cmsar0 = 0, fbrst = 0;
  u32 sticky = 0;      // status sticky bits, kept apart from the per-instruction ones
  Vu0();
};

struct Cpu {
  Reg128 r[32];
  Reg128 hi, lo;  // pipeline 0 is d[0], pipeline 1 (the *1 instructions) is d[1]
  u32 sa = 0;
  float f[32];
  float acc = 0;
  u32 fcr31 = 0;
  u32 cop0[32] = {};
  Vu0 vu;
  Memory* mem = nullptr;
  void* user = nullptr;  // the kernel
  u32 pc_hint = 0;       // address of the instruction being run, for fault messages (set by traps only)
  int budget = 4096;     // backward branches and calls left before recompiled code yields to the kernel (see poll())

  Cpu();
  s64 gpr(unsigned i) const { return r[i].sd[0]; }
  u32 gpr32(unsigned i) const { return r[i].w[0]; }
};

}  // namespace ps2rt
