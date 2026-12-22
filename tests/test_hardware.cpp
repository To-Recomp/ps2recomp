// SPDX-License-Identifier: GPL-3.0-or-later
// Tests of EE hardware registers the integrator answers itself (EeHardware), with hand-written values.
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "ps2rt/gif.hpp"
#include "ps2rt/gs.hpp"
#include "ps2rt/hardware.hpp"
#include "ps2rt/iop.hpp"
#include "ps2rt/kernel.hpp"
#include "ps2rt/runtime.hpp"
#include "ps2rt/vif.hpp"

using namespace ps2rt;

static int g_failures = 0;
#define CHECK_EQ(a, b)                                                                                                       \
  do {                                                                                                                       \
    unsigned long long a_ = static_cast<unsigned long long>(a), b_ = static_cast<unsigned long long>(b);                     \
    if (a_ != b_) {                                                                                                          \
      std::fprintf(stderr, "%s:%d: %s == %s failed: 0x%llx vs 0x%llx\n", __FILE__, __LINE__, #a, #b, a_, b_);               \
      ++g_failures;                                                                                                          \
    }                                                                                                                        \
  } while (0)

namespace {

s32 sys(Cpu& c, int nr, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0) {
  c.r[3].d[0] = static_cast<u64>(static_cast<s64>(nr));
  c.r[4].d[0] = a0;
  c.r[5].d[0] = a1;
  c.r[6].d[0] = a2;
  c.r[7].d[0] = a3;
  do_syscall(c, 0);
  return static_cast<s32>(c.r[2].d[0]);
}

constexpr u32 kGifMode = 0x10003010, kGifStat = 0x10003020, kVif1Fifo = 0x10005000;

// Sony's graphics library masks PATH3 by writing the VIF1 code MSKPATH3 (cmd 0x06, immediate bit 15) to the VIF1 FIFO and then waits
// until GIF_STAT.M3P (bit 1) says the mask is in force; GIF_MODE.M3R (bit 0) and .IMT (bit 2) read back in GIF_STAT bits 0 and 2.
void test_gif_stat() {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  Gs gs;
  Gif gif(gs);
  Vif1 vif1(mem, gif);
  EeHardware hw(mem, kernel, iop, gs, gif, vif1);
  mem.hardware = &hw;
  auto vif_code = [&](u32 code) {
    Reg128 q;
    std::memset(q.b, 0, 16);
    std::memcpy(q.b, &code, 4);  // the other three words are NOP codes
    hw.write128(kVif1Fifo, q);
  };
  CHECK_EQ(hw.read(kGifStat, 4), 0);
  vif_code(0x06008000);  // MSKPATH3, masked
  CHECK_EQ(hw.read(kGifStat, 4), 2);
  hw.write(kGifMode, 4, 5);  // M3R and IMT
  CHECK_EQ(hw.read(kGifStat, 4), 7);
  vif_code(0x06000000);  // MSKPATH3, unmasked
  CHECK_EQ(hw.read(kGifStat, 4), 5);
  hw.write(kGifMode, 4, 0);
  CHECK_EQ(hw.read(kGifStat, 4), 0);
}

// A channel 2 transfer in flight keeps quadwords in the GIF FIFO (GIF_STAT.FQC, at most 16) until it completes; Sony's graphics library
// starts PATH3 in intermittent mode and spins until FQC is not zero.
void test_gif_stat_fqc() {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  Gs gs;
  Gif gif(gs);
  Vif1 vif1(mem, gif);
  EeHardware hw(mem, kernel, iop, gs, gif, vif1);
  mem.hardware = &hw;
  static s32 main_id;
  FuncEntry fns[] = {{0x100200, [](Cpu& c) { sys(c, -52, static_cast<u32>(main_id)); }}};
  register_functions(fns, 1);
  kernel.run([&](Cpu& c) {
    main_id = sys(c, 47);
    auto start = [&](u32 qwc) {  // zero quadwords are GIF tags with NLOOP 0: they carry no data
      hw.write(0x1000A010, 4, 0x180000);
      hw.write(0x1000A020, 4, qwc);
      hw.write(0x1000A000, 4, 0x101);
    };
    start(4);
    CHECK_EQ(hw.read(kGifStat, 4) >> 24, 4);
    start(100);  // another one behind it: the FIFO holds 16
    CHECK_EQ(hw.read(kGifStat, 4) >> 24, 16);
    sys(c, 24, 200, 0x100200, 0);
    sys(c, 50);
    CHECK_EQ(hw.read(kGifStat, 4) >> 24, 0);
  });
}

// A program that polls a device register for a completion must reach the kernel (which finishes the device's work) within a few
// polls: each read of a device register spends 64 of the 4096 backward branches the running thread has before it yields, and a read
// of RAM spends none.
void test_device_poll_spends_budget() {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  Gs gs;
  Gif gif(gs);
  Vif1 vif1(mem, gif);
  EeHardware hw(mem, kernel, iop, gs, gif, vif1);
  mem.hardware = &hw;
  int budget = 4096;
  running_budget = &budget;
  (void)mem.rd<u32>(0x10003020);  // GIF_STAT
  CHECK_EQ(budget, 4096 - 64);
  (void)mem.rd<u32>(0x10003020);
  CHECK_EQ(budget, 4096 - 128);
  (void)mem.rd<u32>(0x00100000);  // RAM
  CHECK_EQ(budget, 4096 - 128);
  running_budget = nullptr;
}

}  // namespace

int main() {
  test_device_poll_spends_budget();
  test_gif_stat();
  test_gif_stat_fqc();
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("ps2rt_hardware_tests: all passed");
  return 0;
}
