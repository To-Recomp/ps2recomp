// SPDX-License-Identifier: GPL-3.0-or-later
// Tests of EE hardware registers the integrator answers itself (EeHardware), with hand-written values.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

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

// A scratchpad transfer is over when its data has moved (the copy is synchronous), not at the next timer tick and not when the GS has
// drawn what the GIF holds: a movie player polls channel 9's STR bit for every block it moves, and a completion that needed the
// kernel's next device tick (one per 4096 backward branches) halved its speed.
void test_spr_dma_does_not_wait_for_gs() {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  Gs gs;
  Gif gif(gs, true);
  Vif1 vif1(mem, gif);
  EeHardware hw(mem, kernel, iop, gs, gif, vif1);
  mem.hardware = &hw;
  kernel.run([&](Cpu&) {
    // a 1024x1024 RGBA32 upload keeps the GS busy for a while after the producer is done
    const auto put = [&](std::vector<std::uint64_t>& v, std::uint64_t lo, std::uint64_t hi) { v.push_back(lo); v.push_back(hi); };
    std::vector<std::uint64_t> q;
    put(q, 4 | (1ull << 15) | (1ull << 60), 0xE);  // NLOOP 4, EOP, PACKED, NREG 1, REGS A+D
    put(q, 16ull << 48, 0x50);
    put(q, 0, 0x51);
    put(q, 1024ull | (1024ull << 32), 0x52);
    put(q, 0, 0x53);
    for (int i = 0; i < 8; ++i) {
      put(q, 32767 | (1ull << 15) | (2ull << 58), 0);  // IMAGE
      q.resize(q.size() + 32767 * 2, 0x00112233445566ull);
    }
    gif.submit(3, reinterpret_cast<const std::uint8_t*>(q.data()), q.size() / 2);
    hw.write(0x1000D480, 4, 0);       // SADR
    hw.write(0x1000D410, 4, 0x100000);  // MADR
    hw.write(0x1000D420, 4, 4);       // QWC
    hw.write(0x1000D400, 4, 0x101);   // from memory, STR
    CHECK_EQ(hw.read(0x1000D400, 4) & 0x100, 0);  // at once, with the GS still busy
    CHECK_EQ(hw.read(0x1000E010, 4) & 0x200, 0x200);  // D_STAT.CIS9
  });
}

// PATH3 behind a mask: what channel 2 sends while MSKPATH3 or GIF_MODE.M3R holds PATH3 back reaches the GS only when the program lifts
// the mask, one GIF packet per lifting for MSKPATH3 (the program lifts and raises it again around a FLUSHE), all of it for M3R. Tales of
// the Abyss uploads each atlas of its title room that way, between the draws that use the atlas before it (the later atlases overwrite
// the earlier ones' pages): all at once, the draws sample the wrong texels.
void test_path3_mask(bool async) {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  Gs gs;
  Gif gif(gs, async);
  Vif1 vif1(mem, gif);
  if (async) CHECK_EQ(vif1.enable_async(gif), true);
  EeHardware hw(mem, kernel, iop, gs, gif, vif1);
  mem.hardware = &hw;
  auto vif_code = [&](u32 code) {
    Reg128 q;
    std::memset(q.b, 0, 16);
    std::memcpy(q.b, &code, 4);
    hw.write128(kVif1Fifo, q);
  };
  // Two packets of one A+D write each: GS register 0x62 (LABEL) with the identifier 0x11 and 0x22.
  auto packet = [&](u32 at, u32 id) {
    const std::uint64_t tag[2] = {1ull | (1ull << 15) | (1ull << 60), 0xE};
    const std::uint64_t data[2] = {0xFFFFull << 32 | id, 0x62};
    std::memcpy(mem.wptr(at, 16, "test"), tag, 16);
    std::memcpy(mem.wptr(at + 16, 16, "test"), data, 16);
  };
  packet(0x180000, 0x11);
  packet(0x180020, 0x22);
  auto label = [&] {
    gif.flush();
    if (async) vif1.sync();  // the GS events the VU1 thread found are applied from here
    return static_cast<u32>((gs.priv_read(0x1080) >> 32) & 0xFFFF);  // SIGLBLID: LBLID is the high half
  };
  static s32 main_id;
  FuncEntry fns[] = {{0x100200, [](Cpu& c) { sys(c, -52, static_cast<u32>(main_id)); }}};
  register_functions(fns, 1);
  kernel.run([&](Cpu& c) {
    main_id = sys(c, 47);
    auto send = [&] {
      hw.write(0x1000A010, 4, 0x180000);
      hw.write(0x1000A020, 4, 4);
      hw.write(0x1000A000, 4, 0x101);
    };
    vif_code(0x06008000);  // MSKPATH3, masked
    send();
    CHECK_EQ(label(), 0);
    CHECK_EQ(gif.path3_held(), true);
    vif_code(0x06000000);  // lifted: the first packet goes, the second waits for the next time
    CHECK_EQ(label(), 0x11);
    CHECK_EQ(gif.path3_held(), true);
    vif_code(0x06008000);
    vif_code(0x06000000);
    CHECK_EQ(label(), 0x22);
    CHECK_EQ(gif.path3_held(), false);
    hw.write(kGifMode, 4, 1);  // M3R
    send();
    CHECK_EQ(label(), 0x22);
    CHECK_EQ(gif.path3_held(), true);
    hw.write(kGifMode, 4, 0);  // lifted for good: both go, the second last
    CHECK_EQ(label(), 0x22);
    CHECK_EQ(gif.path3_held(), false);
    // Not masked: nothing is held, the data goes at once.
    packet(0x180000, 0x33);
    send();
    CHECK_EQ(label(), 0x22);  // the second packet of the transfer is 0x22 again
    CHECK_EQ(gif.path3_held(), false);
    sys(c, 24, 200, 0x100200, 0);
    sys(c, 50);
  });
}

// A compare match whose time has passed before the program touches the timer is not lost when the program re-bases the counter: Tales of
// the Abyss' timer 0 handler sets COMPARE = COUNT + 4 (HBLANK clock) and then writes MODE to clear EQUF, and a handler that is late (the host
// descheduled the thread) writes after the match. The match keeps its interrupt; without it the compare would only match again one
// turn of the 16-bit counter later (4.2 s with the HBLANK clock) and the program's 4 ms tick stopped that long.
void test_timer_compare_survives_mode_write() {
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
  FuncEntry fns[] = {{0x100210, [](Cpu& c) { sys(c, -52, static_cast<u32>(main_id)); }}};
  register_functions(fns, 1);
  kernel.run([&](Cpu& c) {
    main_id = sys(c, 47);
    constexpr u32 kT0Mode = 0x10000010, kT0Comp = 0x10000020;
    hw.write(kT0Comp, 4, 4);   // 4 HBLANK clocks, 255 us
    hw.write(kT0Mode, 4, 0x183);  // CUE, compare interrupt, HBLANK clock
    clock.advance(1000000);    // 1 ms with no device tick: the match has passed
    hw.write(kT0Mode, 4, 0x183 | 0x400);  // clears EQUF; the counter is re-based at 15
    sys(c, 24, 200, 0x100210, 0);
    sys(c, 50);  // the kernel's devices run while the thread sleeps
    CHECK_EQ((kernel.intc_stat() >> 9) & 1, 1);
  });
}

// The same for a read: looking at the counter must not consume a match whose interrupt is enabled.
void test_timer_compare_survives_count_read() {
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
  FuncEntry fns[] = {{0x100220, [](Cpu& c) { sys(c, -52, static_cast<u32>(main_id)); }}};
  register_functions(fns, 1);
  kernel.run([&](Cpu& c) {
    main_id = sys(c, 47);
    constexpr u32 kT0Count = 0x10000000, kT0Mode = 0x10000010, kT0Comp = 0x10000020;
    hw.write(kT0Comp, 4, 0x4000);  // one match, far from the next turn of the counter
    hw.write(kT0Mode, 4, 0x183);
    clock.advance(1100000000);  // 0x4000 HBLANK clocks are 1.04 s: the match has passed with no device tick in between
    (void)hw.read(kT0Count, 4);
    sys(c, 24, 200, 0x100220, 0);
    sys(c, 50);
    CHECK_EQ((kernel.intc_stat() >> 9) & 1, 1);
  });
}

// A DMA channel's interrupt is its D_STAT status bit together with its mask: the completion of an earlier transfer that came while the
// channel was masked is gone once the program writes its status bit back, and enabling the channel afterwards does not fire the handler.
// Tales of Destiny 2's colour-conversion code does exactly this (acknowledge, then enable) and counted the stale completion as one of its
// own chunks, so the second half of every frame stayed unconverted.
void test_acknowledged_dma_completion_does_not_fire_later() {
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
  static int runs;
  runs = 0;
  FuncEntry fns[] = {{0x100220, [](Cpu& c) { sys(c, -52, static_cast<u32>(main_id)); }}, {0x100240, [](Cpu&) { ++runs; }}};
  register_functions(fns, 2);
  kernel.run([&](Cpu& c) {
    main_id = sys(c, 47);
    auto delay = [&] {
      sys(c, 24, 200, 0x100220, 0);
      sys(c, 50);
    };
    const s32 id = sys(c, 18, 3, 0x100240, 0, 0);  // AddDmacHandler(cause 3, func)
    sys(c, 92, 3, static_cast<u32>(id));            // EnableDmacHandler
    kernel.raise_dmac(3);                           // a completion while DMAC channel 3 is masked
    delay();
    hw.write(0x1000E010, 4, 8);                     // status bit 3 written back
    sys(c, 22, 3);                                  // EnableDmac(3)
    delay();
    CHECK_EQ(runs, 0);
    kernel.raise_dmac(3);                           // a completion that comes after the enable still runs it
    delay();
    CHECK_EQ(runs, 1);
  });
}

}  // namespace

int main() {
  test_device_poll_spends_budget();
  test_gif_stat();
  test_gif_stat_fqc();
  test_path3_mask(false);
  test_path3_mask(true);
  test_spr_dma_does_not_wait_for_gs();
  test_timer_compare_survives_mode_write();
  test_timer_compare_survives_count_read();
  test_acknowledged_dma_completion_does_not_fire_later();
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("ps2rt_hardware_tests: all passed");
  return 0;
}
