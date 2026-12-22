// SPDX-License-Identifier: GPL-3.0-or-later
// The IOP's processor and the hardware around it: an R3000A interpreter (MIPS I, the IOP's COP0, no GTE) and the bus it sees --
// 2 MB of RAM, the scratchpad, the interrupt controller, the root counters, the DMA channels (the SPU2 ones move data to and from
// the SPU2 chip) and the SPU2's register window. The IOP kernel the program's own IRX modules run on lives in iop_runtime.hpp.
//
// Time model: one instruction takes one clock of the 36.864 MHz IOP clock (the real chip runs at 33.8688 MHz in PS1 mode and
// 36.864 MHz in PS2 mode with cache hits, multiply/divide latencies and bus waits on top; those costs are not modelled). The
// root counters and the DMA channels run on the same clock, so all of them stay consistent with each other.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "ps2rt/cpu.hpp"

namespace ps2rt {

constexpr u64 kIopClockHz = 36864000;
constexpr u32 kIopRamBytes = 2u << 20;

// Convert between the emulated IOP clock and nanoseconds (exact integer arithmetic).
inline u64 iop_cycles_from_ns(u64 ns) { return ns * 36864u / 1000000u; }
inline u64 iop_ns_from_cycles(u64 cycles) { return cycles * 1000000u / 36864u; }

// The SPU2 as the IOP bus sees it. The chip is implemented elsewhere (class Spu2, adapted in iopcpu_spu2.cpp); tests use a fake.
// `off` is relative to 0x1F900000.
class Spu2Port {
public:
  virtual ~Spu2Port() = default;
  virtual u16 read16(u32 off) = 0;
  virtual void write16(u32 off, u16 value) = 0;
  virtual void dma_write(int core, const u8* data, u32 bytes) = 0;  // RAM -> SPU2 memory of `core`
  virtual void dma_read(int core, u8* data, u32 bytes) = 0;         // SPU2 memory of `core` -> RAM
  // True while the core's AutoDMA input is enabled: the chip then consumes what its DMA delivers at the audio rate (48 kHz stereo).
  virtual bool autodma(int /*core*/) { return false; }
  virtual void set_irq_callback(std::function<void(int core, int reason)> cb) = 0;
  virtual void run(u64 ns) = 0;
  virtual std::string describe() const = 0;
};

// ---- the bus ------------------------------------------------------------------------------------------------------------

// IOP interrupt lines (bit numbers of I_STAT) the hardware raises itself.
enum IopIrq : unsigned { kIrqVblank = 0, kIrqDma = 3, kIrqRtc0 = 4, kIrqRtc1 = 5, kIrqRtc2 = 6, kIrqSpu = 9, kIrqEvblank = 11, kIrqRtc3 = 14, kIrqRtc4 = 15, kIrqRtc5 = 16 };

class IopBus {
public:
  IopBus(u8* ram, u32 ram_size);
  // The clock the counters and DMA transfers run on (the processor's cycle counter); must outlive the bus.
  void set_clock(const u64* cycles) { clock_ = cycles; }
  void set_spu2(Spu2Port* spu);
  Spu2Port* spu2() const { return spu2_; }

  // Virtual-address accesses of 1, 2 or 4 bytes (kuseg, kseg0 and kseg1 map to the same physical memory; the caller has checked
  // alignment). Unmapped reads return 0 and unmapped writes are dropped.
  u32 read(u32 vaddr, unsigned size);
  void write(u32 vaddr, unsigned size, u32 value);
  // Host pointer to `len` bytes of RAM at virtual address `vaddr` (any of the three mirrors); nullptr outside the RAM.
  u8* ram_at(u32 vaddr, u32 len) const {
    if (vaddr >= 0xC0000000u) return nullptr;  // kseg2 holds control registers, not memory
    const u32 pa = vaddr & 0x1FFFFFFFu;
    if (pa >= ram_size_ || len > ram_size_ - pa) return nullptr;
    return ram_ + pa;
  }

  // The interrupt line to the processor: (I_STAT & I_MASK) != 0 while I_CTRL bit 0 is set.
  bool irq() const { return irq_; }
  void raise(unsigned line);  // sets bit `line` (< 32) of I_STAT
  u32 istat() const { return istat_; }
  u32 imask() const { return imask_; }
  void set_imask(u32 v) {
    imask_ = v;
    update_irq();
  }
  void set_ictrl(u32 v) {
    ictrl_ = v & 1;
    update_irq();
  }
  void ack(u32 bits) {  // clears the I_STAT bits in `bits`
    istat_ &= ~bits;
    update_irq();
  }
  // DMA channels (0..13) whose completion interrupt is flagged in DICR/DICR2 and enabled there; the flags are cleared. The kernel
  // calls this when I_STAT bit 3 is up to find the handlers it has to run.
  u32 take_dma_flags();

  // Brings the counters and DMA channels up to date with clock `now` (raising interrupts as they fire), and tells when the next
  // thing happens (cycle count, ~0 for never).
  void advance(u64 now);
  u64 next_event() const;

  // Diagnostics: accesses to registers nobody implements are written to stderr (first few distinct addresses only).
  void set_log_unmapped(bool on) { log_unmapped_ = on; }
  const std::vector<std::pair<u32, bool>>& unmapped() const { return unmapped_; }

  u32 dma_madr(int ch) const { return ch >= 0 && ch < kDmaChannels ? dma_[ch].madr : 0; }

private:
  static constexpr int kDmaChannels = 14;
  struct Dma {
    u32 madr = 0, bcr = 0, chcr = 0, tadr = 0;
    u64 done_at = 0;  // cycle at which a started transfer completes
  };
  struct Timer {
    u32 count = 0, mode = 0, target = 0;
    u64 last = 0;      // cycle `count` is valid at
    u64 rem = 0;       // fractional ticks, in units of 1/den of a tick
    bool pend_reset = false;  // reset-on-target: the counter shows `target` for one tick, then restarts
    bool armed = true;        // one-shot interrupts fire once per mode write
  };

  u32 read_reg(u32 pa);              // aligned 32-bit register read
  void write_reg(u32 pa, u32 value);  // aligned 32-bit register write
  void update_irq() { irq_ = (ictrl_ & 1) && (istat_ & imask_) != 0; }
  void dma_start(int ch);
  void dma_finish(int ch);
  void dma_flag(int ch);
  u32 dicr_read(int bank) const;
  void settle(int i, u64 now);
  void rate(int i, u32& num, u64& den) const;
  u32 width_mask(int i) const { return i < 3 ? 0xFFFFu : 0xFFFFFFFFu; }
  u64 timer_next(int i) const;
  void note_unmapped(u32 pa, bool write);

  u8* ram_;
  u32 ram_size_;
  const u64* clock_ = nullptr;
  Spu2Port* spu2_ = nullptr;
  u8 scratch_[1024] = {};
  u32 membuf_[8] = {};   // 0xFFFE0130 and the like: kseg2 control registers
  u32 istat_ = 0, imask_ = 0, ictrl_ = 0;
  bool irq_ = false;
  Timer timers_[6];
  Dma dma_[kDmaChannels];
  u32 dpcr_ = 0x0BBBBBBB, dpcr2_ = 0xBBBBBBBB, dicr_ = 0, dicr2_ = 0, dmacen_ = 0, dmacinten_ = 0;
  u64 adma_tail_[2] = {};  // cycle at which the SPU2 core's AutoDMA input runs dry
  u32 dma_flags_ = 0;  // bit n: channel n has a flagged, enabled completion interrupt
  bool log_unmapped_ = false;
  std::vector<std::pair<u32, bool>> unmapped_;
};

// ---- the processor ------------------------------------------------------------------------------------------------------

class IopCpu {
public:
  // What the environment does with the things a bare R3000A would hand to an operating system.
  class Hooks {
  public:
    virtual ~Hooks() = default;
    // The trap instruction 0xFC000000 | index (opcode 63, reserved on the R3000A) is how the HLE kernel gets control: `pc` is the
    // address of the trap, nothing has been advanced.
    virtual void on_trap(IopCpu& cpu, u32 index) = 0;
    // An exception the processor would vector to 0x80000080: the hook may handle it (true) or let the processor take it (false).
    // `ipc` is the faulting instruction (the branch's address when `in_delay_slot`). For code 0 (interrupt) nothing has been
    // changed: returning true resumes exactly where the processor was.
    virtual bool on_exception(IopCpu& cpu, u32 code, u32 ipc, bool in_delay_slot) = 0;
  };

  // The complete architectural state a context switch has to keep.
  struct Context {
    u32 r[32];
    u32 pc, npc, hi, lo;
  };

  explicit IopCpu(IopBus& bus);
  void set_hooks(Hooks* h) { hooks_ = h; }
  void reset(u32 pc = 0xBFC00000u);

  // Executes up to `budget` instructions (fewer when stop() is called or the budget of a counter event ends the slice early is
  // never visible to the caller: the loop continues). Returns the number executed. Interrupts are taken between instructions.
  u64 run(u64 budget);
  void stop() { stop_ = true; }
  // Idles the clock forward (no instructions) so counters and DMA keep time while every thread sleeps.
  void skip_to(u64 cycle);

  void jump(u32 target) {
    pc = target;
    npc = target + 4;
    delay_next_ = false;
  }
  void discard_load() { ld_reg_ = 0; }  // forgets a load in flight (the caller keeps it in a Snapshot to give back later)
  void flush_load();  // lets a load still in flight land (before a context is saved)
  void save(Context& c) const;
  void load(const Context& c);  // also discards a pending load delay and branch state
  // The state at the instruction boundary including the load delay slot, for nested calls from an interrupt.
  struct Snapshot {
    Context ctx;
    u32 ld_reg, ld_val;
    bool delay_next;
  };
  Snapshot snapshot() const;
  void restore(const Snapshot& s);

  // Plain memory accessors for HLE code (no exceptions; unmapped addresses read 0).
  u32 load32(u32 addr) { return bus_.read(addr, 4); }
  u16 load16(u32 addr) { return static_cast<u16>(bus_.read(addr, 2)); }
  u8 load8(u32 addr) { return static_cast<u8>(bus_.read(addr, 1)); }
  void store32(u32 addr, u32 v) { bus_.write(addr, 4, v); }
  void store16(u32 addr, u16 v) { bus_.write(addr, 2, v); }
  void store8(u32 addr, u8 v) { bus_.write(addr, 1, v); }
  IopBus& bus() { return bus_; }

  // Architectural state, public for the kernel and the tests.
  u32 r[32] = {};
  u32 pc = 0, npc = 4;
  u32 hi = 0, lo = 0;
  u32 sr = 0, cause = 0, epc = 0, badvaddr = 0;
  u64 cycles = 0;
  static constexpr u32 kPrid = 0x1F;  // the IOP's processor id

  // Exception codes (Cause.ExcCode).
  enum : u32 { kInt = 0, kAdEL = 4, kAdES = 5, kSys = 8, kBp = 9, kRI = 10, kCpU = 11, kOv = 12 };
  static u32 trap_word(u32 index) { return 0xFC000000u | (index & 0x03FFFFFFu); }

private:
  void step();
  void exception(u32 code, u32 ipc, bool bd, u32 coproc = 0);
  bool fetch(u32 addr, u32& insn);
  u32 read_cop0(u32 reg) const;
  void write_cop0(u32 reg, u32 v);

  IopBus& bus_;
  Hooks* hooks_ = nullptr;
  bool stop_ = false;
  bool delay_next_ = false;  // the next instruction executes in a branch delay slot
  u32 ld_reg_ = 0, ld_val_ = 0;  // load issued by the previous instruction; lands after the next one
  u32 bp_[8] = {};  // breakpoint registers 3,5,6,7,9,11: stored, never match
};

}  // namespace ps2rt
