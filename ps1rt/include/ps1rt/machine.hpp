// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <functional>
#include <memory>
#include <vector>

#include "ps1rt/cdrom.hpp"
#include "ps1rt/cpu.hpp"
#include "ps1rt/device.hpp"
#include "ps1rt/gpu.hpp"
#include "ps1rt/kernel.hpp"
#include "ps1rt/mdec.hpp"
#include "ps1rt/sio.hpp"
#include "ps1rt/spu.hpp"
#include "ps1rt/state.hpp"

namespace ps1rt {

enum class Irq : u32 { VBlank = 0, Gpu = 1, Cdrom = 2, Dma = 3, Timer0 = 4, Timer1 = 5, Timer2 = 6, Pad = 7, Sio = 8, Spu = 9, Lightpen = 10 };

class Machine;

// DMA controller (0x1f801080..0x1f8010ff): seven channels (0 MDEC in, 1 MDEC out, 2 GPU, 3 CD-ROM, 4 SPU, 5 PIO, 6 OTC), block / slice /
// linked-list modes, DPCR and DICR with Irq::Dma. Transfers complete when CHCR's start bit is written.
class Dma : public Device {
public:
  explicit Dma(Machine& m) : m_(m) {}
  u32 read(u32 offset, unsigned size) override;
  void write(u32 offset, unsigned size, u32 value) override;
  void sync(Ar& ar);

private:
  void run(unsigned ch);
  Machine& m_;
  u32 madr_[7] = {}, bcr_[7] = {}, chcr_[7] = {};
  u32 dpcr_ = 0x07654321, dicr_ = 0;
};

// Root counters (0x1f801100..0x1f80112f): dot clock, hblank, system clock/8, with the modes the games use (reset at target / overflow,
// IRQ on target / overflow, repeat, toggle) raising Irq::Timer0..2.
class Timers : public Device {
public:
  explicit Timers(Machine& m) : m_(m) {}
  u32 read(u32 offset, unsigned size) override;
  void write(u32 offset, unsigned size, u32 value) override;
  void tick(u64 now) override;
  void sync(Ar& ar);

private:
  struct Counter { u32 value = 0, mode = 0, target = 0; u64 base = 0; bool fired = false; };
  u32 current(unsigned i) const;
  Machine& m_;
  Counter t_[3];
  u64 last_ = 0;
};

// The whole machine: memory, the CPU state generated code runs on, the interrupt controller and every device.
class Machine {
public:
  Machine();
  ~Machine();
  Machine(const Machine&) = delete;
  Machine& operator=(const Machine&) = delete;

  Cpu cpu;
  std::vector<u8> ram;      // 2 MiB
  std::vector<u8> scratch;  // 1 KiB
  std::vector<u8> rom;      // 512 KiB BIOS ROM window at 0x1fc00000 (filled by the Kernel; read-only for the game)

  u32 i_stat = 0, i_mask = 0;  // 0x1f801070 / 0x1f801074
  void raise(Irq irq) { i_stat |= 1u << static_cast<u32>(irq); }

  Dma dma;
  Timers timers;
  Gpu gpu;
  Spu spu;
  Cdrom cdrom;
  Mdec mdec;
  Sio sio;
  Kernel kernel;

  // The devices as the bus sees them: the I/O window is decoded here (bus.cpp).
  u32 io_read(u32 addr, unsigned size);
  u32 io_read_untraced(u32 addr, unsigned size);
  void io_write(u32 addr, unsigned size, u32 value);

  // Called through service(): tick every device and deliver an interrupt when one is pending and enabled.
  void run_events();
  bool delivering = false;
  // Called at the end of every run_events() (about every 2000 cycles): the front-end presents frames, pumps window events, paces real time.
  std::function<void()> on_event;

  // A DMA (or the CPU through a kernel call) wrote [addr, addr+len) of main RAM.
  void ram_written(u32 addr, u32 len);

  // ---- save states --------------------------------------------------------------------------------------------------------------
  // The generated code keeps its call stack on the host's stack, which a file cannot hold. What a state holds instead is the machine at a block entry:
  // registers, RAM and every device. Loading it continues from that block in the interpreter (which agrees with the generated code instruction for
  // instruction and cycle for cycle, ADR 0006); every call the interpreted code makes into generated code runs as generated code again.
  int hle_depth = 0;  // BIOS functions, syscalls and interrupt handlers being served: a state cannot be taken while it is not 0
  // True when the machine can be saved here: the program was reported at a block entry, outside the HLE kernel.
  bool state_safe() const { return hle_depth == 0 && cpu.pc != 0 && !delivering; }
  // Appends the whole machine (never the memory cards' contents) to `out`; false unless state_safe().
  bool save_state(std::vector<u8>& out);
  // Replaces the machine with a state written by save_state(). The caller then continues with resume(). False when the data does not line up (the
  // caller checks the state's header and checksum first: a state that gets past those loads).
  bool load_state(const u8* data, std::size_t size);
  // Continues from the block entry a state holds: never returns until the program ends (the host's stack above it is whatever called this).
  void resume();
  // The registers, memory and devices as one byte stream (used by save_state / load_state; `ar` loads or saves).
  void sync(Ar& ar);

private:
  u8 io_regs_[0x100] = {};  // 0x1f801000..0x1f8010ff storage for the registers no device owns
};

}  // namespace ps1rt
