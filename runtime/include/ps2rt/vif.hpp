// SPDX-License-Identifier: GPL-3.0-or-later
// VIF1 with VU1: the vector interface unit that decodes VIF codes from DMA channel 1, unpacks data into VU1 memory, uploads microcode
// and starts microprograms; VU1 itself runs them and sends GIF packets (PATH1) through XGKICK.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "ps2rt/cpu.hpp"
#include "ps2rt/gif.hpp"

namespace ps2rt {

// Chooses the VU1 engine of the VIF1 units made after this call: "jit" (the block engine's blocks as machine code, ADR 0010), "fast" (the block
// engine, ADR 0009) or "interp" (the pair interpreter, the reference). False for any other name. The default is jit where the CPU has AVX2
// (x86-64 Linux and Windows), else fast where it has SSE2; the environment variable PS2RT_VU_ENGINE does the same
// for programs that have no such option.
bool set_vu1_engine(const std::string& name);

// Where VU1 (XGKICK, PATH1) and VIF1 (DIRECT, PATH2) deliver GIF packets. `Gif` is adapted to it by Vif1(Memory&, Gif&); tests
// and other consumers can supply their own. `qwords` quadwords, tags included; a packet may arrive in several calls (DIRECT).
class GifSink {
public:
  virtual ~GifSink() = default;
  virtual void submit(int path, const std::uint8_t* data, std::size_t qwords) = 0;
  // PATH3 data held back by a mask (see Gif::hold_path3); a sink without a hold has none.
  virtual bool take_path3(std::vector<std::uint8_t>&, bool) { return false; }
  virtual bool path3_held() { return false; }
};

class Vif1 {
public:
  // `mem` is main memory (VIF codes like MPG and UNPACK carry data inline; some (DIRECT) forward it to the GIF; the VU1 reads nothing
  // from main memory by itself).
  Vif1(Memory& mem, Gif& gif);
  Vif1(Memory& mem, GifSink& sink);
  ~Vif1();
  Vif1(const Vif1&) = delete;
  Vif1& operator=(const Vif1&) = delete;

  // Feeds `qwords` quadwords from DMA channel 1 (source chain data, tags already stripped; a transfer may be cut at any quadword
  // boundary, a VIF code and its data may straddle calls). Microprograms run to completion inside the call that starts them.
  void write(const std::uint8_t* data, std::size_t qwords);

  // Same decoder, fed 32-bit words (any count; write(d, q) == write_words(d, 4 * q)). For DMA tags with TTE, which push the upper
  // 64 bits of the tag into the VIF.
  void write_words(const std::uint8_t* data, std::size_t words);

  // MSKPATH3 state last set by the VIF code (true: PATH3 masked). The integrator gates DMA channel 2 with it.
  bool path3_masked() const;
  // Puts what the GIF holds of PATH3 into the stream: one packet (the program lifted MSKPATH3: the packet that was waiting goes, then
  // the mask is up again) or everything (the mask is lifted for good: the end of a chain, GIF_MODE.M3R cleared, a new transfer behind
  // data that is still held). With the VU1 thread it joins the stream in order with the commands around it.
  void release_path3(bool all);
  // The chain on DMA channel 1 is over: what PATH3 still holds goes if the mask is not up.
  void end_of_chain();
  // True once after a VIF code with the I bit raised the VIF1 interrupt (INTC cause 5); the decoder then waits for FBRST.STC.
  bool take_interrupt();

  // Registers at 0x10003C00 (VIF1) as the EE reads and writes them: STAT 0x00, FBRST 0x10, ERR 0x20, MARK 0x30, CYCLE 0x40, MODE 0x50,
  // NUM 0x60, MASK 0x70, CODE 0x80, ITOPS 0x90, BASE 0xA0, OFST 0xB0, TOPS 0xC0, ITOP 0xD0, TOP 0xE0, R0-R3 0x100,0x110,0x120,0x130, C0-C3 0x140,0x150,0x160,0x170 (each a 32-bit
  // value). STAT.VEW is always 0 (microprograms run synchronously); a code with the I bit stalls the decoder (STAT.VIS/INT) until FBRST.STC,
  // as do FBRST.STP/FBK; data written meanwhile is queued.
  std::uint32_t reg_read(std::uint32_t offset);
  void reg_write(std::uint32_t offset, std::uint32_t value);

  // Writes the next `max_runs` microprogram runs (0: all) with the machine they started from and the hashes of what they left behind to
  // `path`, for replay checks (replay.hpp). False when the file cannot be created.
  bool start_capture(const std::string& path, std::uint64_t max_runs);

  // VU1 control registers and memory as the EE sees them (0x11008000 micro memory 16 KiB, 0x1100C000 data memory 16 KiB). With the VU1
  // thread the pointers are given out after sync().
  std::uint8_t* vu1_micro();
  std::uint8_t* vu1_data();

  // The VU1 on a thread of its own (ADR 0008). The decoder (registers, codes, the arithmetic of UNPACK) stays on the calling thread;
  // what it does to VU1 (writes to micro and data memory, microprogram starts, DIRECT packets) goes to the VU1 thread as commands
  // that run in order, so the program goes on while the microprograms run and their packets reach the GIF. The state the program can
  // see does not depend on how far that thread has got: GS events (SIGNAL, FINISH, LABEL) a microprogram's packets carry are held
  // back and applied by sync() and at fixed distances of the program's own progress (every `kEventLag` commands posted), never at a
  // moment the host chose. Needs a Gif that queues its stream (Gif(gs, true)); returns false (and changes nothing) otherwise.
  // The Vif1 must be destroyed before the Gif.
  bool enable_async(Gif& gif);
  // The VU1 thread has done everything posted so far and the GS events of it have been applied to the GS (calling thread: the one
  // that feeds the VIF). The caller then raises the GS interrupt as for any event (`take_interrupt` of the GS). Returns false when
  // there was nothing to wait for.
  bool sync();
  // Number of commands the program may be ahead of the VU1 thread before the thread that feeds the VIF waits for it.
  static constexpr unsigned kEventLag = 32;
  // Run-time counters of the VU1 thread for the speed summary (empty without it).
  std::string async_stats() const;

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps2rt
