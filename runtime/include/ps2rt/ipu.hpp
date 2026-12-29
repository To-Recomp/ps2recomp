// SPDX-License-Identifier: GPL-3.0-or-later
// The EE's Image Processing Unit: an MPEG-1/2 macroblock decoder with a colour-space converter, fed through DMA channel 4 (toIPU)
// and drained through DMA channel 3 (fromIPU).
//
// Execution model. DMA is instantaneous in this emulator, so the IPU is synchronous too. A command runs to completion inside the
// write to IPU_CMD when the bits it needs are in the input FIFO. When they are not, the command stays pending (IPU_CTRL.BUSY set)
// and is retried whenever DMA channel 4 delivers more data; it then ends and raises the IPU interrupt (INTC cause 8) as it would
// on the hardware. Each pending unit (a whole VDEC/FDEC/BDEC/IDEC/SETIQ/SETVQ, or one macroblock of CSC/PACK) is atomic: it is
// attempted on a window of the stream and rolled back to the unit's start bit when the stream ends inside it, so a resumed command
// re-reads the same bits and the stream position never depends on how DMA cut the data into quadwords.
//
// Data flow. The input FIFO takes 8 quadwords: `dma_to_ipu` accepts as many as fit and returns the count (the DMA layer keeps
// the remainder and offers it again when commands have made room). Bits are taken from the FIFO into a small window of whole
// quadwords as commands consume them; IPU_BP reports the bit position inside the window's first quadword, FP the quadwords in the
// window and IFC the quadwords left in the FIFO, so the unread bits are IFC*128 + FP*128 - BP as the manual says. Commands that
// decode macroblocks append their result to an output queue that `dma_from_ipu` drains. The hardware's 8-quadword output FIFO
// stalls the command until DMA catches up; here the queue is not bounded, so a command never waits for ch3 (OFC still reads
// at most 8).
#pragma once

#include <array>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "ps2rt/cpu.hpp"

namespace ps2rt {

class Ipu {
public:
  static constexpr u32 kRegBase = 0x10002000, kRegEnd = 0x10002100;  // IPU_CMD, IPU_CTRL, IPU_BP, IPU_TOP
  static constexpr u32 kFifoOut = 0x10007000, kFifoIn = 0x10007010;   // IPU_out_FIFO, IPU_in_FIFO (quadword windows)
  static constexpr unsigned kFifoQwords = 8;

  // Command codes (IPU_CMD bits 31..28).
  enum Command : unsigned { kBclr, kIdec, kBdec, kVdec, kFdec, kSetiq, kSetvq, kCsc, kPack, kSetth };

  struct Stats {
    u64 commands[10] = {};   // executed to completion, per command code
    u64 stalls = 0;          // commands that found the input FIFO empty before they could finish
    u64 bytes_consumed = 0;  // stream bits taken by commands, in whole bytes
    u64 dropped_commands = 0;    // IPU_CMD written while a command was busy (ignored, as on the hardware)
    u64 out_qwords = 0;      // quadwords produced for DMA channel 3
    u64 decode_errors = 0;   // invalid VLC codes and out-of-range run lengths met while decoding
  };

  Ipu();
  // Called when a command ends (INTC cause 8). It runs on the thread that made the access, with no IPU lock the callee could need.
  void set_irq(std::function<void()> irq) { irq_ = std::move(irq); }
  void reset();  // IPU_CTRL.RST: FIFOs, pending command and decoder state; quantiser matrices return to the MPEG defaults

  // Register window (0x10002000..0x100020FF). IPU_CMD and IPU_TOP are 64-bit registers: the value in the low word, the busy flag in
  // bit 63 (bit 31 of the word at +4). Accesses of 1, 2, 4 or 8 bytes.
  u64 read(u32 addr, unsigned bytes);
  void write(u32 addr, unsigned bytes, u64 value);
  u32 read32(u32 addr) { return static_cast<u32>(read(addr, 4)); }
  void write32(u32 addr, u32 value) { write(addr, 4, value); }
  // FIFO windows: a quadword read of kFifoOut pops the output queue (zero when empty), a write to kFifoIn pushes into the input FIFO
  // (returns false when it is full and the quadword was not taken).
  Reg128 read128(u32 addr);
  bool write128(u32 addr, const Reg128& value);

  // DMA channel 4: offers `qwords` quadwords; returns how many the FIFO took (the stream order is preserved).
  u32 dma_to_ipu(const u8* data, u32 qwords);
  // DMA channel 3: copies up to `qwords` quadwords of produced data; returns how many were there.
  u32 dma_from_ipu(u8* dst, u32 qwords);

  // Debug trace: PATH gets one line per command that ended (command word, stream position in bits before and after, result of
  // VDEC/FDEC, errors so far) and PATH.es every byte the input FIFO took, so a parser of the same stream can be compared command by command.
  void set_trace(const std::string& path, std::function<u64()> clock, std::function<u32()> pc);  // `clock` stamps every line (nanoseconds), `pc` is the code that wrote a command
  // A segment of channel 4 was queued: `addr` is its first byte in memory, `qwords` its length (written to the trace with the bytes fed so far).
  void trace_segment(u32 addr, u32 qwords) {
    if (trace_) std::fprintf(trace_, "%llu dma4 addr %08x qwords %u fed %llu\n", static_cast<unsigned long long>(trace_clock_()), addr, qwords, static_cast<unsigned long long>(fed_bytes_));
  }

  bool busy() const { return pending_; }
  unsigned input_qwords() const { return fifo_count_; }   // IFC
  unsigned output_qwords() const { return static_cast<unsigned>((out_.size() - out_pos_) / 16); }
  u32 ctrl() const;    // IPU_CTRL as the program reads it
  u32 top();           // next 32 bits of the stream (zero padded when fewer remain)
  const Stats& stats() const { return stats_; }
  std::string describe() const;

private:
  // ---- bit stream: FIFO -> window ----
  bool pull();                     // moves one quadword from the FIFO to the window
  s64 window_bits() const { return static_cast<s64>(win_.size()) * 8; }
  s64 available() const;           // unread bits in window and FIFO
  // An invalid code is only invalid when the longest code that could start here was fully available; otherwise the unit waits.
  bool short_of(unsigned bits) const { return available() < static_cast<s64>(bits); }
  bool ensure(unsigned bits);      // pulls until `bits` are readable; false when the stream ends first
  u32 peek(unsigned bits);         // 0..32 bits, zero padded beyond the end of the data
  bool skip(unsigned bits);        // false when not enough data
  bool get(unsigned bits, u32& v); // peek + skip for 1..32 bits
  void read_bytes(u8* dst, std::size_t n);  // n*8 bits that ensure() has made available, at any bit alignment
  void commit(u64 bits_used);      // the unit succeeded: discard consumed quadwords, refill the window
  void refill();
  void clear_stream();
  void finish_command(Command c);
  void service();                  // runs the pending command as far as the data allows

  struct Snapshot {
    s64 bitpos;
    s32 dc_pred[3];
    bool dc_reset_pending;
  };
  Snapshot snapshot() const { return {bitpos_, {dc_pred_[0], dc_pred_[1], dc_pred_[2]}, dc_reset_pending_}; }
  void restore(const Snapshot& s);
  void update_start_code_flags();

  // ---- commands (each returns true when it ended, false when the stream ran dry: state is rolled back) ----
  bool run_command();
  void start_command(u32 cmd);
  bool cmd_fdec(u32 cmd);
  bool cmd_vdec(u32 cmd);
  bool cmd_idec(u32 cmd);
  bool cmd_bdec(u32 cmd);
  bool cmd_setiq(u32 cmd);
  bool cmd_setvq(u32 cmd);
  bool cmd_csc(u32 cmd);
  bool cmd_pack(u32 cmd);

  // ---- macroblock decoding ----
  u32 mb_type(unsigned picture_type, bool& ok);  // flags: 16 quant, 8 forward, 4 backward, 2 pattern, 1 intra
  bool decode_block(bool intra, unsigned cc, unsigned qscale, s32* samples);  // 64 values after IDCT (and +128 when intra)
  unsigned quant_scale(unsigned code) const;
  void reset_dc_predictors();

  std::function<void()> irq_;
  // stream
  std::array<u8, kFifoQwords * 16> fifo_{};
  unsigned fifo_head_ = 0, fifo_count_ = 0;  // quadwords
  std::vector<u8> win_;                      // whole quadwords taken from the FIFO
  s64 bitpos_ = 0;                           // read position in the window (BP while below 128 after a commit)
  // output
  std::vector<u8> out_;
  std::size_t out_pos_ = 0;
  // registers and decoder state
  u32 ctrl_ = 0;                // IDP, AS, IVF, QST, MP1, PCT as written; CBP/ECD/SCD as computed
  u32 cmd_data_ = 0;            // result of the last VDEC/FDEC
  u32 th0_ = 0, th1_ = 0;
  u8 intra_matrix_[64], nonintra_matrix_[64];  // raster order
  u16 vq_clut_[16] = {};
  s32 dc_pred_[3] = {};
  bool dc_reset_pending_ = true;
  bool pending_ = false;
  u32 pend_cmd_ = 0;
  u32 pend_mb_left_ = 0;
  Stats stats_;
  bool counted_stall_ = false;
  u64 bits_total_ = 0;
  s64 stream_pos() const { return static_cast<s64>(fed_bytes_) * 8 - available(); }  // bit offset in everything the FIFO took
  std::function<u64()> trace_clock_;
  std::function<u32()> trace_pc_;
  std::FILE* trace_ = nullptr;
  std::FILE* trace_es_ = nullptr;
  u64 fed_bytes_ = 0;
  u64 unit_errors_ = 0;  // decode errors of the unit being attempted; counted when it commits so retries do not repeat them
};

}  // namespace ps2rt
