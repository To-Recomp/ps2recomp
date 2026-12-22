// SPDX-License-Identifier: GPL-3.0-or-later
// Vif1::Impl: the register file and the word-granular VIF code decoder (not installed).
#pragma once

#include <memory>
#include <vector>

#include "ps2rt/vif.hpp"
#include "vu1.hpp"

namespace ps2rt {

struct Vif1::Impl {
  // STAT bits kept in `stat` (VPS is derived from the decoder state, VEW is always 0 as microprograms run synchronously).
  static constexpr u32 kMrk = 1u << 6, kDbf = 1u << 7, kVss = 1u << 8, kVfs = 1u << 9, kVis = 1u << 10, kInt = 1u << 11, kEr0 = 1u << 12,
                       kEr1 = 1u << 13, kFdr = 1u << 23;

  Impl(Memory& m, GifSink* s, std::unique_ptr<GifSink> own);

  Memory& mem;
  std::unique_ptr<GifSink> owned;
  GifSink* sink;
  vu1::Core vu;

  // Vif1::start_capture (see replay.hpp): the microprogram runs are written to a file for replay checks.
  std::unique_ptr<replay::Vu1Writer> cap;
  std::uint64_t cap_max = 0, cap_done = 0;  // runs to write (0: no limit) and written
  void run_vu(u32 addr);

  u32 stat = 0, err = 0, mark = 0, cycle_reg = 0, mode = 0, mask = 0, code = 0, num = 0;
  u32 itops = 0, base = 0, ofst = 0, tops = 0, itop = 0, top = 0;
  u32 row[4] = {0, 0, 0, 0}, col[4] = {0, 0, 0, 0};
  bool path3 = false;

  enum class St { Code, Mask, Row, Col, Mpg, Direct, Unpack };
  St st = St::Code;
  bool data_started = false;
  u32 cmd = 0, imm = 0;
  u32 left = 0;  // words (Mask/Row/Col/Mpg) or quadwords (Direct) still to come
  u32 mpg_word = 0;
  u32 qbuf[4] = {0, 0, 0, 0}, qhave = 0;
  // UNPACK
  u32 up_fmt = 0, up_size = 0, up_base = 0, up_num = 0, up_done = 0, up_cl = 0, up_wl = 0, up_elems = 0, up_words = 0, up_have = 0;
  bool up_usn = false, up_mask = false;
  u8 up_buf[16] = {};

  std::vector<u8> queue;
  std::size_t qoff = 0;

  bool irq_pending = false;  // an I-bit interrupt was raised and not yet handed to the interrupt controller
  bool stalled() const { return (stat & (kVss | kVfs | kVis)) != 0; }
  u32 vps() const { return st == St::Code ? 0u : (data_started ? 3u : 1u); }
  u32 read_stat() const { return vps() | (stat & ~0x3u); }

  void feed(const u8* p, std::size_t words);
  void drain();
  std::size_t run(const u8* p, std::size_t words);
  std::size_t step(const u8* p, std::size_t words);
  void decode(u32 word);
  void finish();
  void start_vu(u32 addr);
  void begin_unpack();
  void unpack_elem(const u8* src);
  void write_vec(const u32 d[4]);
  void drain_fills();
  void reset();
  void fbrst(u32 v);
};

}  // namespace ps2rt
