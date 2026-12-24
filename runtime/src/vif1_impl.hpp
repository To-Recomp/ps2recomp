// SPDX-License-Identifier: GPL-3.0-or-later
// Vif1::Impl: the register file and the word-granular VIF code decoder (not installed).
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "ps2rt/vif.hpp"
#include "vu1.hpp"

namespace ps2rt {

// The VU1 thread's side of the hand-over: batches of commands in order, the number posted and done, the GS events found while a batch
// ran (kept per batch until the feeding thread applies them), and the first exception a command threw.
struct VifQueue {
  std::mutex mu;
  std::condition_variable cv_work, cv_space, cv_idle;
  std::deque<std::vector<u32>> batches;
  std::size_t queued_words = 0;
  std::uint64_t posted = 0, done = 0, released = 0;  // batches: handed over, finished by the thread, whose events are applied
  std::deque<std::pair<std::uint64_t, std::vector<Gif::Event>>> events;
  std::atomic<bool> idle{true};
  bool stop = false;
  std::exception_ptr error;
  std::thread thread;
  std::thread::id thread_id;
  std::uint64_t stalls = 0, waits = 0, commands = 0;  // counters for async_stats(): the feeder waited for room / for the thread
};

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

  // The VU1 thread (Vif1::enable_async). Commands for it are collected in `stage` while the decoder works and posted at the end of
  // the call that fed the decoder: kVec (UNPACK writes: destination quadword, lane mask, four words), kMpg (microcode words), kDirect
  // (a PATH2 packet) and kRun (top, itop and the start: kTpc continues at the program counter the last run left).
  std::unique_ptr<VifQueue> async;
  Gif* gif = nullptr;
  std::vector<u32> stage;
  std::size_t vec_open = ~std::size_t(0);  // index in `stage` of the header of the kVec group being filled
  enum : u32 { kVec = 1, kMpg = 2, kDirect = 3, kRun = 4, kPath3 = 5, kTpc = 0xFFFFFFFFu };
  void emit_vec(u32 daddr, u32 lanes, const u32 v[4]);
  void release_path3(bool all);
  void emit_words(u32 kind, u32 count, const u32* head, std::size_t nhead, const void* data, std::size_t data_words);
  void post();                                   // hands `stage` to the VU1 thread; applies the GS events that are due
  void execute(const u32* w, std::size_t n);     // the VU1 thread: runs the commands
  void worker();                                 // its main loop
  void apply_vec(u32 daddr, u32 lanes, const u32 v[4]) {
    u8* dst = vu.data + (daddr & 0x3FF) * 16;
    for (u32 f = 0; f < 4; ++f)
      if ((lanes >> f) & 1) std::memcpy(dst + 4 * f, &v[f], 4);
  }
  void submit_direct(const u8* p, std::size_t qwords);  // PATH2: now, or as a command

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
