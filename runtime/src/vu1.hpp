// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 microprogram interpreter state (not installed). Timing model (PCSX2's VU interpreter; the VU1 has the same register interlocks
// in micro mode): one instruction pair issues per cycle. A pair stalls until the vf lanes it reads have been written back (FMAC and
// load/move results: 4 cycles; the accumulator is forwarded and never stalls). MAC/status/clip flags written by an FMAC op become
// visible to instructions issued 4 cycles or more after it; DIV/SQRT/RSQRT (Q: 7/7/13 cycles, the D and I status bits with it) and the
// EFU ops (P) show their old value until the latency has passed, WAITQ/WAITP stall for them. Integer ops take effect at once, except
// that a branch reads a VI register written by the instruction right before it as it stood before that write, and waits 4 cycles for
// an ILW/ILWR result. When both halves of a pair write the same vf register (or the clip flag) the lower half is dropped.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "ps2rt/cpu.hpp"
#include "ps2rt/replay.hpp"
#include "ps2rt/vif.hpp"

#if defined(__SSE2__) || defined(_M_X64) || defined(_M_AMD64)
#define PS2RT_VU1_SSE 1
#endif

namespace ps2rt {
namespace vu1 {

constexpr u32 kMicroBytes = 16384, kDataBytes = 16384, kMaxInstructions = 4u << 20;

struct Pending {  // the result of the upper instruction, committed after the lower one has read its operands
  bool vf = false, acc = false, flags = false, clip = false;
  unsigned fd = 0;
  u32 dest = 0, mac = 0, clipbits = 0;
  float v[4] = {0, 0, 0, 0};
};

// Which engine runs the microprograms. Interp: the pair-by-pair interpreter (decoded pairs, dynamic pipeline model), the reference.
// Fast: the block engine (vu1_block.cpp, ADR 0009): programs decoded once into basic blocks whose stalls are resolved when the block is
// made, with the interpreter as the fallback for everything it does not take. Both leave identical machines.
// Jit: the blocks of the block engine written out as x86-64 machine code (vu1_jit.cpp, ADR 0010); the block engine where that is not possible.
enum class Engine : u8 { Interp, Fast, Jit };
Engine default_engine();            // Jit where the CPU has AVX2 (x86-64 Linux, Windows), else Fast where it has SSE2; the engine tests and --vu-engine change it
void set_default_engine(Engine e);

class Core {
public:
  alignas(16) u8 micro[kMicroBytes] = {};
  alignas(16) u8 data[kDataBytes] = {};
  Reg128 vf[32];
  u16 vi[16] = {};
  float acc[4] = {0, 0, 0, 0};
  float q = 0, p = 0, i = 0;
  u32 r = 0x3F800000;
  u32 status = 0, mac = 0, clip = 0;
  u32 tpc = 0, top = 0, itop = 0;
  GifSink* sink = nullptr;

  Core();
  Engine engine = default_engine();
  // What the block engine did (counters for tools and tests): pairs run in blocks and by the interpreter, blocks started, blocks left before their end.
  struct Stats { u64 block_pairs = 0, interp_pairs = 0, blocks = 0, early_exits = 0, native_blocks = 0; } stats;
  // Runs from instruction index `start` until the E bit (plus its delay slot). Throws Fault after kMaxInstructions pairs.
  void run(u32 start);
  void run_interp(u32 start);
  void run_fast(u32 start);
  // One pair of the interpreter (branch delay slot and E-bit state in pend / e_next); true when the program has ended.
  bool step(int& pend, bool& e_next);

  // The state that survives between runs (see replay.hpp), for capture and replay, and its hash with the data memory.
  void save_regs(replay::Vu1Regs& out) const;
  void load_regs(const replay::Vu1Regs& in);
  u64 state_hash() const;

  // Used by the instruction files.
  u64 cycle = 0;
  u64 vf_ready[32][4] = {};  // per lane: the cycle a result written to the lane can be read
  u64 vf_all[32] = {};       // per register: the latest of its lanes (the cycle of its last write plus 4): when it is past, nothing can stall
  u64 ialu_ready[16] = {};   // ILW/ILWR results: only a branch waits for them
  bool acc_dirty = false;    // the accumulator may hold a value fpu::in changes (set by load_regs: every other writer stores results of the FMAC)
  u32 vf_pend = 0;           // a superset of the vf registers that may not be ready yet (the block engine's entry check looks at these first)
  u64 vf_hi = 0;             // the latest of all vf_ready (a result is ready 4 cycles after the newest write, and the clock never goes back)
  u64 ialu_hi = 0;           // the latest of all ialu_ready
  bool q_pend = false, p_pend = false;
  float q_new = 0, p_new = 0;
  u32 q_status = 0;          // D/I status bits that arrive with Q
  u64 q_ready = 0, p_ready = 0;
  int vi_bk_reg = -1;        // VI register whose value before the last write(s) a branch reads, see vi_backup()
  u16 vi_bk_old = 0;
  u64 vi_bk_cycle = 0;
  struct FlagEv { u64 ready; u32 kind, a, b; } fev[16];
  unsigned fev_head = 0, fev_n = 0;
  int taken = -1;   // branch target set by the lower instruction being executed
  bool e_hit = false;
  u32 pc = 0;

  // Lane masks use the instruction's dest layout: bit 3 = x ... bit 0 = w.
  void need_vf(unsigned r, unsigned mask = 0xF) {
    if (!r || vf_all[r] <= cycle) return;
    for (int k = 0; k < 4; ++k) if (((mask >> (3 - k)) & 1) && vf_ready[r][k] > cycle) cycle = vf_ready[r][k];
  }
  void vf_written(unsigned r, unsigned mask) {
    if (!r) return;
    if (lazy_blk) settle_exit();
    for (int k = 0; k < 4; ++k) if ((mask >> (3 - k)) & 1) vf_ready[r][k] = cycle + 4;
    vf_all[r] = cycle + 4;  // the clock never goes back: this is the newest of the lanes
    vf_hi = cycle + 4;
    vf_pend |= 1u << r;
  }
  // Called before an integer op writes VI register r: a branch right after it still reads the old value.
  void vi_backup(unsigned r) {
    r &= 15;
    if (!r) return;
    if (static_cast<int>(r) == vi_bk_reg && cycle - vi_bk_cycle < 2) {
      vi_bk_cycle = cycle;  // a chain of writes: the branch still sees the value from before the first
      return;
    }
    vi_bk_reg = static_cast<int>(r);
    vi_bk_old = vi[r];
    vi_bk_cycle = cycle;
  }
  void need_branch_vi(unsigned r) { if (r && ialu_ready[r] > cycle) cycle = ialu_ready[r]; }
  u16 branch_vi(unsigned r) const { return (static_cast<int>(r) == vi_bk_reg && cycle - vi_bk_cycle < 2) ? vi_bk_old : vi[r]; }
  static unsigned lower_vf_dest(u32 raw);    // the vf register a lower instruction writes (0: none)
  void wait_p();  // WAITP and a following EFU op: released one cycle before P is visible, as PCSX2 does
  void settle_q();
  float read_q() {
    if (q_pend && cycle >= q_ready) settle_q();
    return q;
  }
  float read_p() {
    if (p_pend && cycle >= p_ready) { p = p_new; p_pend = false; }
    return p;
  }
  void flush_flags();
  void push_flag_slow(u32 kind, u32 a, u32 b);
  void push_flag(u32 kind, u32 a, u32 b) {
    if (fev_n == 16) { push_flag_slow(kind, a, b); return; }  // (the flags are applied lazily; a full queue is flushed first)
    fev[(fev_head + fev_n) & 15] = FlagEv{cycle + 4, kind, a, b};
    ++fev_n;
  }
  void finish_pipes();
  void upper(u32 raw, Pending& out);
  void lower(u32 raw);
  void lower_fast(u32 raw);
  void commit(const Pending& pd);
  void efu(unsigned idx, u32 raw);
  void xgkick(unsigned vis);

  // A pair decoded once: the FMAC instructions (the commonest by far) as a function and its operands, and what run() needs to know
  // about the lower half. An entry is valid for the micro memory word it was made from (`raw`), so a program upload needs no
  // invalidation; a word that was never decoded takes the generic paths, which is always right.
  struct Dec;
  // The FMAC instructions that have a vector routine (vu1_fast.cpp): it leaves the result in `ures` (committed after the lower half
  // has read its operands, see commit_fast) and queues the MAC flags itself.
  using FastFn = void (*)(Core&, const Dec&);
  alignas(16) float ures[4] = {0, 0, 0, 0};
  u32 umac = 0;
  bool uflags = false;
  static FastFn fast_for(int kind, int src, u32 dest);
  // ITOF0/4/12/15 (idx 16-19), FTOI0/4/12/15 (20-23), ABS (29) and CLIP (31) of the special group (idx = (fd << 2) | (f & 3)), or null.
  static FastFn fast_special(int idx, u32 dest);
  u32 uclipbits = 0;  // CLIP: the bits the vector routine made (queued by commit_fast)
  bool uclip = false;
  void commit_fast(const Dec& d);
  using ArithFn = void (*)(Core&, Pending&, u32 dest, unsigned fs, unsigned ft, bool to_acc, unsigned fd);
  struct Dec {
    u64 raw = 0;
    ArithFn ufn = nullptr;  // null: upper() decodes the instruction (and does nothing at all for a NOP)
    FastFn fast = nullptr;  // set when the instruction has a vector routine: used instead of ufn
    u8 udest = 0, ufs = 0, uft = 0, ufd = 0;
    bool uacc = false, unop = false;
    bool lnop = false;      // `move vf0,vf0`: the lower half does nothing
    bool lfcset = false;    // FCSET: it and an upper half that sets the clip flag cannot both act
    bool dropl = false;     // a vector routine writes the vf register the lower half writes: the lower half is dropped
    u8 lvf = 0;             // the vf register the lower half writes (0: none)
    s8 fk = -1, fsrc = -1;  // the vector routine's kind and operand form (fast_for), or
    s16 fspec = -1;         // its index in the special group (fast_special); fast_unchecked finds the routine without the waits
    u8 urs = 0, urt = 0;    // the vf lanes the upper half reads from fs and ft (dest layout), what a wait would be for
  };
  // The routine of a decoded pair without the wait for the vf lanes it reads (block engine: the block's plan has the waits).
  static FastFn fast_unchecked(const Dec& d, int clean = 0, int cm = 0);
  Dec dec[2048];
  void decode(Dec& d, u64 word);

  // The scoreboard writes (vf_ready, vf_all, ialu_ready) of the last block the block engine ran through are not made when it ends but when
  // something reads them (settle_exit): the interpreter, an entry check that may stall, a block left early. vf_pend, vf_hi and ialu_hi are current.
  const void* lazy_blk = nullptr;
  int lazy_side = -1;  // the exit the writes belong to: -1 the end of the block, else the side exit after a branch inside it
  u64 lazy_E = 0;
  void settle_exit();
  struct BlockCache;
  std::shared_ptr<BlockCache> blocks;  // the block engine's translations (vu1_block.cpp)
};

// The FMAC routines come in an SSE2 and an AVX2 version (vu1_fast.cpp) that give identical results; AVX2 is used when the CPU has it.
// force_sse2(true) makes pairs decoded from then on use the SSE2 ones (a Core keeps the routine a pair was decoded with), so tests can
// run both; avx2_active() says which a pair decoded now gets.
void force_sse2(bool on);
bool avx2_active();
bool avx2_cpu();  // the CPU has AVX2 (and the OS saves the YMM registers), whatever force_sse2 says

}  // namespace vu1
}  // namespace ps2rt
