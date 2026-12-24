// SPDX-License-Identifier: GPL-3.0-or-later
// The block engine's plan of a microprogram block (vu1_block.cpp, ADR 0009) as the machine code generator (vu1_jit.cpp, ADR 0010) reads it.
#pragma once

#include <memory>
#include <vector>

#include "vu1.hpp"

#ifdef PS2RT_VU1_SSE

namespace ps2rt::vu1 {
namespace jit {
struct Code;
struct CodeDeleter { void operator()(Code*) const; };
using CodePtr = std::unique_ptr<Code, CodeDeleter>;
}  // namespace jit

namespace blk {

constexpr u32 kMaxPairs = 128;  // a block without a branch or an E bit stops here (the next block starts at the next pair)

enum : u8 { kCtlBranch = 1, kCtlE = 2, kLoi = 4, kDyn = 8, kSplit = 16, kFlagEv = 32, kClipEv = 64, kSideEnd = 128 };  // kSideEnd: the delay slot of a branch inside the block: when the branch was taken the block is left after it
enum : u8 { kCmNone = 0, kCmVf = 1, kCmAcc = 2 };  // where the upper half's result goes
// The lower halves the machine code generator writes out itself (the others it calls the routine for).
enum : u8 {
  kLkCall = 0, kLkLq, kLkSq, kLkMove, kLkIsw, kLkIlw, kLkIaddiu, kLkIsubiu, kLkIaddi, kLkIadd, kLkIsub, kLkIand, kLkIor, kLkLqi, kLkLqd, kLkSqi, kLkSqd,
  kLkB, kLkIbeq, kLkIbne, kLkIbltz, kLkIbgtz, kLkIblez, kLkIbgez
};

struct Op;
using LoFn = void (*)(Core&, const Op&);

struct Op {
  Core::FastFn up = nullptr;  // the FMAC half without the vf waits (null: nothing to do)
  LoFn lo = nullptr;          // the lower half (null: nothing to do)
  Core::Dec d;                // operands of the upper half (and how its result is committed)
  u32 off = 0;                // cycle the lower half runs at and the results are committed at, relative to the block's entry (stalls included)
  u32 offu = 0;               // the cycle the upper half runs at: the stalls of its own reads only (a Q read sees Q at this cycle)
  u32 lraw = 0;               // the lower word (a LOI pair: the immediate)
  s32 imm = 0;
  u16 target = 0;             // branch target
  u8 flags = 0;
  u8 cm = kCmNone;
  u8 lit = 0, lis = 0, lft = 0, lfs = 0, lfd = 0, ldest = 0;
  u16 side = 0;               // (kSideEnd) the index of its exit in Block::sides
  u8 lk = kLkCall;            // which lower instruction `lo` is, for the code generator
  u8 ac = 0, bc = 0, cmode = 0;  // what the plan knew about the upper half's operands (see the FMAC routines) and how its result is committed (up)
};

struct Write {  // a result that becomes readable `rel` cycles after the block's entry
  u32 rel;
  u16 pair;
  u8 reg, mask;  // vf register and lanes (dest layout), or the VI register of an ILW result with mask 0 and ialu set
  bool ialu;
};

struct Entry {  // a read of a register the block has not written before: it must be ready by the cycle the half runs at (`thr` after the entry)
  u16 pair;
  u8 reg, mask;
  bool ialu;
  u32 thr;
};

struct Exit {  // where a block can be left after a branch inside it was taken: what is still in flight there (as Block::exit_writes for the end)
  u32 pairs = 0, total = 0, mask = 0, vf_hi_rel = 0, ialu_hi_rel = 0;
  std::vector<Write> writes;
};

struct Block {
  u32 start = 0, len = 0, cover = 1, total = 0;
  u32 entry_mask = 0;  // vf registers with an entry check
  bool ialu_entries = false;
  u32 exit_mask = 0;   // vf registers with a result still in flight at the end
  // The blocks that followed this one right after it and passed their entry checks in full: when this block is 4 cycles or longer, what is in
  // flight at its end is all there is to check against, so the next time the same successor needs no check (cleared when a block is dropped).
  mutable const Block* succ[2] = {nullptr, nullptr};
  mutable u32 succ_next = 0;
  u32 vf_hi_rel = 0, ialu_hi_rel = 0;  // the latest of the exit writes (relative to the entry, 0: none)
  u8 ctl = 0;     // kCtlBranch, kCtlE: the block ends with that pair and its delay slot
  int grp = -1;   // index of the control pair
  std::vector<Op> ops;
  std::vector<Entry> entries;
  std::vector<Write> writes;       // all, in pair order
  std::vector<Exit> sides;
  std::vector<Write> exit_writes;  // those still in flight at the end (all of them for a block of under 4 cycles)
  u32 (*fn)(Core*, u64) = nullptr;  // the block as machine code (vu1_jit.cpp): runs all pairs from the machine's state at entry (cycle E), returns the number of pairs run, bit 31: left after a pair that waited
  jit::CodePtr code;
};

struct LInfo {
  u8 rd1 = 0, m1 = 0, rd2 = 0, m2 = 0;  // vf registers read, with the lanes the interpreter waits for
  u8 hz1 = 0;                           // the lanes of rd1 the instruction really reads (a different set for MR32, whose wait the interpreter computes from the wrong lanes)
  u8 wr = 0, wm = 0;                    // vf register written, with lanes
  u8 ialu_w = 0;                        // VI register an ILW/ILWR result arrives in 4 cycles later
  u8 vrd1 = 0, vrd2 = 0;                // VI registers a branch reads (and waits for)
  bool branch = false, dyn = false, ok = true;
};


void commit_block(Core& c, const Op& o);

}  // namespace blk
}  // namespace ps2rt::vu1

#endif
