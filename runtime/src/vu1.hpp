// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 microprogram interpreter state (not installed). Timing model, in short: one instruction pair issues per cycle; a pair stalls
// until the vf/ACC registers it reads are written back (FMAC latency 4); MAC/status/clip flags written by an FMAC op become visible
// to instructions issued 4 cycles or more after it; DIV/SQRT/RSQRT (Q: 7/7/13 cycles) and the EFU ops (P) show their old value
// until the latency has passed, WAITQ/WAITP stall for them. Integer ops, loads and stores take effect immediately.
#pragma once

#include <cstddef>
#include <cstdint>

#include "ps2rt/cpu.hpp"
#include "ps2rt/vif.hpp"

namespace ps2rt {
namespace vu1 {

constexpr u32 kMicroBytes = 16384, kDataBytes = 16384, kMaxInstructions = 4u << 20;

struct Pending {  // the result of the upper instruction, committed after the lower one has read its operands
  bool vf = false, acc = false, flags = false, clip = false;
  unsigned fd = 0;
  u32 dest = 0, mac = 0, clipbits = 0;
  float v[4] = {0, 0, 0, 0};
};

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
  // Runs from instruction index `start` until the E bit (plus its delay slot). Throws Fault after kMaxInstructions pairs.
  void run(u32 start);

  // Used by the instruction files.
  u64 cycle = 0;
  u64 vf_ready[32] = {};
  u64 acc_ready = 0;
  bool q_pend = false, p_pend = false;
  float q_new = 0, p_new = 0;
  u64 q_ready = 0, p_ready = 0;
  struct FlagEv { u64 ready; u32 kind, a, b; } fev[16];
  unsigned fev_head = 0, fev_n = 0;
  int taken = -1;   // branch target set by the lower instruction being executed
  bool e_hit = false;
  u32 pc = 0;

  void need_vf(unsigned r) { if (r && vf_ready[r] > cycle) cycle = vf_ready[r]; }
  void need_acc() { if (acc_ready > cycle) cycle = acc_ready; }
  float read_q();
  float read_p();
  void flush_flags();
  void push_flag(u32 kind, u32 a, u32 b);
  void finish_pipes();
  void upper(u32 raw, Pending& out);
  void lower(u32 raw);
  void commit(const Pending& pd);
  void efu(unsigned idx, u32 raw);
  void xgkick(unsigned vis);
};

}  // namespace vu1
}  // namespace ps2rt
