// SPDX-License-Identifier: GPL-3.0-or-later
// VU1: the instruction-pair loop, branch delay slots, the flag/Q/P pipelines and the commit of the upper result.
#include <cstdio>
#include <cstring>

#include "vu1.hpp"

namespace ps2rt::vu1 {

Core::Core() {
  std::memset(vf, 0, sizeof vf);
  vf[0].f[3] = 1.0f;
}

float Core::read_q() {
  if (q_pend && cycle >= q_ready) { q = q_new; q_pend = false; }
  return q;
}

float Core::read_p() {
  if (p_pend && cycle >= p_ready) { p = p_new; p_pend = false; }
  return p;
}

void Core::push_flag(u32 kind, u32 a, u32 b) {
  if (fev_n == 16) flush_flags();  // cannot happen with a 4 cycle latency; keep the ring safe regardless
  if (fev_n == 16) { cycle = fev[fev_head].ready; flush_flags(); }
  fev[(fev_head + fev_n) & 15] = FlagEv{cycle + 4, kind, a, b};
  ++fev_n;
}

void Core::flush_flags() {
  while (fev_n && fev[fev_head].ready <= cycle) {
    const FlagEv& e = fev[fev_head];
    if (e.kind == 0) {
      mac = e.a & 0xFFFF;
      const u32 now = (e.a & 0xF ? 1u : 0u) | ((e.a >> 4) & 0xF ? 2u : 0u) | ((e.a >> 8) & 0xF ? 4u : 0u) | ((e.a >> 12) & 0xF ? 8u : 0u);
      status = (status & 0xFF0u) | now | (now << 6);
    } else {
      clip = ((clip << 6) | e.a) & 0xFFFFFFu;
    }
    fev_head = (fev_head + 1) & 15;
    --fev_n;
  }
}

void Core::finish_pipes() {
  if (q_pend) { q = q_new; q_pend = false; }
  if (p_pend) { p = p_new; p_pend = false; }
  while (fev_n) {
    if (fev[fev_head].ready > cycle) cycle = fev[fev_head].ready;
    flush_flags();
  }
}

void Core::commit(const Pending& pd) {
  if (pd.vf && pd.fd) {
    for (int k = 0; k < 4; ++k) if ((pd.dest >> (3 - k)) & 1) vf[pd.fd].f[k] = pd.v[k];
    vf_ready[pd.fd] = cycle + 4;
  }
  if (pd.acc) {
    for (int k = 0; k < 4; ++k) if ((pd.dest >> (3 - k)) & 1) acc[k] = pd.v[k];
    acc_ready = cycle + 4;
  }
  if (pd.flags) push_flag(0, pd.mac, 0);
  if (pd.clip) push_flag(1, pd.clipbits, 0);
}

void Core::run(u32 start) {
  pc = start & 0x7FF;
  int pend = -1;
  bool e_next = false;
  for (u32 n = 0;; ++n) {
    if (n >= kMaxInstructions) {
      char b[128];
      std::snprintf(b, sizeof b, "VU1: microprogram started at %u still running after %u instructions (infinite loop?) at pc %u", start & 0x7FF,
                    kMaxInstructions, pc);
      throw Fault(b);
    }
    const bool stop = e_next;
    e_next = false;
    e_hit = false;
    taken = -1;
    u64 w;
    std::memcpy(&w, micro + pc * 8, 8);
    const u32 lo = static_cast<u32>(w), hi = static_cast<u32>(w >> 32);
    const bool ibit = (hi & 0x80000000u) != 0;
    flush_flags();
    Pending pd;
    upper(hi, pd);
    if (!ibit) lower(lo);
    commit(pd);
    if (ibit) std::memcpy(&i, &lo, 4);  // LOI: the immediate reaches I after this pair; the upper instruction used the old value
    ++cycle;
    if (hi & 0x40000000u) e_hit = true;
    if (pend >= 0) {
      pc = static_cast<u32>(pend) & 0x7FF;
    } else {
      pc = (pc + 1) & 0x7FF;
    }
    pend = taken;
    if (stop) break;
    if (e_hit) e_next = true;
  }
  tpc = pc;
  finish_pipes();
}

}  // namespace ps2rt::vu1
