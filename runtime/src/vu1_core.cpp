// SPDX-License-Identifier: GPL-3.0-or-later
// VU1: the instruction-pair loop, branch delay slots, the flag/Q/P pipelines and the commit of the upper result.
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "vu1.hpp"

namespace ps2rt::vu1 {

namespace {
Engine initial_engine() {
  if (const char* e = std::getenv("PS2RT_VU_ENGINE")) {
    if (std::strcmp(e, "interp") == 0) return Engine::Interp;
    if (std::strcmp(e, "fast") == 0) return Engine::Fast;
    if (std::strcmp(e, "jit") == 0) return Engine::Jit;
  }
#ifdef PS2RT_VU1_SSE
  return Engine::Jit;  // (the block engine where the machine code back end is not available)
#else
  return Engine::Interp;
#endif
}
std::atomic<Engine> g_engine{initial_engine()};
}  // namespace

Engine default_engine() { return g_engine.load(std::memory_order_relaxed); }
void set_default_engine(Engine e) { g_engine.store(e, std::memory_order_relaxed); }

Core::Core() {
  std::memset(vf, 0, sizeof vf);
  vf[0].f[3] = 1.0f;
}

void Core::save_regs(replay::Vu1Regs& o) const {
  std::memset(&o, 0, sizeof o);
  std::memcpy(o.vf, vf, sizeof vf);
  std::memcpy(o.vi, vi, sizeof vi);
  std::memcpy(o.acc, acc, sizeof acc);
  o.q = q; o.p = p; o.i = i;
  o.r = r; o.status = status; o.mac = mac; o.clip = clip; o.tpc = tpc; o.top = top; o.itop = itop;
}

void Core::load_regs(const replay::Vu1Regs& o) {
  std::memcpy(vf, o.vf, sizeof vf);
  std::memcpy(vi, o.vi, sizeof vi);
  std::memcpy(acc, o.acc, sizeof acc);
  q = o.q; p = o.p; i = o.i;
  acc_dirty = false;
  for (int k = 0; k < 4; ++k) {
    u32 b;
    std::memcpy(&b, &o.acc[k], 4);
    const u32 e = b & 0x7F800000u;
    if (e == 0x7F800000u || (e == 0 && (b & 0x7FFFFFu))) acc_dirty = true;
  }
  r = o.r; status = o.status; mac = o.mac; clip = o.clip; tpc = o.tpc; top = o.top; itop = o.itop;
}

u64 Core::state_hash() const {
  replay::Vu1Regs rg;
  save_regs(rg);
  u64 h = replay::fnv(replay::kFnvBasis, data, kDataBytes);
  return replay::fnv(h, &rg, sizeof rg);
}

void Core::settle_q() {
  q = q_new;
  q_pend = false;
  status = (status & 0xFCFu) | q_status;  // only DIV/SQRT/RSQRT touch the D and I bits, and they arrive with the result
}

void Core::wait_p() {
  if (!p_pend) return;
  if (p_ready > cycle + 1) cycle = p_ready - 1;
  p = p_new;
  p_pend = false;
}

void Core::push_flag_slow(u32 kind, u32 a, u32 b) {
  flush_flags();  // the oldest of 16 events is long due
  if (fev_n == 16) { cycle = fev[fev_head].ready; flush_flags(); }
  fev[(fev_head + fev_n) & 15] = FlagEv{cycle + 4, kind, a, b};
  ++fev_n;
}

namespace {
// For a byte of a MAC flag word (two of its four lane nibbles: zero 3..0, sign 7..4, ...): bit 0 if the low nibble is not zero, bit 1 if the high one is.
struct NowTable {
  u8 t[256];
  NowTable() {
    for (u32 x = 0; x < 256; ++x) t[x] = static_cast<u8>(((x & 0xF) ? 1 : 0) | ((x >> 4) ? 2 : 0));
  }
};
const NowTable g_now;
}  // namespace

void Core::flush_flags() {
  if (q_pend && cycle >= q_ready) settle_q();  // the D/I status bits come with Q
  u32 n = fev_n, head = fev_head;
  if (!n || fev[head].ready > cycle) return;
  // The events that are due, in order: the last MAC event sets the MAC flags and the four low status bits, and every one of them sets its
  // bits in the sticky half of the status (4 lanes of one kind of flag at once: zero, sign, underflow, overflow). The bits an event sets are
  // "some lane has the flag" per kind, which distributes over the OR of the events' MAC words.
  u32 last_mac = 0, or_mac = 0;
  bool any = false;
  while (n && fev[head].ready <= cycle) {
    const FlagEv& e = fev[head];
    if (e.kind == 0) {
      last_mac = e.a & 0xFFFF;
      or_mac |= last_mac;
      any = true;
    } else {
      clip = ((clip << 6) | e.a) & 0xFFFFFFu;
    }
    head = (head + 1) & 15;
    --n;
  }
  fev_head = head;
  fev_n = n;
  if (any) {
    const u32 low = g_now.t[last_mac & 0xFF] | (g_now.t[last_mac >> 8] << 2);
    const u32 sticky = g_now.t[or_mac & 0xFF] | (g_now.t[or_mac >> 8] << 2);
    mac = last_mac;
    status = (status & 0xFF0u) | low | (sticky << 6);
  }
}

void Core::finish_pipes() {
  if (q_pend) settle_q();
  if (p_pend) { p = p_new; p_pend = false; }
  while (fev_n) {
    if (fev[fev_head].ready > cycle) cycle = fev[fev_head].ready;
    flush_flags();
  }
  for (auto& r : vf_ready) for (u64 t : r) if (t > cycle) cycle = t;
  for (u64 t : ialu_ready) if (t > cycle) cycle = t;
  vi_bk_reg = -1;
  vf_pend = 0;
}

void Core::commit(const Pending& pd) {
  if (pd.vf && pd.fd) {
    for (int k = 0; k < 4; ++k) if ((pd.dest >> (3 - k)) & 1) vf[pd.fd].f[k] = pd.v[k];
    vf_written(pd.fd, pd.dest);
  }
  if (pd.acc) {
    for (int k = 0; k < 4; ++k) if ((pd.dest >> (3 - k)) & 1) acc[k] = pd.v[k];
  }
  if (pd.flags) push_flag(0, pd.mac, 0);
  if (pd.clip) push_flag(1, pd.clipbits, 0);
}

// The lower instructions that make up most of a program (loads, stores, the loop counter and its branches), written as lower() has
// them, without its set-up for the rest. Everything else goes to lower().
inline void Core::lower_fast(u32 raw) {
  const u32 op = raw >> 25;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31, it = ft & 15, is = fs & 15;
  const s32 imm11 = static_cast<s32>(raw << 21) >> 21;
  switch (op) {
    case 0x00: {  // LQ
      const u32 dest = (raw >> 21) & 0xF;
      u8 m[16];
      std::memcpy(m, data + ((static_cast<u32>(vi[is]) + static_cast<u32>(imm11)) & 0x3FF) * 16, 16);
      if (ft) {
        for (int k = 0; k < 4; ++k)
          if ((dest >> (3 - k)) & 1) std::memcpy(&vf[ft].w[k], m + 4 * k, 4);
      }
      vf_written(ft, dest);
      return;
    }
    case 0x01: {  // SQ: vf in the fs field, base in the ft field
      const u32 dest = (raw >> 21) & 0xF;
      need_vf(fs, dest);
      u8* p = data + ((static_cast<u32>(vi[it]) + static_cast<u32>(imm11)) & 0x3FF) * 16;
      for (int k = 0; k < 4; ++k)
        if ((dest >> (3 - k)) & 1) std::memcpy(p + 4 * k, &vf[fs].w[k], 4);
      return;
    }
    case 0x08:  // IADDIU
      vi_backup(it);
      if (it) vi[it] = static_cast<u16>(vi[is] + (((raw >> 10) & 0x7800) | (raw & 0x7FF)));
      return;
    case 0x28: case 0x29: {  // IBEQ / IBNE
      need_branch_vi(is);
      need_branch_vi(it);
      if ((branch_vi(it) == branch_vi(is)) == (op == 0x28)) taken = static_cast<int>((pc + 1 + static_cast<u32>(imm11)) & 0x7FF);
      return;
    }
    case 0x04: {  // ILW: the register takes the highest lane the dest field selects
      const u32 dest = (raw >> 21) & 0xF;
      const u8* m = data + ((static_cast<u32>(vi[is]) + static_cast<u32>(imm11)) & 0x3FF) * 16;
      if (dest) {
        const int k = (dest & 1) ? 3 : ((dest & 2) ? 2 : ((dest & 4) ? 1 : 0));
        u32 v;
        std::memcpy(&v, m + 4 * k, 4);
        if (it) vi[it] = static_cast<u16>(v);
      }
      if (it) { if (lazy_blk) settle_exit(); ialu_ready[it] = cycle + 4; ialu_hi = cycle + 4; }
      return;
    }
    case 0x05: {  // ISW
      const u32 dest = (raw >> 21) & 0xF;
      u8* p = data + ((static_cast<u32>(vi[is]) + static_cast<u32>(imm11)) & 0x3FF) * 16;
      const u32 v = vi[it];
      for (int k = 0; k < 4; ++k)
        if ((dest >> (3 - k)) & 1) std::memcpy(p + 4 * k, &v, 4);
      return;
    }
    case 0x09:  // ISUBIU
      vi_backup(it);
      if (it) vi[it] = static_cast<u16>(vi[is] - (((raw >> 10) & 0x7800) | (raw & 0x7FF)));
      return;
    case 0x12: flush_flags(); vi[1] = static_cast<u16>((clip & (raw & 0xFFFFFF)) != 0); return;                               // FCAND
    case 0x13: flush_flags(); vi[1] = static_cast<u16>(((clip | (raw & 0xFFFFFF)) & 0xFFFFFF) == 0xFFFFFF); return;         // FCOR
    case 0x16: flush_flags(); if (it) vi[it] = static_cast<u16>(status & (((raw >> 10) & 0x800) | (raw & 0x7FF))); return;  // FSAND
    case 0x17: flush_flags(); if (it) vi[it] = static_cast<u16>((status & 0xFFF) | (((raw >> 10) & 0x800) | (raw & 0x7FF))); return;  // FSOR
    case 0x1A: flush_flags(); if (it) vi[it] = static_cast<u16>((mac & 0xFFFF) & vi[is]); return;                          // FMAND
    case 0x1C: flush_flags(); if (it) vi[it] = static_cast<u16>(clip & 0xFFF); return;                                     // FCGET
    case 0x20: taken = static_cast<int>((pc + 1 + static_cast<u32>(imm11)) & 0x7FF); return;  // B
    case 0x2C: need_branch_vi(is); if (static_cast<s16>(branch_vi(is)) < 0) taken = static_cast<int>((pc + 1 + static_cast<u32>(imm11)) & 0x7FF); return;   // IBLTZ
    case 0x2D: need_branch_vi(is); if (static_cast<s16>(branch_vi(is)) > 0) taken = static_cast<int>((pc + 1 + static_cast<u32>(imm11)) & 0x7FF); return;   // IBGTZ
    case 0x2E: need_branch_vi(is); if (static_cast<s16>(branch_vi(is)) <= 0) taken = static_cast<int>((pc + 1 + static_cast<u32>(imm11)) & 0x7FF); return;  // IBLEZ
    case 0x2F: need_branch_vi(is); if (static_cast<s16>(branch_vi(is)) >= 0) taken = static_cast<int>((pc + 1 + static_cast<u32>(imm11)) & 0x7FF); return;  // IBGEZ
    case 0x40: {
      const unsigned f = raw & 63, fd = (raw >> 6) & 31;
      switch (f) {
        case 0x30: vi_backup(fd & 15); if (fd & 15) vi[fd & 15] = static_cast<u16>(vi[is] + vi[it]); return;  // IADD
        case 0x31: vi_backup(fd & 15); if (fd & 15) vi[fd & 15] = static_cast<u16>(vi[is] - vi[it]); return;  // ISUB
        case 0x32: vi_backup(it); if (it) vi[it] = static_cast<u16>(vi[is] + (static_cast<s32>(fd << 27) >> 27)); return;  // IADDI
        case 0x34: vi_backup(fd & 15); if (fd & 15) vi[fd & 15] = static_cast<u16>(vi[is] & vi[it]); return;  // IAND
        case 0x35: vi_backup(fd & 15); if (fd & 15) vi[fd & 15] = static_cast<u16>(vi[is] | vi[it]); return;  // IOR
        case 0x3C:
          if (fd == 12) {  // MOVE
            const u32 dest = (raw >> 21) & 0xF;
            need_vf(fs, dest);
            if (ft) {
              for (int k = 0; k < 4; ++k)
                if ((dest >> (3 - k)) & 1) vf[ft].w[k] = vf[fs].w[k];
            }
            vf_written(ft, dest);
            return;
          }
          if (fd != 13) break;
          [[fallthrough]];
        case 0x3E:
          if (fd == 13) {  // LQI (0x3C) / LQD (0x3E): vf[ft] from the quad vi[is] points at, which then moves
            const u32 dest = (raw >> 21) & 0xF;
            vi_backup(is);
            if (f == 0x3E && is) vi[is] = static_cast<u16>(vi[is] - 1);
            u8 m[16];
            std::memcpy(m, data + (static_cast<u32>(vi[is]) & 0x3FF) * 16, 16);
            if (ft) {
              for (int k = 0; k < 4; ++k)
                if ((dest >> (3 - k)) & 1) std::memcpy(&vf[ft].w[k], m + 4 * k, 4);
            }
            vf_written(ft, dest);
            if (f == 0x3C && is) vi[is] = static_cast<u16>(vi[is] + 1);
            return;
          }
          break;
        case 0x3D: case 0x3F:
          if (fd == 13) {  // SQI (0x3D) / SQD (0x3F): vf in the fs field, base in the ft field
            const u32 dest = (raw >> 21) & 0xF;
            need_vf(fs, dest);
            vi_backup(it);
            if (f == 0x3F && it) vi[it] = static_cast<u16>(vi[it] - 1);
            u8* p = data + (static_cast<u32>(vi[it]) & 0x3FF) * 16;
            for (int k = 0; k < 4; ++k)
              if ((dest >> (3 - k)) & 1) std::memcpy(p + 4 * k, &vf[fs].w[k], 4);
            if (f == 0x3D && it) vi[it] = static_cast<u16>(vi[it] + 1);
            return;
          }
          break;
        default: break;
      }
      lower(raw);
      return;
    }
    default: lower(raw); return;
  }
}

bool Core::step(int& pend, bool& e_next) {
  const bool stop = e_next;
  e_next = false;
  e_hit = false;
  taken = -1;
  u64 w;
  std::memcpy(&w, micro + pc * 8, 8);
  const u32 lo = static_cast<u32>(w), hi = static_cast<u32>(w >> 32);
  const bool ibit = (hi & 0x80000000u) != 0;
  Dec& dc = dec[pc];
  if (dc.raw != w) decode(dc, w);
  // (the flag pipeline is applied when something reads it: flush_flags() in the readers and at the end of the run)
  if (dc.fast) {
    // The commonest pair: a vector FMAC op (which never sets the clip flag) and an ordinary lower op.
    dc.fast(*this, dc);
    if (!ibit && !dc.lnop && !dc.dropl) lower_fast(lo);
    commit_fast(dc);
  } else {
    Pending pd;
    if (dc.ufn) dc.ufn(*this, pd, dc.udest, dc.ufs, dc.uft, dc.uacc, dc.ufd);
    else if (!dc.unop) upper(hi, pd);
    if (!ibit && !dc.lnop) {
      // A pair whose halves write the same vf register, or both the clip flag, keeps the upper result only.
      const bool both_vf = pd.vf && pd.fd && dc.lvf == pd.fd;
      const bool both_clip = pd.clip && dc.lfcset;
      if (!both_vf && !both_clip) lower_fast(lo);
    }
    if (pd.vf | pd.acc | pd.flags | pd.clip) commit(pd);
  }
  if (ibit) std::memcpy(&i, &lo, 4);  // LOI: the immediate reaches I after this pair; the upper instruction used the old value
  ++cycle;
  if (hi & 0x40000000u) e_hit = true;
  if (pend >= 0) {
    pc = static_cast<u32>(pend) & 0x7FF;
  } else {
    pc = (pc + 1) & 0x7FF;
  }
  pend = taken;
  if (stop) return true;
  if (e_hit) e_next = true;
  return false;
}

void Core::run(u32 start) {
  if (engine != Engine::Interp) run_fast(start);
  else run_interp(start);
}

void Core::run_interp(u32 start) {
  pc = start & 0x7FF;
  vi_bk_reg = -1;
  int pend = -1;
  bool e_next = false;
  for (u32 n = 0;; ++n) {
    if (n >= kMaxInstructions) {
      char b[128];
      std::snprintf(b, sizeof b, "VU1: microprogram started at %u still running after %u instructions (infinite loop?) at pc %u", start & 0x7FF,
                    kMaxInstructions, pc);
      throw Fault(b);
    }
    if (step(pend, e_next)) break;
  }
  tpc = pc;
  finish_pipes();
}

}  // namespace ps2rt::vu1
