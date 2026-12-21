// SPDX-License-Identifier: GPL-3.0-or-later
// The R3000A interpreter of the IOP.
//
// Delay slots: branches and jumps always execute the following instruction first (pc/npc pair). Load delay slots are modelled
// the way the hardware behaves: the value a load fetches reaches its register only after the *next* instruction has executed, so
// that instruction still sees the old value (compilers for MIPS I fill the slot with an independent instruction, so software
// never depends on it, but hand-written code and LWL/LWR pairs do). An LWR directly after an LWL on the same register merges
// with the value in flight, as on the chip. A write to the register of a load in flight by the following instruction wins over
// the load.
//
// Not modelled: the data cache (cache isolation makes stores vanish, nothing more), the write buffer, instruction timing beyond
// one clock per instruction, the breakpoint registers (they read back what was written and never fire), TLB-less address errors
// on kseg1 accesses from user mode (the IOP kernel runs everything in kernel mode).
#include <algorithm>
#include <cstring>

#include "ps2rt/iop_cpu.hpp"

namespace ps2rt {

IopCpu::IopCpu(IopBus& bus) : bus_(bus) {
  bus_.set_clock(&cycles);
  reset();
}

void IopCpu::reset(u32 start) {
  std::memset(r, 0, sizeof r);
  hi = lo = 0;
  sr = 0x00400000;  // BEV set, interrupts off, kernel mode
  cause = 0;
  epc = badvaddr = 0;
  ld_reg_ = ld_val_ = 0;
  delay_next_ = false;
  stop_ = false;
  jump(start);
}

void IopCpu::save(Context& c) const {
  std::memcpy(c.r, r, sizeof r);
  c.pc = pc;
  c.npc = npc;
  c.hi = hi;
  c.lo = lo;
}

void IopCpu::load(const Context& c) {
  std::memcpy(r, c.r, sizeof r);
  r[0] = 0;
  pc = c.pc;
  npc = c.npc;
  hi = c.hi;
  lo = c.lo;
  ld_reg_ = ld_val_ = 0;
  delay_next_ = false;
}

IopCpu::Snapshot IopCpu::snapshot() const {
  Snapshot s;
  save(s.ctx);
  s.ld_reg = ld_reg_;
  s.ld_val = ld_val_;
  s.delay_next = delay_next_;
  return s;
}

void IopCpu::restore(const Snapshot& s) {
  load(s.ctx);
  ld_reg_ = s.ld_reg;
  ld_val_ = s.ld_val;
  delay_next_ = s.delay_next;
}

void IopCpu::skip_to(u64 cycle) {
  if (cycle > cycles) cycles = cycle;
  bus_.advance(cycles);
}

u64 IopCpu::run(u64 budget) {
  const bool outer_stop = stop_;  // run() nests when an interrupt handler is called from inside a slice
  stop_ = false;
  u64 done = 0;
  while (done < budget && !stop_) {
    bus_.advance(cycles);
    u64 slice = budget - done;
    const u64 ev = bus_.next_event();
    if (ev != ~0ull && ev > cycles) slice = std::min<u64>(slice, ev - cycles);
    else if (ev != ~0ull) slice = std::min<u64>(slice, 1);
    u64 n = 0;
    while (n < slice && !stop_) {
      step();
      ++n;
    }
    done += n;
  }
  bus_.advance(cycles);
  stop_ = outer_stop;
  return done;
}

void IopCpu::flush_load() {
  if (ld_reg_) {
    r[ld_reg_] = ld_val_;
    ld_reg_ = 0;
  }
  r[0] = 0;
}

u32 IopCpu::read_cop0(u32 reg) const {
  switch (reg) {
    case 3: return bp_[0];
    case 5: return bp_[1];
    case 6: return bp_[2];
    case 7: return bp_[3];
    case 8: return badvaddr;
    case 9: return bp_[4];
    case 11: return bp_[5];
    case 12: return sr;
    case 13: return (cause & ~0x400u) | (bus_.irq() ? 0x400u : 0u);  // IP2 follows the interrupt controller
    case 14: return epc;
    case 15: return kPrid;
    default: return 0;
  }
}

void IopCpu::write_cop0(u32 reg, u32 v) {
  switch (reg) {
    case 3: bp_[0] = v; break;
    case 5: bp_[1] = v; break;
    case 6: bp_[2] = v; break;
    case 7: bp_[3] = v; break;
    case 9: bp_[4] = v; break;
    case 11: bp_[5] = v; break;
    case 12: sr = v & 0xF247FF3Fu; break;  // CU3..0, RE, BEV, TS, PE?, CM, PZ, SwC, IsC, IM, KUo..IEc
    case 13: cause = (cause & ~0x300u) | (v & 0x300u); break;  // only the two software interrupt bits are writable
    default: break;
  }
}

void IopCpu::exception(u32 code, u32 ipc, bool bd, u32 coproc) {
  epc = bd ? ipc - 4 : ipc;
  cause = (cause & 0x0000FF00u) | (code << 2) | (bd ? 0x80000000u : 0u) | (coproc << 28);
  sr = (sr & ~0x3Fu) | ((sr << 2) & 0x3Fu);  // push the kernel/interrupt-enable stack
  jump((sr & 0x00400000u) ? 0xBFC00180u : 0x80000080u);
}

bool IopCpu::fetch(u32 addr, u32& insn) {
  if (addr & 3) return false;
  if (const u8* p = bus_.ram_at(addr, 4)) {
    std::memcpy(&insn, p, 4);
  } else {
    insn = bus_.read(addr, 4);
  }
  return true;
}

void IopCpu::step() {
  u32 ipc = pc;
  bool bd = delay_next_;

  const u32 pending = (cause & 0x300u) | (bus_.irq() ? 0x400u : 0u);
  if ((sr & 1u) && (pending & sr & 0xFF00u)) {
    flush_load();  // the interrupted load has completed when the handler runs; a handler would otherwise see it land in its own registers
    if (hooks_ && hooks_->on_exception(*this, kInt, ipc, bd)) {
      // handled in software (the state is intact, or the hook switched to another context): execute what is at pc now
      ipc = pc;
      bd = delay_next_;
    } else {
      ++cycles;
      exception(kInt, ipc, bd);
      return;
    }
  }

  const u32 apply_val = ld_val_;
  u32 apply_reg = ld_reg_;
  ld_reg_ = 0;
  delay_next_ = false;
  ++cycles;

  u32 insn;
  if (!fetch(ipc, insn)) {
    badvaddr = ipc;
    if (hooks_ && hooks_->on_exception(*this, kAdEL, ipc, bd)) return;
    exception(kAdEL, ipc, bd);
    return;
  }
  pc = npc;
  npc = pc + 4;

  auto wr = [&](u32 rd, u32 v) {
    if (rd) {
      r[rd] = v;
      if (rd == apply_reg) apply_reg = 0;
    }
  };
  auto raise = [&](u32 code, u32 cp = 0) {
    if (apply_reg) {
      r[apply_reg] = apply_val;
      apply_reg = 0;
    }
    if (hooks_ && hooks_->on_exception(*this, code, ipc, bd)) return;
    exception(code, ipc, bd, cp);
  };
  auto ldv = [&](u32 rt, u32 v) {
    if (rt) {
      ld_reg_ = rt;
      ld_val_ = v;
    }
  };
  auto read_mem = [&](u32 addr, unsigned size, u32& out) {
    if (size > 1 && (addr & (size - 1))) {
      badvaddr = addr;
      raise(kAdEL);
      return false;
    }
    if (const u8* p = bus_.ram_at(addr, size)) {
      out = 0;
      std::memcpy(&out, p, size);
      return true;
    }
    out = bus_.read(addr, size);
    return true;
  };
  auto write_mem = [&](u32 addr, unsigned size, u32 v) {
    if (size > 1 && (addr & (size - 1))) {
      badvaddr = addr;
      raise(kAdES);
      return false;
    }
    if (sr & 0x10000u) return true;  // isolated cache: the store goes to the cache only
    if (u8* p = bus_.ram_at(addr, size)) {
      std::memcpy(p, &v, size);
      return true;
    }
    bus_.write(addr, size, v);
    return true;
  };
  auto branch = [&](bool taken, u32 target) {
    delay_next_ = true;
    if (taken) npc = target;
  };

  const u32 op = insn >> 26, rs = (insn >> 21) & 31, rt = (insn >> 16) & 31, rd = (insn >> 11) & 31, sa = (insn >> 6) & 31;
  const u32 imm = insn & 0xFFFF;
  const s32 simm = static_cast<s16>(imm);
  const u32 a = r[rs], b = r[rt];
  const u32 btarget = pc + (static_cast<u32>(simm) << 2);  // pc is the delay slot's address here

  switch (op) {
    case 0x00:  // SPECIAL
      switch (insn & 0x3F) {
        case 0x00: wr(rd, b << sa); break;
        case 0x02: wr(rd, b >> sa); break;
        case 0x03: wr(rd, static_cast<u32>(static_cast<s32>(b) >> sa)); break;
        case 0x04: wr(rd, b << (a & 31)); break;
        case 0x06: wr(rd, b >> (a & 31)); break;
        case 0x07: wr(rd, static_cast<u32>(static_cast<s32>(b) >> (a & 31))); break;
        case 0x08: branch(true, a); break;
        case 0x09: {
          const u32 t = a;
          wr(rd, ipc + 8);
          branch(true, t);
          break;
        }
        case 0x0C:
          raise(kSys);
          return;
        case 0x0D:
          raise(kBp);
          return;
        case 0x10: wr(rd, hi); break;
        case 0x11: hi = a; break;
        case 0x12: wr(rd, lo); break;
        case 0x13: lo = a; break;
        case 0x18: {
          const s64 p = static_cast<s64>(static_cast<s32>(a)) * static_cast<s64>(static_cast<s32>(b));
          lo = static_cast<u32>(p);
          hi = static_cast<u32>(static_cast<u64>(p) >> 32);
          break;
        }
        case 0x19: {
          const u64 p = static_cast<u64>(a) * static_cast<u64>(b);
          lo = static_cast<u32>(p);
          hi = static_cast<u32>(p >> 32);
          break;
        }
        case 0x1A: {  // DIV: the results for a zero divisor and for INT_MIN / -1 are what the hardware produces
          const s32 n = static_cast<s32>(a), d = static_cast<s32>(b);
          if (d == 0) {
            lo = n < 0 ? 1u : 0xFFFFFFFFu;
            hi = a;
          } else if (n == INT32_MIN && d == -1) {
            lo = 0x80000000u;
            hi = 0;
          } else {
            lo = static_cast<u32>(n / d);
            hi = static_cast<u32>(n % d);
          }
          break;
        }
        case 0x1B:
          if (b == 0) {
            lo = 0xFFFFFFFFu;
            hi = a;
          } else {
            lo = a / b;
            hi = a % b;
          }
          break;
        case 0x20: {
          const s64 s = static_cast<s64>(static_cast<s32>(a)) + static_cast<s64>(static_cast<s32>(b));
          if (s != static_cast<s32>(s)) {
            raise(kOv);
            return;
          }
          wr(rd, static_cast<u32>(s));
          break;
        }
        case 0x21: wr(rd, a + b); break;
        case 0x22: {
          const s64 s = static_cast<s64>(static_cast<s32>(a)) - static_cast<s64>(static_cast<s32>(b));
          if (s != static_cast<s32>(s)) {
            raise(kOv);
            return;
          }
          wr(rd, static_cast<u32>(s));
          break;
        }
        case 0x23: wr(rd, a - b); break;
        case 0x24: wr(rd, a & b); break;
        case 0x25: wr(rd, a | b); break;
        case 0x26: wr(rd, a ^ b); break;
        case 0x27: wr(rd, ~(a | b)); break;
        case 0x2A: wr(rd, static_cast<s32>(a) < static_cast<s32>(b) ? 1u : 0u); break;
        case 0x2B: wr(rd, a < b ? 1u : 0u); break;
        default:
          raise(kRI);
          return;
      }
      break;
    case 0x01: {  // REGIMM: the hardware decodes bit 16 (ge) and bits 20..17 == 1000 (link) only
      const bool ge = (rt & 1) != 0, link = (rt & 0x1E) == 0x10;
      const bool neg = static_cast<s32>(a) < 0;
      if (link) wr(31, ipc + 8);
      branch(ge ? !neg : neg, btarget);
      break;
    }
    case 0x02: branch(true, (pc & 0xF0000000u) | ((insn & 0x03FFFFFFu) << 2)); break;
    case 0x03:
      wr(31, ipc + 8);
      branch(true, (pc & 0xF0000000u) | ((insn & 0x03FFFFFFu) << 2));
      break;
    case 0x04: branch(a == b, btarget); break;
    case 0x05: branch(a != b, btarget); break;
    case 0x06: branch(static_cast<s32>(a) <= 0, btarget); break;
    case 0x07: branch(static_cast<s32>(a) > 0, btarget); break;
    case 0x08: {
      const s64 s = static_cast<s64>(static_cast<s32>(a)) + simm;
      if (s != static_cast<s32>(s)) {
        raise(kOv);
        return;
      }
      wr(rt, static_cast<u32>(s));
      break;
    }
    case 0x09: wr(rt, a + static_cast<u32>(simm)); break;
    case 0x0A: wr(rt, static_cast<s32>(a) < simm ? 1u : 0u); break;
    case 0x0B: wr(rt, a < static_cast<u32>(simm) ? 1u : 0u); break;
    case 0x0C: wr(rt, a & imm); break;
    case 0x0D: wr(rt, a | imm); break;
    case 0x0E: wr(rt, a ^ imm); break;
    case 0x0F: wr(rt, imm << 16); break;
    case 0x10:  // COP0
      if (rs == 0x00) {
        ldv(rt, read_cop0(rd));  // MFC0 is a load as far as the delay slot goes
      } else if (rs == 0x04) {
        write_cop0(rd, b);
      } else if ((insn & 0x02000000u) && (insn & 0x3F) == 0x10) {  // RFE
        sr = (sr & ~0xFu) | ((sr >> 2) & 0xFu);
      } else {
        raise(kRI);
        return;
      }
      break;
    case 0x11:
    case 0x12:
    case 0x13:  // the IOP has no FPU, GTE or coprocessor 3
    case 0x30: case 0x31: case 0x32: case 0x33:
    case 0x38: case 0x39: case 0x3A: case 0x3B:
      raise(kCpU, op & 3);
      return;
    case 0x20: {
      u32 v;
      if (!read_mem(a + static_cast<u32>(simm), 1, v)) return;
      ldv(rt, static_cast<u32>(static_cast<s32>(static_cast<s8>(v))));
      break;
    }
    case 0x21: {
      u32 v;
      if (!read_mem(a + static_cast<u32>(simm), 2, v)) return;
      ldv(rt, static_cast<u32>(static_cast<s32>(static_cast<s16>(v))));
      break;
    }
    case 0x22: {  // LWL
      const u32 addr = a + static_cast<u32>(simm);
      u32 w;
      if (!read_mem(addr & ~3u, 4, w)) return;
      const u32 old = (rt == apply_reg) ? apply_val : r[rt];
      const u32 s = (addr & 3) * 8;
      ldv(rt, (old & (0x00FFFFFFu >> s)) | (w << (24 - s)));
      break;
    }
    case 0x23: {
      u32 v;
      if (!read_mem(a + static_cast<u32>(simm), 4, v)) return;
      ldv(rt, v);
      break;
    }
    case 0x24: {
      u32 v;
      if (!read_mem(a + static_cast<u32>(simm), 1, v)) return;
      ldv(rt, v & 0xFF);
      break;
    }
    case 0x25: {
      u32 v;
      if (!read_mem(a + static_cast<u32>(simm), 2, v)) return;
      ldv(rt, v & 0xFFFF);
      break;
    }
    case 0x26: {  // LWR
      const u32 addr = a + static_cast<u32>(simm);
      u32 w;
      if (!read_mem(addr & ~3u, 4, w)) return;
      const u32 old = (rt == apply_reg) ? apply_val : r[rt];
      const u32 s = (addr & 3) * 8;
      ldv(rt, (old & (0xFFFFFF00u << (24 - s))) | (w >> s));
      break;
    }
    case 0x28:
      if (!write_mem(a + static_cast<u32>(simm), 1, b & 0xFF)) return;
      break;
    case 0x29:
      if (!write_mem(a + static_cast<u32>(simm), 2, b & 0xFFFF)) return;
      break;
    case 0x2A: {  // SWL
      const u32 addr = a + static_cast<u32>(simm);
      u32 w;
      if (!read_mem(addr & ~3u, 4, w)) return;
      const u32 s = (addr & 3) * 8;
      if (!write_mem(addr & ~3u, 4, (w & (0xFFFFFF00u << s)) | (b >> (24 - s)))) return;
      break;
    }
    case 0x2B:
      if (!write_mem(a + static_cast<u32>(simm), 4, b)) return;
      break;
    case 0x2E: {  // SWR
      const u32 addr = a + static_cast<u32>(simm);
      u32 w;
      if (!read_mem(addr & ~3u, 4, w)) return;
      const u32 s = (addr & 3) * 8;
      if (!write_mem(addr & ~3u, 4, (w & (0x00FFFFFFu >> (24 - s))) | (b << s))) return;
      break;
    }
    case 0x3F:  // the HLE trap
      if (hooks_) {
        if (apply_reg) r[apply_reg] = apply_val;
        pc = ipc;  // the hook sees the address of the trap and decides where execution continues
        npc = ipc + 4;
        hooks_->on_trap(*this, insn & 0x03FFFFFFu);
        r[0] = 0;
        return;
      }
      raise(kRI);
      return;
    default:
      raise(kRI);
      return;
  }
  if (apply_reg) r[apply_reg] = apply_val;
  r[0] = 0;
}

}  // namespace ps2rt
