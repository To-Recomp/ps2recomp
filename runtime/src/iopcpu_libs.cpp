// SPDX-License-Identifier: GPL-3.0-or-later
// The IOP kernel libraries the modules import, implemented in C++ by (library, ordinal). Ordinals and signatures follow the public
// ps2sdk headers (iop/system/*/include, exports.tab); error codes are those of kerr.h. SIF is in iopcpu_sif.cpp.
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "ps2rt/iop.hpp"
#include "ps2rt/iop_runtime.hpp"

namespace ps2rt {

namespace {

using TState = IopRuntime::TState;
using Thread = IopRuntime::Thread;

constexpr s32 KE_OK = 0, KE_CPUDI = -102, KE_ILLEGAL_CONTEXT = -100, KE_ILLEGAL_INTRCODE = -101, KE_FOUND_HANDLER = -104, KE_NOTFOUND_HANDLER = -105,
              KE_NO_TIMER = -150, KE_ILLEGAL_TIMERID = -151, KE_ILLEGAL_SOURCE = -152, KE_ILLEGAL_PRESCALE = -153, KE_TIMER_BUSY = -154,
              KE_TIMER_NOT_SETUP = -155, KE_TIMER_NOT_INUSE = -156, KE_LIBRARY_FOUND = -212, KE_NO_MEMORY = -400, KE_ILLEGAL_PRIORITY = -403,
              KE_ILLEGAL_STACK_SIZE = -404, KE_ILLEGAL_MODE = -405, KE_ILLEGAL_THID = -406, KE_UNKNOWN_THID = -407, KE_UNKNOWN_SEMID = -408,
              KE_UNKNOWN_EVFID = -409, KE_UNKNOWN_MBXID = -410, KE_DORMANT = -413, KE_NOT_DORMANT = -414, KE_NOT_SUSPEND = -415, KE_NOT_WAIT = -416,
              KE_RELEASE_WAIT = -418, KE_SEMA_ZERO = -419, KE_SEMA_OVF = -420, KE_EVF_COND = -421, KE_EVF_MULTI = -422, KE_EVF_ILPAT = -423,
              KE_MBOX_NOMSG = -424, KE_WAIT_DELETE = -425, KE_ILLEGAL_MEMBLOCK = -426;

// ---- helpers ------------------------------------------------------------------------------------------------------------

Thread* thread_arg(IopRuntime& rt, s32 id) { return id == 0 ? rt.cur() : rt.thread_by_id(id); }

std::string lib_name(IopCpu& cpu, u32 at) {
  std::string s;
  for (u32 i = 0; i < 8; ++i) {
    const u8 ch = cpu.load8(at + i);
    if (!ch) break;
    s.push_back(static_cast<char>(ch));
  }
  return s;
}

// The kernel's view of the interrupt lines: lines >= 32 are the DMA channels' completion interrupts, enabled in DICR/DICR2.
void set_intr_enabled(IopRuntime& rt, u32 irq, bool on, bool* previous) {
  IopBus& bus = rt.bus();
  if (irq < 32) {
    const u32 bit = 1u << irq;
    if (previous) *previous = (bus.imask() & bit) != 0;
    bus.set_imask(on ? (bus.imask() | bit) : (bus.imask() & ~bit));
    return;
  }
  const u32 ch = irq < 40 ? irq - 32 : irq - 33;
  if (ch >= 14) return;
  const u32 reg = ch < 7 ? 0x1F8010F4u : 0x1F801574u;
  const u32 k = ch < 7 ? ch : ch - 7;
  u32 v = bus.read(reg, 4) & 0x00FFFFFFu;  // the flag bits (24..30) clear when written as ones: keep them out
  if (previous) *previous = (v & (1u << (16 + k))) != 0;
  if (on) v |= 1u << (16 + k);
  else v &= ~(1u << (16 + k));
  if (on && ch < 7) v |= 1u << 23;  // DICR's master enable
  bus.write(reg, 4, v);
  if (on) bus.set_imask(bus.imask() | 8u);  // all DMA completions arrive through I_STAT bit 3
}

// ---- C library formatting -----------------------------------------------------------------------------------------------

// Where the variadic arguments of a printf-like call are: in the argument registers/stack of the call, or behind a va_list.
struct ArgSrc {
  IopCpu* cpu;
  HleCall* call = nullptr;
  unsigned index = 0;  // call: argument index; va_list: byte offset
  u32 ap = 0;
  u32 next() {
    if (call) return call->arg(index++);
    const u32 v = cpu->load32(ap);
    ap += 4;
    return v;
  }
  u64 next64() {  // o32 passes 64-bit values in an even-aligned pair of slots
    if (call) {
      if (index & 1) ++index;
    } else if (ap & 4) {
      ap += 4;
    }
    const u32 lo = next(), hi = next();
    return (static_cast<u64>(hi) << 32) | lo;
  }
};

std::string guest_format(IopCpu& cpu, u32 fmt, ArgSrc& args) {
  std::string out;
  for (u32 p = fmt;; ++p) {
    const char ch = static_cast<char>(cpu.load8(p));
    if (!ch) break;
    if (ch != '%') {
      out.push_back(ch);
      continue;
    }
    std::string flags;
    int width = 0, prec = -1;
    bool star_w = false;
    ++p;
    for (;; ++p) {
      const char f = static_cast<char>(cpu.load8(p));
      if (f == '-' || f == '+' || f == ' ' || f == '#' || f == '0') flags.push_back(f);
      else break;
    }
    if (cpu.load8(p) == '*') {
      width = static_cast<s32>(args.next());
      star_w = true;
      if (width < 0) {
        flags.push_back('-');
        width = -width;
      }
      ++p;
    } else {
      while (cpu.load8(p) >= '0' && cpu.load8(p) <= '9') width = width * 10 + (cpu.load8(p++) - '0');
    }
    (void)star_w;
    if (cpu.load8(p) == '.') {
      ++p;
      prec = 0;
      if (cpu.load8(p) == '*') {
        prec = static_cast<s32>(args.next());
        ++p;
      } else {
        while (cpu.load8(p) >= '0' && cpu.load8(p) <= '9') prec = prec * 10 + (cpu.load8(p++) - '0');
      }
    }
    int longs = 0;
    for (;; ++p) {
      const char l = static_cast<char>(cpu.load8(p));
      if (l == 'l' || l == 'q' || l == 'L') ++longs;
      else if (l == 'h' || l == 'z' || l == 't' || l == 'j') continue;
      else break;
    }
    const char conv = static_cast<char>(cpu.load8(p));
    if (!conv) break;
    char tmp[512];
    std::string spec = "%" + flags + "*.*";
    switch (conv) {
      case '%': out.push_back('%'); break;
      case 'd':
      case 'i': {
        if (longs >= 2) {
          const long long v = static_cast<long long>(args.next64());
          std::snprintf(tmp, sizeof tmp, (spec + "lld").c_str(), width, prec, v);
        } else {
          const int v = static_cast<s32>(args.next());
          std::snprintf(tmp, sizeof tmp, (spec + "d").c_str(), width, prec, v);
        }
        out += tmp;
        break;
      }
      case 'u':
      case 'x':
      case 'X':
      case 'o': {
        if (longs >= 2) {
          const unsigned long long v = args.next64();
          std::snprintf(tmp, sizeof tmp, (spec + "ll" + conv).c_str(), width, prec, v);
        } else {
          const unsigned v = args.next();
          std::snprintf(tmp, sizeof tmp, (spec + conv).c_str(), width, prec, v);
        }
        out += tmp;
        break;
      }
      case 'p': {
        std::snprintf(tmp, sizeof tmp, "%*.*x", width, prec, args.next());
        out += tmp;
        break;
      }
      case 'c': {
        std::string one(1, static_cast<char>(args.next()));
        std::snprintf(tmp, sizeof tmp, ("%" + flags + "*s").c_str(), width, one.c_str());
        out += tmp;
        break;
      }
      case 's': {
        const u32 sp = args.next();
        std::string s;
        if (!sp) {
          s = "(null)";
        } else {
          for (u32 k = 0; k < 4096; ++k) {
            const u8 c2 = cpu.load8(sp + k);
            if (!c2 || (prec >= 0 && static_cast<int>(k) >= prec)) break;
            s.push_back(static_cast<char>(c2));
          }
        }
        std::snprintf(tmp, sizeof tmp, ("%" + flags + "*s").c_str(), width, s.c_str());
        out += tmp;
        break;
      }
      default:  // floating point and the rest do not exist in the IOP's C library
        out.push_back('%');
        out.push_back(conv);
        break;
    }
  }
  return out;
}

void store_string(IopCpu& cpu, u32 dst, const std::string& s) {
  for (size_t i = 0; i < s.size(); ++i) cpu.store8(dst + static_cast<u32>(i), static_cast<u8>(s[i]));
  cpu.store8(dst + static_cast<u32>(s.size()), 0);
}

void emit_log(HleCall& c, const std::string& s) {
  if (c.rt.iop().log_enabled()) std::fprintf(stderr, "[iop module] %s", s.c_str());
}

u8 ctype_flags(int ch) {  // newlib's classes: 1 upper, 2 lower, 4 digit, 8 space, 0x10 punct, 0x20 control, 0x40 hex, 0x80 blank
  u8 f = 0;
  if (ch >= 'A' && ch <= 'Z') f |= 1;
  if (ch >= 'a' && ch <= 'z') f |= 2;
  if (ch >= '0' && ch <= '9') f |= 4;
  if ((ch >= 9 && ch <= 13) || ch == ' ') f |= 8;
  if (ch > 32 && ch < 127 && !(f & 7)) f |= 0x10;
  if (ch < 32 || ch == 127) f |= 0x20;
  if ((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f') || (ch >= 'A' && ch <= 'F')) f |= 0x40;
  if (ch == ' ') f |= 0x80;
  return f;
}

u32 guest_strtol(IopCpu& cpu, u32 s, u32 endp, int base, bool is_signed) {
  u32 p = s;
  while (ctype_flags(cpu.load8(p)) & 8) ++p;
  bool neg = false;
  if (cpu.load8(p) == '-' || cpu.load8(p) == '+') neg = cpu.load8(p++) == '-';
  if ((base == 0 || base == 16) && cpu.load8(p) == '0' && (cpu.load8(p + 1) | 0x20) == 'x') {
    p += 2;
    base = 16;
  } else if (base == 0) {
    base = cpu.load8(p) == '0' ? 8 : 10;
  }
  u32 v = 0;
  bool any = false;
  for (;; ++p) {
    const int ch = cpu.load8(p);
    int d;
    if (ch >= '0' && ch <= '9') d = ch - '0';
    else if (ch >= 'a' && ch <= 'z') d = ch - 'a' + 10;
    else if (ch >= 'A' && ch <= 'Z') d = ch - 'A' + 10;
    else break;
    if (d >= base) break;
    v = v * static_cast<u32>(base) + static_cast<u32>(d);
    any = true;
  }
  if (endp) cpu.store32(endp, any ? p : s);
  (void)is_signed;
  return neg ? 0u - v : v;
}

// ---- the library table --------------------------------------------------------------------------------------------------

#define HLE [](HleCall & c)

void thread_wake_for_sleep(IopRuntime& rt, Thread& t) {
  if (t.state == TState::Wait && t.wait_type == IopRuntime::kWaitSleep) rt.wake(t, 0);
  else ++t.wakeup_count;
}

void sema_signal(IopRuntime& rt, IopRuntime::Sema& s, HleCall& c) {
  if (!s.waiters.empty()) {
    auto pick = s.waiters.begin();
    if (s.attr & 1) {  // SA_THPRI: the highest-priority waiter first
      for (auto it = s.waiters.begin(); it != s.waiters.end(); ++it) {
        if (rt.thread_by_id(*it) && rt.thread_by_id(*pick) && rt.thread_by_id(*it)->prio < rt.thread_by_id(*pick)->prio) pick = it;
      }
    }
    const s32 id = *pick;
    s.waiters.erase(pick);
    if (Thread* t = rt.thread_by_id(id)) rt.wake(*t, 0);
    c.set(KE_OK);
  } else if (s.count < s.max) {
    ++s.count;
    c.set(KE_OK);
  } else {
    c.set(KE_SEMA_OVF);
  }
}

bool evf_satisfied(const IopRuntime::Evf& e, u32 bits, u32 mode) { return (mode & 1) ? (e.value & bits) != 0 : (e.value & bits) == bits; }

void evf_check(IopRuntime& rt, IopRuntime::Evf& e) {
  for (auto it = e.waiters.begin(); it != e.waiters.end();) {
    Thread* t = rt.thread_by_id(*it);
    if (!t) {
      it = e.waiters.erase(it);
      continue;
    }
    if (evf_satisfied(e, t->evf_bits, t->evf_mode)) {
      if (t->evf_res) rt.cpu().store32(t->evf_res, e.value);
      if (t->evf_mode & 0x10) e.value = 0;
      rt.wake(*t, KE_OK);
      it = e.waiters.erase(it);
    } else {
      ++it;
    }
  }
}

// timrman: the six hardware counters
struct TimerCaps {
  u32 addr;
  u32 sources, size, max_prescale, irq;
};
constexpr TimerCaps kTimerCaps[6] = {{0x1F801100, 0xB, 16, 1, 4},  {0x1F801110, 0xD, 16, 1, 5},  {0x1F801120, 0x1, 16, 8, 6},
                                     {0x1F801480, 0x5, 32, 1, 14}, {0x1F801490, 0x1, 32, 256, 15}, {0x1F8014A0, 0x1, 32, 256, 16}};

s32 timer_index(s32 timid) {
  const u32 idx = (static_cast<u32>(timid) >> 28) - 1;
  return idx < 6 ? static_cast<s32>(idx) : -1;
}

const HleEntry kTable[] = {
    // ---- loadcore ----
    {"loadcore", 3, "GetLoadcoreInternalData", HLE {
       if (!c.rt.loadcore_data_) c.rt.loadcore_data_ = c.rt.sysmem_alloc(0x100);
       c.ret = c.rt.loadcore_data_;
     }},
    {"loadcore", 4, "FlushIcache", HLE { c.set(0); }},
    {"loadcore", 5, "FlushDcache", HLE { c.set(0); }},
    {"loadcore", 6, "RegisterLibraryEntries", HLE {
       const u32 table = c.arg(0);
       const std::string name = lib_name(c.cpu, table + 12);
       if (c.rt.exports_.count(name)) {
         c.set(KE_LIBRARY_FOUND);
         return;
       }
       std::vector<u32> entries;
       for (u32 i = 0; i < 1024; ++i) {
         const u32 f = c.cpu.load32(table + 0x14 + 4 * i);
         if (!f && i > 3) break;  // the table ends with a zero word; entries 0..3 may legitimately be empty
         entries.push_back(f);
       }
       while (!entries.empty() && entries.back() == 0) entries.pop_back();
       c.rt.exports_[name] = std::move(entries);
       c.set(KE_OK);
     }},
    {"loadcore", 7, "ReleaseLibraryEntries", HLE {
       c.rt.exports_.erase(lib_name(c.cpu, c.arg(0) + 12));
       c.set(KE_OK);
     }},
    {"loadcore", 8, "LinkLibraryEntries", HLE { c.set(0); }},
    {"loadcore", 9, "UnLinkLibraryEntries", HLE { c.set(0); }},
    {"loadcore", 12, "QueryBootMode", HLE { c.set(0); }},
    {"loadcore", 13, "RegisterBootMode", HLE { c.set(0); }},
    {"loadcore", 20, "AddRebootNotifyHandler", HLE { c.set(0); }},
    {"loadcore", 21, "SetCacheCtrl", HLE { c.set(0); }},
    {"loadcore", 27, "SetRebootTimeLibraryHandlingMode", HLE { c.set(0); }},

    // ---- sysmem ----
    {"sysmem", 3, "GetSysmemInternalData", HLE { c.set(0); }},
    {"sysmem", 4, "AllocSysMemory", HLE {
       const u32 mode = c.arg(0), size = c.arg(1), at = c.arg(2);
       if (mode == 2) c.ret = c.rt.mem(at, size) ? at : 0;  // ALLOC_ADDRESS: only where the memory exists (not tracked)
       else c.ret = c.rt.sysmem_alloc(size);
     }},
    {"sysmem", 5, "FreeSysMemory", HLE { c.set(c.rt.sysmem_free(c.arg(0)) ? 0 : KE_ILLEGAL_MEMBLOCK); }},
    {"sysmem", 6, "QueryMemSize", HLE { c.ret = kIopRamBytes; }},
    {"sysmem", 7, "QueryMaxFreeMemSize", HLE { c.ret = c.rt.iop().free_memory(); }},
    {"sysmem", 8, "QueryTotalFreeMemSize", HLE { c.ret = c.rt.iop().free_memory(); }},
    {"sysmem", 9, "QueryBlockTopAddress", HLE {
       c.ret = c.rt.sysmem_block_size(c.arg(0)) ? c.arg(0) : 0xFFFFFFFFu;  // only the start of a block is recognised
     }},
    {"sysmem", 10, "QueryBlockSize", HLE {
       const u32 sz = c.rt.sysmem_block_size(c.arg(0));
       c.set(sz ? static_cast<s32>(sz) : KE_ILLEGAL_MEMBLOCK);
     }},
    {"sysmem", 14, "Kprintf", HLE {
       ArgSrc a{&c.cpu, &c, 1};
       const std::string s = guest_format(c.cpu, c.arg(0), a);
       emit_log(c, s);
       c.ret = static_cast<u32>(s.size());
     }},
    {"sysmem", 15, "KprintfSet", HLE { c.set(0); }},

    // ---- intrman ----
    {"intrman", 3, "GetIntrmanInternalData", HLE { c.set(0); }},
    {"intrman", 4, "RegisterIntrHandler", HLE {
       const u32 irq = c.arg(0);
       if (irq >= 0x40) {
         c.set(KE_ILLEGAL_INTRCODE);
         return;
       }
       if (c.rt.intr_handlers_.count(irq)) {
         c.set(KE_FOUND_HANDLER);
         return;
       }
       c.rt.intr_handlers_[irq] = {c.arg(2), c.arg(3), c.cpu.r[28]};
       c.set(KE_OK);
     }},
    {"intrman", 5, "ReleaseIntrHandler", HLE {
       c.set(c.rt.intr_handlers_.erase(c.arg(0)) ? KE_OK : KE_NOTFOUND_HANDLER);
     }},
    {"intrman", 6, "EnableIntr", HLE {
       if (c.arg(0) >= 0x40) {
         c.set(KE_ILLEGAL_INTRCODE);
         return;
       }
       set_intr_enabled(c.rt, c.arg(0), true, nullptr);
       c.set(KE_OK);
     }},
    {"intrman", 7, "DisableIntr", HLE {
       if (c.arg(0) >= 0x40) {
         c.set(KE_ILLEGAL_INTRCODE);
         return;
       }
       bool prev = false;
       set_intr_enabled(c.rt, c.arg(0), false, &prev);
       if (c.arg(1)) c.cpu.store32(c.arg(1), prev ? 1 : 0);
       c.set(KE_OK);
     }},
    {"intrman", 8, "CpuDisableIntr", HLE {
       c.set((c.cpu.sr & 1) ? 0 : KE_CPUDI);
       c.cpu.sr &= ~1u;
     }},
    {"intrman", 9, "CpuEnableIntr", HLE {
       c.cpu.sr |= 1u;
       c.set(0);
     }},
    {"intrman", 10, "CpuDisableIntr", HLE { c.set(0), c.cpu.sr &= ~1u; }},
    {"intrman", 11, "CpuEnableIntr", HLE { c.set(0), c.cpu.sr |= 1u; }},
    {"intrman", 14, "CpuInvokeInKmode", HLE {  // fn(a1, a2, a3) in kernel mode: everything already is
       const u32 fn = c.arg(0);
       c.cpu.r[4] = c.cpu.r[5];
       c.cpu.r[5] = c.cpu.r[6];
       c.cpu.r[6] = c.cpu.r[7];
       c.cpu.jump(fn);
       c.rt.set_switched();
     }},
    {"intrman", 15, "DisableDispatchIntr", HLE { c.set(0); }},
    {"intrman", 16, "EnableDispatchIntr", HLE { c.set(0); }},
    {"intrman", 17, "CpuSuspendIntr", HLE {
       const u32 was = c.cpu.sr & 1;
       if (c.arg(0)) c.cpu.store32(c.arg(0), was);
       c.cpu.sr &= ~1u;
       c.set(was ? KE_OK : KE_CPUDI);
     }},
    {"intrman", 18, "CpuResumeIntr", HLE {
       c.cpu.sr = (c.cpu.sr & ~1u) | (c.arg(0) & 1);
       c.set(KE_OK);
     }},
    {"intrman", 19, "CpuSuspendIntr", HLE {
       const u32 was = c.cpu.sr & 1;
       if (c.arg(0)) c.cpu.store32(c.arg(0), was);
       c.cpu.sr &= ~1u;
       c.set(was ? KE_OK : KE_CPUDI);
     }},
    {"intrman", 20, "CpuResumeIntr", HLE {
       c.cpu.sr = (c.cpu.sr & ~1u) | (c.arg(0) & 1);
       c.set(KE_OK);
     }},
    {"intrman", 23, "QueryIntrContext", HLE { c.set(c.rt.in_interrupt() ? 1 : 0); }},
    {"intrman", 24, "QueryIntrStack", HLE { c.set(0); }},
    {"intrman", 25, "iCatchMultiIntr", HLE { c.set(0); }},
    {"intrman", 28, "SetNewCtxCb", HLE { c.set(0); }},
    {"intrman", 29, "ResetNewCtxCb", HLE { c.set(0); }},
    {"intrman", 30, "SetShouldPreemptCb", HLE { c.set(0); }},
    {"intrman", 31, "ResetShouldPreemptCb", HLE { c.set(0); }},

    // ---- thbase ----
    {"thbase", 3, "GetThreadmanData", HLE { c.set(0); }},
    {"thbase", 4, "CreateThread", HLE {
       const u32 p = c.arg(0);
       const u32 prio = c.cpu.load32(p + 16), stack_size = c.cpu.load32(p + 12);
       if (prio < 1 || prio > 126) {
         c.set(KE_ILLEGAL_PRIORITY);
         return;
       }
       if (stack_size < 0x100 || stack_size > 0x100000) {
         c.set(KE_ILLEGAL_STACK_SIZE);
         return;
       }
       Thread t;
       t.id = c.rt.next_id_++;
       t.attr = c.cpu.load32(p);
       t.option = c.cpu.load32(p + 4);
       t.entry = c.cpu.load32(p + 8);
       t.stack_size = stack_size;
       t.stack = c.rt.sysmem_alloc(stack_size);
       if (!t.stack) {
         c.set(KE_NO_MEMORY);
         return;
       }
       t.init_prio = t.prio = static_cast<s32>(prio);
       t.gp = c.cpu.r[28];  // the creator's global pointer: the kernel gives every thread its module's
       t.name = "thread" + std::to_string(t.id);
       const s32 id = t.id;
       c.rt.threads_.emplace(id, std::move(t));
       c.set(id);
     }},
    {"thbase", 5, "DeleteThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) {
         c.set(KE_UNKNOWN_THID);
         return;
       }
       if (t->state != TState::Dormant) {
         c.set(KE_NOT_DORMANT);
         return;
       }
       c.rt.sysmem_free(t->stack);
       c.rt.threads_.erase(t->id);
       c.set(KE_OK);
     }},
    {"thbase", 6, "StartThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) {
         c.set(KE_UNKNOWN_THID);
         return;
       }
       if (t->state != TState::Dormant) {
         c.set(KE_NOT_DORMANT);
         return;
       }
       std::memset(&t->ctx, 0, sizeof t->ctx);
       t->ctx.r[4] = c.arg(1);
       t->ctx.r[28] = t->gp;
       t->ctx.r[29] = t->stack + t->stack_size - 16;
       t->ctx.r[31] = IopRuntime::kThreadExitAddr;
       t->ctx.pc = t->entry;
       t->ctx.npc = t->entry + 4;
       t->prio = t->init_prio;
       t->wakeup_count = 0;
       t->ie = 1;
       c.rt.make_ready(*t);
       c.rt.need_resched();
       c.set(KE_OK);
     }},
    {"thbase", 7, "StartThreadArgs", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) {
         c.set(KE_UNKNOWN_THID);
         return;
       }
       if (t->state != TState::Dormant) {
         c.set(KE_NOT_DORMANT);
         return;
       }
       std::memset(&t->ctx, 0, sizeof t->ctx);
       t->ctx.r[4] = c.arg(1);
       t->ctx.r[5] = c.arg(2);
       t->ctx.r[28] = t->gp;
       t->ctx.r[29] = t->stack + t->stack_size - 16;
       t->ctx.r[31] = IopRuntime::kThreadExitAddr;
       t->ctx.pc = t->entry;
       t->ctx.npc = t->entry + 4;
       t->prio = t->init_prio;
       t->wakeup_count = 0;
       t->ie = 1;
       c.rt.make_ready(*t);
       c.rt.need_resched();
       c.set(KE_OK);
     }},
    {"thbase", 8, "ExitThread", HLE {
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       c.rt.thread_exit_current(false);
     }},
    {"thbase", 9, "ExitDeleteThread", HLE {
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       c.rt.thread_exit_current(true);
     }},
    {"thbase", 10, "TerminateThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t == c.rt.cur()) c.set(KE_ILLEGAL_THID);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else {
         c.rt.kill_thread(*t);
         c.set(KE_OK);
       }
     }},
    {"thbase", 11, "iTerminateThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t == c.rt.cur()) c.set(KE_ILLEGAL_THID);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else {
         c.rt.kill_thread(*t);
         c.set(KE_OK);
       }
     }},
    {"thbase", 12, "DisableDispatchThread", HLE {
       c.rt.dispatch_disabled_ = true;
       c.set(0);
     }},
    {"thbase", 13, "EnableDispatchThread", HLE {
       c.rt.dispatch_disabled_ = false;
       c.rt.need_resched();
       c.set(0);
     }},
    {"thbase", 14, "ChangeThreadPriority", HLE {
       Thread* t = thread_arg(c.rt, static_cast<s32>(c.arg(0)));
       const s32 prio = static_cast<s32>(c.arg(1));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (prio < 1 || prio > 126) c.set(KE_ILLEGAL_PRIORITY);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else {
         t->prio = prio;
         c.rt.need_resched();
         c.set(KE_OK);
       }
     }},
    {"thbase", 15, "iChangeThreadPriority", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       const s32 prio = static_cast<s32>(c.arg(1));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (prio < 1 || prio > 126) c.set(KE_ILLEGAL_PRIORITY);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else {
         t->prio = prio;
         c.rt.need_resched();
         c.set(KE_OK);
       }
     }},
    {"thbase", 16, "RotateThreadReadyQueue", HLE {
       s32 prio = static_cast<s32>(c.arg(0));
       if (prio == 0 && c.rt.cur()) prio = c.rt.cur()->prio;
       if (prio < 1 || prio > 126) {
         c.set(KE_ILLEGAL_PRIORITY);
         return;
       }
       c.set(KE_OK);
       c.rt.rotate_ready(prio);
     }},
    {"thbase", 17, "iRotateThreadReadyQueue", HLE {
       const s32 prio = static_cast<s32>(c.arg(0));
       if (prio < 1 || prio > 126) {
         c.set(KE_ILLEGAL_PRIORITY);
         return;
       }
       c.rt.rotate_ready(prio);
       c.set(KE_OK);
     }},
    {"thbase", 18, "ReleaseWaitThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t->state != TState::Wait && t->state != TState::WaitSuspend) c.set(KE_NOT_WAIT);
       else {
         c.rt.cancel_wait_links(*t);
         c.rt.wake(*t, KE_RELEASE_WAIT);
         c.set(KE_OK);
       }
     }},
    {"thbase", 19, "iReleaseWaitThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t->state != TState::Wait && t->state != TState::WaitSuspend) c.set(KE_NOT_WAIT);
       else {
         c.rt.cancel_wait_links(*t);
         c.rt.wake(*t, KE_RELEASE_WAIT);
         c.set(KE_OK);
       }
     }},
    {"thbase", 20, "GetThreadId", HLE { c.set(c.rt.cur() ? c.rt.cur()->id : 0); }},
    {"thbase", 21, "CheckThreadStack", HLE { c.set(0); }},
    {"thbase", 22, "ReferThreadStatus", HLE {
       Thread* t = thread_arg(c.rt, static_cast<s32>(c.arg(0)));
       const u32 p = c.arg(1);
       if (!t) {
         c.set(KE_UNKNOWN_THID);
         return;
       }
       static const u32 kStatus[] = {0x10, 0x02, 0x01, 0x04, 0x08, 0x0C};
       c.cpu.store32(p + 0, t->attr);
       c.cpu.store32(p + 4, t->option);
       c.cpu.store32(p + 8, kStatus[static_cast<int>(t->state)]);
       c.cpu.store32(p + 12, t->entry);
       c.cpu.store32(p + 16, t->stack);
       c.cpu.store32(p + 20, t->stack_size);
       c.cpu.store32(p + 24, t->gp);
       c.cpu.store32(p + 28, static_cast<u32>(t->init_prio));
       c.cpu.store32(p + 32, static_cast<u32>(t->prio));
       c.cpu.store32(p + 36, static_cast<u32>(t->wait_type));
       c.cpu.store32(p + 40, static_cast<u32>(t->wait_id));
       c.cpu.store32(p + 44, static_cast<u32>(t->wakeup_count));
       c.cpu.store32(p + 48, 0);
       c.set(KE_OK);
     }},
    {"thbase", 23, "iReferThreadStatus", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       const u32 p = c.arg(1);
       if (!t) {
         c.set(KE_UNKNOWN_THID);
         return;
       }
       static const u32 kStatus[] = {0x10, 0x02, 0x01, 0x04, 0x08, 0x0C};
       c.cpu.store32(p + 8, kStatus[static_cast<int>(t->state)]);
       c.cpu.store32(p + 32, static_cast<u32>(t->prio));
       c.cpu.store32(p + 36, static_cast<u32>(t->wait_type));
       c.cpu.store32(p + 40, static_cast<u32>(t->wait_id));
       c.cpu.store32(p + 44, static_cast<u32>(t->wakeup_count));
       c.set(KE_OK);
     }},
    {"thbase", 24, "SleepThread", HLE {
       Thread* t = c.rt.cur();
       if (!t || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       if (t->wakeup_count > 0) {
         --t->wakeup_count;
         c.set(KE_OK);
         return;
       }
       c.rt.block_current(IopRuntime::kWaitSleep, 0);
     }},
    {"thbase", 25, "WakeupThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t == c.rt.cur()) c.set(KE_ILLEGAL_THID);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else {
         thread_wake_for_sleep(c.rt, *t);
         c.set(KE_OK);
       }
     }},
    {"thbase", 26, "iWakeupThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else {
         thread_wake_for_sleep(c.rt, *t);
         c.set(KE_OK);
       }
     }},
    {"thbase", 27, "CancelWakeupThread", HLE {
       Thread* t = thread_arg(c.rt, static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else {
         c.set(t->wakeup_count);
         t->wakeup_count = 0;
       }
     }},
    {"thbase", 28, "iCancelWakeupThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else {
         c.set(t->wakeup_count);
         t->wakeup_count = 0;
       }
     }},
    {"thbase", 29, "SuspendThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t == c.rt.cur()) c.set(KE_ILLEGAL_THID);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else if (t->state == TState::Ready) {
         c.rt.remove_ready(*t);
         t->state = TState::Suspend;
         c.set(KE_OK);
       } else if (t->state == TState::Wait) {
         t->state = TState::WaitSuspend;
         c.set(KE_OK);
       } else {
         c.set(KE_OK);
       }
     }},
    {"thbase", 30, "iSuspendThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t->state == TState::Dormant) c.set(KE_DORMANT);
       else if (t->state == TState::Ready) {
         c.rt.remove_ready(*t);
         t->state = TState::Suspend;
         c.set(KE_OK);
       } else if (t->state == TState::Wait) {
         t->state = TState::WaitSuspend;
         c.set(KE_OK);
       } else {
         c.set(KE_OK);
       }
     }},
    {"thbase", 31, "ResumeThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t->state == TState::Suspend) {
         c.rt.make_ready(*t);
         c.rt.need_resched();
         c.set(KE_OK);
       } else if (t->state == TState::WaitSuspend) {
         t->state = TState::Wait;
         c.set(KE_OK);
       } else {
         c.set(KE_NOT_SUSPEND);
       }
     }},
    {"thbase", 32, "iResumeThread", HLE {
       Thread* t = c.rt.thread_by_id(static_cast<s32>(c.arg(0)));
       if (!t) c.set(KE_UNKNOWN_THID);
       else if (t->state == TState::Suspend) {
         c.rt.make_ready(*t);
         c.rt.need_resched();
         c.set(KE_OK);
       } else if (t->state == TState::WaitSuspend) {
         t->state = TState::Wait;
         c.set(KE_OK);
       } else {
         c.set(KE_NOT_SUSPEND);
       }
     }},
    {"thbase", 33, "DelayThread", HLE {
       Thread* t = c.rt.cur();
       if (!t || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       const u64 ticks = static_cast<u64>(c.arg(0)) * 36864u / 1000u;
       const s32 id = t->id;
       c.rt.block_current(IopRuntime::kWaitDelay, 0);
       IopRuntime& rt = c.rt;
       t->delay_event = rt.schedule_event(ticks ? ticks : 1, [&rt, id] {
         if (Thread* w = rt.thread_by_id(id)) {
           w->delay_event = 0;
           rt.wake(*w, KE_OK);
         }
       });
     }},
    {"thbase", 34, "GetSystemTime", HLE {
       const u64 t = c.rt.cycles();
       c.cpu.store32(c.arg(0), static_cast<u32>(t));
       c.cpu.store32(c.arg(0) + 4, static_cast<u32>(t >> 32));
       c.set(KE_OK);
     }},
    {"thbase", 35, "SetAlarm", HLE { c.set(c.rt.set_alarm(c.arg(0), c.arg(1), c.arg(2))); }},
    {"thbase", 36, "iSetAlarm", HLE { c.set(c.rt.set_alarm(c.arg(0), c.arg(1), c.arg(2))); }},
    {"thbase", 37, "CancelAlarm", HLE { c.set(c.rt.cancel_alarm(c.arg(0), c.arg(1))); }},
    {"thbase", 38, "iCancelAlarm", HLE { c.set(c.rt.cancel_alarm(c.arg(0), c.arg(1))); }},
    {"thbase", 39, "USec2SysClock", HLE {
       const u64 t = static_cast<u64>(c.arg(0)) * 36864u / 1000u;
       c.cpu.store32(c.arg(1), static_cast<u32>(t));
       c.cpu.store32(c.arg(1) + 4, static_cast<u32>(t >> 32));
       c.set(KE_OK);
     }},
    {"thbase", 40, "SysClock2USec", HLE {
       const u64 t = static_cast<u64>(c.cpu.load32(c.arg(0))) | (static_cast<u64>(c.cpu.load32(c.arg(0) + 4)) << 32);
       const u64 us = t * 1000u / 36864u;
       if (c.arg(1)) c.cpu.store32(c.arg(1), static_cast<u32>(us / 1000000u));
       if (c.arg(2)) c.cpu.store32(c.arg(2), static_cast<u32>(us % 1000000u));
       c.set(KE_OK);
     }},
    {"thbase", 41, "GetSystemStatusFlag", HLE { c.set(0); }},

    // ---- thsemap ----
    {"thsemap", 4, "CreateSema", HLE {
       const u32 p = c.arg(0);
       IopRuntime::Sema s;
       s.id = c.rt.next_id_++;
       s.attr = c.cpu.load32(p);
       s.option = c.cpu.load32(p + 4);
       s.count = s.init = static_cast<s32>(c.cpu.load32(p + 8));
       s.max = static_cast<s32>(c.cpu.load32(p + 12));
       const s32 id = s.id;
       c.rt.semas_.emplace(id, std::move(s));
       c.set(id);
     }},
    {"thsemap", 5, "DeleteSema", HLE {
       IopRuntime::Sema* s = c.rt.sema_by_id(static_cast<s32>(c.arg(0)));
       if (!s) {
         c.set(KE_UNKNOWN_SEMID);
         return;
       }
       const auto waiters = s->waiters;
       c.rt.semas_.erase(s->id);
       for (s32 w : waiters) {
         if (Thread* t = c.rt.thread_by_id(w)) c.rt.wake(*t, KE_WAIT_DELETE);
       }
       c.set(KE_OK);
     }},
    {"thsemap", 6, "SignalSema", HLE {
       IopRuntime::Sema* s = c.rt.sema_by_id(static_cast<s32>(c.arg(0)));
       if (!s) c.set(KE_UNKNOWN_SEMID);
       else sema_signal(c.rt, *s, c);
     }},
    {"thsemap", 7, "iSignalSema", HLE {
       IopRuntime::Sema* s = c.rt.sema_by_id(static_cast<s32>(c.arg(0)));
       if (!s) c.set(KE_UNKNOWN_SEMID);
       else sema_signal(c.rt, *s, c);
     }},
    {"thsemap", 8, "WaitSema", HLE {
       IopRuntime::Sema* s = c.rt.sema_by_id(static_cast<s32>(c.arg(0)));
       if (!s) {
         c.set(KE_UNKNOWN_SEMID);
         return;
       }
       if (s->count > 0) {
         --s->count;
         c.set(KE_OK);
         return;
       }
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       s->waiters.push_back(c.rt.cur()->id);
       c.rt.block_current(IopRuntime::kWaitSema, s->id);
     }},
    {"thsemap", 9, "PollSema", HLE {
       IopRuntime::Sema* s = c.rt.sema_by_id(static_cast<s32>(c.arg(0)));
       if (!s) c.set(KE_UNKNOWN_SEMID);
       else if (s->count > 0) {
         --s->count;
         c.set(KE_OK);
       } else {
         c.set(KE_SEMA_ZERO);
       }
     }},
    {"thsemap", 11, "ReferSemaStatus", HLE {
       IopRuntime::Sema* s = c.rt.sema_by_id(static_cast<s32>(c.arg(0)));
       if (!s) {
         c.set(KE_UNKNOWN_SEMID);
         return;
       }
       const u32 p = c.arg(1);
       c.cpu.store32(p, s->attr);
       c.cpu.store32(p + 4, s->option);
       c.cpu.store32(p + 8, static_cast<u32>(s->init));
       c.cpu.store32(p + 12, static_cast<u32>(s->max));
       c.cpu.store32(p + 16, static_cast<u32>(s->count));
       c.cpu.store32(p + 20, static_cast<u32>(s->waiters.size()));
       c.set(KE_OK);
     }},
    {"thsemap", 12, "iReferSemaStatus", HLE {
       IopRuntime::Sema* s = c.rt.sema_by_id(static_cast<s32>(c.arg(0)));
       if (!s) {
         c.set(KE_UNKNOWN_SEMID);
         return;
       }
       const u32 p = c.arg(1);
       c.cpu.store32(p, s->attr);
       c.cpu.store32(p + 4, s->option);
       c.cpu.store32(p + 8, static_cast<u32>(s->init));
       c.cpu.store32(p + 12, static_cast<u32>(s->max));
       c.cpu.store32(p + 16, static_cast<u32>(s->count));
       c.cpu.store32(p + 20, static_cast<u32>(s->waiters.size()));
       c.set(KE_OK);
     }},

    // ---- thevent ----
    {"thevent", 4, "CreateEventFlag", HLE {
       const u32 p = c.arg(0);
       IopRuntime::Evf e;
       e.id = c.rt.next_id_++;
       e.attr = c.cpu.load32(p);
       e.option = c.cpu.load32(p + 4);
       e.init = e.value = c.cpu.load32(p + 8);
       const s32 id = e.id;
       c.rt.evfs_.emplace(id, std::move(e));
       c.set(id);
     }},
    {"thevent", 5, "DeleteEventFlag", HLE {
       IopRuntime::Evf* e = c.rt.evf_by_id(static_cast<s32>(c.arg(0)));
       if (!e) {
         c.set(KE_UNKNOWN_EVFID);
         return;
       }
       const auto waiters = e->waiters;
       c.rt.evfs_.erase(e->id);
       for (s32 w : waiters) {
         if (Thread* t = c.rt.thread_by_id(w)) c.rt.wake(*t, KE_WAIT_DELETE);
       }
       c.set(KE_OK);
     }},
    {"thevent", 6, "SetEventFlag", HLE {
       IopRuntime::Evf* e = c.rt.evf_by_id(static_cast<s32>(c.arg(0)));
       if (!e) {
         c.set(KE_UNKNOWN_EVFID);
         return;
       }
       e->value |= c.arg(1);
       evf_check(c.rt, *e);
       c.set(KE_OK);
     }},
    {"thevent", 7, "iSetEventFlag", HLE {
       IopRuntime::Evf* e = c.rt.evf_by_id(static_cast<s32>(c.arg(0)));
       if (!e) {
         c.set(KE_UNKNOWN_EVFID);
         return;
       }
       e->value |= c.arg(1);
       evf_check(c.rt, *e);
       c.set(KE_OK);
     }},
    {"thevent", 8, "ClearEventFlag", HLE {
       IopRuntime::Evf* e = c.rt.evf_by_id(static_cast<s32>(c.arg(0)));
       if (!e) {
         c.set(KE_UNKNOWN_EVFID);
         return;
       }
       e->value &= c.arg(1);  // the argument is a mask of the bits to keep
       c.set(KE_OK);
     }},
    {"thevent", 9, "iClearEventFlag", HLE {
       IopRuntime::Evf* e = c.rt.evf_by_id(static_cast<s32>(c.arg(0)));
       if (!e) {
         c.set(KE_UNKNOWN_EVFID);
         return;
       }
       e->value &= c.arg(1);
       c.set(KE_OK);
     }},
    {"thevent", 10, "WaitEventFlag", HLE {
       IopRuntime::Evf* e = c.rt.evf_by_id(static_cast<s32>(c.arg(0)));
       const u32 bits = c.arg(1), mode = c.arg(2), res = c.arg(3);
       if (!e) {
         c.set(KE_UNKNOWN_EVFID);
         return;
       }
       if (bits == 0) {
         c.set(KE_EVF_ILPAT);
         return;
       }
       if (evf_satisfied(*e, bits, mode)) {
         if (res) c.cpu.store32(res, e->value);
         if (mode & 0x10) e->value = 0;
         c.set(KE_OK);
         return;
       }
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       if (!(e->attr & 2) && !e->waiters.empty()) {  // EA_SINGLE: one waiter only
         c.set(KE_EVF_MULTI);
         return;
       }
       Thread* t = c.rt.cur();
       t->evf_bits = bits;
       t->evf_mode = mode;
       t->evf_res = res;
       e->waiters.push_back(t->id);
       c.rt.block_current(IopRuntime::kWaitEvf, e->id);
     }},
    {"thevent", 11, "PollEventFlag", HLE {
       IopRuntime::Evf* e = c.rt.evf_by_id(static_cast<s32>(c.arg(0)));
       const u32 bits = c.arg(1), mode = c.arg(2), res = c.arg(3);
       if (!e) {
         c.set(KE_UNKNOWN_EVFID);
         return;
       }
       if (bits == 0) {
         c.set(KE_EVF_ILPAT);
         return;
       }
       if (res) c.cpu.store32(res, e->value);
       if (!evf_satisfied(*e, bits, mode)) {
         c.set(KE_EVF_COND);
         return;
       }
       if (mode & 0x10) e->value = 0;
       c.set(KE_OK);
     }},
    {"thevent", 13, "ReferEventFlagStatus", HLE {
       IopRuntime::Evf* e = c.rt.evf_by_id(static_cast<s32>(c.arg(0)));
       if (!e) {
         c.set(KE_UNKNOWN_EVFID);
         return;
       }
       const u32 p = c.arg(1);
       c.cpu.store32(p, e->attr);
       c.cpu.store32(p + 4, e->option);
       c.cpu.store32(p + 8, e->init);
       c.cpu.store32(p + 12, e->value);
       c.cpu.store32(p + 16, static_cast<u32>(e->waiters.size()));
       c.set(KE_OK);
     }},
    {"thevent", 14, "iReferEventFlagStatus", HLE {
       IopRuntime::Evf* e = c.rt.evf_by_id(static_cast<s32>(c.arg(0)));
       if (!e) {
         c.set(KE_UNKNOWN_EVFID);
         return;
       }
       const u32 p = c.arg(1);
       c.cpu.store32(p, e->attr);
       c.cpu.store32(p + 4, e->option);
       c.cpu.store32(p + 8, e->init);
       c.cpu.store32(p + 12, e->value);
       c.cpu.store32(p + 16, static_cast<u32>(e->waiters.size()));
       c.set(KE_OK);
     }},

    // ---- thmsgbx ----
    {"thmsgbx", 4, "CreateMbx", HLE {
       IopRuntime::Mbx m;
       m.id = c.rt.next_id_++;
       m.attr = c.cpu.load32(c.arg(0));
       m.option = c.cpu.load32(c.arg(0) + 4);
       const s32 id = m.id;
       c.rt.mbxs_.emplace(id, std::move(m));
       c.set(id);
     }},
    {"thmsgbx", 5, "DeleteMbx", HLE {
       IopRuntime::Mbx* m = c.rt.mbx_by_id(static_cast<s32>(c.arg(0)));
       if (!m) {
         c.set(KE_UNKNOWN_MBXID);
         return;
       }
       const auto waiters = m->waiters;
       c.rt.mbxs_.erase(m->id);
       for (s32 w : waiters) {
         if (Thread* t = c.rt.thread_by_id(w)) c.rt.wake(*t, KE_WAIT_DELETE);
       }
       c.set(KE_OK);
     }},
    {"thmsgbx", 6, "SendMbx", HLE {
       IopRuntime::Mbx* m = c.rt.mbx_by_id(static_cast<s32>(c.arg(0)));
       if (!m) {
         c.set(KE_UNKNOWN_MBXID);
         return;
       }
       if (!m->waiters.empty()) {
         const s32 w = m->waiters.front();
         m->waiters.pop_front();
         if (m->out.count(w)) c.cpu.store32(m->out[w], c.arg(1));
         m->out.erase(w);
         if (Thread* t = c.rt.thread_by_id(w)) c.rt.wake(*t, KE_OK);
       } else {
         m->msgs.push_back(c.arg(1));
       }
       c.set(KE_OK);
     }},
    {"thmsgbx", 7, "iSendMbx", HLE {
       IopRuntime::Mbx* m = c.rt.mbx_by_id(static_cast<s32>(c.arg(0)));
       if (!m) {
         c.set(KE_UNKNOWN_MBXID);
         return;
       }
       if (!m->waiters.empty()) {
         const s32 w = m->waiters.front();
         m->waiters.pop_front();
         if (m->out.count(w)) c.cpu.store32(m->out[w], c.arg(1));
         m->out.erase(w);
         if (Thread* t = c.rt.thread_by_id(w)) c.rt.wake(*t, KE_OK);
       } else {
         m->msgs.push_back(c.arg(1));
       }
       c.set(KE_OK);
     }},
    {"thmsgbx", 8, "ReceiveMbx", HLE {
       IopRuntime::Mbx* m = c.rt.mbx_by_id(static_cast<s32>(c.arg(1)));
       if (!m) {
         c.set(KE_UNKNOWN_MBXID);
         return;
       }
       if (!m->msgs.empty()) {
         c.cpu.store32(c.arg(0), m->msgs.front());
         m->msgs.pop_front();
         c.set(KE_OK);
         return;
       }
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       m->waiters.push_back(c.rt.cur()->id);
       m->out[c.rt.cur()->id] = c.arg(0);
       c.rt.block_current(IopRuntime::kWaitMbx, m->id);
     }},
    {"thmsgbx", 9, "PollMbx", HLE {
       IopRuntime::Mbx* m = c.rt.mbx_by_id(static_cast<s32>(c.arg(1)));
       if (!m) {
         c.set(KE_UNKNOWN_MBXID);
         return;
       }
       if (m->msgs.empty()) {
         c.set(KE_MBOX_NOMSG);
         return;
       }
       c.cpu.store32(c.arg(0), m->msgs.front());
       m->msgs.pop_front();
       c.set(KE_OK);
     }},
    {"thmsgbx", 11, "ReferMbxStatus", HLE {
       IopRuntime::Mbx* m = c.rt.mbx_by_id(static_cast<s32>(c.arg(0)));
       if (!m) {
         c.set(KE_UNKNOWN_MBXID);
         return;
       }
       const u32 p = c.arg(1);
       c.cpu.store32(p, m->attr);
       c.cpu.store32(p + 4, m->option);
       c.cpu.store32(p + 8, static_cast<u32>(m->waiters.size()));
       c.cpu.store32(p + 12, static_cast<u32>(m->msgs.size()));
       c.cpu.store32(p + 16, m->msgs.empty() ? 0 : m->msgs.front());
       c.set(KE_OK);
     }},

    // ---- timrman ----
    {"timrman", 3, "GetTimersTable", HLE { c.set(0); }},
    {"timrman", 4, "AllocHardTimer", HLE {
       if (c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       const u32 source = c.arg(0), size = c.arg(1), prescale = c.arg(2);
       for (int i = 0; i < 6; ++i) {
         const TimerCaps& k = kTimerCaps[i];
         IopRuntime::HardTimer& t = c.rt.timers_[i];
         if (t.users || !(k.sources & source) || k.size != size || k.max_prescale < prescale) continue;
         t = IopRuntime::HardTimer();
         t.users = 1;
         c.rt.bus().write(k.addr + 4, 2, 0);
         bool prev;
         set_intr_enabled(c.rt, k.irq, false, &prev);
         c.set(static_cast<s32>(((static_cast<u32>(i) + 1) << 28) | (k.addr >> 4)));
         return;
       }
       c.set(KE_NO_TIMER);
     }},
    {"timrman", 6, "FreeHardTimer", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       if (i < 0) {
         c.set(KE_ILLEGAL_TIMERID);
         return;
       }
       IopRuntime::HardTimer& t = c.rt.timers_[i];
       if (!t.users) {
         c.set(KE_TIMER_NOT_INUSE);
         return;
       }
       bool prev;
       set_intr_enabled(c.rt, kTimerCaps[i].irq, false, &prev);
       c.rt.bus().write(kTimerCaps[i].addr + 4, 2, 0);
       t = IopRuntime::HardTimer();
       c.set(KE_OK);
     }},
    {"timrman", 7, "SetTimerMode", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       if (i >= 0) c.rt.bus().write(kTimerCaps[i].addr + 4, 2, c.arg(1));
     }},
    {"timrman", 8, "GetTimerStatus", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       c.ret = i >= 0 ? c.rt.bus().read(kTimerCaps[i].addr + 4, 2) : 0;
     }},
    {"timrman", 9, "SetTimerCounter", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       if (i >= 0) c.rt.bus().write(kTimerCaps[i].addr, kTimerCaps[i].size / 8, c.arg(1));
     }},
    {"timrman", 10, "GetTimerCounter", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       c.ret = i >= 0 ? c.rt.bus().read(kTimerCaps[i].addr, 4) : 0;
     }},
    {"timrman", 11, "SetTimerCompare", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       if (i >= 0) c.rt.bus().write(kTimerCaps[i].addr + 8, kTimerCaps[i].size / 8, c.arg(1));
     }},
    {"timrman", 12, "GetTimerCompare", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       c.ret = i >= 0 ? c.rt.bus().read(kTimerCaps[i].addr + 8, 4) : 0;
     }},
    {"timrman", 16, "GetHardTimerIntrCode", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       c.set(i >= 0 ? static_cast<s32>(kTimerCaps[i].irq) : KE_ILLEGAL_TIMERID);
     }},
    {"timrman", 20, "SetTimerHandler", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       if (i < 0) {
         c.set(KE_ILLEGAL_TIMERID);
         return;
       }
       IopRuntime::HardTimer& t = c.rt.timers_[i];
       if (t.mode) {
         c.set(KE_TIMER_NOT_INUSE);
         return;
       }
       t.compare = c.arg(1);
       t.timeup = {c.arg(2), c.arg(3), c.cpu.r[28]};
       t.timeup_flags = c.arg(2) ? (0x08u | 0x10u | 0x40u) : 0;  // reset on target, interrupt on target, repeat
       c.set(KE_OK);
     }},
    {"timrman", 21, "SetOverflowHandler", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       if (i < 0) {
         c.set(KE_ILLEGAL_TIMERID);
         return;
       }
       IopRuntime::HardTimer& t = c.rt.timers_[i];
       if (t.mode) {
         c.set(KE_TIMER_NOT_INUSE);
         return;
       }
       t.overflow = {c.arg(1), c.arg(2), c.cpu.r[28]};
       t.overflow_flags = c.arg(1) ? (0x20u | 0x40u) : 0;
       c.set(KE_OK);
     }},
    {"timrman", 22, "SetupHardTimer", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       const u32 source = c.arg(1), mode = c.arg(2), prescale = c.arg(3);
       if (c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       if (i < 0) {
         c.set(KE_ILLEGAL_TIMERID);
         return;
       }
       IopRuntime::HardTimer& t = c.rt.timers_[i];
       if (t.mode) {
         c.set(KE_TIMER_BUSY);
         return;
       }
       t.ctrl_config = 0;
       t.has_handler = true;
       switch (mode) {
         case 0: case 1: case 3: case 5: case 7: break;
         default: c.set(KE_ILLEGAL_MODE); return;
       }
       u32 m = mode | 0x80000000u;
       if (source == 2 || source == 4) m |= 0x100;
       else if (source != 1) {
         c.set(KE_ILLEGAL_SOURCE);
         return;
       }
       switch (prescale) {
         case 1: break;  // no prescaler: the counter runs at the source's rate (CEI's 4 ms timer asks for this)
         case 8: m |= i >= 3 ? 0x2000u : 0x200u; break;
         case 16: m |= 0x4000; break;
         case 256: m |= 0x6000; break;
         default: c.set(KE_ILLEGAL_PRESCALE); return;
       }
       t.ctrl_config = m;
       c.set(KE_OK);
     }},
    {"timrman", 23, "StartHardTimer", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       if (i < 0) {
         c.set(KE_ILLEGAL_TIMERID);
         return;
       }
       IopRuntime::HardTimer& t = c.rt.timers_[i];
       if (t.mode) {
         c.set(KE_TIMER_BUSY);
         return;
       }
       if (t.ctrl_config == 0) {
         c.set(KE_TIMER_NOT_SETUP);
         return;
       }
       IopBus& bus = c.rt.bus();
       bus.write(kTimerCaps[i].addr + 4, 2, 0);
       if (t.timeup_flags) bus.write(kTimerCaps[i].addr + 8, kTimerCaps[i].size / 8, t.compare);
       t.mode = t.ctrl_config | t.timeup_flags | t.overflow_flags;
       bus.write(kTimerCaps[i].addr + 4, 2, t.mode & 0xFFFF);
       if (t.mode & 0x30) {
         bool prev;
         set_intr_enabled(c.rt, kTimerCaps[i].irq, true, &prev);
       }
       c.set(KE_OK);
     }},
    {"timrman", 24, "StopHardTimer", HLE {
       const s32 i = timer_index(static_cast<s32>(c.arg(0)));
       if (i < 0) {
         c.set(KE_ILLEGAL_TIMERID);
         return;
       }
       IopRuntime::HardTimer& t = c.rt.timers_[i];
       if (!t.mode) {
         c.set(KE_TIMER_NOT_INUSE);
         return;
       }
       if (t.mode & 0x30) {
         bool prev;
         set_intr_enabled(c.rt, kTimerCaps[i].irq, false, &prev);
       }
       t.mode = 0;
       c.rt.bus().write(kTimerCaps[i].addr + 4, 2, 0);
       c.set(KE_OK);
     }},

    // ---- vblank ----
    {"vblank", 4, "WaitVblankStart", HLE {
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       c.rt.vblank_waiters_.push_back({c.rt.cur()->id, 0});
       c.rt.block_current(IopRuntime::kWaitVblank, 0);
     }},
    {"vblank", 5, "WaitVblankEnd", HLE {
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       c.rt.vblank_waiters_.push_back({c.rt.cur()->id, 1});
       c.rt.block_current(IopRuntime::kWaitVblank, 0);
     }},
    {"vblank", 6, "WaitVblank", HLE {
       if (c.rt.in_vblank_) {
         c.set(0);
         return;
       }
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       c.rt.vblank_waiters_.push_back({c.rt.cur()->id, 2});
       c.rt.block_current(IopRuntime::kWaitVblank, 0);
     }},
    {"vblank", 7, "WaitNonVblank", HLE {
       if (!c.rt.in_vblank_) {
         c.set(0);
         return;
       }
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(KE_ILLEGAL_CONTEXT);
         return;
       }
       c.rt.vblank_waiters_.push_back({c.rt.cur()->id, 3});
       c.rt.block_current(IopRuntime::kWaitVblank, 0);
     }},
    {"vblank", 8, "RegisterVblankHandler", HLE {
       const IopRuntime::Callback cb{c.arg(2), c.arg(3), c.cpu.r[28]};
       (c.arg(0) == 0 ? c.rt.vblank_start_handlers_ : c.rt.vblank_end_handlers_).push_back(cb);
       c.set(KE_OK);
     }},
    {"vblank", 9, "ReleaseVblankHandler", HLE {
       auto& v = c.arg(0) == 0 ? c.rt.vblank_start_handlers_ : c.rt.vblank_end_handlers_;
       const u32 fn = c.arg(1);
       const size_t before = v.size();
       v.erase(std::remove_if(v.begin(), v.end(), [fn](const IopRuntime::Callback& cb) { return cb.fn == fn; }), v.end());
       c.set(v.size() != before ? KE_OK : KE_NOTFOUND_HANDLER);
     }},

    // ---- stdio ----
    {"stdio", 4, "printf", HLE {
       ArgSrc a{&c.cpu, &c, 1};
       const std::string s = guest_format(c.cpu, c.arg(0), a);
       emit_log(c, s);
       c.ret = static_cast<u32>(s.size());
     }},
    {"stdio", 6, "putchar", HLE {
       emit_log(c, std::string(1, static_cast<char>(c.arg(0))));
       c.ret = c.arg(0);
     }},
    {"stdio", 7, "puts", HLE {
       const std::string s = c.rt.cstr(c.arg(0), 1024) + "\n";
       emit_log(c, s);
       c.ret = static_cast<u32>(s.size());
     }},

    // ---- sysclib ----
    {"sysclib", 4, "setjmp", HLE {  // saves ra, sp, fp, s0-s7 and gp; returns 0
       const u32 b = c.arg(0);
       u32 i = 0;
       c.cpu.store32(b + 4 * i++, c.cpu.r[31]);
       c.cpu.store32(b + 4 * i++, c.cpu.r[29]);
       c.cpu.store32(b + 4 * i++, c.cpu.r[30]);
       for (u32 r = 16; r <= 23; ++r) c.cpu.store32(b + 4 * i++, c.cpu.r[r]);
       c.cpu.store32(b + 4 * i++, c.cpu.r[28]);
       c.set(0);
     }},
    {"sysclib", 5, "longjmp", HLE {
       const u32 b = c.arg(0);
       u32 val = c.arg(1);
       u32 i = 0;
       const u32 ra = c.cpu.load32(b + 4 * i++);
       c.cpu.r[29] = c.cpu.load32(b + 4 * i++);
       c.cpu.r[30] = c.cpu.load32(b + 4 * i++);
       for (u32 r = 16; r <= 23; ++r) c.cpu.r[r] = c.cpu.load32(b + 4 * i++);
       c.cpu.r[28] = c.cpu.load32(b + 4 * i++);
       c.cpu.r[2] = val ? val : 1;
       c.cpu.jump(ra);
       c.rt.set_switched();
     }},
    {"sysclib", 6, "_toupper", HLE { c.ret = (c.arg(0) >= 'a' && c.arg(0) <= 'z') ? c.arg(0) - 32 : c.arg(0); }},
    {"sysclib", 7, "_tolower", HLE { c.ret = (c.arg(0) >= 'A' && c.arg(0) <= 'Z') ? c.arg(0) + 32 : c.arg(0); }},
    {"sysclib", 8, "look_ctype_table", HLE { c.ret = ctype_flags(static_cast<int>(c.arg(0) & 0xFF)); }},
    {"sysclib", 9, "get_ctype_table", HLE {
       if (!c.rt.ctype_table_) {
         c.rt.ctype_table_ = c.rt.sysmem_alloc(0x100);
         for (int ch = 0; ch < 256; ++ch) c.cpu.store8(c.rt.ctype_table_ + static_cast<u32>(ch), ctype_flags(ch));
       }
       c.ret = c.rt.ctype_table_;
     }},
    {"sysclib", 10, "memchr", HLE {
       const u32 p = c.arg(0), n = c.arg(2);
       c.ret = 0;
       for (u32 i = 0; i < n; ++i) {
         if (c.cpu.load8(p + i) == (c.arg(1) & 0xFF)) {
           c.ret = p + i;
           break;
         }
       }
     }},
    {"sysclib", 11, "memcmp", HLE {
       const u32 a = c.arg(0), b = c.arg(1), n = c.arg(2);
       s32 r = 0;
       for (u32 i = 0; i < n && !r; ++i) r = static_cast<s32>(c.cpu.load8(a + i)) - static_cast<s32>(c.cpu.load8(b + i));
       c.set(r);
     }},
    {"sysclib", 12, "memcpy", HLE {
       const u32 d = c.arg(0), s = c.arg(1), n = c.arg(2);
       u8* dp = c.rt.mem(d, n);
       const u8* sp = c.rt.mem(s, n);
       if (dp && sp) std::memmove(dp, sp, n);
       else for (u32 i = 0; i < n; ++i) c.cpu.store8(d + i, c.cpu.load8(s + i));
       c.ret = d;
     }},
    {"sysclib", 13, "memmove", HLE {
       const u32 d = c.arg(0), s = c.arg(1), n = c.arg(2);
       u8* dp = c.rt.mem(d, n);
       const u8* sp = c.rt.mem(s, n);
       if (dp && sp) std::memmove(dp, sp, n);
       c.ret = d;
     }},
    {"sysclib", 14, "memset", HLE {
       const u32 d = c.arg(0), n = c.arg(2);
       if (u8* dp = c.rt.mem(d, n)) std::memset(dp, static_cast<int>(c.arg(1) & 0xFF), n);
       else for (u32 i = 0; i < n; ++i) c.cpu.store8(d + i, static_cast<u8>(c.arg(1)));
       c.ret = d;
     }},
    {"sysclib", 15, "bcmp", HLE {
       const u32 a = c.arg(0), b = c.arg(1), n = c.arg(2);
       s32 r = 0;
       for (u32 i = 0; i < n && !r; ++i) r = static_cast<s32>(c.cpu.load8(a + i)) - static_cast<s32>(c.cpu.load8(b + i));
       c.set(r);
     }},
    {"sysclib", 16, "bcopy", HLE {
       const u32 s = c.arg(0), d = c.arg(1), n = c.arg(2);
       u8* dp = c.rt.mem(d, n);
       const u8* sp = c.rt.mem(s, n);
       if (dp && sp) std::memmove(dp, sp, n);
     }},
    {"sysclib", 17, "bzero", HLE {
       const u32 d = c.arg(0), n = c.arg(1);
       if (u8* dp = c.rt.mem(d, n)) std::memset(dp, 0, n);
       else for (u32 i = 0; i < n; ++i) c.cpu.store8(d + i, 0);
     }},
    {"sysclib", 19, "sprintf", HLE {
       ArgSrc a{&c.cpu, &c, 2};
       const std::string s = guest_format(c.cpu, c.arg(1), a);
       store_string(c.cpu, c.arg(0), s);
       c.ret = static_cast<u32>(s.size());
     }},
    {"sysclib", 20, "strcat", HLE {
       const u32 d = c.arg(0), s = c.arg(1);
       u32 e = d;
       while (c.cpu.load8(e)) ++e;
       u32 i = 0;
       for (;; ++i) {
         const u8 ch = c.cpu.load8(s + i);
         c.cpu.store8(e + i, ch);
         if (!ch) break;
       }
       c.ret = d;
     }},
    {"sysclib", 21, "strchr", HLE {
       u32 p = c.arg(0);
       const u8 ch = static_cast<u8>(c.arg(1));
       c.ret = 0;
       for (;; ++p) {
         const u8 x = c.cpu.load8(p);
         if (x == ch) {
           c.ret = p;
           break;
         }
         if (!x) break;
       }
     }},
    {"sysclib", 22, "strcmp", HLE {
       u32 a = c.arg(0), b = c.arg(1);
       s32 r = 0;
       for (;; ++a, ++b) {
         const u8 x = c.cpu.load8(a), y = c.cpu.load8(b);
         if (x != y) {
           r = static_cast<s32>(x) - static_cast<s32>(y);
           break;
         }
         if (!x) break;
       }
       c.set(r);
     }},
    {"sysclib", 23, "strcpy", HLE {
       const u32 d = c.arg(0), s = c.arg(1);
       for (u32 i = 0;; ++i) {
         const u8 ch = c.cpu.load8(s + i);
         c.cpu.store8(d + i, ch);
         if (!ch) break;
       }
       c.ret = d;
     }},
    {"sysclib", 24, "strcspn", HLE {
       const std::string rej = c.rt.cstr(c.arg(1), 256);
       u32 n = 0;
       for (;; ++n) {
         const u8 ch = c.cpu.load8(c.arg(0) + n);
         if (!ch || rej.find(static_cast<char>(ch)) != std::string::npos) break;
       }
       c.ret = n;
     }},
    {"sysclib", 25, "index", HLE {
       u32 p = c.arg(0);
       const u8 ch = static_cast<u8>(c.arg(1));
       c.ret = 0;
       for (;; ++p) {
         const u8 x = c.cpu.load8(p);
         if (x == ch) {
           c.ret = p;
           break;
         }
         if (!x) break;
       }
     }},
    {"sysclib", 26, "rindex", HLE {
       u32 p = c.arg(0);
       const u8 ch = static_cast<u8>(c.arg(1));
       c.ret = 0;
       for (;; ++p) {
         const u8 x = c.cpu.load8(p);
         if (x == ch) c.ret = p;
         if (!x) break;
       }
     }},
    {"sysclib", 27, "strlen", HLE {
       u32 n = 0;
       while (c.cpu.load8(c.arg(0) + n)) ++n;
       c.ret = n;
     }},
    {"sysclib", 28, "strncat", HLE {
       const u32 d = c.arg(0), s = c.arg(1), n = c.arg(2);
       u32 e = d;
       while (c.cpu.load8(e)) ++e;
       u32 i = 0;
       for (; i < n; ++i) {
         const u8 ch = c.cpu.load8(s + i);
         if (!ch) break;
         c.cpu.store8(e + i, ch);
       }
       c.cpu.store8(e + i, 0);
       c.ret = d;
     }},
    {"sysclib", 29, "strncmp", HLE {
       const u32 a = c.arg(0), b = c.arg(1), n = c.arg(2);
       s32 r = 0;
       for (u32 i = 0; i < n; ++i) {
         const u8 x = c.cpu.load8(a + i), y = c.cpu.load8(b + i);
         if (x != y) {
           r = static_cast<s32>(x) - static_cast<s32>(y);
           break;
         }
         if (!x) break;
       }
       c.set(r);
     }},
    {"sysclib", 30, "strncpy", HLE {
       const u32 d = c.arg(0), s = c.arg(1), n = c.arg(2);
       bool ended = false;
       for (u32 i = 0; i < n; ++i) {
         const u8 ch = ended ? 0 : c.cpu.load8(s + i);
         if (!ch) ended = true;
         c.cpu.store8(d + i, ch);
       }
       c.ret = d;
     }},
    {"sysclib", 31, "strpbrk", HLE {
       const std::string acc = c.rt.cstr(c.arg(1), 256);
       c.ret = 0;
       for (u32 p = c.arg(0);; ++p) {
         const u8 ch = c.cpu.load8(p);
         if (!ch) break;
         if (acc.find(static_cast<char>(ch)) != std::string::npos) {
           c.ret = p;
           break;
         }
       }
     }},
    {"sysclib", 32, "strrchr", HLE {
       u32 p = c.arg(0);
       const u8 ch = static_cast<u8>(c.arg(1));
       c.ret = 0;
       for (;; ++p) {
         const u8 x = c.cpu.load8(p);
         if (x == ch) c.ret = p;
         if (!x) break;
       }
     }},
    {"sysclib", 33, "strspn", HLE {
       const std::string acc = c.rt.cstr(c.arg(1), 256);
       u32 n = 0;
       for (;; ++n) {
         const u8 ch = c.cpu.load8(c.arg(0) + n);
         if (!ch || acc.find(static_cast<char>(ch)) == std::string::npos) break;
       }
       c.ret = n;
     }},
    {"sysclib", 34, "strstr", HLE {
       const std::string hay = c.rt.cstr(c.arg(0), 65536), needle = c.rt.cstr(c.arg(1), 1024);
       const size_t pos = hay.find(needle);
       c.ret = pos == std::string::npos ? 0 : c.arg(0) + static_cast<u32>(pos);
     }},
    {"sysclib", 36, "strtol", HLE { c.ret = guest_strtol(c.cpu, c.arg(0), c.arg(1), static_cast<int>(c.arg(2)), true); }},
    {"sysclib", 38, "strtoul", HLE { c.ret = guest_strtol(c.cpu, c.arg(0), c.arg(1), static_cast<int>(c.arg(2)), false); }},
    {"sysclib", 40, "_wmemcopy", HLE {
       const u32 d = c.arg(0), s = c.arg(1), n = c.arg(2);
       u8* dp = c.rt.mem(d, n);
       const u8* sp = c.rt.mem(s, n);
       if (dp && sp) std::memmove(dp, sp, n);
       c.ret = d;
     }},
    {"sysclib", 41, "_wmemset", HLE {
       const u32 d = c.arg(0), n = c.arg(2), v = c.arg(1);
       for (u32 i = 0; i + 4 <= n; i += 4) c.cpu.store32(d + i, v);
       c.ret = d;
     }},
    {"sysclib", 42, "vsprintf", HLE {
       ArgSrc a{&c.cpu, nullptr, 0, c.arg(2)};
       const std::string s = guest_format(c.cpu, c.arg(1), a);
       store_string(c.cpu, c.arg(0), s);
       c.ret = static_cast<u32>(s.size());
     }},
};

struct NameEntry {
  const char* lib;
  u32 ordinal;
  const char* name;
};
const NameEntry kNames[] = {
#include "iopcpu_names.inc"
};

}  // namespace

const HleEntry* hle_find_sif(const std::string& lib, u32 ordinal);  // iopcpu_sif.cpp
const HleEntry* hle_find_fs(const std::string& lib, u32 ordinal);   // iopcpu_fs.cpp

const HleEntry* hle_find(const std::string& lib, u32 ordinal) {
  for (const HleEntry& e : kTable) {
    if (e.ordinal == ordinal && lib == e.lib) return &e;
  }
  if (const HleEntry* e = hle_find_sif(lib, ordinal)) return e;
  return hle_find_fs(lib, ordinal);
}

const char* hle_name(const std::string& lib, u32 ordinal) {
  for (const NameEntry& e : kNames) {
    if (e.ordinal == ordinal && lib == e.lib) return e.name;
  }
  return nullptr;
}

// ---- kernel services used above that need the runtime's private state ------------------------------------------------------

void IopRuntime::rotate_ready(s32 prio) {
  // The first ready thread of this priority goes to the back of its queue; when the running thread has that priority it yields to
  // the next one in line.
  if (cur_ && cur_->prio == prio && nest_ == 0 && !dispatch_disabled_) {
    cpu_.flush_load();
    cpu_.save(cur_->ctx);
    cur_->ie = cpu_.sr & 1;
    Thread* me = cur_;
    make_ready(*me);  // at the back
    cur_ = nullptr;
    switch_to(pick_next());
    return;
  }
  for (auto it = ready_.begin(); it != ready_.end(); ++it) {
    if ((*it)->prio == prio) {
      Thread* t = *it;
      ready_.erase(it);
      ready_.push_back(t);
      return;
    }
  }
}

s32 IopRuntime::set_alarm(u32 clock, u32 fn, u32 arg) {
  const u64 ticks = static_cast<u64>(cpu_.load32(clock)) | (static_cast<u64>(cpu_.load32(clock + 4)) << 32);
  if (ticks == 0) return -1;
  const Callback cb{fn, arg, cpu_.r[28]};
  arm_alarm(ticks, cb);
  return 0;
}

void IopRuntime::arm_alarm(u64 ticks, const Callback& cb) {
  Alarm a;
  a.cb = cb;
  a.due = cpu_.cycles + ticks;
  a.event = schedule_event(ticks, [this, cb] {
    for (auto it = alarms_.begin(); it != alarms_.end(); ++it) {
      if (it->cb.fn == cb.fn && it->cb.arg == cb.arg) {
        alarms_.erase(it);
        break;
      }
    }
    const u32 again = call_guest(cb, cb.arg);  // the callback returns the delay of its next call, 0 to stop
    if (again) arm_alarm(again, cb);
  });
  alarms_.push_back(a);
}

s32 IopRuntime::cancel_alarm(u32 fn, u32 arg) {
  for (auto it = alarms_.begin(); it != alarms_.end(); ++it) {
    if (it->cb.fn == fn && it->cb.arg == arg) {
      cancel_event(it->event);
      alarms_.erase(it);
      return 0;
    }
  }
  return KE_NOTFOUND_HANDLER;
}

}  // namespace ps2rt
