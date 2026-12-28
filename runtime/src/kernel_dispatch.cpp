// SPDX-License-Identifier: GPL-3.0-or-later
// System call numbers (the ps2sdk table) to kernel services. $v1 holds the number, $a0..$a3 and $t0 the arguments, $v0 the
// result; a negative number is the variant callable from an interrupt handler (it never blocks and never switches threads).
#include <cstdio>

#include "kernel_impl.hpp"
#include "ps2rt/guest_log.hpp"

namespace ps2rt {

namespace {
std::string describe(int nr) {
  const char* n = nullptr;
  (void)n;
  return "unsupported kernel call " + std::to_string(nr);
}
}  // namespace

void Kernel::syscall(Cpu& c, u32 pc) {
  const s32 nr = static_cast<s32>(c.r[3].w[0]);
  c.pc_hint = pc;
  if (cfg_.trace_syscalls) {
    std::fprintf(stderr, "sys %d (%x %x %x %x) from 0x%08x [thread %d]\n", nr, c.r[4].w[0], c.r[5].w[0], c.r[6].w[0], c.r[7].w[0], pc, current_);
    if (nr == 32) std::fprintf(stderr, "  CreateThread: entry 0x%08x stack 0x%08x size 0x%x priority %u\n", mem_.rd<u32>(c.r[4].w[0] + 4), mem_.rd<u32>(c.r[4].w[0] + 8), mem_.rd<u32>(c.r[4].w[0] + 12), mem_.rd<u32>(c.r[4].w[0] + 20));
  }
  const auto ov = overrides_.find(nr);
  if (ov != overrides_.end()) {
    ov->second(c);
  } else {
    const u32 user = mem_.rd<u32>(cfg_.syscall_table + 4u * (static_cast<u32>(nr < 0 ? -nr : nr) & 0xFFu));
    // A table entry that is a recompiled function replaces the kernel's call. One that points into kernel memory (a patch the program
    // copied there, which was never translated) cannot run: the kernel's own implementation of that number answers instead.
    if (user && find_function(user)) call(c, user);
    else dispatch(c, nr);
  }
  if (cfg_.trace_syscalls) {
    std::fprintf(stderr, "  -> %d\n", static_cast<s32>(c.r[2].w[0]));
    if (nr == 48) std::fprintf(stderr, "  status %u initial priority %u current priority %u\n", mem_.rd<u32>(c.r[5].w[0]), mem_.rd<u32>(c.r[5].w[0] + 20), mem_.rd<u32>(c.r[5].w[0] + 24));
  }
  if (nr < 0) return;
  std::unique_lock<std::mutex> lk(mu_);
  if (shutdown_) throw ThreadExit{};
  Thread& me = self();
  pump();
  if (!pending_.empty() && (c.cop0[12] & 0x10000)) deliver(c, lk);
  yield_if_urgent(lk, me);
}

void Kernel::dispatch(Cpu& c, int nr) {
  const bool irq = nr < 0;
  const int n = irq ? -nr : nr;
  auto arg = [&](int i) -> u32 { return c.r[i < 4 ? 4 + i : 8 + (i - 4)].w[0]; };
  auto ret = [&](s32 v) { c.r[2].sd[0] = v; };
  std::unique_lock<std::mutex> lk(mu_);
  if (shutdown_) throw ThreadExit{};

  // Alarms: the numbers differ between libkernel releases (24/252 set, 25/253/254 release, with interrupt variants).
  if (nr == 24 || nr == 252 || nr == -30 || nr == -253 || nr == -254) {
    ret(set_alarm(arg(0), arg(1), arg(2)));
    return;
  }
  if (nr == 25 || nr == 253 || nr == 254 || nr == -31 || nr == -255) {
    ret(release_alarm(static_cast<s32>(arg(0))));
    return;
  }

  switch (n) {
    // ---- process ----
    case 4:  // Exit
      exit_code_ = static_cast<int>(arg(0));
      done_ = true;
      shutdown_ = true;
      wake_all();
      throw ThreadExit{};
    case 2: ret(0); return;  // SetGsCrt
    case 1: case 6: case 7: case 12: case 123: case 135:  // ResetEE, LoadExecPS2, ExecPS2, Interrupt2Iop, ExecOSD, ExecPSX
      throw Fault("kernel call " + std::to_string(n) + " (reset, load/exec or EE-to-IOP interrupt) is not supported");
    // ---- interrupts ----
    case 10: ret(add_handler(2, arg(0), arg(1), arg(3))); return;  // AddSbusIntcHandler
    case 11: ret(remove_handler(2, arg(0), static_cast<s32>(arg(1)))); return;
    case 13: case 14: case 15: ret(0); return;  // SetVTLBRefillHandler, SetVCommonHandler, SetVInterruptHandler
    case 16: ret(add_handler(0, arg(0), arg(1), arg(3))); return;  // AddIntcHandler(2): cause, handler, next, arg
    case 17: ret(remove_handler(0, arg(0), static_cast<s32>(arg(1)))); return;
    case 18: ret(add_handler(1, arg(0), arg(1), arg(3))); return;  // AddDmacHandler(2)
    case 19: ret(remove_handler(1, arg(0), static_cast<s32>(arg(1)))); return;
    case 20: case 26: ret(static_cast<s32>(set_mask(intc_mask_, arg(0), true))); return;   // EnableIntc: returns the previous state
    case 21: case 27: ret(static_cast<s32>(set_mask(intc_mask_, arg(0), false))); return;
    case 22: case 28: ret(static_cast<s32>(set_mask(dmac_mask_, arg(0), true))); return;
    case 23: case 29: ret(static_cast<s32>(set_mask(dmac_mask_, arg(0), false))); return;
    case 92: case 94: ret(enable_handler(static_cast<s32>(arg(1)), true)); return;   // Enable{Intc,Dmac}Handler(cause, id)
    case 93: case 95: ret(enable_handler(static_cast<s32>(arg(1)), false)); return;
    // ---- threads ----
    case 32: ret(create_thread(arg(0))); return;
    case 33: {  // DeleteThread
      Thread* t = find(static_cast<s32>(arg(0)));
      if (!t) { ret(ke::kUnknownThread); return; }
      if (t->state != ThreadState::Dormant) { ret(ke::kNotDormant); return; }
      t->deleted = true;
      ret(ke::kOk);
      return;
    }
    case 34: ret(start_thread(lk, static_cast<s32>(arg(0)), arg(1))); return;
    case 35: exit_thread(false);
    case 36: exit_thread(true);
    case 37: case 38: ret(terminate_thread(lk, static_cast<s32>(arg(0)))); return;
    case 39: dispatch_disabled_ = true; ret(0); return;
    case 40: dispatch_disabled_ = false; ret(0); return;
    case 41: case 42: ret(change_priority(lk, static_cast<s32>(arg(0)), static_cast<s32>(arg(1)), irq)); return;
    case 43: case 44: {
      const s32 r = rotate_queue(lk, static_cast<s32>(arg(0)), irq);
      ret(r);
      // A thread that yields while no other thread is ready (an idle loop: `RotateThreadReadyQueue` in a loop) changes nothing: the
      // rest of its time slice passes at once instead of a million system calls per second of guest time.
      if (!irq && r == ke::kOk && !dispatch_disabled_ && !pick_ready()) c.budget = 0;
      return;
    }
    case 45: case 46: ret(release_wait(lk, static_cast<s32>(arg(0)), irq)); return;
    case 47: ret(self().id); return;  // GetThreadId
    case 48: case 49: ret(refer_thread(static_cast<s32>(arg(0)), arg(1))); return;
    case 50: ret(sleep_thread(lk)); return;
    case 51: case 52: ret(wakeup_thread(lk, static_cast<s32>(arg(0)), irq)); return;
    case 53: case 54: {  // CancelWakeupThread: returns the number of wake-ups that were pending
      Thread* t = find(static_cast<s32>(arg(0)));
      if (!t) { ret(ke::kUnknownThread); return; }
      ret(t->wakeups);
      t->wakeups = 0;
      return;
    }
    case 55: case 56: ret(suspend_thread(static_cast<s32>(arg(0)))); return;
    case 57: case 58: ret(resume_thread(lk, static_cast<s32>(arg(0)), irq)); return;
    case 60: {  // SetupThread(gp, stack, stack_size, args, root): returns the initial stack pointer
      const u32 size = arg(2) == 0xFFFFFFFFu ? 0x40000 : arg(2);
      const u32 top = arg(1) == 0xFFFFFFFFu ? Memory::kRamSize : arg(1) + size;
      stack_base_ = top - size;
      Thread& me = self();
      me.stack = stack_base_;
      me.stack_size = size;
      me.gp = arg(0);
      // Handlers that fire while every thread waits run on the idle register file: they address the program's globals through the
      // gp that SetupThread gave the kernel (the C library's start-up code passes the program's).
      idle_cpu_.r[28].d[0] = static_cast<u64>(static_cast<s64>(static_cast<s32>(arg(0))));
      c.r[2].d[0] = top - 0x2A0;  // the kernel keeps the argument block at the top
      return;
    }
    case 61:  // SetupHeap(start, size): size -1 extends the heap to the stack
      heap_start_ = arg(0);
      heap_end_ = arg(1) == 0xFFFFFFFFu ? stack_base_ : arg(0) + arg(1);
      c.r[2].d[0] = heap_start_;
      return;
    case 62: c.r[2].d[0] = heap_end_; return;  // EndOfHeap
    // ---- semaphores ----
    case 64: ret(create_sema(arg(0))); return;
    case 65: case 73: ret(delete_sema(lk, static_cast<s32>(arg(0)), irq)); return;
    case 66: case 67: ret(signal_sema(lk, static_cast<s32>(arg(0)), irq)); return;
    case 68: ret(wait_sema(lk, static_cast<s32>(arg(0)))); return;
    case 69: case 70: ret(poll_sema(static_cast<s32>(arg(0)))); return;
    case 71: case 72: ret(refer_sema(static_cast<s32>(arg(0)), arg(1))); return;
    // ---- event flags: creation and the bit store only; waiting on them is not a kernel call of this table ----
    case 80: {
      auto f = std::make_unique<Flag>();
      f->attr = mem_.rd<u32>(arg(0));
      f->option = mem_.rd<u32>(arg(0) + 4);
      f->bits = mem_.rd<u32>(arg(0) + 8);
      f->id = next_flag_++;
      const s32 id = f->id;
      flags_[id] = std::move(f);
      ret(id);
      return;
    }
    case 81: ret(flags_.erase(static_cast<s32>(arg(0))) ? static_cast<s32>(arg(0)) : ke::kUnknownEventFlag); return;
    case 82: case 83: {
      const auto it = flags_.find(static_cast<s32>(arg(0)));
      if (it == flags_.end()) { ret(ke::kUnknownEventFlag); return; }
      it->second->bits |= arg(1);
      ret(ke::kOk);
      return;
    }
    // ---- configuration and information ----
    case 74: osd_config_ = mem_.rd<u32>(arg(0)); ret(0); return;     // SetOsdConfigParam
    case 75: mem_.wr<u32>(arg(0), osd_config_); ret(0); return;      // GetOsdConfigParam
    case 110: osd_config2_ = mem_.rd<u32>(arg(0)); ret(0); return;
    case 111: mem_.wr<u32>(arg(0), osd_config2_); ret(0); return;
    case 76: case 77: case 78: case 79: case 128: ret(0); return;   // Get/SetGs{H,V}Param, GetGsDxDyOffset
    case 85: case 86: case 87: case 88: case 130: ret(0); return;    // TLB calls: no address translation here
    case 89: case 90: case 91: case 96: case 97: case 98: case 100: case 102: case 104: case 106: ret(0); return;  // scratchpad, cache, config: no effect here
    case 99: case 103: ret(static_cast<s32>(c.cop0[arg(0) & 31])); return;  // GetCop0
    case 108: case 109: case 114: ret(0); return;                     // SetCPUTimerHandler, SetCPUTimer, SetPgifHandler
    case 112: ret(static_cast<s32>(gs_imr_)); return;                 // GsGetIMR
    case 113: { const u32 old = gs_imr_; gs_imr_ = arg(0); ret(static_cast<s32>(old)); return; }  // GsPutIMR
    case 115: vsync_flag1_ = arg(0); vsync_flag2_ = arg(1); ret(0); return;  // SetVSyncFlag
    case 116:  // SetSyscall(number, handler): the table is guest memory
      mem_.wr<u32>(cfg_.syscall_table + 4u * (arg(0) & 0xFFu), arg(1));
      ret(0);
      return;
    case 117: ret(0); return;                                         // print
    case 124: {  // Deci2Call(function, parameters): function 0x10 prints the string whose address is the first word of the parameters
      const s32 fn = static_cast<s32>(arg(0));
      const u32 params = arg(1);
      auto sock = [&](u32 sd) -> Deci2Socket* {
        const auto it = deci2_.find(sd);
        return it == deci2_.end() ? nullptr : &it->second;
      };
      // The manager calls the socket's handler(event, socket, opt) in interrupt context.
      auto event = [&](Deci2Socket& s, u32 sd, u32 ev) {
        Cpu h = c;
        h.r[29].d[0] = cfg_.interrupt_stack_top;
        h.r[4].d[0] = ev;
        h.r[5].d[0] = sd;
        h.r[6].d[0] = s.opt;
        h.budget = 1 << 30;
        const u32 fnaddr = s.handler;
        in_interrupt_ = true;
        lk.unlock();
        try {
          call(h, fnaddr);
        } catch (...) {
          lk.lock();
          in_interrupt_ = false;
          throw;
        }
        lk.lock();
        in_interrupt_ = false;
      };
      if (fn == 1 && params) {  // Open(protocol, opt, handler, ...): a socket number
        Deci2Socket s;
        s.protocol = mem_.rd<u32>(params);
        s.opt = mem_.rd<u32>(params + 4);
        s.handler = mem_.rd<u32>(params + 8);
        const u32 sd = next_deci2_++;
        deci2_[sd] = std::move(s);
        ret(static_cast<s32>(sd));
        return;
      }
      if (fn == 2 && params) {  // Close(socket)
        ret(deci2_.erase(mem_.rd<u32>(params)) ? 0 : -1);
        return;
      }
      if (fn == 3 && params) {  // ReqSend(socket, destination): the send is carried out by the next Poll
        Deci2Socket* s = sock(mem_.rd<u32>(params));
        if (!s) {
          ret(-1);
          return;
        }
        s->send_pending = true;
        ret(1);
        return;
      }
      if (fn == 4 && params) {  // Poll(socket): runs what the manager has to tell the handler, here the write and its completion
        const u32 sd = mem_.rd<u32>(params);
        Deci2Socket* s = sock(sd);
        if (s && s->send_pending && s->handler) {
          s->send_pending = false;
          event(*s, sd, 3);  // DECI2_WRITE: the handler hands over its data with ExSend
          if ((s = sock(sd)) != nullptr) event(*s, sd, 4);  // DECI2_WRITEDONE
        }
        ret(0);
        return;
      }
      if (fn == -6 && params) {  // ExSend(socket, data, length): everything is taken
        ret(static_cast<s32>(mem_.rd<u32>(params + 8) & 0xFFFF));
        return;
      }
      if (fn == 0x10 && params) {
        const u32 str = mem_.rd<u32>(arg(1));
        std::string text;
        for (u32 i = 0; i < 1024; ++i) {
          const char ch = static_cast<char>(mem_.rd<u8>(str + i));
          if (!ch) break;
          text.push_back(ch);
        }
        if (!text.empty() && text.back() == '\n') text.pop_back();
        guest_log().emit(text, now_ns());
      }
      ret(0);
      return;
    }
    case 125: ret(0); return;                                         // PSMode
    case 126: ret(0); return;                                         // MachineType
    case 127: ret(static_cast<s32>(Memory::kRamSize)); return;       // GetMemorySize
    case 131: ret(0); return;                                         // FindAddress
    case 107: case 118: case 119: case 120: case 121: case 122:       // SIF DMA and registers: provided by the IOP layer
      throw Fault("SIF kernel call " + std::to_string(n) + " needs the IOP layer (register it with Kernel::on_syscall)");
    default: break;
  }
  throw Fault(describe(nr));
}

}  // namespace ps2rt
