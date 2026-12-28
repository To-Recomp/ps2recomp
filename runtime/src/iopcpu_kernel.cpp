// SPDX-License-Identifier: GPL-3.0-or-later
// The core of the HLE IOP kernel: scheduler, events, interrupt dispatch, guest calls, module loading and the run loop.
// The library functions (the kernel API the modules import) are in iopcpu_libs.cpp and iopcpu_sif.cpp.
#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "ps2rt/iop.hpp"
#include "ps2rt/iop_runtime.hpp"

namespace ps2rt {

namespace {
constexpr u32 kHwIcrBase = 0x1F8010F4;
constexpr u32 kVblankPeriod = 615015;  // NTSC 59.94 Hz in IOP clocks
constexpr u32 kVblankLength = 51610;   // the vertical blanking interval, about 1.4 ms
constexpr unsigned kTimerIrq[6] = {4, 5, 6, 14, 15, 16};
constexpr u32 kTimerAddr[6] = {0x1F801100, 0x1F801110, 0x1F801120, 0x1F801480, 0x1F801490, 0x1F8014A0};
}  // namespace

u32 HleCall::arg(unsigned i) const {
  if (i < 4) return cpu.r[4 + i];
  return cpu.load32(cpu.r[29] + 16 + 4 * (i - 4));  // o32: the stack holds a0..a3's home slots, then the fifth argument
}

IopRuntime::IopRuntime(Iop& iop) : iop_(iop), bus_(iop.ram(0, Iop::kRamSize), Iop::kRamSize), cpu_(bus_) {
  cpu_.set_hooks(this);
  cpu_.sr = 0x401;  // kernel mode, interrupts enabled, the external interrupt line unmasked
  bus_.set_ictrl(1);
  const u32 trap_words[] = {IopCpu::trap_word(kTrapCallRet), IopCpu::trap_word(kTrapThreadExit), IopCpu::trap_word(kTrapContRet),
                            IopCpu::trap_word(kTrapRpcLoop)};
  for (u32 i = 0; i < 4; ++i) std::memcpy(mem(kTrapPage + 4 * i, 4), &trap_words[i], 4);
}

IopRuntime::~IopRuntime() = default;

void IopRuntime::note_unimplemented(const std::string& lib, u32 ordinal) {
  const char* n = hle_name(lib, ordinal);
  char buf[96];
  std::snprintf(buf, sizeof buf, "%s:%u%s%s", lib.c_str(), ordinal, n ? " " : "", n ? n : "");
  for (const auto& s : unimplemented_) {
    if (s == buf) return;
  }
  unimplemented_.push_back(buf);
  std::fprintf(stderr, "[iopcpu] unimplemented import %s\n", buf);
}

// ---- memory -------------------------------------------------------------------------------------------------------------

std::string IopRuntime::cstr(u32 addr, u32 max) {
  std::string s;
  for (u32 i = 0; i < max; ++i) {
    const u8 c = cpu_.load8(addr + i);
    if (!c) break;
    s.push_back(static_cast<char>(c));
  }
  return s;
}

u32 IopRuntime::sysmem_alloc(u32 size) {
  size = (size + 63) & ~63u;
  if (!size) return 0;
  // first the blocks the modules gave back (best fit, the rest of a big block stays free), then the IOP heap
  Alloc* best = nullptr;
  for (Alloc& a : allocs_) {
    if (a.free && a.size >= size && (!best || a.size < best->size)) best = &a;
  }
  if (best) {
    const u32 addr = best->addr;
    if (best->size >= size + 64) {
      const Alloc rest{best->addr + size, best->size - size, true};
      best->size = size;
      best->free = false;
      allocs_.push_back(rest);  // invalidates `best`
    } else {
      best->free = false;
    }
    return addr;
  }
  const u32 addr = iop_.alloc(size);
  if (addr) allocs_.push_back({addr, size, false});
  return addr;
}

bool IopRuntime::sysmem_free(u32 addr) {
  for (Alloc& a : allocs_) {
    if (a.addr == addr && !a.free) {
      a.free = true;
      return true;
    }
  }
  return false;
}

u32 IopRuntime::sysmem_block_size(u32 addr) {
  for (const Alloc& a : allocs_) {
    if (a.addr == addr && !a.free) return a.size;
  }
  return 0;
}

// ---- threads and scheduling ---------------------------------------------------------------------------------------------

IopRuntime::Thread* IopRuntime::thread_by_id(s32 id) {
  auto it = threads_.find(id);
  return it == threads_.end() ? nullptr : &it->second;
}
IopRuntime::Sema* IopRuntime::sema_by_id(s32 id) {
  auto it = semas_.find(id);
  return it == semas_.end() ? nullptr : &it->second;
}
IopRuntime::Evf* IopRuntime::evf_by_id(s32 id) {
  auto it = evfs_.find(id);
  return it == evfs_.end() ? nullptr : &it->second;
}
IopRuntime::Mbx* IopRuntime::mbx_by_id(s32 id) {
  auto it = mbxs_.find(id);
  return it == mbxs_.end() ? nullptr : &it->second;
}

void IopRuntime::make_ready(Thread& t, bool front) {
  t.state = TState::Ready;
  if (front) ready_.push_front(&t);
  else ready_.push_back(&t);
}

void IopRuntime::remove_ready(Thread& t) {
  ready_.erase(std::remove(ready_.begin(), ready_.end(), &t), ready_.end());
}

IopRuntime::Thread* IopRuntime::pick_next() {
  Thread* best = nullptr;
  for (Thread* t : ready_) {
    if (!best || t->prio < best->prio) best = t;
  }
  if (best) remove_ready(*best);
  return best;
}

// Makes `t` the running thread (nullptr: the processor idles). The previous context must have been saved by the caller.
void IopRuntime::switch_to(Thread* t) {
  cur_ = t;
  switched_ = true;
  if (!t) {
    cpu_.stop();
    return;
  }
  t->state = TState::Running;
  ++t->switches;
  cpu_.load(t->ctx);
  cpu_.sr = (cpu_.sr & ~1u) | t->ie;
}

void IopRuntime::reschedule() {
  resched_ = false;
  if (nest_ > 0 || dispatch_disabled_) {
    resched_ = true;
    return;
  }
  Thread* best = nullptr;
  for (Thread* t : ready_) {
    if (!best || t->prio < best->prio) best = t;
  }
  if (!best) return;
  if (cur_) {
    if (best->prio >= cur_->prio) return;
    cpu_.flush_load();
    cpu_.save(cur_->ctx);
    cur_->ie = cpu_.sr & 1;
    make_ready(*cur_, true);
  }
  Thread* next = pick_next();
  switch_to(next);
}

void IopRuntime::block_current(int wait_type, int wait_id, bool restart_loop) {
  Thread* t = cur_;
  if (!t) return;
  cpu_.flush_load();
  cpu_.r[2] = 0;
  cpu_.jump(restart_loop ? kRpcLoopAddr : cpu_.r[31]);
  cpu_.save(t->ctx);
  t->ie = cpu_.sr & 1;
  t->state = TState::Wait;
  t->wait_type = wait_type;
  t->wait_id = wait_id;
  switch_to(pick_next());
}

void IopRuntime::cancel_wait_links(Thread& t) {
  if (t.delay_event) {
    cancel_event(t.delay_event);
    t.delay_event = 0;
  }
  for (auto& kv : semas_) {
    auto& w = kv.second.waiters;
    w.erase(std::remove(w.begin(), w.end(), t.id), w.end());
  }
  for (auto& kv : evfs_) {
    auto& w = kv.second.waiters;
    w.erase(std::remove(w.begin(), w.end(), t.id), w.end());
  }
  for (auto& kv : mbxs_) {
    auto& w = kv.second.waiters;
    w.erase(std::remove(w.begin(), w.end(), t.id), w.end());
  }
  vblank_waiters_.erase(std::remove_if(vblank_waiters_.begin(), vblank_waiters_.end(), [&](const VblankWaiter& v) { return v.thread == t.id; }),
                        vblank_waiters_.end());
}

void IopRuntime::wake(Thread& t, s32 result) {
  if (t.state != TState::Wait && t.state != TState::WaitSuspend) return;
  if (t.delay_event) {
    cancel_event(t.delay_event);
    t.delay_event = 0;
  }
  t.ctx.r[2] = static_cast<u32>(result);
  t.wait_type = 0;
  t.wait_id = 0;
  if (t.state == TState::WaitSuspend) {
    t.state = TState::Suspend;
  } else {
    make_ready(t);
    need_resched();
  }
}

void IopRuntime::kill_thread(Thread& t) {
  cancel_wait_links(t);
  remove_ready(t);
  t.conts.clear();
  t.state = TState::Dormant;
  t.wait_type = t.wait_id = 0;
  t.wakeup_count = 0;
}

void IopRuntime::thread_exit_current(bool delete_it) {
  Thread* t = cur_;
  if (!t) return;
  const s32 id = t->id;
  const u32 stack = t->stack;
  kill_thread(*t);
  cur_ = nullptr;
  if (delete_it) {
    sysmem_free(stack);
    threads_.erase(id);
  }
  switch_to(pick_next());
}

// ---- events -------------------------------------------------------------------------------------------------------------

u64 IopRuntime::schedule_event(u64 delay_cycles, std::function<void()> fn) {
  const u64 id = next_event_id_++;
  events_.emplace(cpu_.cycles + std::max<u64>(delay_cycles, 1), std::make_pair(id, std::move(fn)));
  cpu_.stop();  // the running slice was sized without this event: end it so run() looks at the event queue again
  return id;
}

void IopRuntime::cancel_event(u64 id) {
  for (auto it = events_.begin(); it != events_.end(); ++it) {
    if (it->second.first == id) {
      events_.erase(it);
      return;
    }
  }
}

void IopRuntime::process_events() {
  while (!events_.empty() && events_.begin()->first <= cpu_.cycles) {
    auto fn = std::move(events_.begin()->second.second);
    events_.erase(events_.begin());
    fn();
  }
  if (resched_) reschedule();
}

// ---- guest calls --------------------------------------------------------------------------------------------------------

u32 IopRuntime::call_guest(const Callback& cb, u32 a0, u32 a1, u32 a2) {
  const IopCpu::Snapshot snap = cpu_.snapshot();
  cpu_.discard_load();  // a load in flight belongs to the interrupted code: it lands when the snapshot is restored, not in the handler
  const u32 sr0 = cpu_.sr;
  const bool switched0 = switched_;
  const u32 sp = nest_ == 0 ? kIntrStackTop : (cpu_.r[29] - 128) & ~7u;
  ++nest_;
  cpu_.r[4] = a0;
  cpu_.r[5] = a1;
  cpu_.r[6] = a2;
  cpu_.r[28] = cb.gp;
  cpu_.r[29] = sp;
  cpu_.r[31] = kCallRetAddr;
  cpu_.sr &= ~1u;  // handlers run with interrupts off
  cpu_.jump(cb.fn);
  nested_done_ = false;
  u64 spent = 0;
  while (!nested_done_) {
    spent += cpu_.run(1u << 20);
    if (spent > 400000000ull) {
      std::fprintf(stderr, "[iopcpu] callback 0x%08x did not return\n", cb.fn);
      break;
    }
  }
  nested_done_ = false;
  const u32 result = cpu_.r[2];
  cpu_.restore(snap);
  cpu_.sr = sr0;
  switched_ = switched0;
  --nest_;
  return result;
}

void IopRuntime::thread_call(const Callback& cb, u32 a0, u32 a1, u32 a2, const Cont& cont) {
  Thread* t = cur_;
  Cont c = cont;
  c.saved_ra = cpu_.r[31];
  c.saved_gp = cpu_.r[28];
  t->conts.push_back(c);
  cpu_.r[4] = a0;
  cpu_.r[5] = a1;
  cpu_.r[6] = a2;
  cpu_.r[28] = cb.gp;
  cpu_.r[31] = kContRetAddr;
  cpu_.jump(cb.fn);
  switched_ = true;
}

// ---- interrupts ---------------------------------------------------------------------------------------------------------

void IopRuntime::timer_irq(unsigned irq) {
  int i = -1;
  for (int k = 0; k < 6; ++k) {
    if (kTimerIrq[k] == irq) i = k;
  }
  if (i < 0 || !timers_[i].has_handler) return;
  HardTimer& t = timers_[i];
  const u32 reg = kTimerAddr[i];
  const u32 ctrl = bus_.read(reg + 4, 2);
  u32 stop = 0;
  if ((ctrl & 0x1000) && t.overflow.fn) {
    if (call_guest(t.overflow, t.overflow.arg) == 0) stop |= 1u << 5;
  }
  if ((ctrl & 0x800) && t.timeup.fn) {
    const u32 next = call_guest(t.timeup, t.timeup.arg);
    if (next == 0) stop |= 1u << 4;
    else bus_.write(reg + 8, i < 3 ? 2 : 4, next);  // the handler's return value is the new compare value
  }
  if (stop || t.mode == 0) {
    t.mode = 0;
    bus_.write(reg + 4, 2, 0);
  }
}

void IopRuntime::dispatch_irq(unsigned irq) {
  if (irq == kIrqDma) {
    const u32 flags = bus_.take_dma_flags();
    for (unsigned ch = 0; ch < 14; ++ch) {
      if (flags & (1u << ch)) dispatch_irq(ch < 7 ? 32 + ch : 33 + ch);
    }
  }
  if (irq < 32) {
    for (unsigned k = 0; k < 6; ++k) {
      if (kTimerIrq[k] == irq) timer_irq(irq);
    }
  }
  auto it = intr_handlers_.find(irq);
  if (it != intr_handlers_.end()) call_guest(it->second, it->second.arg);
}

void IopRuntime::service_interrupts() {
  for (int guard = 0; guard < 64 && bus_.irq(); ++guard) {
    const u32 pend = bus_.istat() & bus_.imask();
    for (unsigned bit = 0; bit < 32; ++bit) {
      if (!(pend & (1u << bit))) continue;
      bus_.ack(1u << bit);  // the kernel acknowledges the line before running its handler
      dispatch_irq(bit);
    }
  }
}

bool IopRuntime::on_exception(IopCpu& cpu, u32 code, u32 ipc, bool bd) {
  if (code == IopCpu::kInt) {
    service_interrupts();
    if (resched_) reschedule();
    return true;
  }
  if (code == IopCpu::kBp || code == IopCpu::kSys) {  // `break` is how compilers report division by zero; the kernel ignores both
    cpu.jump(ipc + 4);
    return true;
  }
  std::fprintf(stderr, "[iopcpu] exception %u at 0x%08x%s (badvaddr 0x%08x, thread %d): %s\n", code, ipc, bd ? " (delay slot)" : "", cpu.badvaddr,
               cur_ ? cur_->id : 0, cur_ ? "thread terminated" : "ignored");
  if (nest_ > 0) {  // a handler faulted: abandon it
    nested_done_ = true;
    cpu.stop();
    cpu.r[2] = 0;
    return true;
  }
  if (cur_) {
    thread_exit_current(false);
    return true;
  }
  cpu.jump(ipc + 4);
  return true;
}

// ---- traps --------------------------------------------------------------------------------------------------------------

void IopRuntime::on_trap(IopCpu&, u32 index) {
  switched_ = false;
  if (index >= kFirstImport) on_import_trap(index - kFirstImport);
  else run_internal_trap(index);
  if (resched_ && nest_ == 0 && !dispatch_disabled_) reschedule();
}

void IopRuntime::on_import_trap(u32 slot_index) {
  if (slot_index >= slots_.size()) {
    cpu_.r[2] = 0;
    cpu_.jump(cpu_.r[31]);
    return;
  }
  ImportSlot& s = slots_[slot_index];
  if (!s.fn) {
    u32 addr;
    if (resolve_guest_export(s.lib, s.ordinal, addr)) {  // the exporting module registered after this one was linked
      const u32 j = 0x08000000u | ((addr >> 2) & 0x03FFFFFFu), nopw = 0;
      std::memcpy(mem(s.stub, 4), &j, 4);
      std::memcpy(mem(s.stub + 4, 4), &nopw, 4);
      cpu_.jump(s.stub);
      return;
    }
    note_unimplemented(s.lib, s.ordinal);
    const char* n = hle_name(s.lib, s.ordinal);
    char buf[96];
    std::snprintf(buf, sizeof buf, "%s:%u%s%s", s.lib.c_str(), s.ordinal, n ? " " : "", n ? n : "");
    if (std::find(called_.begin(), called_.end(), buf) == called_.end()) {
      called_.push_back(buf);
      std::fprintf(stderr, "[iopcpu] unimplemented import %s CALLED from 0x%x (0x%x, 0x%x, 0x%x, 0x%x), returns 0\n", buf, cpu_.r[31], cpu_.r[4], cpu_.r[5],
                   cpu_.r[6], cpu_.r[7]);
    }
    cpu_.r[2] = 0;
    cpu_.jump(cpu_.r[31]);
    return;
  }
  HleCall c{*this, cpu_};
  const u32 ra = cpu_.r[31], a0 = cpu_.r[4], a1 = cpu_.r[5], a2 = cpu_.r[6], a3 = cpu_.r[7];
  s.fn->fn(c);
  if (trace_calls_) {
    std::fprintf(stderr, "[iopcpu] t%d %s:%s(0x%x, 0x%x, 0x%x, 0x%x) ra=0x%x -> 0x%x%s\n", cur_ ? cur_->id : 0, s.lib.c_str(), s.fn->name, a0, a1, a2, a3, ra,
                 c.ret, switched_ ? " (switched)" : "");
  }
  if (!switched_) {
    cpu_.r[2] = c.ret;
    cpu_.jump(cpu_.r[31]);
  }
}

void IopRuntime::run_internal_trap(u32 index) {
  switch (index) {
    case kTrapCallRet:
      nested_done_ = true;
      cpu_.stop();
      break;
    case kTrapThreadExit: {
      Thread* t = cur_;
      if (!t) break;
      if (t->loader_done) {
        LoadDone done = std::move(t->loader_done);
        t->loader_done = nullptr;
        const s32 id = t->loader_id, result = static_cast<s32>(cpu_.r[2]);
        for (auto& m : modules_) {
          if (m.id == static_cast<u32>(id)) {
            m.started = true;
            m.start_result = result;
          }
        }
        thread_exit_current(true);
        done(id, result);
      } else {
        thread_exit_current(false);
      }
      break;
    }
    case kTrapContRet: {
      Thread* t = cur_;
      if (!t || t->conts.empty()) {
        cpu_.jump(cpu_.r[31]);
        break;
      }
      const Cont c = t->conts.back();
      t->conts.pop_back();
      const u32 result = cpu_.r[2];
      rpc_finish(c, result);
      cpu_.r[28] = c.saved_gp;
      if (c.kind == Cont::RpcLoop) {
        rpc_loop_step();
      } else {
        cpu_.r[2] = 0;
        cpu_.jump(c.saved_ra);
      }
      break;
    }
    case kTrapRpcLoop:
      rpc_loop_step();
      break;
    default:
      cpu_.jump(cpu_.r[31]);
      break;
  }
}

// ---- the RPC server loop ------------------------------------------------------------------------------------------------

const IopRuntime::RpcServer* IopRuntime::find_rpc_server(u32 sid) const {
  auto it = servers_.find(sid);
  return it == servers_.end() ? nullptr : &it->second;
}

void IopRuntime::rpc_loop_step() {
  Thread* t = cur_;
  auto qit = queues_.find(t->rpc_queue);
  if (qit == queues_.end() || qit->second.pending.empty()) {
    t->wakeup_count = 0;  // SleepThread consumes stored wakeups, then the loop finds nothing again
    block_current(kWaitSleep, 0, true);
    return;
  }
  const RpcRequest req = qit->second.pending.front();
  qit->second.pending.pop_front();
  auto sit = servers_.find(req.sid);
  if (sit == servers_.end()) {
    rpc_finish(Cont{Cont::RpcLoop, 0, 0, 0, 0, req}, 0);
    rpc_loop_step();
    return;
  }
  const RpcServer& s = sit->second;
  Cont c;
  c.kind = Cont::RpcLoop;
  c.qd = t->rpc_queue;
  c.sd = s.sd;
  c.req = req;
  cpu_.store32(s.sd + 36, req.fno);  // the fields the real library keeps in the server data
  cpu_.store32(s.sd + 12, req.ssize);
  cpu_.store32(s.sd + 44, req.rsize);
  thread_call({s.func, 0, s.gp}, req.fno, s.buf, req.ssize, c);
}

void IopRuntime::rpc_finish(const Cont& c, u32 result_ptr) {
  std::vector<u8> reply(c.req.rsize, 0);
  if (c.req.rsize && result_ptr) {
    if (const u8* p = mem(result_ptr, c.req.rsize)) std::memcpy(reply.data(), p, c.req.rsize);
  }
  if (on_rpc_done) on_rpc_done(c.req.token, std::move(reply));
}

bool IopRuntime::rpc_enqueue(const RpcRequest& req) {
  auto sit = servers_.find(req.sid);
  if (sit == servers_.end()) return false;
  RpcQueue& q = queues_[sit->second.qd];
  q.pending.push_back(req);
  if (Thread* t = thread_by_id(q.thread)) {
    if (t->state == TState::Wait && t->wait_type == kWaitSleep) wake(*t, 0);
    else ++t->wakeup_count;
    reschedule();
  }
  return true;
}

bool IopRuntime::sif_command(u32 cid, u32 pkt, u32 size) {
  auto it = cmd_handlers_.find(cid);
  if (it == cmd_handlers_.end()) return false;
  const Callback cb = it->second;
  // A SIF command packet is at most 112 bytes. The ring holds more packets than the IOP can fall behind by between two of its
  // time slices.
  constexpr u32 kSlot = 128, kSlots = 256;
  if (!cmd_ring_) cmd_ring_ = sysmem_alloc(kSlot * kSlots);
  u8* src = mem(pkt, std::min<u32>(size, kSlot));
  u32 copy = pkt;
  if (cmd_ring_ && src) {
    copy = cmd_ring_ + (cmd_slot_++ % kSlots) * kSlot;
    std::memcpy(mem(copy, kSlot), src, std::min<u32>(size, kSlot));
  }
  schedule_event(1, [this, cb, copy] { call_guest(cb, copy, cb.arg); });
  return true;
}

// ---- vertical blank -----------------------------------------------------------------------------------------------------

void IopRuntime::setup_vblank() {
  if (vblank_running_) return;
  vblank_running_ = true;
  schedule_event(kVblankPeriod - kVblankLength, [this] { vblank_start(); });
}

void IopRuntime::vblank_start() {
  in_vblank_ = true;
  bus_.raise(kIrqVblank);
  for (auto it = vblank_waiters_.begin(); it != vblank_waiters_.end();) {
    if (it->kind == 0 || it->kind == 2) {
      if (Thread* t = thread_by_id(it->thread)) wake(*t, 0);
      it = vblank_waiters_.erase(it);
    } else {
      ++it;
    }
  }
  const auto handlers = vblank_start_handlers_;
  for (const Callback& cb : handlers) call_guest(cb, cb.arg);
  schedule_event(kVblankLength, [this] { vblank_end(); });
}

void IopRuntime::vblank_end() {
  in_vblank_ = false;
  bus_.raise(kIrqEvblank);
  for (auto it = vblank_waiters_.begin(); it != vblank_waiters_.end();) {
    if (it->kind == 1 || it->kind == 3) {
      if (Thread* t = thread_by_id(it->thread)) wake(*t, 0);
      it = vblank_waiters_.erase(it);
    } else {
      ++it;
    }
  }
  const auto handlers = vblank_end_handlers_;
  for (const Callback& cb : handlers) call_guest(cb, cb.arg);
  schedule_event(kVblankPeriod - kVblankLength, [this] { vblank_start(); });
}

// ---- modules ------------------------------------------------------------------------------------------------------------

bool IopRuntime::is_stock_module(const std::string& name) {
  static const char* const kStock[] = {
      "loadcore", "excepman", "intrman", "sysmem", "threadman", "timrman", "vblank", "dmacman", "heaplib", "stdio", "sysclib", "modload",
      "sifman", "sifcmd", "sifinit", "ioman", "iomanx", "fileio", "fileio_service", "loadfile", "iopmgr", "secrman", "secrman_special",
      "sio2man", "padman", "xpadman", "mtapman", "multitap_manager", "xmtapman", "mcman", "mcserv", "xmcman", "xmcserv", "cdvd_driver",
      "cdvdman", "cdvdfsv", "cdvd_ee_driver", "cdvd_st_driver", "cdvdstm", "rmman", "rmman2", "rmrpc", "iop_heap", "iopheap"};
  std::string l;
  for (char c : name) l.push_back(static_cast<char>(c >= 'A' && c <= 'Z' ? c + 32 : c));
  for (const char* s : kStock) {
    if (l == s) return true;
  }
  return false;
}

bool IopRuntime::resolve_guest_export(const std::string& lib, u32 ordinal, u32& addr) const {
  auto it = exports_.find(lib);
  if (it == exports_.end() || ordinal >= it->second.size() || it->second[ordinal] == 0) return false;
  addr = it->second[ordinal];
  return true;
}

void IopRuntime::link_imports(const std::vector<IrxImport>& imports, u32 base) {
  for (const IrxImport& imp : imports) {
    for (size_t k = 0; k < imp.ordinals.size(); ++k) {
      const u32 stub = base + imp.table + 0x14 + 8 * static_cast<u32>(k);
      const u32 ord = imp.ordinals[k];
      u32 target;
      u32 w0, w1 = 0;
      if (resolve_guest_export(imp.lib, ord, target)) {
        w0 = 0x08000000u | ((target >> 2) & 0x03FFFFFFu);  // j <exported function>; the delay slot is a nop
      } else {
        ImportSlot slot;
        slot.lib = imp.lib;
        slot.ordinal = ord;
        slot.stub = stub;
        slot.fn = hle_find(imp.lib, ord);
        slots_.push_back(slot);
        w0 = IopCpu::trap_word(kFirstImport + static_cast<u32>(slots_.size() - 1));
        std::memcpy(&w1, mem(stub + 4, 4), 4);  // keep the ordinal marker for readability in dumps
        if (slot.fn == nullptr && is_kernel_library(imp.lib)) note_unimplemented(imp.lib, ord);
      }
      std::memcpy(mem(stub, 4), &w0, 4);
      std::memcpy(mem(stub + 4, 4), &w1, 4);
    }
  }
}

bool IopRuntime::is_kernel_library(const std::string& lib) const {
  // The libraries of the real IOP kernel and its stock modules. Anything else is exported by a module of the program, which may
  // register after the importer was linked, so only a call that finds nothing reports it.
  static const char* const kHle[] = {"loadcore", "sysmem", "intrman", "thbase", "thsemap", "thevent", "thmsgbx", "timrman", "vblank",
                                     "sifman",   "sifcmd", "stdio",   "sysclib", "ioman",   "modload", "dmacman", "excepman", "heaplib",
                                     "thfpool", "thvpool", "cdvdman", "sio2man", "secrman", "iomanx", "mcman", "padman"};
  for (const char* h : kHle) {
    if (lib == h) return true;
  }
  return false;
}

bool IopRuntime::load_module(const u8* elf, std::size_t size, const std::string& label, const std::vector<u8>& args, LoadDone done, std::string& err) {
  const s32 id = load_module_image(elf, size, err);
  if (id < 0) return false;
  return start_module(static_cast<u32>(id), label, args, std::move(done));
}

s32 IopRuntime::load_module_image(const u8* elf, std::size_t size, std::string& err) {
  IrxInfo info;
  if (!irx_parse(elf, size, info, err)) return -1;
  const u32 base = sysmem_alloc(info.mem_size);
  if (!base) {
    err = "out of IOP memory";
    return -1;
  }
  u8* img = mem(base, info.mem_size);
  if (!img) {
    err = "bad image address";
    return -1;
  }
  std::string rerr;
  if (!irx_relocate(elf, info, base, img, rerr)) std::fprintf(stderr, "[iopcpu] %s: %s\n", info.name.c_str(), rerr.c_str());
  link_imports(irx_find_imports(img, info.mem_size), base);

  ModuleInfo m;
  m.name = info.name;
  m.id = iop_.add_module(info.name);
  m.base = base;
  m.size = info.mem_size;
  m.entry = base + info.entry;
  m.gp = base + info.gp;
  modules_.push_back(m);
  setup_vblank();
  return static_cast<s32>(m.id);
}

bool IopRuntime::start_module(u32 module_id, const std::string& label, const std::vector<u8>& args, LoadDone done) {
  const ModuleInfo* found = nullptr;
  for (const ModuleInfo& mi : modules_) {
    if (mi.id == module_id) found = &mi;
  }
  if (!found) return false;
  const ModuleInfo m = *found;

  // argv: the module's path first, then the strings the EE sent
  std::vector<std::string> argv{label};
  {
    std::string cur;
    for (size_t i = 0; i < args.size(); ++i) {
      if (args[i]) {
        cur.push_back(static_cast<char>(args[i]));
      } else {
        argv.push_back(cur);
        cur.clear();
      }
    }
    if (!cur.empty()) argv.push_back(cur);
  }
  size_t bytes = 4 * argv.size();
  for (const auto& s : argv) bytes += s.size() + 1;
  const u32 argmem = sysmem_alloc(static_cast<u32>(bytes) + 16);
  u32 argv_ptr = 0;
  if (argmem) {
    u32 str = argmem + 4 * static_cast<u32>(argv.size());
    for (size_t i = 0; i < argv.size(); ++i) {
      cpu_.store32(argmem + 4 * static_cast<u32>(i), str);
      std::memcpy(mem(str, static_cast<u32>(argv[i].size()) + 1), argv[i].c_str(), argv[i].size() + 1);
      str += static_cast<u32>(argv[i].size()) + 1;
    }
    argv_ptr = argmem;
  }

  Thread t;
  t.id = next_id_++;
  t.name = "start:" + m.name;
  t.entry = m.entry;
  t.gp = m.gp;
  t.attr = 0x02000000;
  t.stack_size = 0x4000;
  t.stack = sysmem_alloc(t.stack_size);
  t.init_prio = t.prio = 8;
  t.loader_done = std::move(done);
  t.loader_id = static_cast<s32>(m.id);
  std::memset(&t.ctx, 0, sizeof t.ctx);
  t.ctx.r[4] = static_cast<u32>(argv.size());
  t.ctx.r[5] = argv_ptr;
  t.ctx.r[28] = t.gp;
  t.ctx.r[29] = t.stack + t.stack_size - 16;
  t.ctx.r[31] = kThreadExitAddr;
  t.ctx.pc = t.entry;
  t.ctx.npc = t.entry + 4;
  auto ins = threads_.emplace(t.id, std::move(t));
  make_ready(ins.first->second);
  reschedule();
  return true;
}

// ---- running ------------------------------------------------------------------------------------------------------------

bool IopRuntime::busy() const {
  return cur_ != nullptr || !ready_.empty();
}

u64 IopRuntime::next_wake_ns() const {
  u64 best = ~0ull;
  if (!events_.empty()) best = events_.begin()->first;
  const u64 b = const_cast<IopRuntime*>(this)->bus_.next_event();
  best = std::min(best, b);
  if (best == ~0ull) return best;
  return best > cpu_.cycles ? iop_ns_from_cycles(best - cpu_.cycles) : 0;
}

void IopRuntime::run(u64 ns) {
  total_ns_ += ns;
  const u64 target = iop_cycles_from_ns(total_ns_);
  // Timed events (sleeps, alarms) are interrupts in the real kernel: they do not reach a thread that has interrupts off (CpuSuspendIntr),
  // which is how modules protect their lists from the timer callbacks and from the threads those wake. Deferred, they run one
  // instruction after the section ends.
  const auto events_allowed = [this] { return !cur_ || (cpu_.sr & 1u); };
  while (cpu_.cycles < target) {
    if (events_allowed()) process_events();
    if (!cur_) {
      if (Thread* t = pick_next()) switch_to(t);
    }
    u64 until = target;
    if (!events_.empty()) until = std::min(until, std::max<u64>(events_.begin()->first, cpu_.cycles + 1));
    if (cur_) {
      cpu_.run(until - cpu_.cycles);
    } else {
      const u64 ev = bus_.next_event();
      u64 t = until;
      if (ev != ~0ull) t = std::min(t, std::max<u64>(ev, cpu_.cycles + 1));
      cpu_.skip_to(t);
      service_interrupts();
      if (resched_) reschedule();
    }
  }
  if (events_allowed()) process_events();
}

// ---- diagnostics --------------------------------------------------------------------------------------------------------

std::string IopRuntime::describe() const {
  std::string out;
  char line[256];
  std::snprintf(line, sizeof line, "iopcpu: %llu cycles, %zu modules, %zu threads, current %d, %zu ready, %zu events\n",
                static_cast<unsigned long long>(cpu_.cycles), modules_.size(), threads_.size(), cur_ ? cur_->id : 0, ready_.size(), events_.size());
  out += line;
  for (const auto& m : modules_) {
    std::snprintf(line, sizeof line, "  module %u %s base 0x%x size 0x%x entry 0x%x %s (start returned %d)\n", m.id, m.name.c_str(), m.base, m.size, m.entry,
                  m.started ? "started" : "starting", m.start_result);
    out += line;
  }
  static const char* const kState[] = {"dormant", "ready", "running", "wait", "suspend", "wait+suspend"};
  for (const auto& kv : threads_) {
    const Thread& t = kv.second;
    std::snprintf(line, sizeof line, "  thread %d %s prio %d %s%s wait %d/%d pc 0x%08x\n", t.id, t.name.c_str(), t.prio, kState[static_cast<int>(t.state)],
                  &t == cur_ ? " (cpu)" : "", t.wait_type, t.wait_id, &t == cur_ ? cpu_.pc : t.ctx.pc);
    out += line;
  }
  for (const auto& kv : servers_) {
    const RpcServer& s = kv.second;
    std::snprintf(line, sizeof line, "  rpc server 0x%08x func 0x%x buf 0x%x queue 0x%x (%zu pending)\n", s.sid, s.func, s.buf, s.qd,
                  queues_.count(s.qd) ? queues_.at(s.qd).pending.size() : 0);
    out += line;
  }
  for (const auto& kv : exports_) {
    std::snprintf(line, sizeof line, "  library %s: %zu entries\n", kv.first.c_str(), kv.second.size());
    out += line;
  }
  for (const auto& u : unimplemented_) out += "  unimplemented import " + u + "\n";
  return out;
}

}  // namespace ps2rt
