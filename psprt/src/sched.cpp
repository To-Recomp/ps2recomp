// SPDX-License-Identifier: GPL-3.0-or-later
// The scheduler. Every guest thread has a host thread of its own (its C++ stack holds the recompiled code's frames), but only the thread that
// holds the baton runs: the others wait on their condition variable. Switches happen only at kernel calls that block or wake, and at service()
// points, so a run is deterministic. Time is the machine clock (instructions the generated code reports); when every thread waits, the clock
// jumps to the next event (a timed wait, the next vblank).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>

#include "psprt/ge.hpp"
#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

Thread* Machine::create_thread(const std::string& name, u32 entry, s32 prio, u32 stack_size, u32 attr) {
  auto t = std::make_unique<Thread>();
  t->id = new_uid();
  t->name = name;
  t->entry = entry;
  t->attr = attr;
  t->init_prio = t->prio = prio;
  stack_size = (stack_size + 0xfffu) & ~0xfffu;
  if (stack_size < 0x1000) stack_size = 0x1000;
  t->stack_size = stack_size;
  t->stack_addr = alloc(stack_size, 256, true, "stack:" + name, &t->stack_block);
  // The kernel fills a new stack with 0xff; the C library reads such a pattern from uninitialised locals (per-thread lookup falls back to the global reent).
  if (u8* sp = host_ptr(t->stack_addr, stack_size)) std::memset(sp, 0xff, stack_size);
  if (!t->stack_addr) return nullptr;
  t->cpu = std::make_unique<Cpu>(*this);
  t->cpu->th = t.get();
  t->cpu->r[28] = registered_module() ? registered_module()->gp : 0;
  Thread* raw = t.get();
  threads[raw->id] = std::move(t);
  return raw;
}

void Machine::make_ready(Thread* t) {
  t->state = Thread::State::Ready;
  t->wait = WaitKind::None;
  t->wake_time = 0;
  t->ready_seq = ++seq;
}

Thread* Machine::pick_next() {
  Thread* best = nullptr;
  for (auto& [id, t] : threads) {
    if (t->state != Thread::State::Ready) continue;
    if (!best || t->prio < best->prio || (t->prio == best->prio && t->ready_seq < best->ready_seq)) best = t.get();
  }
  return best;
}

void Machine::start_thread(Thread* t, u32 arg_len, const u8* arg) {
  if (t->host.joinable()) t->host.join();
  t->arg.assign(arg, arg + arg_len);
  t->arg_len = arg_len;
  t->kill = false;
  t->saved_intr_disabled = false;
  t->go = false;
  t->exit_status = 0;
  t->prio = t->init_prio;
  t->cpu = std::make_unique<Cpu>(*this);
  t->cpu->th = t;
  t->cpu->r[28] = registered_module() ? registered_module()->gp : 0;
  make_ready(t);
  t->host = std::thread([this, t] { thread_main(t); });
}

void Machine::thread_main(Thread* t) {
  {
    std::unique_lock<std::mutex> lk(baton);
    t->cv.wait(lk, [&] { return t->go; });
    t->go = false;
  }
  s32 status = 0;
  if (t->terminated) {  // terminated before it ever ran
    t->terminated = false;
    return;
  }
  try {
    if (quitting) throw GameQuit{};
    if (resetting) throw StateReset{};
    t->started = true;
    Cpu& c = *t->cpu;
    // The arguments sit at the top of the stack; the stack pointer is below them.
    // k0 points to the thread's kernel-side record (libc keeps its per-thread pointer at 4(k0)): 256 bytes at the top of the stack.
    const u32 k0 = t->stack_addr + t->stack_size - 0x100;
    if (u8* p = host_ptr(k0, 0x100)) {
      std::memset(p, 0, 0x100);
      // The C library finds its per-thread record through the thread id (k0+0xc0); the kernel also leaves the stack base and two -1 words.
      const u32 uid = t->id, base = t->stack_addr, minus1 = 0xffffffffu;
      std::memcpy(p + 0xc0, &uid, 4);
      std::memcpy(p + 0xc8, &base, 4);
      std::memcpy(p + 0xf8, &minus1, 4);
      std::memcpy(p + 0xfc, &minus1, 4);
    }
    c.r[26] = k0;
    u32 sp = k0 - 64;
    u32 argp = 0;
    if (t->arg_len) {
      sp -= (t->arg_len + 63u) & ~63u;
      argp = sp;
      if (u8* p = host_ptr(argp, t->arg_len)) std::memcpy(p, t->arg.data(), t->arg_len);
    }
    c.r[29] = sp;
    c.r[4] = t->arg_len;
    c.r[5] = argp;
    c.r[31] = 0x08000000u;
    call_top(c, t->entry);
    status = static_cast<s32>(c.r[2]);
  } catch (const ThreadExit& e) {
    if (t->terminated) {  // killed by another thread: that thread owns the baton, this one only unwinds
      t->terminated = false;
      return;
    }
    status = e.status;
  } catch (const GameQuit&) {
    if (!quitting) quitting = true;
    return;
  } catch (const StateReset&) {
    return;
  }
  finish_thread(t, status);
}

void Machine::finish_thread(Thread* t, s32 status) {
  if (quitting || resetting) return;
  t->state = Thread::State::Dormant;
  t->exit_status = status;
  for (auto& [id, w] : threads) {
    if (w->state == Thread::State::Waiting && w->wait == WaitKind::ThreadEnd && w->wait_object == t->id) wake(w.get(), status);
  }
  // The stack stays with the thread (sceKernelStartThread runs a dormant thread again on it); sceKernelDeleteThread frees it.
  // pass the baton on; this host thread then ends
  Thread* next = idle_until_ready(nullptr);
  if (!next) {
    stop_flag = true;
    return;
  }
  std::unique_lock<std::mutex> lk(baton);
  cur = next;
  if (prof::g_on) prof::switch_to(&next->prof);
  intr_disabled = next->saved_intr_disabled;
  next->state = Thread::State::Running;
  next->go = true;
  next->cv.notify_one();
}

// Hands the baton to `next` and waits until this thread is given it back. The caller has already set this thread's state.
void Machine::yield_to(Thread* next) {
  Thread* self = cur;
  if (next == self) {
    self->state = Thread::State::Running;
    return;
  }
  std::unique_lock<std::mutex> lk(baton);
  cur = next;
  if (prof::g_on) prof::switch_to(&next->prof);
  // The interrupt mask belongs to the thread: one that blocks inside a CpuSuspendIntr section leaves the others running with interrupts enabled.
  self->saved_intr_disabled = intr_disabled;
  intr_disabled = next->saved_intr_disabled;
  next->state = Thread::State::Running;
  next->go = true;
  next->cv.notify_one();
  self->cv.wait(lk, [&] { return self->go; });
  self->go = false;
  lk.unlock();
  if (quitting) throw GameQuit{};
  if (resetting) throw StateReset{};
  if (self->kill) {
    self->kill = false;
    throw ThreadExit{0};
  }
}

namespace {
u64 earliest_timed_wait(Machine& m) {
  u64 best = ~0ull;
  for (auto& [id, t] : m.threads)
    if (t->state == Thread::State::Waiting && t->wake_time) best = std::min(best, t->wake_time);
  return best;
}
}  // namespace

// The next thread to run when the calling thread cannot continue. With nothing runnable the clock jumps to the next event (a timed wait, the next
// vblank); when no thread is alive any more the game has ended (nullptr); when none runs for a long stretch of vblanks it is a deadlock.
Thread* Machine::idle_until_ready(Thread* waiting) {
  u64 idle_vblanks = 0;
  for (;;) {
    if (quitting) return nullptr;
    if (state_hook && !resetting) state_hook(true);  // a round of the idle loop: every thread is parked, this one is the scheduler
    if (Thread* next = pick_next()) return next;
    bool any_alive = false;
    for (auto& [id, th] : threads)
      if (th->state != Thread::State::Dormant && th->state != Thread::State::Dead) any_alive = true;
    if (!any_alive) return nullptr;
    const u64 when = std::min(vblank_at, earliest_timed_wait(*this));
    if (when > clock) clock = when;
    const u64 before = vcount;
    process_events();
    idle_vblanks += vcount - before;
    if (idle_vblanks > 3600) {
      std::fprintf(stderr, "psprt: every thread has been blocked for %llu vblanks: deadlock\n", static_cast<unsigned long long>(idle_vblanks));
      for (auto& [id, th] : threads)
        std::fprintf(stderr, "  thread %-24s state %d wait %d object 0x%x\n", th->name.c_str(), static_cast<int>(th->state), static_cast<int>(th->wait), th->wait_object);
      (void)waiting;
      exit_status = 4;
      return nullptr;
    }
  }
}

s32 Machine::block(WaitKind kind, u32 object, s64 timeout_us, bool callbacks, Cont cont, u32 cont_a, u64 cont_b) {
  Thread* t = cur;
  t->state = Thread::State::Waiting;
  t->wait = kind;
  t->wait_object = object;
  t->wait_cb = callbacks;
  t->wait_result = 0;
  t->wake_time = timeout_us >= 0 ? clock + std::max<u64>(1, us_to_clock(static_cast<u64>(timeout_us))) : 0;
  t->park = Park::Hle;
  t->cont = cont;
  t->cont_a = cont_a;
  t->cont_b = cont_b;
  recompute_next_event();
  Thread* next = idle_until_ready(t);
  if (!next) {
    stop_flag = true;
    quitting = true;
    throw GameQuit{};
  }
  yield_to(next);
  t->park = Park::None;
  if (t->kill) {
    t->kill = false;
    throw ThreadExit{0};
  }
  const s32 result = t->wait_result;
  if (callbacks && !pending_callbacks.empty()) run_callbacks(t);
  return result;
}

void Machine::wake(Thread* t, s32 result) {
  if (t->state == Thread::State::WaitSuspended) {
    t->state = Thread::State::Suspended;
    t->wait_result = result;
    t->wait = WaitKind::None;
    return;
  }
  if (t->state != Thread::State::Waiting) return;
  t->wait_result = result;
  make_ready(t);
  if (cur && t->prio < cur->prio) need_resched = true;
}

void Machine::preempt_check() {
  if (intr_disabled || in_interrupt || !cur) return;  // the request stays pending until interrupts are enabled again / the handler has returned
  need_resched = false;
  Thread* best = pick_next();
  if (best && best->prio < cur->prio) {
    Thread* self = cur;
    self->state = Thread::State::Ready;
    self->ready_seq = 0;  // a preempted thread stays at the head of its priority
    self->park = self->in_hle ? Park::Hle : Park::Block;
    if (self->in_hle) self->cont = Cont::Keep;
    yield_to(best);
    self->park = Park::None;
  }
}

void Machine::terminate(Thread* t) {
  if (t == cur) throw ThreadExit{0};
  if (t->state == Thread::State::Dormant || t->state == Thread::State::Dead) return;
  // The target is parked on its condition variable; resume it so that its C++ frames unwind, then take the baton back.
  for (auto& s : semas) s.second.waiters.erase(std::remove(s.second.waiters.begin(), s.second.waiters.end(), t), s.second.waiters.end());
  for (auto& s : evfs) s.second.waiters.erase(std::remove(s.second.waiters.begin(), s.second.waiters.end(), t), s.second.waiters.end());
  t->kill = true;
  t->terminated = true;
  t->state = Thread::State::Dormant;
  t->wait = WaitKind::None;
  t->wake_time = 0;
  Thread* self = cur;
  {
    std::unique_lock<std::mutex> lk(baton);
    t->go = true;
    t->cv.notify_one();
    // wait for it to unwind: it throws ThreadExit in thread_main's caller chain and ends without touching the baton
  }
  if (t->host.joinable()) t->host.join();
  t->state = Thread::State::Dormant;
  (void)self;
}

// ---- Events ------------------------------------------------------------------------------------------------------------------------
void Machine::recompute_next_event() {
  u64 next = vblank_at;
  for (auto& [id, t] : threads)
    if (t->state == Thread::State::Waiting && t->wake_time) next = std::min(next, t->wake_time);
  next_event = next;
}

void Machine::process_events() {
  while (vblank_at <= clock) {
    on_vblank();
    vblank_at += us_to_clock(kVblankUs);
  }
  for (auto& [id, t] : threads) {
    if (t->state == Thread::State::Waiting && t->wake_time && t->wake_time <= clock) {
      s32 result = 0;
      switch (t->wait) {
        case WaitKind::Delay: case WaitKind::Audio: result = 0; break;
        case WaitKind::Sema: {
          auto& w = semas[t->wait_object].waiters;
          w.erase(std::remove(w.begin(), w.end(), t.get()), w.end());
          result = kErrWaitTimeout;
          break;
        }
        case WaitKind::EventFlag: {
          auto& w = evfs[t->wait_object].waiters;
          w.erase(std::remove(w.begin(), w.end(), t.get()), w.end());
          result = kErrWaitTimeout;
          break;
        }
        default: result = kErrWaitTimeout; break;
      }
      wake(t.get(), result);
    }
  }
  recompute_next_event();
}

void Machine::on_vblank() {
  ++vcount;
  ++display.frame_count;
  for (const Poke& k : opt.pokes)
    if (k.frame == frames_shown)
      if (u8* host = host_ptr(k.addr, static_cast<u32>(k.bytes.size()))) std::memcpy(host, k.bytes.data(), k.bytes.size());
  if (!opt.presses.empty()) {
    u32 buttons = 0;
    for (const Press& p : opt.presses)
      if (frames_shown >= p.frame && frames_shown < p.frame + p.hold) buttons |= p.mask;
    pad_script = buttons;
  }
  for (auto& [id, t] : threads)
    if (t->state == Thread::State::Waiting && t->wait == WaitKind::Vblank) wake(t.get(), 0);
  // vblank interrupt handlers (intno 30)
  if (!in_interrupt) {
    for (auto& [key, si] : sub_intr) {
      if (key.first != 30 || !si.enabled) continue;
      in_interrupt = true;
      const bool saved = intr_disabled;
      intr_cpu->r[29] = intr_stack + 0x8000 - 0x180;
      call_guest(*intr_cpu, si.handler, key.second, si.arg);
      intr_disabled = saved;
      in_interrupt = false;
    }
  }
  ge->on_vblank();
  ++frames_shown;
  if (opt.shot_every && frames_shown >= opt.shot_from && frames_shown % opt.shot_every == 0 && !opt.shot_prefix.empty()) {
    prof::Scope stage(prof::kCapture);
    char name[512];
    std::snprintf(name, sizeof name, "%s%06llu.png", opt.shot_prefix.c_str(), static_cast<unsigned long long>(frames_shown));
    write_shot(name);
  }
  if (opt.hash_log) {
    prof::Scope stage(prof::kCapture);
    char line[64];
    std::snprintf(line, sizeof line, "%llu %016llx", static_cast<unsigned long long>(frames_shown), static_cast<unsigned long long>(frame_hash()));
    hash_lines.push_back(line);
    std::printf("%s\n", line);
  }
  if (present) {
    Frame f;
    {
      prof::Scope stage(prof::kCapture);
      f = capture_frame();
    }
    prof::Scope stage(prof::kPresent);
    present(f);
  }
  if (opt.realtime) {
    static auto next = std::chrono::steady_clock::now();
    next += std::chrono::microseconds(kVblankUs);
    std::this_thread::sleep_until(next);
  }
  if (frame_hook) frame_hook();
  if (prof::g_on) prof::frame_done();
  if (opt.frames && frames_shown >= opt.frames) {
    quitting = true;
    stop_flag = true;
  }
}

void service(Cpu& c) {
  Machine& m = c.m;
  if (m.in_interrupt) {
    m.next_event = m.clock + 1000;  // handlers run to completion; look again soon
    return;
  }
  if (m.quitting) throw GameQuit{};
  if (m.state_hook) m.state_hook(false);
  m.process_events();
  if (m.quitting) throw GameQuit{};
  m.preempt_check();
}

// ---- Callbacks ---------------------------------------------------------------------------------------------------------------------
void Machine::notify_callback(u32 cbid, u32 arg2) {
  const auto it = callbacks.find(cbid);
  if (it == callbacks.end()) return;
  ++it->second.notify_count;
  it->second.notify_arg = arg2;
  if (std::find(pending_callbacks.begin(), pending_callbacks.end(), cbid) == pending_callbacks.end()) pending_callbacks.push_back(cbid);
}

void Machine::run_callbacks(Thread* t) {
  const std::vector<u32> list = pending_callbacks;
  for (u32 id : list) {
    auto it = callbacks.find(id);
    if (it == callbacks.end() || it->second.thread != t->id) continue;
    pending_callbacks.erase(std::remove(pending_callbacks.begin(), pending_callbacks.end(), id), pending_callbacks.end());
    Callback& cb = it->second;
    const u32 count = cb.notify_count, arg2 = cb.notify_arg, func = cb.func, arg = cb.arg;
    cb.notify_count = 0;
    Cpu& c = *t->cpu;
    u32 saved[32];
    std::memcpy(saved, c.r, sizeof saved);
    call_guest(c, func, count, arg2, arg);
    std::memcpy(c.r, saved, sizeof saved);
  }
}

}  // namespace psprt
