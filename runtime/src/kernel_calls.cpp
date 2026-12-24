// SPDX-License-Identifier: GPL-3.0-or-later
// EE kernel services: threads, semaphores, interrupt handlers and alarms.
#include <algorithm>

#include "kernel_impl.hpp"

namespace ps2rt {

namespace {
constexpr double kTickNs = 1e9 / 15734.375;  // SetAlarm counts horizontal sync periods
}

void Kernel::end_wait(Thread& t, s32 result) {
  t.wait_result = result;
  t.wait = WaitKind::None;
  if (t.state == ThreadState::Waiting) make_ready(t);
  else if (t.state == ThreadState::WaitSuspended) t.state = ThreadState::Suspended;
}

void Kernel::forget_waiter(Thread& t) {
  if (t.wait != WaitKind::Sema) return;
  const auto it = semas_.find(t.wait_id);
  if (it == semas_.end()) return;
  auto& w = it->second->waiters;
  w.erase(std::remove(w.begin(), w.end(), &t), w.end());
}

// ---- threads ----------------------------------------------------------------------------------------------------------

s32 Kernel::create_thread(u32 param) {
  auto t = std::make_unique<Thread>();
  t->func = mem_.rd<u32>(param + 4);
  t->stack = mem_.rd<u32>(param + 8);
  t->stack_size = mem_.rd<u32>(param + 12);
  t->gp = mem_.rd<u32>(param + 16);
  t->init_priority = static_cast<s32>(mem_.rd<u32>(param + 20));
  t->attr = mem_.rd<u32>(param + 28);
  t->option = mem_.rd<u32>(param + 32);
  if (t->init_priority < 0 || t->init_priority > 127) return ke::kIllegalPriority;  // 0 is the highest priority: the game creates a thread with it
  t->priority = t->init_priority;
  t->id = next_thread_++;
  const s32 id = t->id;
  threads_[id] = std::move(t);
  return id;
}

s32 Kernel::start_thread(std::unique_lock<std::mutex>& lk, s32 id, u32 arg) {
  Thread* t = find(id);
  if (!t) return ke::kUnknownThread;
  if (t->state != ThreadState::Dormant) return ke::kNotDormant;
  if (t->host.joinable()) {  // the previous run has ended or was terminated: reap its host thread first
    lk.unlock();
    t->host.join();
    lk.lock();
  }
  t->terminated = false;
  t->priority = t->init_priority;
  t->wakeups = 0;
  t->wait = WaitKind::None;
  t->cpu = Cpu();
  t->cpu.mem = &mem_;
  t->cpu.user = this;
  t->cpu.cop0[12] = cfg_.initial_status;
  t->cpu.r[28].d[0] = static_cast<u64>(static_cast<s64>(static_cast<s32>(t->gp)));
  t->cpu.r[29].d[0] = (t->stack + t->stack_size - 0x10) & ~0xFull;
  t->cpu.r[4].d[0] = arg;
  const u32 entry = t->func;
  t->body = [entry](Cpu& c) { call(c, entry); };
  t->host = std::thread(&Kernel::thread_main, this, t);
  make_ready(*t);
  return id;
}

void Kernel::exit_thread(bool del) {
  self().delete_on_exit = del;
  throw ThreadExit{};
}

s32 Kernel::terminate_thread(std::unique_lock<std::mutex>&, s32 id) {
  Thread* t = find(id);
  if (!t) return ke::kUnknownThread;
  if (t == &self()) return ke::kIllegalContext;
  if (t->state == ThreadState::Dormant) return ke::kDormant;
  if (t->state == ThreadState::Ready) unready(*t);
  forget_waiter(*t);
  t->state = ThreadState::Dormant;
  t->wait = WaitKind::None;
  t->terminated = true;
  t->cv.notify_all();  // its host thread is parked: let it unwind
  return ke::kOk;
}

s32 Kernel::refer_thread(s32 id, u32 out) {
  Thread* t = id == 0 ? &self() : find(id);
  if (!t) return ke::kUnknownThread;
  mem_.wr<u32>(out + 0, static_cast<u32>(t->state));
  mem_.wr<u32>(out + 4, t->func);
  mem_.wr<u32>(out + 8, t->stack);
  mem_.wr<u32>(out + 12, t->stack_size);
  mem_.wr<u32>(out + 16, t->gp);
  mem_.wr<u32>(out + 20, static_cast<u32>(t->init_priority));
  mem_.wr<u32>(out + 24, static_cast<u32>(t->priority));
  mem_.wr<u32>(out + 28, t->attr);
  mem_.wr<u32>(out + 32, t->option);
  mem_.wr<u32>(out + 36, static_cast<u32>(t->wait));
  mem_.wr<u32>(out + 40, static_cast<u32>(t->wait_id));
  mem_.wr<u32>(out + 44, static_cast<u32>(t->wakeups));
  return ke::kOk;
}

s32 Kernel::change_priority(std::unique_lock<std::mutex>&, s32 id, s32 prio, bool) {
  Thread* t = id == 0 ? &self() : find(id);
  if (!t) return ke::kUnknownThread;
  if (prio < 0 || prio > 127) return ke::kIllegalPriority;  // 0 is the highest priority: the game enters its critical sections with it
  if (t->state == ThreadState::Dormant) return ke::kDormant;
  const s32 old = t->priority;  // the call returns the priority the thread had: programs restore it with a second call
  if (t->state == ThreadState::Ready) {
    unready(*t);
    t->priority = prio;
    make_ready(*t);
  } else {
    t->priority = prio;
  }
  return old;
}

s32 Kernel::rotate_queue(std::unique_lock<std::mutex>& lk, s32 prio, bool irq) {
  Thread& me = self();
  if (prio == 0) prio = me.priority;  // rotating "priority 0" means the caller's own queue
  if (prio < 1 || prio > 127) return ke::kIllegalPriority;
  if (!irq && me.state == ThreadState::Running && me.priority == prio) {
    const auto it = ready_.find(prio);
    if (it != ready_.end() && !it->second.empty()) {
      make_ready(me);  // to the back of its own queue: the thread that was first runs
      block(lk, me);
    }
    return ke::kOk;
  }
  const auto it = ready_.find(prio);
  if (it != ready_.end() && it->second.size() > 1) {
    Thread* first = it->second.front();
    it->second.pop_front();
    it->second.push_back(first);
  }
  return ke::kOk;
}

s32 Kernel::sleep_thread(std::unique_lock<std::mutex>& lk) {
  Thread& me = self();
  if (me.wakeups > 0) {
    --me.wakeups;
    return ke::kOk;
  }
  me.state = ThreadState::Waiting;
  me.wait = WaitKind::Sleep;
  me.wait_id = 0;
  me.wait_result = ke::kOk;
  block(lk, me);
  return me.wait_result;
}

s32 Kernel::wakeup_thread(std::unique_lock<std::mutex>&, s32 id, bool) {
  Thread* t = id == 0 ? &self() : find(id);
  if (!t) return ke::kUnknownThread;
  if (t->state == ThreadState::Dormant) return ke::kDormant;
  if ((t->state == ThreadState::Waiting || t->state == ThreadState::WaitSuspended) && t->wait == WaitKind::Sleep) {
    end_wait(*t, ke::kOk);
  } else {
    ++t->wakeups;
  }
  return ke::kOk;
}

s32 Kernel::suspend_thread(s32 id) {
  Thread* t = find(id);
  if (!t) return ke::kUnknownThread;
  if (t->state == ThreadState::Dormant) return ke::kDormant;
  if (t == &self()) return ke::kIllegalContext;
  if (t->state == ThreadState::Ready) {
    unready(*t);
    t->state = ThreadState::Suspended;
  } else if (t->state == ThreadState::Waiting) {
    t->state = ThreadState::WaitSuspended;
  } else {
    return ke::kError;  // already suspended
  }
  return id;  // the BIOS answers the thread id (a program compares the answer with it to know the call took effect)
}

s32 Kernel::resume_thread(std::unique_lock<std::mutex>&, s32 id, bool) {
  Thread* t = find(id);
  if (!t) return ke::kUnknownThread;
  if (t->state == ThreadState::Suspended) make_ready(*t);
  else if (t->state == ThreadState::WaitSuspended) t->state = ThreadState::Waiting;
  else return ke::kNotSuspended;
  return id;  // the thread id, as the BIOS does
}

s32 Kernel::release_wait(std::unique_lock<std::mutex>&, s32 id, bool) {
  Thread* t = find(id);
  if (!t) return ke::kUnknownThread;
  if (t->state != ThreadState::Waiting && t->state != ThreadState::WaitSuspended) return ke::kNotWaiting;
  forget_waiter(*t);
  end_wait(*t, ke::kReleased);
  return ke::kOk;
}

// ---- semaphores ---------------------------------------------------------------------------------------------------------

s32 Kernel::create_sema(u32 param) {
  auto s = std::make_unique<Sema>();
  s->max = static_cast<s32>(mem_.rd<u32>(param + 4));
  s->init = static_cast<s32>(mem_.rd<u32>(param + 8));
  s->attr = mem_.rd<u32>(param + 16);
  s->option = mem_.rd<u32>(param + 20);
  if (s->max <= 0 || s->init < 0 || s->init > s->max) return ke::kError;
  s->count = s->init;
  s->id = next_sema_++;
  const s32 id = s->id;
  semas_[id] = std::move(s);
  return id;
}

s32 Kernel::delete_sema(std::unique_lock<std::mutex>&, s32 id, bool) {
  const auto it = semas_.find(id);
  if (it == semas_.end()) return ke::kUnknownSema;
  std::deque<Thread*> waiters;
  waiters.swap(it->second->waiters);
  for (Thread* w : waiters) end_wait(*w, ke::kWaitDeleted);
  semas_.erase(it);
  return id;
}

s32 Kernel::wait_sema(std::unique_lock<std::mutex>& lk, s32 id) {
  const auto it = semas_.find(id);
  if (it == semas_.end()) return ke::kUnknownSema;
  Sema& s = *it->second;
  if (s.count > 0) {
    --s.count;
    return id;
  }
  Thread& me = self();
  me.state = ThreadState::Waiting;
  me.wait = WaitKind::Sema;
  me.wait_id = id;
  s.waiters.push_back(&me);
  block(lk, me);
  return me.wait_result;
}

s32 Kernel::poll_sema(s32 id) {
  const auto it = semas_.find(id);
  if (it == semas_.end()) return ke::kUnknownSema;
  if (it->second->count <= 0) return ke::kSemaZero;
  --it->second->count;
  return id;
}

s32 Kernel::signal_sema(std::unique_lock<std::mutex>&, s32 id, bool) {
  const auto it = semas_.find(id);
  if (it == semas_.end()) return ke::kUnknownSema;
  Sema& s = *it->second;
  if (!s.waiters.empty()) {
    auto pick = s.waiters.begin();
    if (s.attr & 1) {  // SA_THPRI: the most urgent waiter first, arrival order among equals
      for (auto w = s.waiters.begin(); w != s.waiters.end(); ++w) {
        if ((*w)->priority < (*pick)->priority) pick = w;
      }
    }
    Thread* w = *pick;
    s.waiters.erase(pick);
    end_wait(*w, id);
    return id;
  }
  if (s.count >= s.max) return ke::kSemaOverflow;
  ++s.count;
  return id;
}

s32 Kernel::refer_sema(s32 id, u32 out) {
  const auto it = semas_.find(id);
  if (it == semas_.end()) return ke::kUnknownSema;
  const Sema& s = *it->second;
  mem_.wr<u32>(out + 0, static_cast<u32>(s.count));
  mem_.wr<u32>(out + 4, static_cast<u32>(s.max));
  mem_.wr<u32>(out + 8, static_cast<u32>(s.init));
  mem_.wr<u32>(out + 12, static_cast<u32>(s.waiters.size()));
  mem_.wr<u32>(out + 16, s.attr);
  mem_.wr<u32>(out + 20, s.option);
  return id;
}

// ---- interrupt handlers and alarms ------------------------------------------------------------------------------------

s32 Kernel::add_handler(int kind, u32 cause, u32 func, u32 arg) {
  if (cause >= 32) return ke::kError;
  auto h = std::make_unique<Handler>();
  h->id = next_handler_++;
  h->kind = static_cast<u32>(kind);
  h->cause = cause;
  h->func = func;
  h->arg = arg;
  const s32 id = h->id;
  handlers_.push_back(std::move(h));
  return id;
}

s32 Kernel::remove_handler(int kind, u32 cause, s32 id) {
  for (auto it = handlers_.begin(); it != handlers_.end(); ++it) {
    if ((*it)->id == id && (*it)->kind == static_cast<u32>(kind) && (*it)->cause == cause) {
      handlers_.erase(it);
      return ke::kOk;
    }
  }
  return ke::kUnknownHandler;
}

s32 Kernel::enable_handler(s32 id, bool on) {
  for (auto& h : handlers_) {
    if (h->id == id) {
      h->enabled = on;
      return ke::kOk;
    }
  }
  return ke::kUnknownHandler;
}

u32 Kernel::set_mask(u32& mask, u32 cause, bool on) {
  if (cause >= 32) return 0;
  const u32 old = (mask >> cause) & 1u;  // called with mu_ held
  if (on) {
    mask |= 1u << cause;
    if (&mask == &dmac_mask_ && ((dmac_deferred_ >> cause) & 1u)) {  // it was raised while masked: it fires now
      dmac_deferred_ &= ~(1u << cause);
      raised_.push_back({1, cause});
    }
  }
  else mask &= ~(1u << cause);
  return old;
}

s32 Kernel::set_alarm(u32 ticks, u32 func, u32 arg) {
  auto a = std::make_unique<Alarm>();
  a->id = next_alarm_++;
  a->ticks = ticks;
  a->func = func;
  a->arg = arg;
  a->due_ns = clock_->now_ns() + static_cast<u64>(ticks * kTickNs);
  const s32 id = a->id;
  alarms_[id] = std::move(a);
  return id;
}

s32 Kernel::release_alarm(s32 id) { return alarms_.erase(id) ? id : ke::kError; }

}  // namespace ps2rt
