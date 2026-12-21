// SPDX-License-Identifier: GPL-3.0-or-later
// Threads, the scheduler, the clock and the user memory heap. Every PSP thread is a host thread; exactly one of them runs guest code at any
// time (a baton passed under g_mu), so the recompiled code needs no locking.
#include "psprt/kernel.hpp"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <thread>

#include "kernel_internal.hpp"
#include "psprt/dispatch.hpp"
#include "psprt/ops.hpp"

namespace psprt {

u64 g_cycles = 0, g_next_event = 0;
Machine* g_machine = nullptr;

namespace {

constexpr u64 kCyclesPerUs = 222;
constexpr u64 kVblankPeriod = 222000000ull * 1001 / 60000;  // 59.94 Hz

std::mutex g_mu;
std::condition_variable g_cv;
Thread* g_running = nullptr;
bool g_done = false;
int g_exit_code = 0;
u64 g_next_vblank = kVblankPeriod;
u64 g_seq = 0;
bool g_need_resched = false;
u32 g_image_end = 0, g_module_gp = 0;

struct Block {
  u32 addr, size;
};
std::map<u32, u32> g_free;      // free intervals of the user heap: start -> size
std::map<u32, u32> g_allocated;  // allocated blocks: start -> size

struct ThreadExit {};

}  // namespace

// ---- Registries (kernel_internal.hpp) ---------------------------------------------------------------------------------------------
std::map<int, std::unique_ptr<Thread>> g_threads;
std::map<int, Sema> g_semas;
std::map<int, EventFlag> g_flags;
std::map<int, Callback> g_callbacks;
std::map<int, u32> g_blocks;  // memory block id -> address
std::vector<SubIntr> g_subintrs;
int g_next_id = 0x1000;
int new_id() { return g_next_id++; }

Machine::Machine() : ram(kRamSize, 0), vram(kVramSize, 0), scratch(kScratchSize, 0) {}

u64 system_time_us() { return g_cycles / kCyclesPerUs; }

// ---- Guest heap -----------------------------------------------------------------------------------------------------------------------
u32 guest_alloc(u32 size, u32 align, bool high) {
  if (size == 0) size = 1;
  if (align < 64) align = 64;
  size = (size + 63) & ~63u;
  if (high) {
    for (auto it = g_free.rbegin(); it != g_free.rend(); ++it) {
      const u32 start = it->first, len = it->second, end = start + len;
      if (len < size) continue;
      u32 a = (end - size) & ~(align - 1);
      if (a < start) continue;
      const u32 tail = end - (a + size);
      g_free.erase(start);
      if (a > start) g_free[start] = a - start;
      if (tail) g_free[a + size] = tail;
      g_allocated[a] = size;
      return a;
    }
    return 0;
  }
  for (auto it = g_free.begin(); it != g_free.end(); ++it) {
    const u32 start = it->first, len = it->second;
    const u32 a = (start + align - 1) & ~(align - 1);
    if (a + size > start + len) continue;
    const u32 end = start + len;
    g_free.erase(it);
    if (a > start) g_free[start] = a - start;
    if (a + size < end) g_free[a + size] = end - (a + size);
    g_allocated[a] = size;
    return a;
  }
  return 0;
}

void guest_free(u32 addr) {
  const auto it = g_allocated.find(addr);
  if (it == g_allocated.end()) return;
  u32 start = addr, size = it->second;
  g_allocated.erase(it);
  auto next = g_free.lower_bound(start);
  if (next != g_free.end() && next->first == start + size) {
    size += next->second;
    next = g_free.erase(next);
  }
  if (next != g_free.begin()) {
    auto prev = std::prev(next);
    if (prev->first + prev->second == start) {
      start = prev->first;
      size += prev->second;
      g_free.erase(prev);
    }
  }
  g_free[start] = size;
}

// ---- Scheduler ------------------------------------------------------------------------------------------------------------------------
namespace {

Thread* pick_next() {
  Thread* best = nullptr;
  for (auto& [id, t] : g_threads) {
    if (t->state != TState::Ready && t->state != TState::Running) continue;
    if (!best || t->prio < best->prio || (t->prio == best->prio && t->seq < best->seq)) best = t.get();
  }
  return best;
}

void set_next_event() {
  u64 next = g_next_vblank;
  for (auto& [id, t] : g_threads)
    if (t->state == TState::Waiting && t->timed && t->wake_at < next) next = t->wake_at;
  g_next_event = next;
}

void finish_wait(Thread* t, u32 result) {
  t->state = TState::Ready;
  t->wait = WaitType::None;
  t->timed = false;
  t->wait_result = result;
  t->seq = ++g_seq;
}

void do_vblank(Cpu& c);

// Processes everything due at the current time. Returns true when it woke a thread more urgent than the running one.
void process_events(Cpu* c) {
  for (auto& [id, t] : g_threads)
    if (t->state == TState::Waiting && t->timed && t->wake_at <= g_cycles) finish_wait(t.get(), t->wait == WaitType::Delay || t->wait == WaitType::Vblank ? 0 : kErrTimeout);
  while (g_next_vblank <= g_cycles) {
    g_next_vblank += kVblankPeriod;
    ++g_machine->vcount;
    for (auto& [id, t] : g_threads)
      if (t->state == TState::Waiting && t->wait == WaitType::Vblank) finish_wait(t.get(), 0);
    if (g_machine->on_vblank) g_machine->on_vblank(*g_machine);
    if (c) run_vblank_handlers(*c);
  }
  set_next_event();
  g_need_resched = true;
}

std::atomic<bool> g_exited{false};
bool g_has_main_loop = false;

void exit_machine(int code) {
  std::fflush(stdout);
  std::fflush(stderr);
  if (g_has_main_loop) {  // the main thread leaves its loop and ends the process; this thread stops here
    g_exit_code = code;
    g_exited = true;
    std::mutex m;
    std::condition_variable never;
    std::unique_lock<std::mutex> lk(m);
    never.wait(lk, [] { return false; });
  }
  std::_Exit(code);
}

// Gives the CPU to `next`; returns when `self` is picked again.
void switch_to(Thread* self, Thread* next) {
  std::unique_lock<std::mutex> lk(g_mu);
  if (self->state == TState::Running) self->state = TState::Ready;
  next->state = TState::Running;
  g_running = next;
  g_cv.notify_all();
  g_cv.wait(lk, [&] { return g_running == self; });
}

}  // namespace

// Lets the clock run while nothing is ready, then returns the thread to run.
void reschedule(Cpu& c) {
  Thread* self = c.thread;
  for (;;) {
    g_need_resched = false;
    Thread* n = pick_next();
    if (!n) {
      // Idle: jump the clock to the next event.
      u64 next = g_next_event;
      if (next <= g_cycles) next = g_cycles + 1;
      bool anything = g_next_vblank != 0;
      if (!anything) exit_machine(4);
      g_cycles = next;
      process_events(&c);
      continue;
    }
    if (n == self) {
      self->state = TState::Running;
      break;
    }
    switch_to(self, n);
    if (self->terminate) throw ThreadExit{};
    // We were scheduled again; the thread that picked us set us Running. Loop to re-check nothing more urgent is ready.
    if (!g_need_resched) break;
  }
  if (self->terminate) throw ThreadExit{};
}

void reschedule_if_needed(Cpu& c) {
  if (!g_need_resched) return;
  Thread* n = pick_next();
  if (n && n != c.thread && c.thread->state == TState::Running && n->prio < c.thread->prio) reschedule(c);
  else if (c.thread->state != TState::Running) reschedule(c);
  else g_need_resched = false;
}

void block_current(Cpu& c, WaitType type, int obj, bool timed, u64 timeout_us) {
  Thread* t = c.thread;
  t->state = TState::Waiting;
  t->wait = type;
  t->wait_id = obj;
  t->timed = timed;
  t->wake_at = g_cycles + timeout_us * kCyclesPerUs;
  t->wait_result = 0;
  set_next_event();
  reschedule(c);
}

void wake(Thread* t, u32 result) {
  finish_wait(t, result);
  g_need_resched = true;
}

void request_reschedule() { g_need_resched = true; }

void dump_threads() {
  static const char* st[] = {"dormant", "ready", "running", "waiting", "dead"};
  static const char* wt[] = {"-", "sleep", "delay", "sema", "evf", "thread-end", "vblank"};
  for (auto& [id, t] : g_threads)
    std::fprintf(stderr, "[thread] %04x %-16s entry %08x prio %02x %-8s wait %-10s obj %04x timed %d  ra=%08x sp=%08x\n", id, t->name.c_str(), t->entry, t->prio,
                 st[static_cast<int>(t->state)], wt[static_cast<int>(t->wait)], t->wait_id, t->timed, t->cpu.r[31], t->cpu.r[29]);
}

void wait_vblank(Cpu& c) { block_current(c, WaitType::Vblank, 0, false, 0); }

void kernel_tick(Cpu& c) {
  process_events(&c);
  reschedule_if_needed(c);
}

u32 call_guest(Cpu& c, u32 fn, u32 a0, u32 a1, u32 a2, u32 a3) {
  Cpu saved = c;
  c.r[29] = saved.r[29] - 0x400;
  c.r[4] = a0;
  c.r[5] = a1;
  c.r[6] = a2;
  c.r[7] = a3;
  call(c, fn);
  const u32 v = c.r[2];
  Thread* t = c.thread;
  c = saved;
  c.thread = t;
  return v;
}

void run_vblank_handlers(Cpu& c) {
  for (const SubIntr& s : g_subintrs)
    if (s.enabled && s.intr == 30 && s.handler) call_guest(c, s.handler, s.sub, s.arg, 0, 0);
}

// ---- Threads --------------------------------------------------------------------------------------------------------------------------
namespace {

void thread_body(Thread* t) {
  {
    std::unique_lock<std::mutex> lk(g_mu);
    g_cv.wait(lk, [&] { return g_running == t; });
  }
  try {
    if (t->terminate) throw ThreadExit{};
    call(t->cpu, t->entry);
    t->exit_status = static_cast<s32>(t->cpu.r[2]);
  } catch (const ThreadExit&) {
  }
  // The thread ended: wake those waiting for it and hand the CPU on.
  t->state = TState::Dead;
  for (auto& [id, w] : g_threads)
    if (w->state == TState::Waiting && w->wait == WaitType::ThreadEnd && w->wait_id == t->id) wake(w.get(), static_cast<u32>(t->exit_status));
  for (;;) {
    Thread* n = pick_next();
    if (!n) {
      bool alive = false;
      for (auto& [id, w] : g_threads) alive |= w->state == TState::Waiting;
      if (!alive) {
        std::fprintf(stderr, "psprt: every thread has ended\n");
        exit_machine(0);
      }
      u64 next = g_next_event;
      if (next <= g_cycles) next = g_cycles + 1;
      g_cycles = next;
      process_events(&t->cpu);
      continue;
    }
    std::unique_lock<std::mutex> lk(g_mu);
    n->state = TState::Running;
    g_running = n;
    g_cv.notify_all();
    return;
  }
}

}  // namespace

int g_main_thread_id = 0;

int create_thread(const std::string& name, u32 entry, int prio, u32 stack_size, u32 attr) {
  auto t = std::make_unique<Thread>();
  t->id = new_id();
  t->name = name;
  t->entry = entry;
  t->prio = t->init_prio = prio;
  t->attr = attr;
  if (stack_size < 0x1000) stack_size = 0x1000;
  t->stack_size = (stack_size + 63) & ~63u;
  t->stack = guest_alloc(t->stack_size, 64, true);
  if (!t->stack) return -1;
  // The kernel fills a new stack with 0xff; the C library's per-thread lookup relies on reading such a pattern from uninitialised locals.
  std::memset(g_machine->ram.data() + (t->stack - kRamBase), 0xff, t->stack_size);
  t->cpu.ram = g_machine->ram.data();
  t->cpu.vram = g_machine->vram.data();
  t->cpu.scratch = g_machine->scratch.data();
  t->cpu.m = g_machine;
  t->cpu.thread = t.get();
  const int id = t->id;
  g_threads[id] = std::move(t);
  return id;
}

bool start_thread(int id, u32 arglen, u32 argp) {
  auto it = g_threads.find(id);
  if (it == g_threads.end()) return false;
  Thread* t = it->second.get();
  if (t->state != TState::Dormant) return false;
  Cpu& c = t->cpu;
  for (auto& r : c.r) r = 0;
  // $k0 points at a 256-byte per-thread block at the top of the stack (newlib keeps its reentrancy pointer at k0+4).
  const u32 k0 = t->stack + t->stack_size - 0x100;
  if (u8* kp = guest_ptr(c, k0, 0x100)) {
    std::memset(kp, 0, 0x100);
    const u32 uid = static_cast<u32>(t->id), base = t->stack, minus1 = 0xffffffffu;
    std::memcpy(kp + 0xc0, &uid, 4);
    std::memcpy(kp + 0xc8, &base, 4);
    std::memcpy(kp + 0xf8, &minus1, 4);
    std::memcpy(kp + 0xfc, &minus1, 4);
  }
  c.r[26] = k0;
  u32 sp = k0 - 0x40;
  u32 argv = 0;
  if (argp && arglen) {
    sp -= (arglen + 15) & ~15u;
    if (u8* dst = guest_ptr(c, sp, arglen)) {
      if (const u8* src = guest_ptr(c, argp, arglen)) std::memcpy(dst, src, arglen);
    }
    argv = sp;
  }
  c.r[4] = arglen;
  c.r[5] = argv;
  c.r[28] = g_module_gp;
  c.r[29] = sp;
  c.r[31] = 0x08000100;  // returning from a thread's entry ends it
  t->prio = t->init_prio;
  t->terminate = false;
  t->state = TState::Ready;
  t->seq = ++g_seq;
  t->host = std::thread(thread_body, t);
  t->host.detach();
  g_need_resched = true;
  return true;
}

[[noreturn]] void exit_current_thread(Cpu& c, s32 status) {
  c.thread->exit_status = status;
  throw ThreadExit{};
}

void terminate_thread(Cpu& c, int id) {
  const auto it = g_threads.find(id);
  if (it == g_threads.end()) return;
  Thread* t = it->second.get();
  if (t == c.thread) exit_current_thread(c, 0);
  if (t->state == TState::Dormant || t->state == TState::Dead) return;
  t->terminate = true;
  if (t->state == TState::Waiting) finish_wait(t, 0);
  // Let it unwind now: switch to it until it dies.
  while (t->state != TState::Dead) {
    t->prio = -1;  // most urgent so that pick_next prefers it
    reschedule(c);
  }
}

void machine_exit(int code) { exit_machine(code); }
bool machine_exited() { return g_exited; }
int machine_exit_code() { return g_exit_code; }

int run_machine(Machine& m, u32 entry, u32 gp, u32 image_end, const std::string& arg0, const std::function<void()>& main_loop) {
  g_has_main_loop = static_cast<bool>(main_loop);
  g_machine = &m;
  g_module_gp = gp;
  g_image_end = image_end;
  g_free.clear();
  const u32 heap_lo = (image_end + 0xfff) & ~0xfffu;
  g_free[heap_lo] = 0x0a000000 - heap_lo;
  g_next_event = g_next_vblank;
  register_all_hle();

  const int id = create_thread("user_main", entry, 0x20, 0x40000, 0);
  if (id < 0) return 1;
  g_main_thread_id = id;
  // The module's arguments: argv[0] is the path of the program.
  u32 args = guest_alloc(arg0.size() + 1, 16, false);
  std::memcpy(m.ram.data() + (args - kRamBase), arg0.c_str(), arg0.size() + 1);
  Thread* t = g_threads[id].get();
  g_running = t;
  start_thread(id, static_cast<u32>(arg0.size() + 1), args);
  std::unique_lock<std::mutex> lk(g_mu);
  g_running = t;
  t->state = TState::Running;
  g_cv.notify_all();
  if (main_loop) {
    lk.unlock();
    main_loop();
    return g_exit_code;
  }
  g_cv.wait(lk, [] { return g_done; });
  return g_exit_code;
}

}  // namespace psprt
