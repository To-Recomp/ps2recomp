// SPDX-License-Identifier: GPL-3.0-or-later
// Tests of the EE kernel: scheduling, semaphores, alarms, interrupts, errors. Threads are C++ functions registered as guest
// functions; they call the kernel through the same entry point as recompiled code, with the SDK system call numbers.
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "ps2rt/kernel.hpp"
#include "ps2rt/runtime.hpp"

using namespace ps2rt;

static int g_failures = 0;
#define CHECK(cond)                                                                    \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);    \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)

namespace {

std::vector<std::string> g_log;
void note(const std::string& s) { g_log.push_back(s); }
#define CHECK_LOG(expected)                                                                                         \
  do {                                                                                                              \
    const std::string want_ = (expected);                                                                           \
    if (joined() != want_) {                                                                                        \
      std::fprintf(stderr, "%s:%d: log is \"%s\", expected \"%s\"\n", __FILE__, __LINE__, joined().c_str(), want_.c_str()); \
      ++g_failures;                                                                                                 \
    }                                                                                                               \
  } while (0)

std::string joined() {
  std::string out;
  for (const auto& s : g_log) out += (out.empty() ? "" : " ") + s;
  return out;
}

// System call numbers of the ps2sdk table.
enum : int {
  EXIT = 4, ADD_INTC = 16, ENABLE_INTC = 20, DISABLE_INTC = 21, SET_ALARM = 24, RELEASE_ALARM = 25, CREATE_THREAD = 32, DELETE_THREAD = 33,
  START_THREAD = 34, EXIT_THREAD = 35, EXIT_DELETE_THREAD = 36, TERMINATE_THREAD = 37, DISABLE_DISPATCH = 39, ENABLE_DISPATCH = 40,
  CHANGE_PRIORITY = 41, ROTATE_QUEUE = 43, GET_THREAD_ID = 47, REFER_THREAD = 48, SLEEP_THREAD = 50, WAKEUP_THREAD = 51,
  CANCEL_WAKEUP = 53, SUSPEND_THREAD = 55, RESUME_THREAD = 57, SETUP_THREAD = 60, SETUP_HEAP = 61, END_OF_HEAP = 62, CREATE_SEMA = 64,
  DELETE_SEMA = 65, SIGNAL_SEMA = 66, WAIT_SEMA = 68, POLL_SEMA = 69, REFER_SEMA = 71, SET_SYSCALL = 116, GET_MEMORY_SIZE = 127,
  DECI2_CALL = 124, I_WAKEUP = -52, I_SIGNAL = -67
};

s32 sys(Cpu& c, int nr, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0) {
  c.r[3].d[0] = static_cast<u64>(static_cast<s64>(nr));
  c.r[4].d[0] = a0;
  c.r[5].d[0] = a1;
  c.r[6].d[0] = a2;
  c.r[7].d[0] = a3;
  do_syscall(c, 0);
  return static_cast<s32>(c.r[2].d[0]);
}

constexpr u32 kParams = 0x300000;  // scratch area for parameter blocks

u32 thread_param(Memory& m, u32 at, u32 func, int prio) {
  m.wr<u32>(at + 4, func);
  m.wr<u32>(at + 8, 0x200000);
  m.wr<u32>(at + 12, 0x4000);
  m.wr<u32>(at + 16, 0);
  m.wr<u32>(at + 20, static_cast<u32>(prio));
  return at;
}

s32 spawn(Cpu& c, u32 func, int prio, u32 arg = 0, bool start = true) {
  static u32 slot = 0;
  Memory& m = *c.mem;
  const s32 id = sys(c, CREATE_THREAD, thread_param(m, kParams + 0x40 * (slot++ % 64), func, prio));
  if (start) sys(c, START_THREAD, static_cast<u32>(id), arg);
  return id;
}

struct Env {
  std::unique_ptr<Memory> mem = std::make_unique<Memory>();
  VirtualClock clock;
  std::unique_ptr<Kernel> kernel;
  explicit Env(double vblank_hz = 0, u32 ns_per_poll = 0) {
    KernelConfig cfg;
    cfg.clock = &clock;
    cfg.ns_per_poll = ns_per_poll;
    cfg.vblank_hz = vblank_hz;
    kernel = std::make_unique<Kernel>(*mem, cfg);
    g_log.clear();
  }
  static void table(std::vector<FuncEntry> entries) { register_functions(entries.data(), entries.size()); }
};

// ---- priorities and preemption -------------------------------------------------------------------------------------

s32 g_main_id;
void t1_a(Cpu&) { note("A-run"); }
void t1_b(Cpu& c) {
  note("B-start");
  sys(c, WAKEUP_THREAD, static_cast<u32>(g_main_id));  // main is more urgent: it runs at once
  note("B-end");
}

void test_priorities() {
  Env e;
  Env::table({{0x100100, t1_a}, {0x100200, t1_b}});
  e.kernel->run([](Cpu& c) {
    g_main_id = sys(c, GET_THREAD_ID);
    spawn(c, 0x100100, 5);
    spawn(c, 0x100200, 3);
    note("main-sleep");
    sys(c, SLEEP_THREAD);  // only now can the less urgent threads run, the more urgent first
    note("main-woke");
  });
  CHECK_LOG("main-sleep B-start main-woke B-end A-run");
}

void t2_x(Cpu& c) {
  note("X1");
  sys(c, ROTATE_QUEUE, 0);
  note("X2");
}
void t2_y(Cpu&) { note("Y1"); }

void test_equal_priority_round_robin() {
  Env e;
  Env::table({{0x100100, t2_x}, {0x100200, t2_y}});
  e.kernel->run([](Cpu& c) {
    spawn(c, 0x100100, 1);  // equal priority: they wait for main to give way
    spawn(c, 0x100200, 1);
    note("main1");
    sys(c, ROTATE_QUEUE, 0);  // main goes to the back: X, Y, then main again
    note("main2");
  });
  CHECK_LOG("main1 X1 Y1 main2 X2");
}

// ---- wake-ups, suspend, termination -----------------------------------------------------------------------------------

void t3_sleeper(Cpu& c) {
  note("S-sleep");
  const s32 r = sys(c, SLEEP_THREAD);
  note("S-woke:" + std::to_string(r));
}

void test_sleep_wakeup() {
  Env e;
  Env::table({{0x100100, t3_sleeper}});
  e.kernel->run([](Cpu& c) {
    const s32 id = spawn(c, 0x100100, 2);
    // A wake-up before the sleep is remembered once.
    CHECK(sys(c, WAKEUP_THREAD, static_cast<u32>(id)) == 0);
    sys(c, CHANGE_PRIORITY, 0, 3);  // main now less urgent than the sleeper (priority 2): it runs
    note("main-after");
    CHECK(sys(c, CANCEL_WAKEUP, static_cast<u32>(id)) == 0);  // already consumed
    // Sleep again: a fresh wake-up is needed.
    sys(c, WAKEUP_THREAD, static_cast<u32>(id));
    note("main-end");
  });
  CHECK_LOG("S-sleep S-woke:0 main-after main-end");
}

void test_suspend_resume() {
  Env e;
  Env::table({{0x100100, t1_a}});
  e.kernel->run([](Cpu& c) {
    const s32 id = spawn(c, 0x100100, 1, 0, false);
    sys(c, START_THREAD, static_cast<u32>(id), 0);
    CHECK(sys(c, SUSPEND_THREAD, static_cast<u32>(id)) == id);  // the BIOS answers the thread id
    CHECK(sys(c, SUSPEND_THREAD, static_cast<u32>(id)) != 0);  // already suspended
    sys(c, ROTATE_QUEUE, 0);                                    // nothing ready: the suspended thread must not run
    note("main-1");
    CHECK(sys(c, RESUME_THREAD, static_cast<u32>(id)) == id);
    CHECK(sys(c, RESUME_THREAD, static_cast<u32>(id)) != 0);    // no longer suspended
    sys(c, ROTATE_QUEUE, 0);
    note("main-2");
  });
  CHECK_LOG("main-1 A-run main-2");
}

void t4_wait(Cpu& c) {
  note("T-wait");
  const s32 r = sys(c, SLEEP_THREAD);
  note("T-after:" + std::to_string(r));
}

void test_terminate_and_restart() {
  Env e;
  Env::table({{0x100100, t4_wait}});
  e.kernel->run([](Cpu& c) {
    const s32 id = spawn(c, 0x100100, 2);  // main is more urgent: the thread has not run yet
    sys(c, CHANGE_PRIORITY, 0, 3);         // now it runs, prints and goes to sleep
    CHECK(sys(c, TERMINATE_THREAD, static_cast<u32>(id)) == 0);
    CHECK(sys(c, TERMINATE_THREAD, static_cast<u32>(id)) == ke::kDormant);
    CHECK(sys(c, START_THREAD, static_cast<u32>(id), 0) == id);  // a fresh run, more urgent than main: it starts at once
    sys(c, WAKEUP_THREAD, static_cast<u32>(id));
    note("main-end");
  });
  CHECK_LOG("T-wait T-wait T-after:0 main-end");  // the terminated run never woke up
}

// ---- semaphores -----------------------------------------------------------------------------------------------------------

s32 g_sema;
void w_wait(Cpu& c) {
  const s32 r = sys(c, WAIT_SEMA, static_cast<u32>(g_sema));
  note("W-got:" + std::to_string(r == g_sema ? 0 : r));
}

s32 make_sema(Cpu& c, int init, int max, u32 attr = 0) {
  const u32 p = kParams + 0x1000;
  c.mem->wr<u32>(p + 0, 0);
  c.mem->wr<u32>(p + 4, static_cast<u32>(max));
  c.mem->wr<u32>(p + 8, static_cast<u32>(init));
  c.mem->wr<u32>(p + 16, attr);
  return sys(c, CREATE_SEMA, p);
}

void test_semaphores() {
  Env e;
  Env::table({{0x100100, w_wait}});
  e.kernel->run([](Cpu& c) {
    g_sema = make_sema(c, 0, 1);
    CHECK(g_sema > 0);
    CHECK(sys(c, POLL_SEMA, static_cast<u32>(g_sema)) == ke::kSemaZero);
    spawn(c, 0x100100, 2);
    sys(c, CHANGE_PRIORITY, 0, 5);  // the waiter is more urgent than main now: it runs and blocks
    sys(c, CHANGE_PRIORITY, 0, 1);
    CHECK(sys(c, SIGNAL_SEMA, static_cast<u32>(g_sema)) == g_sema);
    note("signalled");
    CHECK(sys(c, SIGNAL_SEMA, static_cast<u32>(g_sema)) == g_sema);  // count 1 now
    CHECK(sys(c, SIGNAL_SEMA, static_cast<u32>(g_sema)) == ke::kSemaOverflow);
    CHECK(sys(c, POLL_SEMA, static_cast<u32>(g_sema)) == g_sema);
    u32 out = kParams + 0x2000;
    CHECK(sys(c, REFER_SEMA, static_cast<u32>(g_sema), out) == g_sema);
    CHECK(c.mem->rd<u32>(out) == 0 && c.mem->rd<u32>(out + 4) == 1);
    CHECK(sys(c, DELETE_SEMA, static_cast<u32>(g_sema)) == g_sema);
    CHECK(sys(c, POLL_SEMA, static_cast<u32>(g_sema)) == ke::kUnknownSema);
  });
  CHECK_LOG("signalled W-got:0");
}

void test_semaphore_delete_wakes_waiters() {
  Env e;
  Env::table({{0x100100, w_wait}});
  e.kernel->run([](Cpu& c) {
    g_sema = make_sema(c, 0, 1);
    spawn(c, 0x100100, 2);
    sys(c, CHANGE_PRIORITY, 0, 5);  // the waiter runs and blocks
    sys(c, CHANGE_PRIORITY, 0, 1);
    sys(c, DELETE_SEMA, static_cast<u32>(g_sema));
    note("deleted");
  });
  CHECK_LOG("deleted W-got:" + std::to_string(ke::kWaitDeleted));
}

s32 g_sema2;
void ord_a(Cpu& c) { sys(c, WAIT_SEMA, static_cast<u32>(g_sema2)); note("low"); }
void ord_b(Cpu& c) { sys(c, WAIT_SEMA, static_cast<u32>(g_sema2)); note("high"); }

void run_order(u32 attr, const char* expected) {
  Env e;
  Env::table({{0x100100, ord_a}, {0x100200, ord_b}});
  e.kernel->run([attr](Cpu& c) {
    g_sema2 = make_sema(c, 0, 2, attr);
    spawn(c, 0x100100, 6);           // arrives first, less urgent
    sys(c, CHANGE_PRIORITY, 0, 20);  // it runs and blocks
    sys(c, CHANGE_PRIORITY, 0, 1);
    spawn(c, 0x100200, 4);           // arrives second, more urgent
    sys(c, CHANGE_PRIORITY, 0, 20);
    sys(c, CHANGE_PRIORITY, 0, 1);
    sys(c, SIGNAL_SEMA, static_cast<u32>(g_sema2));  // wakes one waiter
    sys(c, CHANGE_PRIORITY, 0, 20);                  // which runs now
    sys(c, CHANGE_PRIORITY, 0, 1);
    sys(c, SIGNAL_SEMA, static_cast<u32>(g_sema2));
    sys(c, CHANGE_PRIORITY, 0, 20);
  });
  CHECK_LOG(expected);
}

// ---- alarms and interrupts ------------------------------------------------------------------------------------------------

s32 g_alarm_main;
u32 g_handler_cause = 0xFFFFFFFFu, g_handler_arg = 0;
int g_ticks = 0;
void alarm_handler(Cpu& c) {
  note("alarm:" + std::to_string(static_cast<s32>(c.r[5].d[0])) + ":" + std::to_string(static_cast<u32>(c.r[6].d[0])));
  sys(c, I_WAKEUP, static_cast<u32>(g_alarm_main));
}
void vblank_handler(Cpu& c) {
  g_handler_cause = static_cast<u32>(c.r[4].d[0]);
  g_handler_arg = static_cast<u32>(c.r[5].d[0]);
  if (++g_ticks == 3) sys(c, I_WAKEUP, static_cast<u32>(g_alarm_main));
}

void test_alarm() {
  Env e;
  Env::table({{0x100100, alarm_handler}});
  e.kernel->run([&e](Cpu& c) {
    g_alarm_main = sys(c, GET_THREAD_ID);
    const s32 id = sys(c, SET_ALARM, 15734, 0x100100, 0x1234);  // about one second of horizontal sync periods
    CHECK(id > 0);
    sys(c, SLEEP_THREAD);
    note("main");
    const u64 t = e.clock.now_ns();
    CHECK(t >= 990000000ull && t <= 1010000000ull);  // virtual time moved to the deadline, no further
  });
  CHECK_LOG("alarm:" + std::to_string(15734) + ":" + std::to_string(0x1234) + " main");
}

// An alarm that fires while every thread sleeps runs with the gp the program gave SetupThread: its globals (gp-relative) stay reachable.
u64 g_handler_gp = 0;
void gp_alarm_handler(Cpu& c) {
  g_handler_gp = c.r[28].d[0];
  sys(c, I_WAKEUP, static_cast<u32>(g_alarm_main));
}
void test_handler_gp_at_idle() {
  Env e;
  Env::table({{0x100100, gp_alarm_handler}});
  g_handler_gp = 0;
  e.kernel->run([](Cpu& c) {
    g_alarm_main = sys(c, GET_THREAD_ID);
    sys(c, SETUP_THREAD, 0x5DD4F0, 0xFFFFFFFFu, 0x10000, 0);
    sys(c, SET_ALARM, 100, 0x100100, 0);
    sys(c, SLEEP_THREAD);
  });
  CHECK(g_handler_gp == 0x5DD4F0u);
}

// A handler that waits for the clock to move (a DMA channel that finishes in guest time) must see it move while it runs: handlers run
// in time slices like threads, the clock is charged at the end of each. (Charged only when the handler returned, it would never end.)
VirtualClock* g_wait_clock = nullptr;
long g_wait_polls = 0;
bool g_wait_done = false;
void waiting_handler(Cpu& c) {
  const u64 t0 = g_wait_clock->now_ns();
  while (g_wait_clock->now_ns() < t0 + 1000000 && g_wait_polls < 5000000) {
    ++g_wait_polls;
    poll(c);
  }
  g_wait_done = g_wait_clock->now_ns() >= t0 + 1000000;
  sys(c, I_WAKEUP, static_cast<u32>(g_alarm_main));
}

void test_handler_waits_for_time() {
  Env e(0, 10);
  Env::table({{0x100100, waiting_handler}});
  g_wait_clock = &e.clock;
  g_wait_polls = 0;
  g_wait_done = false;
  e.kernel->run([](Cpu& c) {
    g_alarm_main = sys(c, GET_THREAD_ID);
    sys(c, SET_ALARM, 100, 0x100100, 0);
    sys(c, SLEEP_THREAD);
  });
  CHECK(g_wait_done);
}

void test_alarm_release() {
  Env e;
  Env::table({{0x100100, alarm_handler}});
  e.kernel->run([](Cpu& c) {
    g_alarm_main = sys(c, GET_THREAD_ID);
    const s32 id = sys(c, SET_ALARM, 1000, 0x100100, 0);
    CHECK(sys(c, RELEASE_ALARM, static_cast<u32>(id)) == id);
    CHECK(sys(c, RELEASE_ALARM, static_cast<u32>(id)) != id);
    note("ok");
  });
  CHECK_LOG("ok");  // the released alarm never fires, and the run ends instead of waiting for it
}

void test_vblank_interrupts() {
  Env e(60.0);
  Env::table({{0x100100, vblank_handler}});
  g_ticks = 0;
  g_handler_cause = 0xFFFFFFFFu;
  e.kernel->run([&e](Cpu& c) {
    g_alarm_main = sys(c, GET_THREAD_ID);
    const s32 id = sys(c, ADD_INTC, 2, 0x100100, 0, 0xBEEF);  // VBLANK start
    CHECK(id > 0);
    CHECK(sys(c, ENABLE_INTC, 2) == 0);
    CHECK(sys(c, ENABLE_INTC, 2) == 1);  // the previous state is returned
    sys(c, SLEEP_THREAD);
    note("woke");
    const u64 t = e.clock.now_ns();
    CHECK(t >= 2 * 16666666ull && t < 4 * 16666667ull);  // three frame starts: at 1/60, 2/60 and 3/60 s
    CHECK(sys(c, DISABLE_INTC, 2) == 1);
  });
  CHECK(g_ticks == 3 && g_handler_cause == 2 && g_handler_arg == 0xBEEF);
}

// ---- the idle device -------------------------------------------------------------------------------------------------------

// What the machine still owes the program when no thread can run is brought in before the clock jumps: an idle device raises an
// interrupt the first time the kernel is idle, and the handler wakes the sleeping thread, at the guest time of the idle moment (not
// at the vertical blank the clock would have jumped to).
s32 g_idle_main = 0;
void idle_handler(Cpu& c) { sys(c, I_WAKEUP, static_cast<u32>(g_idle_main)); }
void test_idle_device() {
  Env e(60.0);
  Env::table({{0x100100, idle_handler}});
  int calls = 0;
  e.kernel->add_idle_device([&calls](u64, std::vector<std::pair<int, u32>>& raised) {
    if (++calls == 1) raised.push_back({0, 0});  // INTC cause 0 (GS), once
    return ~0ull;
  });
  e.kernel->run([&e](Cpu& c) {
    g_idle_main = sys(c, GET_THREAD_ID);
    sys(c, ADD_INTC, 0, 0x100100, 0, 0);
    sys(c, ENABLE_INTC, 0);
    sys(c, SLEEP_THREAD);
    CHECK(e.clock.now_ns() < 1000000ull);  // woken by the device's interrupt, long before the first vertical blank (16.7 ms)
  });
  CHECK(calls >= 1);
}

// ---- other services -------------------------------------------------------------------------------------------------------

void t_fault(Cpu&) { throw Fault("deliberate"); }

void test_faults_and_deadlock() {
  {
    Env e;
    bool caught = false;
    try {
      e.kernel->run([](Cpu& c) { sys(c, SLEEP_THREAD); });
    } catch (const Fault& f) {
      caught = std::string(f.what()).find("deadlock") != std::string::npos;
    }
    CHECK(caught);
  }
  {
    Env e;
    Env::table({{0x100100, t_fault}});
    bool caught = false;
    try {
      e.kernel->run([](Cpu& c) {
        spawn(c, 0x100100, 1);
        sys(c, SLEEP_THREAD);
      });
    } catch (const Fault& f) {
      caught = std::string(f.what()).rfind("deliberate", 0) == 0;
    }
    CHECK(caught);  // a fault in any thread stops the run and reaches the caller
  }
  {
    Env e;
    bool caught = false;
    try {
      e.kernel->run([](Cpu& c) { sys(c, 999); });
    } catch (const Fault& f) {
      caught = std::string(f.what()).find("999") != std::string::npos;
    }
    CHECK(caught);
  }
}

void test_exit_and_info() {
  Env e;
  e.kernel->run([](Cpu& c) {
    CHECK(sys(c, GET_MEMORY_SIZE) == 32 * 1024 * 1024);
    // SetupThread: the stack lies below the top of memory, the kernel keeps 0x2A0 bytes for the arguments.
    const u32 sp = static_cast<u32>(sys(c, SETUP_THREAD, 0x123456, 0xFFFFFFFFu, 0x10000, 0));
    CHECK(sp == Memory::kRamSize - 0x2A0);
    CHECK(static_cast<u32>(sys(c, SETUP_HEAP, 0x400000, 0xFFFFFFFFu)) == 0x400000);
    CHECK(static_cast<u32>(sys(c, END_OF_HEAP)) == Memory::kRamSize - 0x10000);
    // ReferThreadStatus on oneself: running, priority 1.
    const u32 out = kParams + 0x3000;
    CHECK(sys(c, REFER_THREAD, 0, out) == 0);
    CHECK(c.mem->rd<u32>(out) == 1 && c.mem->rd<u32>(out + 24) == 1);
    CHECK(sys(c, GET_THREAD_ID) >= 1);
    CHECK(sys(c, WAKEUP_THREAD, 12345) == ke::kUnknownThread);
    sys(c, EXIT, 7);
    note("not reached");
  });
  CHECK(e.kernel->exit_code() == 7 && g_log.empty());
}

// ---- the baton goes to one thread --------------------------------------------------------------------------------------------

// Threads park on their own condition variables and the baton wakes only its new owner, so a wakeup that is lost, or sent to the wrong
// thread, hangs this test: two threads hand the baton to each other through two semaphores many times while a dozen others sleep,
// then Exit ends the run with all of them still parked.
s32 g_ping, g_pong;
int g_rounds_done = 0;
constexpr int kRounds = 4000;
void t_sleeper(Cpu& c) { sys(c, SLEEP_THREAD); note("sleeper-woke"); }
void t_pong(Cpu& c) {
  for (int i = 0; i < kRounds; ++i) {
    sys(c, WAIT_SEMA, static_cast<u32>(g_ping));
    ++g_rounds_done;
    sys(c, SIGNAL_SEMA, static_cast<u32>(g_pong));
  }
}

void test_baton_with_many_parked_threads() {
  Env e;
  Env::table({{0x100100, t_sleeper}, {0x100200, t_pong}});
  g_rounds_done = 0;
  e.kernel->run([](Cpu& c) {
    g_ping = make_sema(c, 0, 1);
    g_pong = make_sema(c, 0, 1);
    for (int i = 0; i < 12; ++i) spawn(c, 0x100100, 2);
    sys(c, CHANGE_PRIORITY, 0, 5);  // let the sleepers run into their sleep
    sys(c, CHANGE_PRIORITY, 0, 1);
    spawn(c, 0x100200, 1);
    for (int i = 0; i < kRounds; ++i) {
      sys(c, SIGNAL_SEMA, static_cast<u32>(g_ping));
      sys(c, WAIT_SEMA, static_cast<u32>(g_pong));
    }
    CHECK(g_rounds_done == kRounds);
    sys(c, EXIT, 0);
  });
  CHECK(g_rounds_done == kRounds);
  CHECK(g_log.empty());  // nobody was woken but the thread that held the baton
}

void t_user_syscall(Cpu& c) { c.r[2].d[0] = 4242; }

void test_user_syscall() {
  Env e;
  Env::table({{0x100100, t_user_syscall}});
  e.kernel->run([](Cpu& c) {
    CHECK(sys(c, SET_SYSCALL, 200, 0x100100) == 0);
    CHECK(sys(c, 200) == 4242);
  });
}

void t_priority_boost(Cpu&) { note("boosted"); }

void test_dispatch_lock() {
  Env e;
  Env::table({{0x100100, t_priority_boost}});
  e.kernel->run([](Cpu& c) {
    spawn(c, 0x100100, 10);
    sys(c, DISABLE_DISPATCH);
    sys(c, CHANGE_PRIORITY, 0, 20);  // the thread (10) is now more urgent, but dispatching is off
    note("still-main");
    sys(c, ENABLE_DISPATCH);         // and it runs as soon as dispatching is back
    note("main-end");
  });
  CHECK_LOG("still-main boosted main-end");
}

// The debug protocol manager completes a send: the handler gets DECI2_WRITE (it hands over its data with ExSend) and then
// DECI2_WRITEDONE, both from the Poll a program makes while it waits (a program that sends text to the host loops on exactly that).
u32 g_deci2_busy = 0;
u32 g_deci2_sent = 0;
void deci2_handler(Cpu& c) {
  const u32 ev = static_cast<u32>(c.r[4].d[0]);
  const u32 opt = static_cast<u32>(c.r[6].d[0]);
  Memory& m = *c.mem;
  note("ev" + std::to_string(ev));
  if (ev == 3) {  // ExSend(socket, data, length) with the length the program stored in opt
    m.wr<u32>(kParams + 0x1000, static_cast<u32>(c.r[5].d[0]));
    m.wr<u32>(kParams + 0x1004, opt + 0x10);
    m.wr<u32>(kParams + 0x1008, m.rd<u32>(opt + 4));
    g_deci2_sent = static_cast<u32>(sys(c, DECI2_CALL, static_cast<u32>(-6), kParams + 0x1000));
  } else if (ev == 4) {
    g_deci2_busy = 0;
  }
}
void test_deci2_send_completes() {
  Env e;
  Env::table({{0x100100, deci2_handler}});
  g_deci2_busy = 1;
  g_deci2_sent = 0;
  e.kernel->run([](Cpu& c) {
    Memory& m = *c.mem;
    const u32 opt = kParams + 0x800;
    m.wr<u32>(opt + 4, 24);  // 24 bytes to send
    m.wr<u32>(kParams + 0x900, 0x210);
    m.wr<u32>(kParams + 0x904, opt);
    m.wr<u32>(kParams + 0x908, 0x100100);
    const s32 sd = sys(c, DECI2_CALL, 1, kParams + 0x900);
    CHECK(sd > 0);
    m.wr<u32>(kParams + 0x940, static_cast<u32>(sd));
    CHECK(sys(c, DECI2_CALL, 3, kParams + 0x940) >= 0);  // ReqSend
    for (int i = 0; i < 100 && g_deci2_busy; ++i) sys(c, DECI2_CALL, 4, kParams + 0x940);  // Poll until the handler says it is done
    CHECK(g_deci2_busy == 0);
    CHECK(sys(c, DECI2_CALL, 2, kParams + 0x940) == 0);
  });
  CHECK_LOG("ev3 ev4");
  CHECK(g_deci2_sent == 24);
}

}  // namespace

// ChangeThreadPriority returns the priority the thread had, which programs pass back to undo a temporary change.
void test_change_priority_returns_old() {
  Env e;
  e.kernel->run([](Cpu& c) {
    CHECK(sys(c, CHANGE_PRIORITY, 0, 5) == 1);   // main starts at priority 1
    CHECK(sys(c, CHANGE_PRIORITY, 0, 9) == 5);
    CHECK(sys(c, CHANGE_PRIORITY, 0, 200) == ke::kIllegalPriority);
    CHECK(sys(c, CHANGE_PRIORITY, 0, 1) == 9);
  });
}

// An interrupt handler runs on a stack of its own, in the kernel's memory: its frames must not land on the stack of the thread it
// interrupts, which a program keeps at the top of RAM (a 4 KiB LZSS window on the stack was corrupted by the frames of a handler
// that fired in the middle of the decoding).
void stack_hog_handler(Cpu& c) {
  const u32 sp = static_cast<u32>(c.r[29].d[0]);
  std::memset(c.mem->ptr(sp - 0x800, 0x800), 0x55, 0x800);  // a deep call chain's frames
  sys(c, I_WAKEUP, static_cast<u32>(g_alarm_main));
}
void test_handler_stack_is_not_the_thread_stack() {
  Env e;
  Env::table({{0x100100, stack_hog_handler}});
  bool intact = true;
  e.kernel->run([&](Cpu& c) {
    g_alarm_main = sys(c, GET_THREAD_ID);
    const u32 lo = 0x01FFE800, hi = 0x02000000;  // the live part of a thread stack at the top of RAM
    std::memset(c.mem->ptr(lo, hi - lo), 0xAA, hi - lo);
    c.r[29].d[0] = lo;
    sys(c, SET_ALARM, 100, 0x100100, 0);
    sys(c, SLEEP_THREAD);
    const u8* p = c.mem->ptr(lo, hi - lo);
    for (u32 i = 0; i < hi - lo; ++i) intact = intact && p[i] == 0xAA;
  });
  CHECK(intact);
}

// ---- guest time: a run does not depend on the host ---------------------------------------------------------------------

// Guest time moves with the work the program does (1000 ns per backward branch or call) and with idle jumps, not with the host:
// the same program gives the same trace whatever the load of the machine, which the host jitter below stands for.
Kernel* g_gk = nullptr;
std::mt19937 g_jitter;
bool g_jitter_on = false;
void host_jitter() {
  if (g_jitter_on && (g_jitter() & 7) == 0) std::this_thread::sleep_for(std::chrono::microseconds(g_jitter() % 300));
}
void spin(Cpu& c, int polls) {
  for (int i = 0; i < polls; ++i) {
    poll(c);
    if ((i & 1023) == 0) host_jitter();
  }
}
s32 g_gmain = 0;
void gk_worker(Cpu& c) {
  note("worker@" + std::to_string(g_gk->now_ns()));
  spin(c, 300000);  // 300 ms of guest time
  note("worker-done@" + std::to_string(g_gk->now_ns()));
  sys(c, WAKEUP_THREAD, static_cast<u32>(g_gmain));
}
void gk_vblank(Cpu& c) {
  note("vblank" + std::to_string(c.r[4].d[0]) + "@" + std::to_string(g_gk->now_ns()));
}

std::string guest_run(bool jitter) {
  g_jitter_on = jitter;
  g_jitter.seed(jitter ? std::random_device{}() : 1);
  auto mem = std::make_unique<Memory>();
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  cfg.ns_per_poll = 1000;
  cfg.vblank_hz = 59.94;
  Kernel kernel(*mem, cfg);
  g_gk = &kernel;
  g_log.clear();
  Env::table({{0x100100, gk_worker}, {0x100200, gk_vblank}});
  kernel.at(100000000ull, [] { note("at100ms@" + std::to_string(g_gk->now_ns())); });
  kernel.at(50000000ull, [] { note("at50ms@" + std::to_string(g_gk->now_ns())); });
  kernel.run([](Cpu& c) {
    g_gmain = sys(c, GET_THREAD_ID);
    sys(c, ADD_INTC, 2, 0x100200, 0, 0);
    sys(c, ENABLE_INTC, 2);
    spawn(c, 0x100100, 5);
    sys(c, SLEEP_THREAD);  // the worker runs while main waits; vblanks arrive in between
    spin(c, 1000);
    note("main@" + std::to_string(g_gk->now_ns()));
  });
  g_gk = nullptr;
  return joined();
}

void test_guest_time_is_reproducible() {
  const std::string quiet = guest_run(false);
  const std::string again = guest_run(false);
  const std::string loaded = guest_run(true);
  const std::string loaded2 = guest_run(true);
  CHECK(quiet == again);
  CHECK(quiet == loaded);
  CHECK(quiet == loaded2);
  // The worker spun 300000 polls at 1000 ns: the clock reads about 300 ms (whole slices are charged) when it ends, and the timeline events run in time order
  // at the first slice boundary after their time (a slice is 4096 polls, 4.1 ms).
  const auto find = [&](const std::string& key) {
    const auto at = quiet.find(key);
    return at == std::string::npos ? -1ll : std::stoll(quiet.substr(at + key.size()));
  };
  const long long done = find("worker-done@");
  CHECK(done >= 290000000ll && done < 310000000ll);
  const long long t50 = find("at50ms@"), t100 = find("at100ms@");
  CHECK(t50 >= 50000000ll && t50 < 56000000ll);
  CHECK(t100 >= 100000000ll && t100 < 106000000ll);
  CHECK(quiet.find("at50ms") < quiet.find("at100ms"));
  CHECK(quiet.find("vblank2@") != std::string::npos);
  g_jitter_on = false;
}

// COP0 Count reads the guest clock: 294.912 cycles per microsecond of guest time, the same on every run.
u32 g_count_before = 0, g_count_after = 0;
void gk_count(Cpu& c) {
  op_mfc0(c, 8, 9);
  g_count_before = static_cast<u32>(c.r[8].d[0]);
  spin(c, 10000);  // two whole slices of 4097 polls are charged: 8.194 ms
  op_mfc0(c, 8, 9);
  g_count_after = static_cast<u32>(c.r[8].d[0]);
}
void test_count_follows_guest_clock() {
  auto mem = std::make_unique<Memory>();
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  cfg.ns_per_poll = 1000;
  Kernel kernel(*mem, cfg);
  Env::table({{0x100100, gk_count}});
  kernel.run([](Cpu& c) { call(c, 0x100100); });
  const u32 spent = g_count_after - g_count_before;
  CHECK(spent >= 2400000u && spent <= 2450000u);  // 8.194 ms * 294.912 MHz
}

int main() {
  test_priorities();
  test_change_priority_returns_old();
  test_equal_priority_round_robin();
  test_sleep_wakeup();
  test_suspend_resume();
  test_terminate_and_restart();
  test_semaphores();
  test_semaphore_delete_wakes_waiters();
  run_order(0, "low high");   // first come, first served
  run_order(1, "high low");   // SA_THPRI: the more urgent waiter first
  test_alarm();
  test_alarm_release();
  test_handler_waits_for_time();
  test_handler_gp_at_idle();
  test_vblank_interrupts();
  test_faults_and_deadlock();
  test_exit_and_info();
  test_user_syscall();
  test_dispatch_lock();
  test_deci2_send_completes();
  test_handler_stack_is_not_the_thread_stack();
  test_guest_time_is_reproducible();
  test_count_follows_guest_clock();
  test_baton_with_many_parked_threads();
  test_idle_device();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("all kernel tests passed");
  return 0;
}
