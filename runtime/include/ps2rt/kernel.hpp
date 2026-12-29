// SPDX-License-Identifier: GPL-3.0-or-later
// The Emotion Engine kernel as the game sees it: threads with priorities, semaphores, event flags, alarms, interrupt
// handlers and the system calls that reach them (numbers of the public ps2sdk table).
//
// Execution model. Every EE thread is a host thread with its own Cpu, but only one of them runs at any time: the one that
// holds the baton (`current_`). A thread gives the baton up when it blocks or exits, or when a more urgent thread becomes
// ready; the scheduler hands it to the highest-priority ready thread (a lower number is more urgent; equals are served in
// arrival order), as the EE kernel does. Interrupt handlers run on the host thread of the thread they interrupt, on a separate
// interrupt stack, at the next preemption point (a system call, or every few thousand backward branches and calls) when that
// thread has interrupts enabled. Time comes from a Clock, so tests run on virtual time. Only host facilities of the C++
// standard library are used: the kernel behaves the same on Linux and Windows.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ps2rt/runtime.hpp"

namespace ps2rt {

// Error codes returned in $v0 (the values of the EE kernel).
namespace ke {
constexpr s32 kOk = 0, kError = -1, kUnknownThread = -406, kUnknownSema = -407, kUnknownEventFlag = -408, kDormant = -413, kNotDormant = -414,
              kNotSuspended = -415, kNotWaiting = -416, kSemaZero = -419, kSemaOverflow = -420, kWaitDeleted = -425, kReleased = -426,
              kIllegalContext = -100, kIllegalPriority = -401, kUnknownHandler = -410;
}  // namespace ke

// Source of time. The default is the host's steady clock; tests install a virtual one that jumps to the next deadline.
class Clock {
public:
  virtual ~Clock() = default;
  virtual u64 now_ns() = 0;
  // Waits until `until_ns` or until `cv` is notified; the lock is released while waiting. Returning early is allowed.
  virtual void wait_until(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, u64 until_ns) = 0;
  // Guest execution took `ns` of emulated time. A clock that follows the host's time ignores it; a virtual clock moves forward.
  virtual void advance(u64 /*ns*/) {}
};

// Guest time: it moves only when the program executes (KernelConfig::ns_per_poll per unit of work, see Kernel::preempt) and when
// every thread waits (it jumps to the next deadline), never with the host's speed or load, so a run is reproducible. The
// kernel's vertical blank, alarms, EE timers, the IOP, the SPU2 and the DMA completions all follow it.
class VirtualClock : public Clock {
public:
  u64 now_ns() override { return now_.load(std::memory_order_relaxed); }
  void wait_until(std::unique_lock<std::mutex>&, std::condition_variable&, u64 until_ns) override {
    if (until_ns > now_.load(std::memory_order_relaxed)) now_.store(until_ns, std::memory_order_relaxed);
  }
  void advance(u64 ns) override { now_.fetch_add(ns, std::memory_order_relaxed); }

private:
  std::atomic<u64> now_{0};
};

enum class ThreadState : u32 { Running = 1, Ready = 2, Waiting = 4, Suspended = 8, WaitSuspended = 12, Dormant = 16 };

struct KernelConfig {
  // Where interrupt handlers run: the kernel's own memory below the program (0x90000..0xA0000), as on the real machine. A stack in the
  // program's memory would overlap the stack of a thread near the top of RAM, and a handler that fires in the middle of a deep call
  // chain (or of a 4 KiB buffer on the stack) would overwrite its live data.
  u32 interrupt_stack_top = 0x000A0000;
  u32 main_stack_top = 0x01FEF000;       // the first thread's stack until the program sets up its own (SetupThread)
  u32 initial_status = 0x10001;          // COP0 Status of a new thread: interrupts enabled (IE and EIE; the program reads IE)
  // The system call table lives in guest memory, one word per call number, as in the real kernel: SetSyscall writes it and games
  // that look for it in kernel memory (and patch it) find it. A zero entry means the kernel's own implementation.
  u32 syscall_table = 0x80018000;
  Clock* clock = nullptr;                // not owned; nullptr selects the host clock
  bool trace_syscalls = false;           // print every system call (number, arguments) to stderr
  double vblank_hz = 0;                  // > 0 raises the VBLANK start and end interrupts at this rate
  // > 0 charges the clock for the code that runs: every backward branch and call of recompiled code (a "poll", about ten
  // instructions) takes this many ns of guest time. With a VirtualClock this is what makes time pass while threads run; with the
  // host clock it must stay 0.
  u32 ns_per_poll = 0;
};

class Kernel {
public:
  explicit Kernel(Memory& mem, KernelConfig config = {});
  ~Kernel();
  Kernel(const Kernel&) = delete;
  Kernel& operator=(const Kernel&) = delete;

  // Runs `main` as the first thread (priority 1) and returns when every thread has ended, or when the program calls Exit.
  // Rethrows the first Fault raised by any thread; a deadlock (every thread waiting and nothing due) is a Fault too.
  void run(const std::function<void(Cpu&)>& main);
  int exit_code() const { return exit_code_; }

  // Replaces the kernel's own handling of one system call (SIF, IOP and other HLE layers plug in here). `number` is the value
  // of $v1, negative for the interrupt-safe variants.
  void on_syscall(int number, std::function<void(Cpu&)> handler);
  // Raised by device emulation. INTC causes: 0 GS, 1 SBUS, 2 VBLANK start, 3 VBLANK end, 4 VIF0, 5 VIF1, 8 IPU, 9 TIMER0 ...
  void raise_intc(unsigned cause);
  void raise_dmac(unsigned channel);
  // D_STAT status bits written back (one clears): a completion that waited for its channel to be enabled is gone with its status, as on the
  // hardware where the interrupt is the status bit and the mask, not a message: enabling the channel afterwards does not fire it.
  void dmac_acknowledge(u32 channels);
  // A device that lives on the kernel's timeline (the IOP). `tick` runs whenever the kernel looks at time, with the kernel's lock
  // held: it must not call back into the Kernel; it appends the interrupts it raises (same pairs as raise_intc/raise_dmac: kind 0
  // INTC, 1 DMAC) to `raised` and returns the time of its next event in ns (or UINT64_MAX for none).
  using DeviceTick = std::function<u64(u64 now_ns, std::vector<std::pair<int, u32>>& raised)>;
  void add_device(DeviceTick tick) {
    std::lock_guard<std::mutex> g(mu_);
    devices_.push_back({std::move(tick), ~0ull});
  }
  // Like add_device, but `tick` runs only when no thread can run and the kernel is about to wait for the next event: whatever the
  // machine still owes the program at that point (work another thread of the host has not finished) is brought in first. When it
  // raises an interrupt the kernel looks again before it waits.
  void add_idle_device(DeviceTick tick) {
    std::lock_guard<std::mutex> g(mu_);
    idle_devices_.push_back(std::move(tick));
  }
  u64 now_ns() { return clock_->now_ns(); }
  // Vertical blanks raised so far (one per guest frame at vblank_hz): with the wall time it is the speed counter of a run.
  u64 vblanks() const { return vblank_count_.load(std::memory_order_relaxed); }
  // Runs `fn` on a thread of the program (outside the kernel's lock, between two slices of code) once the clock reaches `at_ns`.
  // Events due together run in the order they were added. For scripted input, screenshots and memory dumps at a guest time.
  void at(u64 at_ns, std::function<void()> fn);
  // The interrupt controller registers the program reads and writes directly (INTC_STAT, INTC_MASK) and the GS's CSR flags for the
  // vertical blank.
  u32 thread_pc(s32 id);  // the last function a thread entered (profiling)
  u32 intc_stat() const { return intc_stat_; }
  void intc_ack(u32 bits) { intc_stat_ &= ~bits; }
  u32 intc_mask() {
    std::lock_guard<std::mutex> g(mu_);
    return intc_mask_;
  }
  void intc_toggle_mask(u32 bits) {
    std::lock_guard<std::mutex> g(mu_);
    intc_mask_ ^= bits;
  }
  u32 gs_csr() const { return gs_csr_; }
  void gs_csr_ack(u32 bits) { gs_csr_ &= ~bits; }
  Memory& memory() { return mem_; }
  u32 heap_end() const { return heap_end_; }

  // One line per thread (state, priority, what it waits for, the last function it entered): a debugging aid that is safe to call
  // from another host thread while the program runs.
  std::string describe_threads();
  // The last recorded position (function entry or loop branch) of the thread that runs now, for sampling profilers.
  u32 sample_pc();

  // For tests: the state of thread `id`.
  bool thread_info(s32 id, ThreadState& state, s32& priority, s32& wakeups);

private:
  struct Thread;
  struct Sema;
  struct Flag;
  struct Alarm;
  struct Handler;
  struct ThreadExit {};
  struct Pending {
    u32 func, a0, a1, a2, a3;
  };

  void syscall(Cpu& c, u32 pc);
  void preempt(Cpu& c);
  void dispatch(Cpu& c, int nr);

  // Scheduler; every one of these runs with mu_ held through `lk`.
  void make_ready(Thread& t, bool front = false);
  void unready(Thread& t);
  Thread* pick_ready();
  void block(std::unique_lock<std::mutex>& lk, Thread& me);          // gives the baton up and returns when it is back
  void hand_over(std::unique_lock<std::mutex>& lk);                  // chooses who runs next, idling when nobody can
  void yield_if_urgent(std::unique_lock<std::mutex>& lk, Thread& me);  // a more urgent thread is ready: let it run
  void thread_main(Thread* t);
  void fail(const std::string& why);
  void wake_all();  // shutdown and the end of the run: every parked host thread looks at its predicate again (mu_ held)
  Thread* find(s32 id);
  Thread& self();
  void end_wait(Thread& t, s32 result);
  void forget_waiter(Thread& t);

  // Time, interrupts, alarms.
  void pump();
  u64 next_deadline();
  void deliver(Cpu& base, std::unique_lock<std::mutex>& lk);
  void run_pending(Cpu& base, std::unique_lock<std::mutex>& lk);
  void run_handler(Cpu& base, const Pending& p);
  void run_timeline(std::unique_lock<std::mutex>& lk);
  void charge(u64 polls);

  // System calls.
  s32 create_thread(u32 param);
  s32 start_thread(std::unique_lock<std::mutex>& lk, s32 id, u32 arg);
  [[noreturn]] void exit_thread(bool del);
  s32 terminate_thread(std::unique_lock<std::mutex>& lk, s32 id);
  s32 refer_thread(s32 id, u32 out);
  s32 change_priority(std::unique_lock<std::mutex>& lk, s32 id, s32 prio, bool irq);
  s32 rotate_queue(std::unique_lock<std::mutex>& lk, s32 prio, bool irq);
  s32 sleep_thread(std::unique_lock<std::mutex>& lk);
  s32 wakeup_thread(std::unique_lock<std::mutex>& lk, s32 id, bool irq);
  s32 suspend_thread(s32 id);
  s32 resume_thread(std::unique_lock<std::mutex>& lk, s32 id, bool irq);
  s32 release_wait(std::unique_lock<std::mutex>& lk, s32 id, bool irq);
  s32 create_sema(u32 param);
  s32 delete_sema(std::unique_lock<std::mutex>& lk, s32 id, bool irq);
  s32 wait_sema(std::unique_lock<std::mutex>& lk, s32 id);
  s32 poll_sema(s32 id);
  s32 signal_sema(std::unique_lock<std::mutex>& lk, s32 id, bool irq);
  s32 refer_sema(s32 id, u32 out);
  s32 add_handler(int kind, u32 cause, u32 func, u32 arg);
  s32 remove_handler(int kind, u32 cause, s32 id);
  s32 enable_handler(s32 id, bool on);
  s32 set_alarm(u32 ticks, u32 func, u32 arg);
  s32 release_alarm(s32 id);
  u32 set_mask(u32& mask, u32 cause, bool on);

  Memory& mem_;
  KernelConfig cfg_;
  std::unique_ptr<Clock> owned_clock_;
  Clock* clock_ = nullptr;
  std::mutex mu_;
  std::condition_variable cv_;       // the idle loop on the host clock (interrupts and timeline events wake it)
  std::condition_variable done_cv_;  // run() waits here for the end; the threads wait on their own (Thread::cv)
  std::map<s32, std::unique_ptr<Thread>> threads_;
  std::map<s32, std::deque<Thread*>> ready_;  // by priority
  std::map<s32, std::unique_ptr<Sema>> semas_;
  std::map<s32, std::unique_ptr<Flag>> flags_;
  std::map<s32, std::unique_ptr<Alarm>> alarms_;
  std::vector<std::unique_ptr<Handler>> handlers_;
  std::map<int, std::function<void(Cpu&)>> overrides_;
  struct Device {
    DeviceTick tick;
    u64 due;
  };
  std::vector<Device> devices_;
  std::vector<DeviceTick> idle_devices_;
  struct Timed {
    u64 at;
    std::function<void()> fn;
  };
  std::vector<Timed> timeline_, timeline_due_;  // Kernel::at events not yet due / due and not yet run
  std::vector<Pending> pending_;                 // interrupt handler calls queued by pump(), run by deliver()
  std::vector<std::pair<int, u32>> raised_;      // (kind, cause) raised by devices and not yet queued
  u32 intc_mask_ = 0, dmac_mask_ = 0, dmac_deferred_ = 0;
  std::uint64_t intc_raised_[16] = {}, dmac_raised_[16] = {};  // how many times each INTC cause was raised (diagnostics)
  std::atomic<u32> intc_stat_{0}, gs_csr_{0};
  Cpu idle_cpu_;                                 // register file for handlers fired while every thread is waiting
  s32 current_ = 0;       // thread holding the baton; 0 nobody, -1 the idle loop
  s32 next_thread_ = 1, next_sema_ = 1, next_flag_ = 1, next_alarm_ = 1, next_handler_ = 1;
  bool dispatch_disabled_ = false;
  bool shutdown_ = false;
  bool done_ = false;
  bool in_interrupt_ = false;
  // DECI2 (the host debug protocol): a program that sends text through a socket waits for the manager's events. There is no host
  // behind it: every send is accepted at once and completes.
  struct Deci2Socket {
    u32 protocol = 0, opt = 0, handler = 0;
    bool send_pending = false;
    std::vector<std::uint8_t> sent;
  };
  std::map<u32, Deci2Socket> deci2_;
  u32 next_deci2_ = 1;
  int exit_code_ = 0;
  std::string fault_;
  u32 heap_start_ = 0, heap_end_ = 0, stack_base_ = 0;
  u32 gs_imr_ = 0, vsync_flag1_ = 0, vsync_flag2_ = 0, osd_config_ = 0, osd_config2_ = 0;
  u64 next_vblank_ns_ = 0;
  bool vblank_end_next_ = false;
  std::atomic<u64> vblank_count_{0};
};

}  // namespace ps2rt
