// SPDX-License-Identifier: GPL-3.0-or-later
// Kernel records shared by the kernel sources (not installed).
#pragma once

#include "ps2rt/kernel.hpp"

namespace ps2rt {

enum class WaitKind : u32 { None = 0, Sleep = 1, Sema = 2, EventFlag = 3 };

// The thread running on the current host thread (null outside the kernel's threads).
extern thread_local void* tl_self;

struct Kernel::Thread {
  s32 id = 0;
  s32 priority = 0, init_priority = 0;
  ThreadState state = ThreadState::Dormant;
  WaitKind wait = WaitKind::None;
  s32 wait_id = 0;
  s32 wait_result = 0;
  u32 func = 0, stack = 0, stack_size = 0, gp = 0, attr = 0, option = 0;
  s32 wakeups = 0;
  bool terminated = false, deleted = false, delete_on_exit = false;
  Cpu cpu;
  std::thread host;
  std::condition_variable cv;  // the baton: the thread waits here until current_ is its id (see Kernel::hand_over)
  std::function<void(Cpu&)> body;
};

struct Kernel::Sema {
  s32 id = 0, count = 0, max = 0, init = 0;
  u32 attr = 0, option = 0;
  std::deque<Thread*> waiters;
};

struct Kernel::Flag {
  s32 id = 0;
  u32 bits = 0, attr = 0, option = 0;
};

struct Kernel::Alarm {
  s32 id = 0;
  u64 due_ns = 0;
  u32 ticks = 0, func = 0, arg = 0;
};

struct Kernel::Handler {
  s32 id = 0;
  u32 kind = 0;  // 0 INTC, 1 DMAC, 2 SBUS
  u32 cause = 0, func = 0, arg = 0;
  bool enabled = true;
};

}  // namespace ps2rt
