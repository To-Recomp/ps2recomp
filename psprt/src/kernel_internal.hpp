// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Kernel objects shared by kernel.cpp and the hle_*.cpp files.
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "psprt/kernel.hpp"

namespace psprt {

enum class TState { Dormant, Ready, Running, Waiting, Dead };
enum class WaitType { None, Sleep, Delay, Sema, Evf, ThreadEnd, Vblank };

struct Thread {
  int id = 0;
  std::string name;
  u32 entry = 0, stack = 0, stack_size = 0, attr = 0;
  int prio = 0, init_prio = 0;
  TState state = TState::Dormant;
  WaitType wait = WaitType::None;
  int wait_id = 0;
  u32 wait_need = 0, wait_mode = 0, wait_out = 0;
  bool timed = false, terminate = false;
  u64 wake_at = 0, seq = 0;
  u32 wait_result = 0;
  int wakeup_count = 0;
  s32 exit_status = 0;
  Cpu cpu;
  std::thread host;
};

struct Sema {
  std::string name;
  u32 attr = 0;
  s32 count = 0, max = 0;
};

struct EventFlag {
  std::string name;
  u32 attr = 0;
  u32 bits = 0;
};

struct Callback {
  std::string name;
  u32 fn = 0, arg = 0;
};

struct SubIntr {
  u32 intr = 0, sub = 0, handler = 0, arg = 0;
  bool enabled = false;
};

extern std::map<int, std::unique_ptr<Thread>> g_threads;
extern std::map<int, Sema> g_semas;
extern std::map<int, EventFlag> g_flags;
extern std::map<int, Callback> g_callbacks;
extern std::map<int, u32> g_blocks;
extern std::vector<SubIntr> g_subintrs;
extern int g_main_thread_id;

int new_id();
int create_thread(const std::string& name, u32 entry, int prio, u32 stack_size, u32 attr);
bool start_thread(int id, u32 arglen, u32 argp);
[[noreturn]] void exit_current_thread(Cpu& c, s32 status);
void terminate_thread(Cpu& c, int id);
void reschedule(Cpu& c);
void block_current(Cpu& c, WaitType type, int obj, bool timed, u64 timeout_us);
void wake(Thread* t, u32 result);
void request_reschedule();
void run_vblank_handlers(Cpu& c);
void register_all_hle();

inline std::string guest_string(Cpu& c, u32 addr, u32 max = 256) {
  std::string s;
  for (u32 i = 0; i < max; ++i) {
    const u8* p = guest_ptr(c, addr + i, 1);
    if (!p || !*p) break;
    s.push_back(static_cast<char>(*p));
  }
  return s;
}

}  // namespace psprt
