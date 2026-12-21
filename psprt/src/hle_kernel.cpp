// SPDX-License-Identifier: GPL-3.0-or-later
// HLE of ThreadManForUser, SysMemUserForUser, UtilsForUser, InterruptManager, Kernel_Library, LoadExecForUser, ModuleMgrForUser, StdioForUser.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>

#include "kernel_internal.hpp"
#include "psprt/dispatch.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

constexpr u32 kErrNotFoundThread = 0x80020198, kErrNotFoundSema = 0x80020199, kErrNotFoundFlag = 0x8002019a, kErrDormant = 0x800201a2,
              kErrNotWaiting = 0x800201a9, kErrSemaZero = 0x800201ad, kErrPolled = 0x800201af;

Thread* thread_of(Cpu& c, u32 id) {
  if (id == 0) return c.thread;
  const auto it = g_threads.find(static_cast<int>(id));
  return it == g_threads.end() ? nullptr : it->second.get();
}

u64 timeout_us(Cpu& c, u32 ptr, bool& timed) {
  timed = false;
  if (!ptr) return 0;
  timed = true;
  return rd32(c, ptr);
}

// ---- Threads ------------------------------------------------------------------------------------------------------------------------
void CreateThread(Cpu& c) {
  const int id = create_thread(guest_string(c, arg(c, 0), 32), arg(c, 1), static_cast<int>(arg(c, 2)), arg(c, 3), arg(c, 4));
  ret(c, id < 0 ? kErrNoMemory : static_cast<u32>(id));
}
void StartThread(Cpu& c) { ret(c, start_thread(static_cast<int>(arg(c, 0)), arg(c, 1), arg(c, 2)) ? 0 : kErrNotFoundThread); }
void ExitThread(Cpu& c) { exit_current_thread(c, static_cast<s32>(arg(c, 0))); }
void DeleteThread(Cpu& c) {
  const auto it = g_threads.find(static_cast<int>(arg(c, 0)));
  if (it == g_threads.end()) return ret(c, kErrNotFoundThread);
  if (it->second->state != TState::Dormant && it->second->state != TState::Dead) return ret(c, kErrDormant);
  guest_free(it->second->stack);
  g_threads.erase(it);
  ret(c, 0);
}
void TerminateDeleteThread(Cpu& c) {
  Thread* t = thread_of(c, arg(c, 0));
  if (!t) return ret(c, kErrNotFoundThread);
  const int id = t->id;
  terminate_thread(c, id);
  const auto it = g_threads.find(id);
  if (it != g_threads.end() && it->second->state == TState::Dead) {
    guest_free(it->second->stack);
    g_threads.erase(it);
  }
  ret(c, 0);
}
void ChangeThreadPriority(Cpu& c) {
  Thread* t = thread_of(c, arg(c, 0));
  if (!t) return ret(c, kErrNotFoundThread);
  t->prio = static_cast<int>(arg(c, 1));
  request_reschedule();
  ret(c, 0);
}
void GetThreadId(Cpu& c) { ret(c, static_cast<u32>(c.thread->id)); }
void SleepThread(Cpu& c) {
  if (c.thread->wakeup_count > 0) {
    --c.thread->wakeup_count;
    return ret(c, 0);
  }
  block_current(c, WaitType::Sleep, 0, false, 0);
  ret(c, 0);
}
void WakeupThread(Cpu& c) {
  Thread* t = thread_of(c, arg(c, 0));
  if (!t) return ret(c, kErrNotFoundThread);
  if (t->state == TState::Waiting && t->wait == WaitType::Sleep) wake(t, 0);
  else ++t->wakeup_count;
  ret(c, 0);
}
void SuspendThread(Cpu& c) { ret(c, 0); }
void WaitThreadEnd(Cpu& c) {
  Thread* t = thread_of(c, arg(c, 0));
  if (!t) return ret(c, kErrNotFoundThread);
  if (t->state != TState::Dead && t->state != TState::Dormant) {
    bool timed;
    const u64 us = timeout_us(c, arg(c, 1), timed);
    block_current(c, WaitType::ThreadEnd, t->id, timed, us);
    return ret(c, c.thread->wait_result);
  }
  ret(c, static_cast<u32>(t->exit_status));
}
void DelayThread(Cpu& c) {
  block_current(c, WaitType::Delay, 0, true, arg(c, 0));
  ret(c, 0);
}

// ---- Semaphores -----------------------------------------------------------------------------------------------------------------------
void CreateSema(Cpu& c) {
  Sema s;
  s.name = guest_string(c, arg(c, 0), 32);
  s.attr = arg(c, 1);
  s.count = static_cast<s32>(arg(c, 2));
  s.max = static_cast<s32>(arg(c, 3));
  const int id = new_id();
  g_semas[id] = s;
  ret(c, static_cast<u32>(id));
}
void DeleteSema(Cpu& c) {
  const int id = static_cast<int>(arg(c, 0));
  if (!g_semas.erase(id)) return ret(c, kErrNotFoundSema);
  for (auto& [tid, t] : g_threads)
    if (t->state == TState::Waiting && t->wait == WaitType::Sema && t->wait_id == id) wake(t.get(), 0x80020199);
  ret(c, 0);
}
void serve_sema(int id) {
  Sema& s = g_semas[id];
  for (;;) {
    Thread* best = nullptr;
    for (auto& [tid, t] : g_threads) {
      if (t->state != TState::Waiting || t->wait != WaitType::Sema || t->wait_id != id) continue;
      if (!best || ((s.attr & 0x100) ? t->prio < best->prio || (t->prio == best->prio && t->seq < best->seq) : t->seq < best->seq)) best = t.get();
    }
    if (!best || s.count < static_cast<s32>(best->wait_need)) return;
    s.count -= static_cast<s32>(best->wait_need);
    wake(best, 0);
  }
}
void SignalSema(Cpu& c) {
  const int id = static_cast<int>(arg(c, 0));
  const auto it = g_semas.find(id);
  if (it == g_semas.end()) return ret(c, kErrNotFoundSema);
  it->second.count += static_cast<s32>(arg(c, 1));
  if (it->second.count > it->second.max) it->second.count = it->second.max;
  serve_sema(id);
  ret(c, 0);
}
void WaitSema(Cpu& c) {
  const int id = static_cast<int>(arg(c, 0));
  const auto it = g_semas.find(id);
  if (it == g_semas.end()) return ret(c, kErrNotFoundSema);
  Sema& s = it->second;
  const s32 need = static_cast<s32>(arg(c, 1));
  bool others = false;
  for (auto& [tid, t] : g_threads) others |= t->state == TState::Waiting && t->wait == WaitType::Sema && t->wait_id == id;
  if (!others && s.count >= need) {
    s.count -= need;
    return ret(c, 0);
  }
  bool timed;
  const u64 us = timeout_us(c, arg(c, 2), timed);
  c.thread->wait_need = static_cast<u32>(need);
  block_current(c, WaitType::Sema, id, timed, us);
  ret(c, c.thread->wait_result);
}
void PollSema(Cpu& c) {
  const auto it = g_semas.find(static_cast<int>(arg(c, 0)));
  if (it == g_semas.end()) return ret(c, kErrNotFoundSema);
  const s32 need = static_cast<s32>(arg(c, 1));
  if (it->second.count >= need) {
    it->second.count -= need;
    return ret(c, 0);
  }
  ret(c, kErrSemaZero);
}

// ---- Event flags ----------------------------------------------------------------------------------------------------------------------
bool flag_matches(const EventFlag& f, u32 bits, u32 mode) { return (mode & 1) ? (f.bits & bits) != 0 : (f.bits & bits) == bits; }
void apply_clear(EventFlag& f, u32 bits, u32 mode) {
  if (mode & 0x10) f.bits = 0;
  else if (mode & 0x20) f.bits &= ~bits;
}
void CreateEventFlag(Cpu& c) {
  EventFlag f;
  f.name = guest_string(c, arg(c, 0), 32);
  f.attr = arg(c, 1);
  f.bits = arg(c, 2);
  const int id = new_id();
  g_flags[id] = f;
  ret(c, static_cast<u32>(id));
}
void DeleteEventFlag(Cpu& c) {
  const int id = static_cast<int>(arg(c, 0));
  if (!g_flags.erase(id)) return ret(c, kErrNotFoundFlag);
  for (auto& [tid, t] : g_threads)
    if (t->state == TState::Waiting && t->wait == WaitType::Evf && t->wait_id == id) wake(t.get(), kErrNotFoundFlag);
  ret(c, 0);
}
void SetEventFlag(Cpu& c) {
  const int id = static_cast<int>(arg(c, 0));
  const auto it = g_flags.find(id);
  if (it == g_flags.end()) return ret(c, kErrNotFoundFlag);
  EventFlag& f = it->second;
  f.bits |= arg(c, 1);
  for (auto& [tid, t] : g_threads) {
    if (t->state != TState::Waiting || t->wait != WaitType::Evf || t->wait_id != id) continue;
    if (!flag_matches(f, t->wait_need, t->wait_mode)) continue;
    if (t->wait_out) {
      if (u8* p = guest_ptr(t->cpu, t->wait_out, 4)) std::memcpy(p, &f.bits, 4);
    }
    const u32 need = t->wait_need, mode = t->wait_mode;
    wake(t.get(), 0);
    apply_clear(f, need, mode);
  }
  ret(c, 0);
}
void ClearEventFlag(Cpu& c) {
  const auto it = g_flags.find(static_cast<int>(arg(c, 0)));
  if (it == g_flags.end()) return ret(c, kErrNotFoundFlag);
  it->second.bits &= arg(c, 1);
  ret(c, 0);
}
void WaitEventFlag(Cpu& c) {
  const int id = static_cast<int>(arg(c, 0));
  const auto it = g_flags.find(id);
  if (it == g_flags.end()) return ret(c, kErrNotFoundFlag);
  EventFlag& f = it->second;
  const u32 bits = arg(c, 1), mode = arg(c, 2), out = arg(c, 3);
  if (flag_matches(f, bits, mode)) {
    if (out) wr32(c, out, f.bits);
    apply_clear(f, bits, mode);
    return ret(c, 0);
  }
  bool timed;
  const u64 us = timeout_us(c, arg(c, 4), timed);
  c.thread->wait_need = bits;
  c.thread->wait_mode = mode;
  c.thread->wait_out = out;
  block_current(c, WaitType::Evf, id, timed, us);
  ret(c, c.thread->wait_result);
}
void PollEventFlag(Cpu& c) {
  const auto it = g_flags.find(static_cast<int>(arg(c, 0)));
  if (it == g_flags.end()) return ret(c, kErrNotFoundFlag);
  EventFlag& f = it->second;
  const u32 bits = arg(c, 1), mode = arg(c, 2), out = arg(c, 3);
  if (!flag_matches(f, bits, mode)) return ret(c, kErrPolled);
  if (out) wr32(c, out, f.bits);
  apply_clear(f, bits, mode);
  ret(c, 0);
}

void CreateCallback(Cpu& c) {
  Callback cb;
  cb.name = guest_string(c, arg(c, 0), 32);
  cb.fn = arg(c, 1);
  cb.arg = arg(c, 2);
  const int id = new_id();
  g_callbacks[id] = cb;
  ret(c, static_cast<u32>(id));
}
void GetSystemTimeLow(Cpu& c) { ret(c, static_cast<u32>(system_time_us())); }

// ---- SysMem ---------------------------------------------------------------------------------------------------------------------------
void AllocPartitionMemory(Cpu& c) {
  const u32 type = arg(c, 2), size = arg(c, 3);
  const u32 addr = guest_alloc(size, 64, type == 1);
  if (!addr) return ret(c, kErrNoMemory);
  const int id = new_id();
  g_blocks[id] = addr;
  ret(c, static_cast<u32>(id));
}
void FreePartitionMemory(Cpu& c) {
  const auto it = g_blocks.find(static_cast<int>(arg(c, 0)));
  if (it == g_blocks.end()) return ret(c, kErrBadId);
  guest_free(it->second);
  g_blocks.erase(it);
  ret(c, 0);
}
void GetBlockHeadAddr(Cpu& c) {
  const auto it = g_blocks.find(static_cast<int>(arg(c, 0)));
  ret(c, it == g_blocks.end() ? 0 : it->second);
}

// ---- Utils ----------------------------------------------------------------------------------------------------------------------------
void LibcClock(Cpu& c) { ret(c, static_cast<u32>(system_time_us())); }
void LibcTime(Cpu& c) {
  const u32 t = static_cast<u32>(std::time(nullptr));
  if (arg(c, 0)) wr32(c, arg(c, 0), t);
  ret(c, t);
}
void LibcGettimeofday(Cpu& c) {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const u64 us = std::chrono::duration_cast<std::chrono::microseconds>(now).count();
  if (arg(c, 0)) {
    wr32(c, arg(c, 0), static_cast<u32>(us / 1000000));
    wr32(c, arg(c, 0) + 4, static_cast<u32>(us % 1000000));
  }
  if (arg(c, 1)) {
    wr32(c, arg(c, 1), 0);
    wr32(c, arg(c, 1) + 4, 0);
  }
  ret(c, 0);
}
void Nop0(Cpu& c) { ret(c, 0); }

// ---- Interrupts, loader, modules ------------------------------------------------------------------------------------------------------
void RegisterSubIntrHandler(Cpu& c) {
  SubIntr s;
  s.intr = arg(c, 0);
  s.sub = arg(c, 1);
  s.handler = arg(c, 2);
  s.arg = arg(c, 3);
  for (auto& e : g_subintrs)
    if (e.intr == s.intr && e.sub == s.sub) {
      e = s;
      return ret(c, 0);
    }
  g_subintrs.push_back(s);
  ret(c, 0);
}
void ReleaseSubIntrHandler(Cpu& c) {
  for (auto it = g_subintrs.begin(); it != g_subintrs.end(); ++it)
    if (it->intr == arg(c, 0) && it->sub == arg(c, 1)) {
      g_subintrs.erase(it);
      break;
    }
  ret(c, 0);
}
void EnableSubIntr(Cpu& c) {
  for (auto& e : g_subintrs)
    if (e.intr == arg(c, 0) && e.sub == arg(c, 1)) e.enabled = true;
  ret(c, 0);
}
void CpuSuspendIntr(Cpu& c) { ret(c, 1); }
void ExitGame(Cpu& c) {
  (void)c;
  std::fflush(stdout);
  std::fflush(stderr);
  std::_Exit(0);
}
int g_next_module = 0x2000;
void LoadModule(Cpu& c) {
  std::fprintf(stderr, "psprt: sceKernelLoadModule(%s) is not supported: returning a dummy module id\n", guest_string(c, arg(c, 0)).c_str());
  ret(c, static_cast<u32>(g_next_module++));
}
void Fd0(Cpu& c) { ret(c, 0); }
void Fd1(Cpu& c) { ret(c, 1); }
void Fd2(Cpu& c) { ret(c, 2); }

}  // namespace

void register_hle_kernel() {
  register_hle("sceKernelCreateThread", CreateThread);
  register_hle("sceKernelStartThread", StartThread);
  register_hle("sceKernelExitThread", ExitThread);
  register_hle("sceKernelDeleteThread", DeleteThread);
  register_hle("sceKernelTerminateDeleteThread", TerminateDeleteThread);
  register_hle("sceKernelChangeThreadPriority", ChangeThreadPriority);
  register_hle("sceKernelGetThreadId", GetThreadId);
  register_hle("sceKernelSleepThread", SleepThread);
  register_hle("sceKernelWakeupThread", WakeupThread);
  register_hle("sceKernelSuspendThread", SuspendThread);
  register_hle("sceKernelWaitThreadEnd", WaitThreadEnd);
  register_hle("sceKernelWaitThreadEndCB", WaitThreadEnd);
  register_hle("sceKernelDelayThread", DelayThread);
  register_hle("sceKernelDelayThreadCB", DelayThread);
  register_hle("sceKernelCreateSema", CreateSema);
  register_hle("sceKernelDeleteSema", DeleteSema);
  register_hle("sceKernelSignalSema", SignalSema);
  register_hle("sceKernelWaitSemaCB", WaitSema);
  register_hle("sceKernelWaitSema", WaitSema);
  register_hle("sceKernelPollSema", PollSema);
  register_hle("sceKernelCreateEventFlag", CreateEventFlag);
  register_hle("sceKernelDeleteEventFlag", DeleteEventFlag);
  register_hle("sceKernelSetEventFlag", SetEventFlag);
  register_hle("sceKernelClearEventFlag", ClearEventFlag);
  register_hle("sceKernelWaitEventFlag", WaitEventFlag);
  register_hle("sceKernelWaitEventFlagCB", WaitEventFlag);
  register_hle("sceKernelPollEventFlag", PollEventFlag);
  register_hle("sceKernelCreateCallback", CreateCallback);
  register_hle("sceKernelGetSystemTimeLow", GetSystemTimeLow);
  register_hle("sceKernelAllocPartitionMemory", AllocPartitionMemory);
  register_hle("sceKernelFreePartitionMemory", FreePartitionMemory);
  register_hle("sceKernelGetBlockHeadAddr", GetBlockHeadAddr);
  register_hle("sceKernelLibcClock", LibcClock);
  register_hle("sceKernelLibcTime", LibcTime);
  register_hle("sceKernelLibcGettimeofday", LibcGettimeofday);
  register_hle("sceKernelDcacheWritebackInvalidateAll", Nop0);
  register_hle("sceKernelDcacheWritebackRange", Nop0);
  register_hle("sceKernelDcacheWritebackInvalidateRange", Nop0);
  register_hle("sceKernelRegisterSubIntrHandler", RegisterSubIntrHandler);
  register_hle("sceKernelReleaseSubIntrHandler", ReleaseSubIntrHandler);
  register_hle("sceKernelEnableSubIntr", EnableSubIntr);
  register_hle("sceKernelCpuSuspendIntr", CpuSuspendIntr);
  register_hle("sceKernelCpuResumeIntr", Nop0);
  register_hle("sceKernelExitGame", ExitGame);
  register_hle("sceKernelRegisterExitCallback", Nop0);
  register_hle("sceKernelLoadModule", LoadModule);
  register_hle("sceKernelStartModule", Nop0);
  register_hle("sceKernelStopModule", Nop0);
  register_hle("sceKernelUnloadModule", Nop0);
  register_hle("sceKernelSelfStopUnloadModule", ExitGame);
  register_hle("sceKernelStdin", Fd0);
  register_hle("sceKernelStdout", Fd1);
  register_hle("sceKernelStderr", Fd2);
}

}  // namespace psprt
