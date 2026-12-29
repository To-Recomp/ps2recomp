// SPDX-License-Identifier: GPL-3.0-or-later
// The kernel services the second PSP title (Narikiri Dungeon X) calls beyond the first: mutexes and light-weight mutexes, virtual timers, 64-bit
// system time, volatile memory, UMD media check, utility modules and system parameters, kernel memcpy/memset and a few one-line services.
#include <algorithm>
#include <cstring>
#include <deque>
#include <map>

#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

Machine& M(Cpu& c) { return c.m; }
void zero(Cpu& c) { RETV(0); }

constexpr s32 kErrMutexNotFound = static_cast<s32>(0x800201c3);  // unknown mutex id
constexpr s32 kErrMutexUnlocked = static_cast<s32>(0x800201c7);  // unlock of a mutex that is not locked
constexpr s32 kErrMutexFailedToOwn = static_cast<s32>(0x800201c4);  // trylock of a mutex another thread owns
constexpr s32 kErrMutexLockLevel = static_cast<s32>(0x800201c6);  // recursion on a non-recursive mutex

s64 timeout_of(Machine& m, u32 ptr) { return ptr ? static_cast<s64>(m.rd32g(ptr)) : -1; }

// ---- Mutexes (sceKernelCreateMutex ...) and light-weight mutexes (sceKernelCreateLwMutex ..., keyed by the guest's work area) ----------------
struct Mutex {
  u32 attr = 0;
  Thread* owner = nullptr;
  s32 depth = 0;
  std::deque<Thread*> waiters;
  bool recursive() const { return (attr & 0x200) != 0; }
};
std::map<u32, Mutex> g_mutex;     // id -> mutex
std::map<u32, Mutex> g_lwmutex;   // work area address -> mutex

s32 mutex_lock(Machine& m, Mutex& mu, u32 key, s32 count, s64 timeout, bool cb, bool try_only, bool lw) {
  Thread* me = m.cur;
  if (cb && !m.pending_callbacks.empty()) m.run_callbacks(me);
  if (!mu.owner) { mu.owner = me; mu.depth = count; return 0; }
  if (mu.owner == me) {
    if (!mu.recursive()) return kErrMutexLockLevel;
    mu.depth += count;
    return 0;
  }
  if (try_only) return kErrMutexFailedToOwn;
  me->need = static_cast<u32>(count);
  mu.waiters.push_back(me);
  const s32 r = m.block(WaitKind::Mutex, key, timeout, cb, Cont::Mutex, key, lw ? 1 : 0);
  if (r != 0) mu.waiters.erase(std::remove(mu.waiters.begin(), mu.waiters.end(), me), mu.waiters.end());  // timeout, deletion
  return r;
}

s32 mutex_unlock(Machine& m, Mutex& mu, s32 count) {
  if (mu.owner != m.cur) return kErrMutexUnlocked;
  mu.depth -= count;
  if (mu.depth > 0) return 0;
  mu.owner = nullptr;
  mu.depth = 0;
  if (mu.waiters.empty()) return 0;
  auto pick = mu.waiters.begin();
  if (mu.attr & 0x100)
    for (auto it = mu.waiters.begin(); it != mu.waiters.end(); ++it)
      if ((*it)->prio < (*pick)->prio) pick = it;
  Thread* t = *pick;
  mu.waiters.erase(pick);
  mu.owner = t;
  mu.depth = static_cast<s32>(t->need);
  m.wake(t, 0);
  return 0;
}

void sceKernelCreateMutex(Cpu& c) {  // (name, attr, initial count, options)
  Machine& m = M(c);
  const u32 id = m.new_uid();
  Mutex mu;
  mu.attr = ARG(1);
  if (static_cast<s32>(ARG(2)) > 0) { mu.owner = m.cur; mu.depth = static_cast<s32>(ARG(2)); }
  g_mutex[id] = std::move(mu);
  RETV(id);
}
void sceKernelDeleteMutex(Cpu& c) {
  Machine& m = M(c);
  const auto it = g_mutex.find(ARG(0));
  if (it == g_mutex.end()) { RETV(kErrMutexNotFound); return; }
  const std::deque<Thread*> w = std::move(it->second.waiters);
  g_mutex.erase(it);
  for (Thread* t : w) m.wake(t, kErrWaitDelete);
  RETV(0);
}
void mutex_lock_call(Cpu& c, bool cb, bool try_only) {  // (id, count, timeout*)
  Machine& m = M(c);
  const auto it = g_mutex.find(ARG(0));
  if (it == g_mutex.end()) { RETV(kErrMutexNotFound); return; }
  const s32 count = static_cast<s32>(ARG(1));
  if (count <= 0) { RETV(kErrInvalidArg); return; }
  RETV(mutex_lock(m, it->second, ARG(0), count, timeout_of(m, ARG(2)), cb, try_only, false));
}
void sceKernelLockMutex(Cpu& c) { mutex_lock_call(c, false, false); }
void sceKernelLockMutexCB(Cpu& c) { mutex_lock_call(c, true, false); }
void sceKernelTryLockMutex(Cpu& c) { mutex_lock_call(c, false, true); }
void sceKernelUnlockMutex(Cpu& c) {  // (id, count)
  const auto it = g_mutex.find(ARG(0));
  if (it == g_mutex.end()) { RETV(kErrMutexNotFound); return; }
  RETV(mutex_unlock(M(c), it->second, static_cast<s32>(ARG(1))));
}

void sceKernelCreateLwMutex(Cpu& c) {  // (work area, name, attr, initial count, options)
  Machine& m = M(c);
  Mutex mu;
  mu.attr = ARG(2);
  if (static_cast<s32>(ARG(3)) > 0) { mu.owner = m.cur; mu.depth = static_cast<s32>(ARG(3)); }
  g_lwmutex[ARG(0)] = std::move(mu);
  RETV(0);
}
void sceKernelDeleteLwMutex(Cpu& c) {
  Machine& m = M(c);
  const auto it = g_lwmutex.find(ARG(0));
  if (it == g_lwmutex.end()) { RETV(kErrMutexNotFound); return; }
  const std::deque<Thread*> w = std::move(it->second.waiters);
  g_lwmutex.erase(it);
  for (Thread* t : w) m.wake(t, kErrWaitDelete);
  RETV(0);
}
void lwmutex_lock_call(Cpu& c, bool try_only) {  // (work area, count, timeout*)
  Machine& m = M(c);
  const auto it = g_lwmutex.find(ARG(0));
  if (it == g_lwmutex.end()) { RETV(kErrMutexNotFound); return; }
  const s32 count = static_cast<s32>(ARG(1));
  if (count <= 0) { RETV(kErrInvalidArg); return; }
  RETV(mutex_lock(m, it->second, ARG(0), count, timeout_of(m, ARG(2)), false, try_only, true));
}
void sceKernelLockLwMutex(Cpu& c) { lwmutex_lock_call(c, false); }
void sceKernelTryLockLwMutex(Cpu& c) { lwmutex_lock_call(c, true); }
void sceKernelUnlockLwMutex(Cpu& c) {  // (work area, count)
  const auto it = g_lwmutex.find(ARG(0));
  if (it == g_lwmutex.end()) { RETV(kErrMutexNotFound); return; }
  RETV(mutex_unlock(M(c), it->second, static_cast<s32>(ARG(1))));
}

// ---- Virtual timers: a clock that runs while the timer is started (no handlers) -------------------------------------------------------
struct VTimer {
  bool running = false;
  u64 base = 0;       // accumulated microseconds
  u64 started = 0;    // machine time of the last start
};
std::map<u32, VTimer> g_vtimer;
u64 vtimer_now(Machine& m, const VTimer& v) { return v.base + (v.running ? m.now_us() - v.started : 0); }

void sceKernelCreateVTimer(Cpu& c) {
  const u32 id = M(c).new_uid();
  g_vtimer[id] = VTimer{};
  RETV(id);
}
void sceKernelDeleteVTimer(Cpu& c) { RETV(g_vtimer.erase(ARG(0)) ? 0 : kErrUnknownUid); }
void sceKernelStartVTimer(Cpu& c) {
  const auto it = g_vtimer.find(ARG(0));
  if (it == g_vtimer.end()) { RETV(kErrUnknownUid); return; }
  const bool was = it->second.running;
  if (!was) { it->second.running = true; it->second.started = M(c).now_us(); }
  RETV(was ? 1 : 0);
}
void sceKernelStopVTimer(Cpu& c) {
  Machine& m = M(c);
  const auto it = g_vtimer.find(ARG(0));
  if (it == g_vtimer.end()) { RETV(kErrUnknownUid); return; }
  const bool was = it->second.running;
  it->second.base = vtimer_now(m, it->second);
  it->second.running = false;
  RETV(was ? 1 : 0);
}
void store64(Machine& m, u32 addr, u64 v) { m.wr32g(addr, static_cast<u32>(v)); m.wr32g(addr + 4, static_cast<u32>(v >> 32)); }
void sceKernelGetVTimerTime(Cpu& c) {  // (id, SceKernelSysClock*)
  Machine& m = M(c);
  const auto it = g_vtimer.find(ARG(0));
  if (it == g_vtimer.end()) { RETV(kErrUnknownUid); return; }
  if (ARG(1)) store64(m, ARG(1), vtimer_now(m, it->second));
  RETV(0);
}
void sceKernelGetVTimerTimeWide(Cpu& c) {
  Machine& m = M(c);
  const auto it = g_vtimer.find(ARG(0));
  const u64 t = it == g_vtimer.end() ? 0 : vtimer_now(m, it->second);
  RETV(static_cast<u32>(t));
  c.r[3] = static_cast<u32>(t >> 32);
}
void sceKernelSetVTimerTime(Cpu& c) {  // (id, SceKernelSysClock*): returns the previous time through v0 (low word)
  Machine& m = M(c);
  const auto it = g_vtimer.find(ARG(0));
  if (it == g_vtimer.end()) { RETV(kErrUnknownUid); return; }
  const u64 prev = vtimer_now(m, it->second);
  u64 t = m.rd32g(ARG(1)) | static_cast<u64>(m.rd32g(ARG(1) + 4)) << 32;
  it->second.base = t;
  it->second.started = m.now_us();
  RETV(static_cast<u32>(prev));
}

// ---- Time, threads, callbacks, memory --------------------------------------------------------------------------------------------------
void sceKernelGetSystemTimeWide(Cpu& c) {
  const u64 t = M(c).now_us();
  RETV(static_cast<u32>(t));
  c.r[3] = static_cast<u32>(t >> 32);
}
void sceKernelGetThreadExitStatus(Cpu& c) {
  Machine& m = M(c);
  const auto it = m.threads.find(ARG(0));
  RETV(it == m.threads.end() ? static_cast<u32>(kErrUnknownThid) : static_cast<u32>(it->second->exit_status));
}
void sceKernelDeleteCallback(Cpu& c) {
  Machine& m = M(c);
  m.callbacks.erase(ARG(0));
  m.pending_callbacks.erase(std::remove(m.pending_callbacks.begin(), m.pending_callbacks.end(), ARG(0)), m.pending_callbacks.end());
  RETV(0);
}
void sceKernelFreeMemoryBlock(Cpu& c) { M(c).free_block(ARG(0)); RETV(0); }
void sceKernelVolatileMemLock(Cpu& c) {  // (unknown, void** ptr, int* size): the 4 MiB below the user partition
  Machine& m = M(c);
  if (ARG(1)) m.wr32g(ARG(1), 0x08400000u);
  if (ARG(2)) m.wr32g(ARG(2), 0x00400000u);
  RETV(0);
}
void sceKernelMemcpy(Cpu& c) {  // (dst, src, size): returns dst
  Machine& m = M(c);
  const u32 dst = ARG(0), src = ARG(1), n = ARG(2);
  u8* d = m.host_ptr(dst, n ? n : 1);
  const u8* s = m.host_ptr(src, n ? n : 1);
  if (n && d && s) std::memmove(d, s, n);
  RETV(dst);
}
void sceKernelMemset(Cpu& c) {  // (dst, byte, size): returns dst
  Machine& m = M(c);
  const u32 n = ARG(2);
  if (u8* d = m.host_ptr(ARG(0), n ? n : 1); d && n) std::memset(d, static_cast<int>(ARG(1) & 0xff), n);
  RETV(ARG(0));
}
void sceDmacMemcpy(Cpu& c) {
  Machine& m = M(c);
  const u32 n = ARG(2);
  u8* d = m.host_ptr(ARG(0), n ? n : 1);
  const u8* s = m.host_ptr(ARG(1), n ? n : 1);
  if (n && d && s) std::memmove(d, s, n);
  RETV(0);
}
void sceKernelStopUnloadSelfModule(Cpu& c) { throw ThreadExit{0}; }
void sceKernelLoadExec(Cpu& c) {  // the game starts another program (the XMB, a patch): the run ends
  M(c).quitting = true;
  M(c).stop_flag = true;
  throw GameQuit{};
}

// ---- Media, utility, system parameters --------------------------------------------------------------------------------------------------
void sceGeEdramGetSize(Cpu& c) { RETV(0x00200000); }

const HleEntry kTable[] = {
    {"ThreadManForUser", "sceKernelCreateMutex", sceKernelCreateMutex},
    {"ThreadManForUser", "sceKernelDeleteMutex", sceKernelDeleteMutex},
    {"ThreadManForUser", "sceKernelLockMutex", sceKernelLockMutex},
    {"ThreadManForUser", "sceKernelLockMutexCB", sceKernelLockMutexCB},
    {"ThreadManForUser", "sceKernelTryLockMutex", sceKernelTryLockMutex},
    {"ThreadManForUser", "sceKernelUnlockMutex", sceKernelUnlockMutex},
    {"ThreadManForUser", "sceKernelCreateLwMutex", sceKernelCreateLwMutex},
    {"ThreadManForUser", "sceKernelDeleteLwMutex", sceKernelDeleteLwMutex},
    {"ThreadManForUser", "sceKernelLockLwMutex", sceKernelLockLwMutex},
    {"ThreadManForUser", "sceKernelTryLockLwMutex", sceKernelTryLockLwMutex},
    {"ThreadManForUser", "sceKernelUnlockLwMutex", sceKernelUnlockLwMutex},
    {"ThreadManForUser", "sceKernelCreateVTimer", sceKernelCreateVTimer},
    {"ThreadManForUser", "sceKernelDeleteVTimer", sceKernelDeleteVTimer},
    {"ThreadManForUser", "sceKernelStartVTimer", sceKernelStartVTimer},
    {"ThreadManForUser", "sceKernelStopVTimer", sceKernelStopVTimer},
    {"ThreadManForUser", "sceKernelGetVTimerTime", sceKernelGetVTimerTime},
    {"ThreadManForUser", "sceKernelGetVTimerTimeWide", sceKernelGetVTimerTimeWide},
    {"ThreadManForUser", "sceKernelSetVTimerTime", sceKernelSetVTimerTime},
    {"ThreadManForUser", "sceKernelGetSystemTimeWide", sceKernelGetSystemTimeWide},
    {"ThreadManForUser", "sceKernelGetThreadExitStatus", sceKernelGetThreadExitStatus},
    {"ThreadManForUser", "sceKernelDeleteCallback", sceKernelDeleteCallback},
    {"SysMemUserForUser", "sceKernelFreeMemoryBlock", sceKernelFreeMemoryBlock},
    {"SysMemUserForUser", "sceKernelSetCompiledSdkVersion600_620", zero},
    {"sceSuspendForUser", "sceKernelVolatileMemLock", sceKernelVolatileMemLock},
    {"sceSuspendForUser", "sceKernelVolatileMemUnlock", zero},
    {"Kernel_Library", "sceKernelMemcpy", sceKernelMemcpy},
    {"Kernel_Library", "sceKernelMemset", sceKernelMemset},
    {"sceDmac", "sceDmacMemcpy", sceDmacMemcpy},
    {"ModuleMgrForUser", "sceKernelStopUnloadSelfModule", sceKernelStopUnloadSelfModule},
    {"LoadExecForUser", "sceKernelLoadExec", sceKernelLoadExec},
    {"UtilsForUser", "sceKernelDcacheInvalidateRange", zero},
    {"UtilsForUser", "sceKernelSetGPO", zero},
    {"sceUtility", "sceUtilityLoadModule", zero},
    {"sceUtility", "sceUtilityUnloadModule", zero},
    {"sceImpose", "sceImposeSetLanguageMode", zero},
    {"sceCtrl", "sceCtrlSetIdleCancelThreshold", zero},
    {"sceHprm", "sceHprmIsHeadphoneExist", zero},
    {"scePower", "scePowerSetClockFrequency", zero},
    {"sceGe_user", "sceGeEdramGetSize", sceGeEdramGetSize},
    {"sceGe_user", "sceGeBreak", zero},
    {"sceGe_user", "sceGeContinue", zero},
};

}  // namespace

void hle_init_sdk() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }


// The rest of a blocked mutex lock after its wait ended with `result` (Cont::Mutex): a wait that did not end by the mutex being handed over leaves the queue.
void mutex_wait_ended(Machine& m, u32 key, bool lw, Thread* t, s32 result) {
  (void)m;
  if (result == 0) return;
  auto& mu = lw ? g_lwmutex : g_mutex;
  const auto it = mu.find(key);
  if (it == mu.end()) return;
  auto& w = it->second.waiters;
  w.erase(std::remove(w.begin(), w.end(), t), w.end());
}

// ---- Save state: mutexes and virtual timers ----------------------------------------------------------------------------------------------
void hle_sdk_sync(Machine& m, Ar& ar) {
  auto id_of = [](Thread* t) -> u32 { return t ? t->id : 0; };
  auto thread_of = [&](u32 id) -> Thread* {
    const auto it = m.threads.find(id);
    return it == m.threads.end() ? nullptr : it->second.get();
  };
  for (std::map<u32, Mutex>* table : {&g_mutex, &g_lwmutex}) {
    u32 n = static_cast<u32>(table->size());
    ar(n);
    if (ar.saving()) {
      for (auto& [key, mu] : *table) {
        u32 k = key, owner = id_of(mu.owner);
        std::vector<u32> waiters;
        for (Thread* t : mu.waiters) waiters.push_back(t->id);
        ar(k)(mu.attr)(owner)(mu.depth)(waiters);
      }
    } else {
      table->clear();
      for (u32 i = 0; i < n; ++i) {
        u32 k = 0, owner = 0;
        Mutex mu;
        std::vector<u32> waiters;
        ar(k)(mu.attr)(owner)(mu.depth)(waiters);
        mu.owner = thread_of(owner);
        for (u32 w : waiters)
          if (Thread* t = thread_of(w)) mu.waiters.push_back(t);
        (*table)[k] = std::move(mu);
      }
    }
  }
  u32 n = static_cast<u32>(g_vtimer.size());
  ar(n);
  if (ar.saving()) {
    for (auto& [id, v] : g_vtimer) {
      u32 k = id;
      ar(k)(v);
    }
  } else {
    g_vtimer.clear();
    for (u32 i = 0; i < n; ++i) {
      u32 k = 0;
      VTimer v;
      ar(k)(v);
      g_vtimer[k] = v;
    }
  }
}

}  // namespace psprt
