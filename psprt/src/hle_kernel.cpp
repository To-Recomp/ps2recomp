// SPDX-License-Identifier: GPL-3.0-or-later
// HLE of the kernel libraries: ThreadManForUser, SysMemUserForUser, ModuleMgrForUser, LoadExecForUser, UtilsForUser, Kernel_Library, InterruptManager,
// StdioForUser, sceSuspendForUser, scePower, sceUmdUser.
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

Machine& M(Cpu& c) { return c.m; }

Thread* thread_of(Machine& m, u32 id) {
  if (id == 0) return m.cur;
  const auto it = m.threads.find(id);
  return it == m.threads.end() ? nullptr : it->second.get();
}

s64 read_timeout(Machine& m, u32 ptr) {  // a pointer to a u32 in microseconds; 0 = wait forever
  if (!ptr) return -1;
  return static_cast<s64>(m.rd32g(ptr));
}

// ---- Threads ---------------------------------------------------------------------------------------------------------------------
void sceKernelCreateThread(Cpu& c) {
  Machine& m = M(c);
  const std::string name = m.cstr(ARG(0), 32);
  Thread* t = m.create_thread(name, ARG(1), static_cast<s32>(ARG(2)), ARG(3), ARG(4));
  RETV(t ? t->id : static_cast<u32>(kErrNoMem));
}
void sceKernelStartThread(Cpu& c) {
  Machine& m = M(c);
  Thread* t = thread_of(m, ARG(0));
  if (!t) { RETV(kErrUnknownThid); return; }
  if (t->state != Thread::State::Dormant) { RETV(kErrNotDormant); return; }
  std::vector<u8> arg;
  if (ARG(2) && ARG(1)) {
    if (const u8* p = m.host_ptr(ARG(2), ARG(1))) arg.assign(p, p + ARG(1));
  }
  m.start_thread(t, static_cast<u32>(arg.size()), arg.data());
  if (t->prio < m.cur->prio) m.need_resched = true;
  RETV(0);
}
void sceKernelExitThread(Cpu& c) { throw ThreadExit{static_cast<s32>(ARG(0))}; }
void sceKernelDeleteThread(Cpu& c) {
  Machine& m = M(c);
  Thread* t = thread_of(m, ARG(0));
  if (!t) { RETV(kErrUnknownThid); return; }
  if (t->state != Thread::State::Dormant) { RETV(kErrNotDormant); return; }
  if (t->host.joinable()) t->host.join();
  m.free_block(t->stack_block);
  m.threads.erase(t->id);
  RETV(0);
}
void sceKernelTerminateThread(Cpu& c) {
  Machine& m = M(c);
  Thread* t = thread_of(m, ARG(0));
  if (!t) { RETV(kErrUnknownThid); return; }
  if (t->state == Thread::State::Dormant) { RETV(kErrThreadDormant); return; }
  m.terminate(t);
  RETV(0);
}
void delay(Cpu& c, bool cb) {
  Machine& m = M(c);
  if (cb && !m.pending_callbacks.empty()) m.run_callbacks(m.cur);
  m.block(WaitKind::Delay, 0, static_cast<s64>(ARG(0)), cb, Cont::RetZero);
  RETV(0);
}
void sceKernelDelayThread(Cpu& c) { delay(c, false); }
void sceKernelDelayThreadCB(Cpu& c) { delay(c, true); }
void wait_end(Cpu& c, bool cb) {
  Machine& m = M(c);
  Thread* t = thread_of(m, ARG(0));
  if (!t) { RETV(kErrUnknownThid); return; }
  if (t->state == Thread::State::Dormant) { RETV(t->exit_status); return; }
  RETV(m.block(WaitKind::ThreadEnd, t->id, read_timeout(m, ARG(1)), cb));
}
void sceKernelWaitThreadEnd(Cpu& c) { wait_end(c, false); }
void sceKernelWaitThreadEndCB(Cpu& c) { wait_end(c, true); }
void sceKernelSuspendThread(Cpu& c) {
  Machine& m = M(c);
  Thread* t = thread_of(m, ARG(0));
  if (!t) { RETV(kErrUnknownThid); return; }
  if (t == m.cur) { RETV(kErrInvalidArg); return; }
  if (t->state == Thread::State::Ready) t->state = Thread::State::Suspended;
  else if (t->state == Thread::State::Waiting) t->state = Thread::State::WaitSuspended;
  RETV(0);
}
void sceKernelResumeThread(Cpu& c) {
  Machine& m = M(c);
  Thread* t = thread_of(m, ARG(0));
  if (!t) { RETV(kErrUnknownThid); return; }
  if (t->state == Thread::State::Suspended) { m.make_ready(t); if (t->prio < m.cur->prio) m.need_resched = true; }
  else if (t->state == Thread::State::WaitSuspended) t->state = Thread::State::Waiting;
  RETV(0);
}
void sceKernelGetThreadCurrentPriority(Cpu& c) { RETV(M(c).cur->prio); }
void sceKernelChangeCurrentThreadAttr(Cpu& c) {
  Thread* t = M(c).cur;
  t->attr = (t->attr & ~ARG(0)) | ARG(1);
  RETV(0);
}
void sceKernelGetSystemTimeLow(Cpu& c) { RETV(static_cast<u32>(M(c).now_us())); }

// ---- Semaphores ------------------------------------------------------------------------------------------------------------------
void sceKernelCreateSema(Cpu& c) {
  Machine& m = M(c);
  Semaphore s;
  s.id = m.new_uid();
  s.name = m.cstr(ARG(0), 32);
  s.attr = ARG(1);
  s.init = s.count = static_cast<s32>(ARG(2));
  s.max = static_cast<s32>(ARG(3));
  const u32 id = s.id;
  m.semas[id] = std::move(s);
  RETV(id);
}
void sceKernelDeleteSema(Cpu& c) {
  Machine& m = M(c);
  const auto it = m.semas.find(ARG(0));
  if (it == m.semas.end()) { RETV(kErrUnknownSemid); return; }
  for (Thread* t : it->second.waiters) m.wake(t, kErrWaitDelete);
  m.semas.erase(it);
  RETV(0);
}
void sema_service(Machine& m, Semaphore& s) {
  // Wake waiters in order (first come first served, or by priority when the attribute asks) while the count suffices.
  for (;;) {
    if (s.waiters.empty()) return;
    auto pick = s.waiters.begin();
    if (s.attr & 0x100)
      for (auto it = s.waiters.begin(); it != s.waiters.end(); ++it)
        if ((*it)->prio < (*pick)->prio) pick = it;
    Thread* t = *pick;
    if (s.count < static_cast<s32>(t->need)) return;
    s.count -= static_cast<s32>(t->need);
    s.waiters.erase(pick);
    m.wake(t, 0);
  }
}
void sceKernelSignalSema(Cpu& c) {
  Machine& m = M(c);
  const auto it = m.semas.find(ARG(0));
  if (it == m.semas.end()) { RETV(kErrUnknownSemid); return; }
  Semaphore& s = it->second;
  const s32 n = static_cast<s32>(ARG(1));
  if (s.count + n > s.max) { RETV(kErrSemaOvf); return; }
  s.count += n;
  sema_service(m, s);
  RETV(0);
}
void wait_sema(Cpu& c, bool cb) {
  Machine& m = M(c);
  const auto it = m.semas.find(ARG(0));
  if (it == m.semas.end()) { RETV(kErrUnknownSemid); return; }
  Semaphore& s = it->second;
  const s32 need = static_cast<s32>(ARG(1));
  if (need <= 0 || need > s.max) { RETV(kErrInvalidArg); return; }
  if (cb && !m.pending_callbacks.empty()) m.run_callbacks(m.cur);
  if (s.count >= need && s.waiters.empty()) { s.count -= need; RETV(0); return; }
  m.cur->need = static_cast<u32>(need);
  s.waiters.push_back(m.cur);
  const u32 id = s.id;
  const s32 r = m.block(WaitKind::Sema, id, read_timeout(m, ARG(2)), cb);
  if (r == kErrWaitTimeout || r == kErrWaitDelete) {
    // the sema may be gone; a timeout already removed us from the list
  }
  RETV(r);
}
void sceKernelWaitSema(Cpu& c) { wait_sema(c, false); }
void sceKernelWaitSemaCB(Cpu& c) { wait_sema(c, true); }
void sceKernelReferSemaStatus(Cpu& c) {
  Machine& m = M(c);
  const auto it = m.semas.find(ARG(0));
  if (it == m.semas.end()) { RETV(kErrUnknownSemid); return; }
  const Semaphore& s = it->second;
  u8* p = m.host_ptr(ARG(1), 56);
  if (!p) { RETV(kErrIllegalAddr); return; }
  std::memset(p + 4, 0, 52);
  const u32 size = 56;
  std::memcpy(p, &size, 4);
  std::strncpy(reinterpret_cast<char*>(p + 4), s.name.c_str(), 31);
  const u32 vals[5] = {s.attr, static_cast<u32>(s.init), static_cast<u32>(s.count), static_cast<u32>(s.max), static_cast<u32>(s.waiters.size())};
  std::memcpy(p + 36, vals, sizeof vals);
  RETV(0);
}

// ---- Event flags -----------------------------------------------------------------------------------------------------------------
bool evf_match(const EventFlag& f, u32 bits, u32 mode) {  // mode: 0x01 OR, 0x00 AND; 0x20 clear all, 0x10 clear the matched bits
  return (mode & 1) ? (f.pattern & bits) != 0 : (f.pattern & bits) == bits;
}
void evf_service(Machine& m, EventFlag& f) {
  for (auto it = f.waiters.begin(); it != f.waiters.end();) {
    Thread* t = *it;
    if (evf_match(f, t->need, t->mode)) {
      if (t->out_ptr) m.wr32g(t->out_ptr, f.pattern);
      if (t->mode & 0x20) f.pattern = 0;
      else if (t->mode & 0x10) f.pattern &= ~t->need;
      it = f.waiters.erase(it);
      m.wake(t, 0);
    } else {
      ++it;
    }
  }
}
void sceKernelCreateEventFlag(Cpu& c) {
  Machine& m = M(c);
  EventFlag f;
  f.id = m.new_uid();
  f.name = m.cstr(ARG(0), 32);
  f.attr = ARG(1);
  f.init = f.pattern = ARG(2);
  const u32 id = f.id;
  m.evfs[id] = std::move(f);
  RETV(id);
}
void sceKernelDeleteEventFlag(Cpu& c) {
  Machine& m = M(c);
  const auto it = m.evfs.find(ARG(0));
  if (it == m.evfs.end()) { RETV(kErrUnknownEvfid); return; }
  for (Thread* t : it->second.waiters) m.wake(t, kErrWaitDelete);
  m.evfs.erase(it);
  RETV(0);
}
void sceKernelSetEventFlag(Cpu& c) {
  Machine& m = M(c);
  const auto it = m.evfs.find(ARG(0));
  if (it == m.evfs.end()) { RETV(kErrUnknownEvfid); return; }
  it->second.pattern |= ARG(1);
  evf_service(m, it->second);
  RETV(0);
}
void sceKernelClearEventFlag(Cpu& c) {
  Machine& m = M(c);
  const auto it = m.evfs.find(ARG(0));
  if (it == m.evfs.end()) { RETV(kErrUnknownEvfid); return; }
  it->second.pattern &= ARG(1);
  RETV(0);
}
void wait_evf(Cpu& c, bool cb, bool poll) {
  Machine& m = M(c);
  const auto it = m.evfs.find(ARG(0));
  if (it == m.evfs.end()) { RETV(kErrUnknownEvfid); return; }
  EventFlag& f = it->second;
  const u32 bits = ARG(1), mode = ARG(2), outp = ARG(3);
  if (bits == 0) { RETV(kErrInvalidArg); return; }
  if (evf_match(f, bits, mode)) {
    if (outp) m.wr32g(outp, f.pattern);
    if (mode & 0x20) f.pattern = 0;
    else if (mode & 0x10) f.pattern &= ~bits;
    RETV(0);
    return;
  }
  if (poll) { RETV(kErrEvfCond); return; }
  if (!(f.attr & 0x200) && !f.waiters.empty()) { RETV(kErrEvfMulti); return; }
  m.cur->need = bits;
  m.cur->mode = mode;
  m.cur->out_ptr = outp;
  f.waiters.push_back(m.cur);
  RETV(m.block(WaitKind::EventFlag, f.id, read_timeout(m, ARG(4)), cb));
}
void sceKernelWaitEventFlag(Cpu& c) { wait_evf(c, false, false); }
void sceKernelWaitEventFlagCB(Cpu& c) { wait_evf(c, true, false); }
void sceKernelPollEventFlag(Cpu& c) { wait_evf(c, false, true); }

// ---- Sleep / wakeup --------------------------------------------------------------------------------------------------------------
void sceKernelSleepThread(Cpu& c) {
  Machine& m = M(c);
  if (m.cur->wakeup_count) { --m.cur->wakeup_count; RETV(0); return; }
  RETV(m.block(WaitKind::Sleep, 0, -1, false));
}
void sceKernelSleepThreadCB(Cpu& c) {
  Machine& m = M(c);
  if (!m.pending_callbacks.empty()) m.run_callbacks(m.cur);
  if (m.cur->wakeup_count) { --m.cur->wakeup_count; RETV(0); return; }
  RETV(m.block(WaitKind::Sleep, 0, -1, true));
}
void sceKernelWakeupThread(Cpu& c) {
  Machine& m = M(c);
  Thread* t = thread_of(m, ARG(0));
  if (!t) { RETV(kErrUnknownThid); return; }
  if (t->state == Thread::State::Waiting && t->wait == WaitKind::Sleep) m.wake(t, 0);
  else ++t->wakeup_count;
  RETV(0);
}
void sceKernelGetThreadId(Cpu& c) { RETV(M(c).cur->id); }
void sceKernelChangeThreadPriority(Cpu& c) {
  Machine& m = M(c);
  Thread* t = thread_of(m, ARG(0));
  if (!t) { RETV(kErrUnknownThid); return; }
  t->prio = static_cast<s32>(ARG(1));
  m.need_resched = true;
  RETV(0);
}
void sceKernelRotateThreadReadyQueue(Cpu& c) {
  Machine& m = M(c);
  m.cur->ready_seq = ++m.seq;
  m.cur->state = Thread::State::Ready;
  Thread* next = m.pick_next();
  Thread* self = m.cur;
  self->park = Park::Hle;
  self->cont = Cont::RetZero;
  m.yield_to(next ? next : m.cur);
  self->park = Park::None;
  RETV(0);
}

// ---- Callbacks -------------------------------------------------------------------------------------------------------------------
void sceKernelCreateCallback(Cpu& c) {
  Machine& m = M(c);
  Callback cb;
  cb.id = m.new_uid();
  cb.name = m.cstr(ARG(0), 32);
  cb.thread = m.cur->id;
  cb.func = ARG(1);
  cb.arg = ARG(2);
  const u32 id = cb.id;
  m.callbacks[id] = cb;
  RETV(id);
}
void sceKernelCheckCallback(Cpu& c) {
  Machine& m = M(c);
  const bool any = !m.pending_callbacks.empty();
  if (any) m.run_callbacks(m.cur);
  RETV(any ? 1 : 0);
}
void sceKernelRegisterExitCallback(Cpu& c) {
  M(c).exit_callback = ARG(0);
  RETV(0);
}
void scePowerRegisterCallback(Cpu& c) {
  Machine& m = M(c);
  // On registration the kernel notifies the callback once with the current power state (AC power, battery present).
  m.notify_callback(ARG(1), 0x00001080u);
  RETV(0);
}
void sceKernelExitGame(Cpu& c) {
  Machine& m = M(c);
  m.quitting = true;
  m.stop_flag = true;
  (void)c;
  throw GameQuit{};
}

// ---- System memory ---------------------------------------------------------------------------------------------------------------
void sceKernelAllocPartitionMemory(Cpu& c) {
  Machine& m = M(c);
  const std::string name = m.cstr(ARG(1), 32);
  const u32 type = ARG(2), size = ARG(3), arg = ARG(4);
  u32 uid = 0;
  u32 addr = 0;
  switch (type) {
    case 0: addr = m.alloc(size, 256, false, name, &uid); break;                    // PSP_SMEM_Low
    case 1: addr = m.alloc(size, 256, true, name, &uid); break;                     // PSP_SMEM_High
    case 2: addr = m.alloc(size, 4, false, name, &uid, arg); break;                 // PSP_SMEM_Addr
    case 3: addr = m.alloc(size, arg ? arg : 256, false, name, &uid); break;        // PSP_SMEM_LowAligned
    default: addr = m.alloc(size, arg ? arg : 256, true, name, &uid); break;        // PSP_SMEM_HighAligned
  }
  if (!addr) {
    std::fprintf(stderr, "psprt: sceKernelAllocPartitionMemory(%s, %u bytes) failed\n", name.c_str(), size);
    RETV(kErrNoMem);
    return;
  }
  RETV(uid);
}
void sceKernelFreePartitionMemory(Cpu& c) {
  M(c).free_block(ARG(0));
  RETV(0);
}
void sceKernelGetBlockHeadAddr(Cpu& c) {
  const auto it = M(c).blocks.find(ARG(0));
  RETV(it == M(c).blocks.end() ? 0u : it->second.addr);
}
void zero(Cpu& c) { RETV(0); }
void sceKernelPrintf(Cpu& c) {
  std::fprintf(stderr, "[game] %s\n", M(c).cstr(ARG(0), 256).c_str());
  RETV(0);
}

// ---- Modules ---------------------------------------------------------------------------------------------------------------------
void sceKernelLoadModule(Cpu& c) {
  Machine& m = M(c);
  const std::string path = m.cstr(ARG(0), 256);
  // The media libraries (AUDIOCODEC, LIBATRAC3PLUS, MPEG, SC_SASCORE, VIDEOCODEC ...) are the HLE's own: loading one succeeds without a file.
  const u32 id = m.module_next++;
  m.modules[id] = path;
  RETV(id);
}
void sceKernelStartModule(Cpu& c) {
  Machine& m = M(c);
  if (ARG(3)) m.wr32g(ARG(3), 0);
  RETV(ARG(0));
}
void sceKernelStopModule(Cpu& c) {
  Machine& m = M(c);
  if (ARG(3)) m.wr32g(ARG(3), 0);
  RETV(0);
}
void sceKernelUnloadModule(Cpu& c) {
  M(c).modules.erase(ARG(0));
  RETV(0);
}
void sceKernelGetModuleId(Cpu& c) { RETV(M(c).main_module_id); }
void sceKernelSelfStopUnloadModule(Cpu& c) { throw ThreadExit{0}; }

// ---- Utils -----------------------------------------------------------------------------------------------------------------------
void sceKernelLibcGettimeofday(Cpu& c) {
  Machine& m = M(c);
  if (ARG(0)) {
    const u64 us = 1'700'000'000ull * 1'000'000ull + m.now_us();
    m.wr32g(ARG(0), static_cast<u32>(us / 1'000'000));
    m.wr32g(ARG(0) + 4, static_cast<u32>(us % 1'000'000));
  }
  if (ARG(1)) { m.wr32g(ARG(1), 0); m.wr32g(ARG(1) + 4, 0); }
  RETV(0);
}
void sceKernelLibcTime(Cpu& c) {
  const u32 t = static_cast<u32>(1'700'000'000ull + M(c).now_us() / 1'000'000);
  if (ARG(0)) M(c).wr32g(ARG(0), t);
  RETV(t);
}
void sceKernelLibcClock(Cpu& c) { RETV(static_cast<u32>(M(c).now_us())); }

// ---- Interrupts ------------------------------------------------------------------------------------------------------------------
void sceKernelCpuSuspendIntr(Cpu& c) {
  Machine& m = M(c);
  const u32 old = m.intr_disabled ? 0 : 1;
  m.intr_disabled = true;
  RETV(old);
}
void sceKernelCpuResumeIntr(Cpu& c) {
  Machine& m = M(c);
  m.intr_disabled = ARG(0) == 0;
  if (!m.intr_disabled && m.need_resched) m.preempt_check();
}
void sceKernelRegisterSubIntrHandler(Cpu& c) {
  Machine& m = M(c);
  SubIntr s;
  s.handler = ARG(2);
  s.arg = ARG(3);
  m.sub_intr[{ARG(0), ARG(1)}] = s;
  RETV(0);
}
void sceKernelReleaseSubIntrHandler(Cpu& c) {
  M(c).sub_intr.erase({ARG(0), ARG(1)});
  RETV(0);
}
void sceKernelEnableSubIntr(Cpu& c) {
  const auto it = M(c).sub_intr.find({ARG(0), ARG(1)});
  if (it != M(c).sub_intr.end()) it->second.enabled = true;
  RETV(0);
}

// ---- stdio -----------------------------------------------------------------------------------------------------------------------
void sceKernelStdin(Cpu& c) { RETV(0); }
void sceKernelStdout(Cpu& c) { RETV(1); }
void sceKernelStderr(Cpu& c) { RETV(2); }

// ---- UMD -------------------------------------------------------------------------------------------------------------------------
void sceUmdGetDriveStat(Cpu& c) { RETV(0x32); }  // present, initialised, ready
void sceUmdWaitDriveStat(Cpu& c) { RETV(0); }  // the wait for the requested status succeeds at once (callers loop until it returns 0)
void sceUmdActivate(Cpu& c) { RETV(0); }

const HleEntry kTable[] = {
    {"ThreadManForUser", "sceKernelCreateThread", sceKernelCreateThread},
    {"ThreadManForUser", "sceKernelStartThread", sceKernelStartThread},
    {"ThreadManForUser", "sceKernelExitThread", sceKernelExitThread},
    {"ThreadManForUser", "sceKernelDeleteThread", sceKernelDeleteThread},
    {"ThreadManForUser", "sceKernelTerminateThread", sceKernelTerminateThread},
    {"ThreadManForUser", "sceKernelDelayThread", sceKernelDelayThread},
    {"ThreadManForUser", "sceKernelDelayThreadCB", sceKernelDelayThreadCB},
    {"ThreadManForUser", "sceKernelWaitThreadEnd", sceKernelWaitThreadEnd},
    {"ThreadManForUser", "sceKernelWaitThreadEndCB", sceKernelWaitThreadEndCB},
    {"ThreadManForUser", "sceKernelSuspendThread", sceKernelSuspendThread},
    {"ThreadManForUser", "sceKernelResumeThread", sceKernelResumeThread},
    {"ThreadManForUser", "sceKernelGetThreadCurrentPriority", sceKernelGetThreadCurrentPriority},
    {"ThreadManForUser", "sceKernelChangeCurrentThreadAttr", sceKernelChangeCurrentThreadAttr},
    {"ThreadManForUser", "sceKernelGetSystemTimeLow", sceKernelGetSystemTimeLow},
    {"ThreadManForUser", "sceKernelCreateSema", sceKernelCreateSema},
    {"ThreadManForUser", "sceKernelDeleteSema", sceKernelDeleteSema},
    {"ThreadManForUser", "sceKernelSignalSema", sceKernelSignalSema},
    {"ThreadManForUser", "sceKernelWaitSema", sceKernelWaitSema},
    {"ThreadManForUser", "sceKernelWaitSemaCB", sceKernelWaitSemaCB},
    {"ThreadManForUser", "sceKernelReferSemaStatus", sceKernelReferSemaStatus},
    {"ThreadManForUser", "sceKernelCreateEventFlag", sceKernelCreateEventFlag},
    {"ThreadManForUser", "sceKernelDeleteEventFlag", sceKernelDeleteEventFlag},
    {"ThreadManForUser", "sceKernelSetEventFlag", sceKernelSetEventFlag},
    {"ThreadManForUser", "sceKernelClearEventFlag", sceKernelClearEventFlag},
    {"ThreadManForUser", "sceKernelWaitEventFlag", sceKernelWaitEventFlag},
    {"ThreadManForUser", "sceKernelWaitEventFlagCB", sceKernelWaitEventFlagCB},
    {"ThreadManForUser", "sceKernelPollEventFlag", sceKernelPollEventFlag},
    {"ThreadManForUser", "sceKernelSleepThread", sceKernelSleepThread},
    {"ThreadManForUser", "sceKernelSleepThreadCB", sceKernelSleepThreadCB},
    {"ThreadManForUser", "sceKernelWakeupThread", sceKernelWakeupThread},
    {"ThreadManForUser", "sceKernelGetThreadId", sceKernelGetThreadId},
    {"ThreadManForUser", "sceKernelChangeThreadPriority", sceKernelChangeThreadPriority},
    {"ThreadManForUser", "sceKernelRotateThreadReadyQueue", sceKernelRotateThreadReadyQueue},
    {"ThreadManForUser", "sceKernelCreateCallback", sceKernelCreateCallback},
    {"ThreadManForUser", "sceKernelCheckCallback", sceKernelCheckCallback},
    {"LoadExecForUser", "sceKernelExitGame", sceKernelExitGame},
    {"LoadExecForUser", "sceKernelRegisterExitCallback", sceKernelRegisterExitCallback},
    {"scePower", "scePowerRegisterCallback", scePowerRegisterCallback},
    {"SysMemUserForUser", "sceKernelAllocPartitionMemory", sceKernelAllocPartitionMemory},
    {"SysMemUserForUser", "sceKernelFreePartitionMemory", sceKernelFreePartitionMemory},
    {"SysMemUserForUser", "sceKernelGetBlockHeadAddr", sceKernelGetBlockHeadAddr},
    {"SysMemUserForUser", "sceKernelSetCompiledSdkVersion", zero},
    {"SysMemUserForUser", "sceKernelSetCompilerVersion", zero},
    {"SysMemUserForUser", "sceKernelPrintf", sceKernelPrintf},
    {"ModuleMgrForUser", "sceKernelLoadModule", sceKernelLoadModule},
    {"ModuleMgrForUser", "sceKernelStartModule", sceKernelStartModule},
    {"ModuleMgrForUser", "sceKernelStopModule", sceKernelStopModule},
    {"ModuleMgrForUser", "sceKernelUnloadModule", sceKernelUnloadModule},
    {"ModuleMgrForUser", "sceKernelGetModuleId", sceKernelGetModuleId},
    {"ModuleMgrForUser", "sceKernelGetModuleIdByAddress", sceKernelGetModuleId},
    {"ModuleMgrForUser", "sceKernelSelfStopUnloadModule", sceKernelSelfStopUnloadModule},
    {"UtilsForUser", "sceKernelLibcGettimeofday", sceKernelLibcGettimeofday},
    {"UtilsForUser", "sceKernelLibcTime", sceKernelLibcTime},
    {"UtilsForUser", "sceKernelLibcClock", sceKernelLibcClock},
    {"UtilsForUser", "sceKernelDcacheWritebackAll", zero},
    {"UtilsForUser", "sceKernelDcacheWritebackInvalidateRange", zero},
    {"UtilsForUser", "sceKernelDcacheWritebackRange", zero},
    {"sceSuspendForUser", "sceKernelPowerTick", zero},
    {"sceSuspendForUser", "sceKernelPowerLock", zero},
    {"sceSuspendForUser", "sceKernelPowerUnlock", zero},
    {"Kernel_Library", "sceKernelCpuSuspendIntr", sceKernelCpuSuspendIntr},
    {"Kernel_Library", "sceKernelCpuResumeIntr", sceKernelCpuResumeIntr},
    {"InterruptManager", "sceKernelRegisterSubIntrHandler", sceKernelRegisterSubIntrHandler},
    {"InterruptManager", "sceKernelReleaseSubIntrHandler", sceKernelReleaseSubIntrHandler},
    {"InterruptManager", "sceKernelEnableSubIntr", sceKernelEnableSubIntr},
    {"StdioForUser", "sceKernelStdin", sceKernelStdin},
    {"StdioForUser", "sceKernelStdout", sceKernelStdout},
    {"StdioForUser", "sceKernelStderr", sceKernelStderr},
    {"sceUmdUser", "sceUmdGetDriveStat", sceUmdGetDriveStat},
    {"sceUmdUser", "sceUmdWaitDriveStat", sceUmdWaitDriveStat},
    {"sceUmdUser", "sceUmdWaitDriveStatCB", sceUmdWaitDriveStat},
    {"sceUmdUser", "sceUmdWaitDriveStatWithTimer", sceUmdWaitDriveStat},
    {"sceUmdUser", "sceUmdCancelWaitDriveStat", zero},
    {"sceUmdUser", "sceUmdActivate", sceUmdActivate},
    {"sceUmdUser", "sceUmdDeactivate", zero},
};
}  // namespace

void hle_init_kernel() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }

}  // namespace psprt
