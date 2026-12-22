// SPDX-License-Identifier: GPL-3.0-or-later
// Small imports the other HLE files do not cover (found by running Tales of Eternia): UMD medium check, polling a semaphore, the system
// parameters, battery icon, horizontal counter, cache maintenance, terminate-and-delete.
#include <chrono>

#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

Machine& M(Cpu& c) { return c.m; }

void one(Cpu& c) { RETV(1); }
void zero(Cpu& c) { RETV(0); }

void sceKernelPollSema(Cpu& c) {
  Machine& m = M(c);
  const auto it = m.semas.find(ARG(0));
  if (it == m.semas.end()) { RETV(kErrUnknownSemid); return; }
  Semaphore& s = it->second;
  const s32 need = static_cast<s32>(ARG(1));
  if (s.count >= need) {
    s.count -= need;
    RETV(0);
  } else {
    RETV(kErrSemaZero);
  }
}

// PSP_SYSTEMPARAM_ID_INT_LANGUAGE 8 (English = 1), BUTTON_PREFERENCE 9 (0 circle confirms, 1 cross: the European firmware default).
void sceUtilityGetSystemParamInt(Cpu& c) {
  const u32 id = ARG(0);
  u32 v = 0;
  if (id == 8) v = 1;
  if (id == 9) v = 1;
  if (ARG(1)) M(c).wr32g(ARG(1), v);
  RETV(0);
}

void sceDisplayGetCurrentHcount(Cpu& c) { RETV(static_cast<u32>(M(c).clock / (M(c).opt.clock_per_us * 63) % 100000)); }

void sceKernelTerminateDeleteThread(Cpu& c) {
  Machine& m = M(c);
  const auto it = m.threads.find(ARG(0));
  if (it == m.threads.end()) { RETV(kErrUnknownThid); return; }
  Thread* t = it->second.get();
  if (t != m.cur && t->state != Thread::State::Dormant) m.terminate(t);
  if (t != m.cur) {
    if (t->host.joinable()) t->host.join();
    m.free_block(t->stack_block);
    m.threads.erase(it);
  }
  RETV(0);
}

const HleEntry kTable[] = {
    {"sceUmdUser", "sceUmdCheckMedium", one},
    {"ThreadManForUser", "sceKernelPollSema", sceKernelPollSema},
    {"sceUtility", "sceUtilityGetSystemParamInt", sceUtilityGetSystemParamInt},
    {"sceImpose", "sceImposeGetBatteryIconStatus", zero},
    {"sceDisplay", "sceDisplayGetCurrentHcount", sceDisplayGetCurrentHcount},
    {"UtilsForUser", "sceKernelDcacheWritebackInvalidateAll", zero},
    {"ThreadManForUser", "sceKernelTerminateDeleteThread", sceKernelTerminateDeleteThread},
};

}  // namespace

void hle_init_extra() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }

}  // namespace psprt
