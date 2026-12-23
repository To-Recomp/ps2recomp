// SPDX-License-Identifier: GPL-3.0-or-later
// Names the calling host thread so that profilers and scripts/ps2-thread-cpu.py can tell the machine's threads apart (EE, GS worker, GS
// row pool). Linux only (the name is at most 15 characters); a no-op elsewhere.
#pragma once

#if defined(__linux__)
#include <pthread.h>
#endif

namespace ps2rt {

inline void name_this_thread(const char* name) {
#if defined(__linux__)
  pthread_setname_np(pthread_self(), name);
#else
  (void)name;
#endif
}

}  // namespace ps2rt
