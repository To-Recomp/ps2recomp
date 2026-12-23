// SPDX-License-Identifier: GPL-3.0-or-later
// CPU seconds the process's threads have used, by thread name (see thread_name.hpp): on a machine that is shared with other jobs the wall
// clock says little about the machine's own cost, but the CPU time of the EE thread and of the GS threads, per second of guest time, says
// which of them could keep up with real time. Linux reads /proc; elsewhere the sample is empty.
#pragma once

#include <cstdio>
#include <map>
#include <string>

#if defined(__linux__)
#include <dirent.h>
#include <unistd.h>
#endif

namespace ps2rt {

// Reads one /proc/PID/task/TID/stat line: "tid (name) state ppid ... utime stime ..." (fields 14 and 15, in clock ticks). The name may
// contain spaces and parentheses, so the fields are counted from the last ')'. Returns false for a line that is not of that form.
inline bool parse_task_stat(const std::string& text, std::string* name, double* cpu_ticks) {
  const std::size_t open = text.find('(');
  const std::size_t close = text.rfind(')');
  if (open == std::string::npos || close == std::string::npos || close < open) return false;
  *name = text.substr(open + 1, close - open - 1);
  // after ")": state(3) ppid(4) pgrp(5) session(6) tty(7) tpgid(8) flags(9) minflt(10) cminflt(11) majflt(12) cmajflt(13) utime(14) stime(15)
  const char* p = text.c_str() + close + 1;
  unsigned long long field = 0, ut = 0, st = 0;
  char state = 0;
  int n = 0;
  if (std::sscanf(p, " %c%n", &state, &n) != 1) return false;
  p += n;
  for (field = 4; field <= 13; ++field) {
    unsigned long long skip = 0;
    if (std::sscanf(p, " %llu%n", &skip, &n) != 1) return false;
    p += n;
  }
  if (std::sscanf(p, " %llu %llu", &ut, &st) != 2) return false;
  *cpu_ticks = static_cast<double>(ut + st);
  return true;
}

// CPU seconds of the threads alive now, summed by name. Threads that have ended are not in it.
inline std::map<std::string, double> sample_thread_cpu() {
  std::map<std::string, double> out;
#if defined(__linux__)
  const double hz = static_cast<double>(sysconf(_SC_CLK_TCK));
  if (DIR* d = opendir("/proc/self/task")) {
    while (const dirent* e = readdir(d)) {
      if (e->d_name[0] == '.') continue;
      const std::string path = std::string("/proc/self/task/") + e->d_name + "/stat";
      if (std::FILE* f = std::fopen(path.c_str(), "r")) {
        char buf[1024];
        const std::size_t n = std::fread(buf, 1, sizeof buf - 1, f);
        std::fclose(f);
        buf[n] = 0;
        std::string name;
        double ticks = 0;
        if (parse_task_stat(buf, &name, &ticks)) out[name] += ticks / hz;
      }
    }
    closedir(d);
  }
#endif
  return out;
}

// "ps2-ee 0.61, ps2-gs 0.30, ..." for the names in `now`: the CPU seconds used since `before` (threads that are new count in full), divided
// by `per` (the guest seconds that passed: CPU seconds per second of guest time; a value above 1 is a thread that cannot keep up).
inline std::string format_thread_cpu(const std::map<std::string, double>& now, const std::map<std::string, double>& before, double per) {
  std::string out;
  if (per <= 0) return "no thread data";
  for (const auto& kv : now) {
    const auto it = before.find(kv.first);
    const double d = (kv.second - (it == before.end() ? 0.0 : it->second)) / per;
    if (d < 0.005) continue;
    char b[96];
    std::snprintf(b, sizeof b, "%s%s %.2f", out.empty() ? "" : ", ", kv.first.c_str(), d);
    out += b;
  }
  return out.empty() ? "no thread data" : out;
}

}  // namespace ps2rt
