// SPDX-License-Identifier: GPL-3.0-or-later
// PSPRT_PROFILE=1: per-stage timing (see profile.hpp).
#include "psprt/profile.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>

namespace psprt::prof {

bool g_on = false;

namespace {

u64 now_ns() { return static_cast<u64>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()); }

struct Acc {
  u64 calls = 0, ns = 0;
};

struct State {
  Ctx boot;
  Ctx* cur = &boot;
  u64 last = 0, started = 0, last_frame = 0, switches = 0;
  std::vector<Acc> acc = std::vector<Acc>(kStageCount);  // fixed stages, then the imported functions
  std::vector<std::string> hle_names;
  FrameAcc frames;
  std::mutex ext_mu;
  std::map<std::string, Acc> external;
};

State& st() {
  static State s;
  return s;
}

struct Init {
  Init() { g_on = std::getenv("PSPRT_PROFILE") != nullptr; }
} g_init;

}  // namespace

void FrameAcc::add(u64 ns) {
  const int b = static_cast<int>(std::min<u64>(static_cast<u64>(kBuckets - 1), static_cast<u64>(static_cast<double>(ns) / (kBucketMs * 1e6))));
  ++hist[b];
  ++frames;
  sum_ns += ns;
  max_ns = std::max(max_ns, ns);
  if (ns > 16683000ull) ++over_16ms;
  if (ns > 33366000ull) ++over_33ms;
}

void start() {
  if (!g_on) return;
  State& s = st();
  s.last = s.started = s.last_frame = now_ns();
}

void enter(int id) {
  State& s = st();
  const u64 t = now_ns();
  Ctx& c = *s.cur;
  s.acc[c.n ? c.stack[c.n - 1] : kGuest].ns += t - s.last;
  s.last = t;
  if (c.n < 64) c.stack[c.n++] = id;
  ++s.acc[id].calls;
}

void leave() {
  State& s = st();
  const u64 t = now_ns();
  Ctx& c = *s.cur;
  if (c.n == 0) return;
  s.acc[c.stack[--c.n]].ns += t - s.last;
  s.last = t;
}

void switch_to(Ctx* to) {
  State& s = st();
  const u64 t = now_ns();
  Ctx& c = *s.cur;
  s.acc[c.n ? c.stack[c.n - 1] : kGuest].ns += t - s.last;
  s.last = t;
  s.cur = to ? to : &s.boot;
  ++s.switches;
}

void frame_done() {
  State& s = st();
  const u64 t = now_ns();
  s.frames.add(t - s.last_frame);
  s.last_frame = t;
}

void add_external(const char* name, u64 ns) {
  State& s = st();
  std::lock_guard<std::mutex> lk(s.ext_mu);
  Acc& a = s.external[name];
  ++a.calls;
  a.ns += ns;
}

int register_hle(const std::string& name) {
  State& s = st();
  s.hle_names.push_back(name);
  s.acc.emplace_back();
  return static_cast<int>(s.acc.size()) - 1;
}

FrameStats frame_stats_from(const FrameAcc& a) {
  FrameStats f;
  f.frames = a.frames;
  if (!a.frames) return f;
  f.mean_ms = static_cast<double>(a.sum_ns) / static_cast<double>(a.frames) / 1e6;
  f.max_ms = static_cast<double>(a.max_ns) / 1e6;
  f.over_16ms = a.over_16ms;
  f.over_33ms = a.over_33ms;
  auto pct = [&](double p) {
    const u64 want = static_cast<u64>(static_cast<double>(a.frames) * p + 0.999999);
    u64 seen = 0;
    for (int b = 0; b < kBuckets; ++b) {
      seen += a.hist[b];
      if (seen >= std::max<u64>(want, 1)) return std::min(static_cast<double>(b + 1) * kBucketMs, f.max_ms);
    }
    return f.max_ms;
  };
  f.p50_ms = pct(0.50);
  f.p95_ms = pct(0.95);
  f.p99_ms = pct(0.99);
  return f;
}

Report snapshot() {
  State& s = st();
  Report r;
  const u64 t = now_ns();
  Ctx& c = *s.cur;
  s.acc[c.n ? c.stack[c.n - 1] : kGuest].ns += t - s.last;  // the open stage up to now
  s.last = t;
  r.wall_ns = t - s.started;
  r.switches = s.switches;
  for (int i = 0; i < kStageCount; ++i) r.stages.push_back({kStageNames[i], s.acc[i].calls, s.acc[i].ns});
  {
    std::lock_guard<std::mutex> lk(s.ext_mu);
    for (const auto& [name, a] : s.external) r.stages.push_back({name, a.calls, a.ns});
  }
  for (std::size_t i = 0; i < s.hle_names.size(); ++i) r.hle.push_back({s.hle_names[i], s.acc[kStageCount + i].calls, s.acc[kStageCount + i].ns});
  r.frame = frame_stats_from(s.frames);
  return r;
}

std::string format_report(const Report& r, std::size_t top_hle) {
  std::string out;
  char line[256];
  const double wall_ms = static_cast<double>(r.wall_ns) / 1e6;
  const double frames = static_cast<double>(std::max<u64>(r.frame.frames, 1));
  // The imported functions' own time is one row of the table (guest code does not include it); the busiest of them are listed below.
  u64 hle_ns = 0;
  for (const Row& h : r.hle) hle_ns += h.ns;
  std::snprintf(line, sizeof line, "psprt profile: %.1f ms wall, %llu frames, %.2f frames per second\n", wall_ms, static_cast<unsigned long long>(r.frame.frames),
                wall_ms > 0 ? static_cast<double>(r.frame.frames) * 1000.0 / wall_ms : 0.0);
  out += line;
  std::snprintf(line, sizeof line, "  %-24s %10s %12s %10s %7s\n", "stage", "calls", "total ms", "ms/frame", "share");
  out += line;
  auto row = [&](const std::string& name, u64 calls, u64 ns) {
    const double ms = static_cast<double>(ns) / 1e6;
    std::snprintf(line, sizeof line, "  %-24s %10llu %12.1f %10.3f %6.1f%%\n", name.c_str(), static_cast<unsigned long long>(calls), ms, ms / frames,
                  wall_ms > 0 ? ms * 100.0 / wall_ms : 0.0);
    out += line;
  };
  for (std::size_t i = 0; i < r.stages.size(); ++i) {
    const Row& s = r.stages[i];
    if (i == 0) {
      row("guest code", s.calls, s.ns);
      row("hle (own time)", 0, hle_ns);
    } else {
      row(s.name, s.calls, s.ns);
    }
  }
  std::vector<Row> hle = r.hle;
  std::sort(hle.begin(), hle.end(), [](const Row& a, const Row& b) { return a.ns > b.ns; });
  if (hle.size() > top_hle) hle.resize(top_hle);
  if (!hle.empty() && hle.front().ns) {
    out += "  busiest imported functions (own time):\n";
    for (const Row& h : hle) {
      if (!h.ns) break;
      std::snprintf(line, sizeof line, "    %-38s %10llu calls %10.1f ms %8.3f ms/frame\n", h.name.c_str(), static_cast<unsigned long long>(h.calls),
                    static_cast<double>(h.ns) / 1e6, static_cast<double>(h.ns) / 1e6 / frames);
      out += line;
    }
  }
  std::snprintf(line, sizeof line, "  host thread switches: %llu (%.1f per frame)\n", static_cast<unsigned long long>(r.switches), static_cast<double>(r.switches) / frames);
  out += line;
  std::snprintf(line, sizeof line, "  wall ms per frame: mean %.2f, p50 %.1f, p95 %.1f, p99 %.1f, max %.2f; over 16.7 ms: %llu, over 33.4 ms: %llu\n", r.frame.mean_ms,
                r.frame.p50_ms, r.frame.p95_ms, r.frame.p99_ms, r.frame.max_ms, static_cast<unsigned long long>(r.frame.over_16ms),
                static_cast<unsigned long long>(r.frame.over_33ms));
  out += line;
  return out;
}

void print_report() {
  if (!g_on) return;
  const std::string s = format_report(snapshot());
  std::fputs(s.c_str(), stderr);
}

}  // namespace psprt::prof
