// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// PSPRT_PROFILE=1: a per-stage timing report printed to stderr when the run ends.
//
// Time is charged to the innermost open stage of the guest thread that runs (a stage's own time, not that of the stages nested in it), so the rows add
// up to the wall time of the run. Everything not inside a stage is "guest code": generated code (or the interpreter), the scheduler and the HLE
// functions that have no stage of their own. Each guest thread has its own stack of open stages; the baton hand-over (Machine::yield_to) switches
// stacks, so a thread that waits is not charged for the time the others run. Per imported function the dispatcher opens a stage named after it.
//
// Switched off (the default) a Scope costs one test of a global flag.
#include <cstdint>
#include <string>
#include <vector>

#include "psprt/types.hpp"

namespace psprt::prof {

enum Stage : int {
  kGuest = 0,   // generated code / interpreter / scheduler: everything outside the stages below
  kGeList,      // display-list interpretation (state commands, matrices, CLUT load, block transfer)
  kGeVertex,    // vertex fetch and decode, transform, lighting
  kGeTriangle,  // triangle rasteriser, per-pixel pipeline included
  kGeSprite,    // rectangle (sprite) rasteriser
  kGeOther,     // lines, points
  kAtrac,       // ATRAC3/ATRAC3+ decoding (sceAtrac, the audio of sceMpeg)
  kVideo,       // H.264 decoding (sceMpeg)
  kSas,         // SAS voices and mixing
  kAudio,       // sceAudio buffers: copy, mixer, wav
  kCapture,     // frame buffer to RGBA, picture hash, screenshots
  kPresent,     // hand-over of the picture to the window (copy), device pacing bookkeeping
  kIdle,        // the player waiting for the sound device (window runs); never charged in headless runs
  kStageCount
};

inline constexpr const char* kStageNames[kStageCount] = {"guest code",   "ge list",       "ge vertex",    "ge triangle", "ge sprite",
                                                         "ge line/point", "atrac decode",  "video decode", "sas",         "audio out",
                                                         "frame capture", "present",       "paced wait"};

extern bool g_on;

struct Ctx {  // the open stages of one guest thread
  int stack[64];
  int n = 0;
};

// Starts the clock; the run's wall time is measured from here.
void start();
void enter(int id);
void leave();
// The baton goes to `to` (nullptr: the boot context).
void switch_to(Ctx* to);
void frame_done();
// Time spent by another host thread (the window thread): added to a row of its own, not to the stage stack.
void add_external(const char* name, u64 ns);
// An HLE function's stage: ids from the dispatcher; `name` is printed.
int register_hle(const std::string& name);

struct Scope {
  explicit Scope(int id) : on_(g_on) {
    if (on_) enter(id);
  }
  ~Scope() {
    if (on_) leave();
  }
  Scope(const Scope&) = delete;
  Scope& operator=(const Scope&) = delete;

 private:
  bool on_;
};

// ---- Report ----------------------------------------------------------------------------------------------------------------------------
struct Row {
  std::string name;
  u64 calls = 0, ns = 0;
};
struct FrameStats {
  u64 frames = 0;
  double mean_ms = 0, p50_ms = 0, p95_ms = 0, p99_ms = 0, max_ms = 0;
  u64 over_16ms = 0, over_33ms = 0;  // frames that took longer than 1/60 s and than 1/30 s of wall time
};
// A frame that took long to compute (the wall time of the frame less the time the player waited for the sound device): which stage, and which imported
// function, took the time.
struct SlowFrame {
  u64 frame = 0, compute_ns = 0, top_hle_ns = 0;
  std::string top_hle;
  u64 stage_ns[kStageCount] = {};
};
struct Report {
  std::vector<SlowFrame> slowest;  // the worst frames of the run, worst first
  u64 wall_ns = 0, switches = 0;
  std::vector<Row> stages;  // fixed stages and external rows
  std::vector<Row> hle;     // imported functions, any order
  FrameStats frame;
};
// The text printed at the end of a run: one row per stage (calls, total ms, ms per frame, share of the wall time), the busiest imported functions,
// the host thread switches and the distribution of the wall time per frame.
std::string format_report(const Report& r, std::size_t top_hle = 12);
Report snapshot();
// Prints the report to stderr when profiling is on.
void print_report();

// Wall time per video frame: counts per bucket of kBucketMs (the last bucket is open), plus exact sums for the mean, the maximum and the slow frames.
constexpr double kBucketMs = 0.5;
constexpr int kBuckets = 256;
struct FrameAcc {
  u64 hist[kBuckets] = {};
  u64 frames = 0, sum_ns = 0, max_ns = 0, over_16ms = 0, over_33ms = 0;
  void add(u64 ns);
};
// Percentiles are the upper edge of the bucket that holds them.
FrameStats frame_stats_from(const FrameAcc& a);

}  // namespace psprt::prof
