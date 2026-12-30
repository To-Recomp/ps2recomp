// SPDX-License-Identifier: GPL-3.0-or-later
#include "sdl_frontend.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <thread>
#if defined(__SSE2__) || defined(_M_X64)
#include <emmintrin.h>
#endif

#include "psprt/machine.hpp"
#include "psprt/pcm_queue.hpp"
#include "psprt/resolution_governor.hpp"
#include "shell.hpp"

namespace psprt {

namespace {
// The PSP button bit of each action (settings.toml's positional names): south is cross, east circle, west square, north triangle. The PSP has no L2, R2.
constexpr u32 kBit[ps2rt::sdl3::kActionCount] = {
    /*up*/ 0x10, /*down*/ 0x40, /*left*/ 0x80, /*right*/ 0x20, /*south*/ 0x4000, /*east*/ 0x2000, /*west*/ 0x8000, /*north*/ 0x1000, /*l1*/ 0x100, /*r1*/ 0x200,
    /*l2*/ 0, /*r2*/ 0, /*start*/ 0x8, /*select*/ 0x1,
};
}  // namespace

struct SdlFrontend::Impl {
  std::unique_ptr<ps2rt::sdl3::Shell> shell;
  bool audio = false;
  std::mutex mu;  // the picture only: the sound device callback never takes it
  std::vector<u32> frame;
  int fw = 480, fh = 272;
  std::function<bool()> job_pending;
  bool fresh = false;
  PcmQueue queue;
  AudioPacer pacer;
  u64 seen_underruns = 0;
  s32 fast_l = 0, fast_r = 0;  // fast-forward: the frames of the group being averaged
  int fast_n = 0;
  // Device callback timing (written by the callback, read at exit and by the pacer).
  std::atomic<u64> last_callback_ns{0}, callbacks{0}, max_gap_ns{0}, late_callbacks{0};
  u64 callback_period_ns = 0;
  // Wall-clock pacing while the device is not consuming (before the first prebuffer, device stalled or absent).
  std::chrono::steady_clock::time_point next_frame{};
  u64 paced_frames = 0, wall_frames = 0;
  u32 min_fill = ~0u;
  u64 fill_sum = 0, fill_samples = 0;
  u64 last_pace_exit_ns = 0, max_compute_ns = 0, slow_frames = 0, very_slow_frames = 0;  // game thread: time from one pace() to the next, minus the wait
  u64 max_present_ns = 0, slow_presents = 0;  // window thread: how long the display server kept it
  // Which video frames (counted from the start) saw a sound underrun, and the first ones that took longer than a video frame to run.
  ResolutionGovernor governor;
  int res_cap = 4;  // what the governor allows: the resolution drawn is the lower of this and the setting
  std::vector<u64> underrun_frames, slow_frame_list;
  std::vector<u64> slow_per_1000;  // how many frames of each block of 1000 video frames ran longer than a video frame
};

constexpr int kDeviceSamples = 1024;  // frames per device callback (23 ms)

static u64 now_ns() { return static_cast<u64>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()); }

SdlFrontend::SdlFrontend(std::string title, int scale, bool fullscreen, bool allow_restart, bool can_states) : impl_(new Impl) {
  Impl& s = *impl_;
  ps2rt::sdl3::ShellOptions o;
  o.title = std::move(title);
  o.width = 480;
  o.height = 272;
  o.aspect = 480.0 / 272.0;
  o.cli_scale = scale;
  o.cli_fullscreen = fullscreen;
  o.allow_restart = allow_restart;
  o.can_speed = true;
  o.can_pause = true;
  o.can_resolution = true;
  o.can_states = can_states;
  s.frame.assign(480 * 272, 0xff000000u);
  Impl* im = impl_.get();
  s.shell = std::make_unique<ps2rt::sdl3::Shell>(o, [im](std::int16_t* out, std::uint32_t frames) {
    Impl& s = *im;
    const u64 t = now_ns(), last = s.last_callback_ns.exchange(t, std::memory_order_relaxed);
    if (last) {
      const u64 gap = t - last;
      if (gap > s.max_gap_ns.load(std::memory_order_relaxed)) s.max_gap_ns.store(gap, std::memory_order_relaxed);
      if (s.callback_period_ns && gap > s.callback_period_ns * 3 / 2) s.late_callbacks.fetch_add(1, std::memory_order_relaxed);
    }
    s.callbacks.fetch_add(1, std::memory_order_relaxed);
    if (s.shell->paused()) {  // the game stands still: silence, and what is queued waits for it (it would be counted as dropouts otherwise)
      std::memset(out, 0, frames * 4u);
      return;
    }
    s.queue.pull(reinterpret_cast<s16*>(out), frames);
  });
  s.audio = s.shell->audio_open();
  if (s.audio) {
    s.callback_period_ns = static_cast<u64>(kDeviceSamples) * 1000000000ull / 44100;
    s.queue.set_prebuffer(s.pacer.target());
    s.queue.set_slowdown(std::getenv("PSPRT_NO_SOUND_SLOWDOWN") == nullptr);  // a host below real time gets slow continuous sound, not bursts of it
  }
  s.shell->set_stats([im](std::vector<ps2rt::sdl3::StatRow>& rows, bool french) {
    if (!im->audio) return;
    rows.push_back({french ? "Silences du son" : "Sound underruns", std::to_string(im->queue.underruns()), -1.0f});
    char buf[48];
    std::snprintf(buf, sizeof buf, "%.0f ms", im->queue.fill() * 1000.0 / 44100);
    rows.push_back({french ? "Son en attente" : "Sound queued", buf, -1.0f});
  });
}

SdlFrontend::~SdlFrontend() {
  Impl& s = *impl_;
  s.shell.reset();  // the sound device and the window are closed before the figures below are read
  if (s.audio) {
    std::fprintf(stderr, "sound: %llu underruns, %.0f ms of silence after the start, %.0f ms dropped\n", static_cast<unsigned long long>(s.queue.underruns()),
                 s.queue.silent_frames() * 1000.0 / 44100, s.queue.dropped_frames() * 1000.0 / 44100);
    std::fprintf(stderr, "sound device: %llu callbacks of %.1f ms, %llu late, longest gap %.1f ms; queue %.0f ms on average, %.0f ms at the lowest, target %.0f ms; %llu frames paced by the device, %llu by the clock\n",
                 static_cast<unsigned long long>(s.callbacks.load()), s.callback_period_ns / 1e6, static_cast<unsigned long long>(s.late_callbacks.load()),
                 s.max_gap_ns.load() / 1e6, s.fill_samples ? s.fill_sum * 1000.0 / 44100 / s.fill_samples : 0.0, s.min_fill == ~0u ? 0.0 : s.min_fill * 1000.0 / 44100,
                 s.pacer.target() * 1000.0 / 44100, static_cast<unsigned long long>(s.paced_frames), static_cast<unsigned long long>(s.wall_frames));
    std::fprintf(stderr, "game thread: %llu frames took longer than a video frame to run (%llu longer than two), longest %.1f ms\n", static_cast<unsigned long long>(s.slow_frames),
                 static_cast<unsigned long long>(s.very_slow_frames), s.max_compute_ns / 1e6);
    auto list = [](const char* what, const std::vector<u64>& v) {
      if (v.empty()) return;
      std::fprintf(stderr, "%s", what);
      for (u64 f : v) std::fprintf(stderr, " %llu", static_cast<unsigned long long>(f));
      std::fputc('\n', stderr);
    };
    list("sound underruns seen at video frames:", s.underrun_frames);
    list("slow game thread frames (first ones):", s.slow_frame_list);
    if (s.slow_frames) {
      std::fprintf(stderr, "slow game thread frames per 1000 video frames:");
      for (size_t k = 0; k < s.slow_per_1000.size(); k++)
        if (s.slow_per_1000[k]) std::fprintf(stderr, " %zuk:%llu", k, static_cast<unsigned long long>(s.slow_per_1000[k]));
      std::fputc('\n', stderr);
    }
    std::fprintf(stderr, "window: longest present %.1f ms (with the texture upload), %llu presents over 100 ms\n", s.max_present_ns / 1e6,
                 static_cast<unsigned long long>(s.slow_presents));
  }
}

bool SdlFrontend::restart_requested() const { return impl_->shell->restart_requested(); }

void SdlFrontend::publish_frame(const Frame& f) {
  std::lock_guard<std::mutex> lk(impl_->mu);
  impl_->frame = f.rgba;
  impl_->fw = static_cast<int>(f.width);
  impl_->fh = static_cast<int>(f.height);
  impl_->frame.resize(static_cast<size_t>(impl_->fw) * static_cast<size_t>(impl_->fh), 0xff000000u);
  impl_->fresh = true;
  impl_->shell->note_frame();
}

void SdlFrontend::set_job_pending(std::function<bool()> pending) { impl_->job_pending = std::move(pending); }
void SdlFrontend::set_state_hooks(StateAct act, StateInfo info) {
  impl_->shell->set_state_handlers(
      [act = std::move(act)](bool save, int slot, bool french) {
        const auto r = act(save, slot, french);
        return ps2rt::sdl3::StateReply{r.first, r.second};
      },
      [info = std::move(info)](int slot, bool french) {
        const auto r = info(slot, french);
        return ps2rt::sdl3::StateSlotInfo{r.first, r.second};
      });
}
int SdlFrontend::resolution() const { return std::min(impl_->shell->resolution(), impl_->res_cap); }
int SdlFrontend::speed() const { return impl_->shell->speed(); }
bool SdlFrontend::paused() const { return impl_->shell->paused(); }

// Fast-forward plays the sound `speed` times as fast, at the pitch that goes with it: each output frame is the average of `speed` frames of the game's, so the
// queue fills at the rate the device empties it and the device clock keeps pacing the game (no backlog, nothing dropped).
void SdlFrontend::queue_audio(const s16* stereo, u32 frames) {
  Impl& s = *impl_;
  if (s.shell->paused()) return;  // a paused game that runs on for a state action makes no sound: the queue does not grow behind the menu
  const int n = impl_->shell->speed();
  if (n <= 1) {
    s.fast_n = 0;
    s.queue.push(stereo, frames);
    return;
  }
  std::vector<s16> out;
  out.reserve(frames / static_cast<u32>(n) * 2 + 2);
  for (u32 i = 0; i < frames; ++i) {
    s.fast_l += stereo[i * 2];
    s.fast_r += stereo[i * 2 + 1];
    if (++s.fast_n == n) {
      out.push_back(static_cast<s16>(s.fast_l / n));
      out.push_back(static_cast<s16>(s.fast_r / n));
      s.fast_l = s.fast_r = 0;
      s.fast_n = 0;
    }
  }
  if (!out.empty()) s.queue.push(out.data(), static_cast<u32>(out.size() / 2));
}

// Waits `us` microseconds. On Windows with 4 or more hardware threads (PSPRT_SPIN_WAIT=1 forces it elsewhere, 0 turns it off) the last PSPRT_SPIN_US microseconds
// of the wait (default 1500) keep the core busy instead of sleeping, the rest sleeps. The busy part matters: a core that idles for half of every video
// frame is clocked down by the power management and the next frame's work then runs at a fraction of the speed (800 MHz to 3 GHz on the i7-6700K the
// soak runs use: frames of 5 ms took 30 ms); but spinning the whole wait burns one core at 100 %. Waits longer than 50 ms (the sound device stopped) sleep.
static void wait_hot(u32 us) {
  struct Spin {
    bool on;
    u32 us;
  };
  static const Spin spin = [] {
    Spin r{false, 1500};
    const char* e = std::getenv("PSPRT_SPIN_WAIT");
#ifdef _WIN32
    r.on = e ? std::atoi(e) != 0 : std::thread::hardware_concurrency() >= 4;  // a machine with fewer cores needs the idle one for the sound and window threads
#else
    r.on = e && std::atoi(e) != 0;
#endif
    if (const char* u = std::getenv("PSPRT_SPIN_US")) r.us = static_cast<u32>(std::max(0, std::atoi(u)));
    return r;
  }();
  if (!spin.on || us > 50000) {
    std::this_thread::sleep_for(std::chrono::microseconds(us));
    return;
  }
  const auto end = std::chrono::steady_clock::now() + std::chrono::microseconds(us);
  if (us > spin.us) std::this_thread::sleep_for(std::chrono::microseconds(us - spin.us));
  while (std::chrono::steady_clock::now() < end) {
#if defined(__SSE2__) || defined(_M_X64)
    _mm_pause();
#else
    std::this_thread::yield();
#endif
  }
}

void SdlFrontend::pace() {
  Impl& s = *impl_;
  using clk = std::chrono::steady_clock;
  constexpr auto kFrame = std::chrono::microseconds(Machine::kVblankUs);
  const u64 now = now_ns(), last = s.last_callback_ns.load(std::memory_order_relaxed);
  if (s.last_pace_exit_ns) {
    const u64 compute = now - s.last_pace_exit_ns;
    const int before = s.res_cap;
    static const bool governed = std::getenv("PSPRT_NO_RESOLUTION_GOVERNOR") == nullptr;  // (for comparing: the resolution asked for is always drawn)
    if (governed) s.res_cap = s.governor.update(static_cast<double>(compute) / 1e6, s.shell->resolution());
    if (s.res_cap != before && s.res_cap < s.shell->resolution()) std::fprintf(stderr, "internal resolution %dx -> %dx (the host needs %.1f ms per frame)\n", before, s.res_cap, static_cast<double>(compute) / 1e6);
    s.max_compute_ns = std::max(s.max_compute_ns, compute);
    if (compute > 16683000ull) {
      ++s.slow_frames;
      const u64 frame = s.paced_frames + s.wall_frames;
      if (s.slow_frame_list.size() < 32) s.slow_frame_list.push_back(frame);
      if (s.slow_per_1000.size() <= frame / 1000) s.slow_per_1000.resize(frame / 1000 + 1);
      ++s.slow_per_1000[frame / 1000];
    }
    if (compute > 33366000ull) ++s.very_slow_frames;
  }
  // Paused (the overlay is open): the game thread waits here, between two frames; the pace starts over when it goes on.
  if (s.shell->paused()) {
    while (s.shell->paused() && !(s.job_pending && s.job_pending())) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    s.next_frame = {};
    s.last_pace_exit_ns = 0;
    return;
  }
  struct Stamp { Impl& s; ~Stamp() { s.last_pace_exit_ns = now_ns(); } } stamp{s};
  // The device sets the speed once it plays and keeps calling back; otherwise the wall clock does.
  const bool device = s.audio && s.queue.started() && last && now - last < 250000000ull;
  if (s.audio && s.queue.underruns() != s.seen_underruns) {  // the host was too busy for this much queued sound: queue more
    if (s.underrun_frames.size() < 32) s.underrun_frames.push_back(s.paced_frames + s.wall_frames);
    s.seen_underruns = s.queue.underruns();
    s.pacer.underrun();
    s.queue.set_prebuffer(s.pacer.target());
  }
  if (device) {
    const u32 fill = s.queue.fill();
    s.min_fill = std::min(s.min_fill, fill);
    s.fill_sum += fill;
    ++s.fill_samples;
    ++s.paced_frames;
    const u32 wait = s.pacer.wait_us(fill);
    if (wait) {
      prof::Scope stage(prof::kIdle);
      wait_hot(wait);
    }
    s.next_frame = clk::now();  // the clock resumes from here if the device stops
    return;
  }
  ++s.wall_frames;
  auto t = clk::now();
  if (s.next_frame.time_since_epoch().count() == 0 || t - s.next_frame > std::chrono::milliseconds(100)) s.next_frame = t;  // do not run fast to catch up
  s.next_frame += kFrame / std::max(1, s.shell->speed());
  prof::Scope stage(prof::kIdle);
  const auto left = std::chrono::duration_cast<std::chrono::microseconds>(s.next_frame - clk::now()).count();
  if (left > 0) wait_hot(static_cast<u32>(left));
}

void SdlFrontend::run(const std::function<bool()>& stop, const std::function<void(u32 buttons, u8 lx, u8 ly)>& input) {
  Impl& s = *impl_;
  std::vector<u32> shown;
  int shown_w = 480, shown_h = 272;
  while (stop() == false) {
    if (!s.shell->poll()) return;
    const ps2rt::sdl3::Shell::Pad& p = s.shell->pad();
    u32 buttons = 0;
    for (int a = 0; a < ps2rt::sdl3::kActionCount; ++a)
      if (p.actions & (1u << a)) buttons |= kBit[a];
    input(buttons, p.lx, p.ly);
    bool upload = false;
    {
      std::lock_guard<std::mutex> lk(s.mu);  // only the swap under the lock: the upload may wait for the display server
      if (s.fresh) {
        std::swap(s.frame, shown);
        shown_w = s.fw;
        shown_h = s.fh;
        s.fresh = false;
        upload = true;
      }
    }
    const u64 t_present = now_ns();
    s.shell->present(upload ? shown.data() : nullptr, shown_w, shown_h);  // the upload and the draw; with V-Sync it waits for the display's refresh
    const u64 present_ns = now_ns() - t_present;
    s.max_present_ns = std::max(s.max_present_ns, present_ns);
    if (prof::g_on) prof::add_external("window: render present", present_ns);
    if (present_ns > 100000000ull) ++s.slow_presents;
  }
}

}  // namespace psprt
