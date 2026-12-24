// SPDX-License-Identifier: GPL-3.0-or-later
#include "sdl_frontend.hpp"

// The runner has its own main(): SDL must not rename it to SDL_main (Windows), and SDL_Init must be told main ran.
#define SDL_MAIN_HANDLED
#include <SDL.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <stdexcept>
#include <thread>
#if defined(__SSE2__) || defined(_M_X64)
#include <emmintrin.h>
#endif

#include "psprt/machine.hpp"
#include "psprt/pcm_queue.hpp"

namespace psprt {

namespace {
// Keyboard: arrows = d-pad, Z = cross, X = circle, A = square, S = triangle, Q/W = L/R, Enter = start, Right Shift = select.
struct KeyMap { SDL_Scancode key; u32 bit; };
const KeyMap kKeys[] = {
    {SDL_SCANCODE_UP, 0x10},     {SDL_SCANCODE_RIGHT, 0x20}, {SDL_SCANCODE_DOWN, 0x40},   {SDL_SCANCODE_LEFT, 0x80},
    {SDL_SCANCODE_Z, 0x4000},    {SDL_SCANCODE_X, 0x2000},   {SDL_SCANCODE_A, 0x8000},    {SDL_SCANCODE_S, 0x1000},
    {SDL_SCANCODE_Q, 0x100},     {SDL_SCANCODE_W, 0x200},    {SDL_SCANCODE_RETURN, 0x8},  {SDL_SCANCODE_RSHIFT, 0x1},
};
struct PadMap { SDL_GameControllerButton button; u32 bit; };
const PadMap kPad[] = {
    {SDL_CONTROLLER_BUTTON_DPAD_UP, 0x10},   {SDL_CONTROLLER_BUTTON_DPAD_RIGHT, 0x20}, {SDL_CONTROLLER_BUTTON_DPAD_DOWN, 0x40},
    {SDL_CONTROLLER_BUTTON_DPAD_LEFT, 0x80}, {SDL_CONTROLLER_BUTTON_A, 0x4000},        {SDL_CONTROLLER_BUTTON_B, 0x2000},
    {SDL_CONTROLLER_BUTTON_X, 0x8000},       {SDL_CONTROLLER_BUTTON_Y, 0x1000},        {SDL_CONTROLLER_BUTTON_LEFTSHOULDER, 0x100},
    {SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, 0x200}, {SDL_CONTROLLER_BUTTON_START, 0x8},  {SDL_CONTROLLER_BUTTON_BACK, 0x1},
};
SDL_GameController* open_pad(int index) {
  SDL_GameController* pad = SDL_GameControllerOpen(index);
  if (pad) std::fprintf(stderr, "controller: %s\n", SDL_GameControllerName(pad));
  return pad;
}
}  // namespace

struct SdlFrontend::Impl {
  SDL_Window* window = nullptr;
  SDL_Renderer* renderer = nullptr;
  SDL_Texture* texture = nullptr;
  SDL_GameController* pad = nullptr;
  SDL_AudioDeviceID audio = 0;
  std::mutex mu;  // the picture only: the sound device callback never takes it
  std::vector<u32> frame;
  bool fresh = false;
  PcmQueue queue;
  AudioPacer pacer;
  u64 seen_underruns = 0;
  // Device callback timing (written by the callback, read at exit and by the pacer).
  std::atomic<u64> last_callback_ns{0}, callbacks{0}, max_gap_ns{0}, late_callbacks{0};
  u64 callback_period_ns = 0;
  // Wall-clock pacing while the device is not consuming (before the first prebuffer, device stalled or absent).
  std::chrono::steady_clock::time_point next_frame{};
  u64 paced_frames = 0, wall_frames = 0;
  u32 min_fill = ~0u;
  u64 fill_sum = 0, fill_samples = 0;
  u64 last_pace_exit_ns = 0, max_compute_ns = 0, slow_frames = 0, very_slow_frames = 0;  // game thread: time from one pace() to the next, minus the wait
  u64 max_upload_ns = 0, max_present_ns = 0, slow_presents = 0;  // window thread: how long the display server kept it
  // Which video frames (counted from the start) saw a sound underrun, and the first ones that took longer than a video frame to run.
  std::vector<u64> underrun_frames, slow_frame_list;
  std::vector<u64> slow_per_1000;  // how many frames of each block of 1000 video frames ran longer than a video frame
};

constexpr int kDeviceSamples = 1024;  // frames per device callback (23 ms)

static u64 now_ns() { return static_cast<u64>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()); }

SdlFrontend::SdlFrontend(std::string title, int scale, bool fullscreen) : impl_(new Impl) {
  SDL_SetMainReady();
  if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMECONTROLLER) != 0) {
    std::fprintf(stderr, "SDL: %s\n", SDL_GetError());
    delete impl_;
    throw std::runtime_error("SDL_Init failed");
  }
  Impl& s = *impl_;
  const int w = 480 * scale, h = 272 * scale;
  s.window = SDL_CreateWindow(title.c_str(), SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, w, h, SDL_WINDOW_RESIZABLE | (fullscreen ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0));
  if (!s.window) throw std::runtime_error(std::string("SDL_CreateWindow: ") + SDL_GetError());
  s.renderer = SDL_CreateRenderer(s.window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
  if (!s.renderer) s.renderer = SDL_CreateRenderer(s.window, -1, SDL_RENDERER_SOFTWARE);
  if (!s.renderer) throw std::runtime_error(std::string("SDL_CreateRenderer: ") + SDL_GetError());
  SDL_RenderSetLogicalSize(s.renderer, 480, 272);
  s.texture = SDL_CreateTexture(s.renderer, SDL_PIXELFORMAT_ABGR8888, SDL_TEXTUREACCESS_STREAMING, 480, 272);
  s.frame.assign(480 * 272, 0xff000000u);
  for (int i = 0; i < SDL_NumJoysticks(); ++i)
    if (SDL_IsGameController(i) && (s.pad = open_pad(i))) break;
  SDL_AudioSpec want{};
  want.freq = 44100;
  want.format = AUDIO_S16SYS;
  want.channels = 2;
  want.samples = kDeviceSamples;
  want.userdata = impl_;
  want.callback = [](void* user, Uint8* out, int len) {
    Impl& im = *static_cast<Impl*>(user);
    const u64 t = now_ns(), last = im.last_callback_ns.exchange(t, std::memory_order_relaxed);
    if (last) {
      const u64 gap = t - last;
      if (gap > im.max_gap_ns.load(std::memory_order_relaxed)) im.max_gap_ns.store(gap, std::memory_order_relaxed);
      if (im.callback_period_ns && gap > im.callback_period_ns * 3 / 2) im.late_callbacks.fetch_add(1, std::memory_order_relaxed);
    }
    im.callbacks.fetch_add(1, std::memory_order_relaxed);
    im.queue.pull(reinterpret_cast<s16*>(out), static_cast<u32>(len) / 4);
  };
  SDL_AudioSpec got{};
  s.audio = SDL_OpenAudioDevice(nullptr, 0, &want, &got, 0);
  if (s.audio) {
    s.callback_period_ns = static_cast<u64>(got.samples) * 1000000000ull / static_cast<u64>(got.freq ? got.freq : 44100);
    s.queue.set_prebuffer(s.pacer.target());
    SDL_PauseAudioDevice(s.audio, 0);
  }
  else std::fprintf(stderr, "SDL audio: %s (no sound)\n", SDL_GetError());
}

SdlFrontend::~SdlFrontend() {
  Impl& s = *impl_;
  if (s.audio) {
    SDL_CloseAudioDevice(s.audio);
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
    std::fprintf(stderr, "window: longest texture upload %.1f ms, longest present %.1f ms, %llu presents over 100 ms\n", s.max_upload_ns / 1e6, s.max_present_ns / 1e6,
                 static_cast<unsigned long long>(s.slow_presents));
  }
  if (s.pad) SDL_GameControllerClose(s.pad);
  if (s.texture) SDL_DestroyTexture(s.texture);
  if (s.renderer) SDL_DestroyRenderer(s.renderer);
  if (s.window) SDL_DestroyWindow(s.window);
  SDL_Quit();
  delete impl_;
}

void SdlFrontend::publish_frame(const Frame& f) {
  std::lock_guard<std::mutex> lk(impl_->mu);
  impl_->frame = f.rgba;
  impl_->frame.resize(480 * 272, 0xff000000u);
  impl_->fresh = true;
}

void SdlFrontend::queue_audio(const s16* stereo, u32 frames) { impl_->queue.push(stereo, frames); }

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
  s.next_frame += kFrame;
  prof::Scope stage(prof::kIdle);
  const auto left = std::chrono::duration_cast<std::chrono::microseconds>(s.next_frame - clk::now()).count();
  if (left > 0) wait_hot(static_cast<u32>(left));
}

void SdlFrontend::run(const std::function<bool()>& stop, const std::function<void(u32 buttons, u8 lx, u8 ly)>& input) {
  Impl& s = *impl_;
  bool quit = false, upload = false;
  std::vector<u32> shown;
  while (!quit && !stop()) {
    SDL_Event e;
    while (SDL_PollEvent(&e)) {
      if (e.type == SDL_QUIT) quit = true;
      if (e.type == SDL_KEYDOWN && e.key.keysym.scancode == SDL_SCANCODE_ESCAPE) quit = true;
      if (e.type == SDL_CONTROLLERDEVICEADDED && !s.pad) s.pad = open_pad(e.cdevice.which);  // a pad plugged in while the game runs
      if (e.type == SDL_CONTROLLERDEVICEREMOVED && s.pad && e.cdevice.which == SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(s.pad))) {
        SDL_GameControllerClose(s.pad);
        s.pad = nullptr;
        for (int i = 0; i < SDL_NumJoysticks() && !s.pad; ++i)
          if (SDL_IsGameController(i)) s.pad = open_pad(i);
      }
      if (e.type == SDL_KEYDOWN && e.key.keysym.scancode == SDL_SCANCODE_F11 && !e.key.repeat) {
        const Uint32 f = SDL_GetWindowFlags(s.window);
        SDL_SetWindowFullscreen(s.window, (f & SDL_WINDOW_FULLSCREEN_DESKTOP) ? 0 : SDL_WINDOW_FULLSCREEN_DESKTOP);
      }
    }
    u32 buttons = 0;
    const Uint8* keys = SDL_GetKeyboardState(nullptr);
    for (const KeyMap& k : kKeys)
      if (keys[k.key]) buttons |= k.bit;
    int lx = 128, ly = 128;
    if (s.pad) {
      for (const PadMap& p : kPad)
        if (SDL_GameControllerGetButton(s.pad, p.button)) buttons |= p.bit;
      const int ax = SDL_GameControllerGetAxis(s.pad, SDL_CONTROLLER_AXIS_LEFTX), ay = SDL_GameControllerGetAxis(s.pad, SDL_CONTROLLER_AXIS_LEFTY);
      lx = std::clamp((ax >> 8) + 128, 0, 255);
      ly = std::clamp((ay >> 8) + 128, 0, 255);
    }
    input(buttons, static_cast<u8>(lx), static_cast<u8>(ly));
    {
      {
        std::lock_guard<std::mutex> lk(s.mu);  // only the swap under the lock: the upload may wait for the display server
        if (s.fresh) {
          std::swap(s.frame, shown);
          s.fresh = false;
          upload = true;
        }
      }
      if (upload) {
        const u64 t = now_ns();
        SDL_UpdateTexture(s.texture, nullptr, shown.data(), 480 * 4);
        s.max_upload_ns = std::max(s.max_upload_ns, now_ns() - t);
        if (prof::g_on) prof::add_external("window: texture upload", now_ns() - t);
        upload = false;
      }
    }
    SDL_RenderClear(s.renderer);
    SDL_RenderCopy(s.renderer, s.texture, nullptr, nullptr);
    const u64 t_present = now_ns();
    SDL_RenderPresent(s.renderer);
    const u64 present_ns = now_ns() - t_present;
    s.max_present_ns = std::max(s.max_present_ns, present_ns);
    if (prof::g_on) prof::add_external("window: render present", present_ns);
    if (present_ns > 100000000ull) ++s.slow_presents;
    SDL_Delay(4);
  }
}

}  // namespace psprt
