// SPDX-License-Identifier: GPL-3.0-or-later
#include "sdl_frontend.hpp"

#include <SDL.h>

#include <algorithm>
#include <cstdio>
#include <deque>
#include <mutex>
#include <stdexcept>

#include "psprt/display.hpp"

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
}  // namespace

struct SdlFrontend::Impl {
  Machine& m;
  SDL_Window* window = nullptr;
  SDL_Renderer* renderer = nullptr;
  SDL_Texture* texture = nullptr;
  SDL_GameController* pad = nullptr;
  SDL_AudioDeviceID audio = 0;
  std::mutex mu;
  std::vector<u32> frame;
  bool fresh = false;
  std::deque<s16> samples;  // interleaved stereo waiting for the device
  explicit Impl(Machine& machine) : m(machine) {}
};

SdlFrontend::SdlFrontend(Machine& machine, std::string title, int scale, bool fullscreen) : impl_(new Impl(machine)) {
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
    if (SDL_IsGameController(i) && (s.pad = SDL_GameControllerOpen(i))) break;
  SDL_AudioSpec want{};
  want.freq = 44100;
  want.format = AUDIO_S16SYS;
  want.channels = 2;
  want.samples = 1024;
  want.userdata = impl_;
  want.callback = [](void* user, Uint8* out, int len) {
    Impl& im = *static_cast<Impl*>(user);
    std::lock_guard<std::mutex> lk(im.mu);
    s16* o = reinterpret_cast<s16*>(out);
    const int n = len / 2;
    for (int i = 0; i < n; ++i) {
      if (im.samples.empty()) {
        o[i] = 0;
      } else {
        o[i] = im.samples.front();
        im.samples.pop_front();
      }
    }
  };
  SDL_AudioSpec got{};
  s.audio = SDL_OpenAudioDevice(nullptr, 0, &want, &got, 0);
  if (s.audio) SDL_PauseAudioDevice(s.audio, 0);
  else std::fprintf(stderr, "SDL audio: %s (no sound)\n", SDL_GetError());
}

SdlFrontend::~SdlFrontend() {
  Impl& s = *impl_;
  if (s.audio) SDL_CloseAudioDevice(s.audio);
  if (s.pad) SDL_GameControllerClose(s.pad);
  if (s.texture) SDL_DestroyTexture(s.texture);
  if (s.renderer) SDL_DestroyRenderer(s.renderer);
  if (s.window) SDL_DestroyWindow(s.window);
  SDL_Quit();
  delete impl_;
}

void SdlFrontend::publish_frame() {
  int w, h;
  std::vector<u32> img = read_display(impl_->m, w, h);
  std::lock_guard<std::mutex> lk(impl_->mu);
  impl_->frame.swap(img);
  impl_->fresh = true;
}

void SdlFrontend::queue_audio(const s16* stereo, u32 frames) {
  std::lock_guard<std::mutex> lk(impl_->mu);
  impl_->samples.insert(impl_->samples.end(), stereo, stereo + 2 * static_cast<size_t>(frames));
  constexpr size_t kMax = 44100 * 2 / 2;  // half a second: drop the oldest when the game runs ahead of the device
  while (impl_->samples.size() > kMax) impl_->samples.pop_front();
}

void SdlFrontend::run(const std::function<bool()>& stop) {
  Impl& s = *impl_;
  bool quit = false;
  while (!quit && !stop()) {
    SDL_Event e;
    while (SDL_PollEvent(&e)) {
      if (e.type == SDL_QUIT) quit = true;
      if (e.type == SDL_KEYDOWN && e.key.keysym.scancode == SDL_SCANCODE_ESCAPE) quit = true;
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
    s.m.window_buttons = buttons;
    s.m.pad_lx = static_cast<u8>(lx);
    s.m.pad_ly = static_cast<u8>(ly);
    {
      std::lock_guard<std::mutex> lk(s.mu);
      if (s.fresh) {
        SDL_UpdateTexture(s.texture, nullptr, s.frame.data(), 480 * 4);
        s.fresh = false;
      }
    }
    SDL_RenderClear(s.renderer);
    SDL_RenderCopy(s.renderer, s.texture, nullptr, nullptr);
    SDL_RenderPresent(s.renderer);
    SDL_Delay(4);
  }
}

}  // namespace psprt
