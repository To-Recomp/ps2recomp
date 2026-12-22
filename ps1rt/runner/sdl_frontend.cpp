// SPDX-License-Identifier: GPL-3.0-or-later
#include "sdl_frontend.hpp"

// The runner has its own main(): SDL must not rename it to SDL_main (Windows), and SDL_Init must be told main ran.
#define SDL_MAIN_HANDLED
#include <SDL.h>

#include <chrono>
#include <cstdio>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace ps1rt {

namespace {
// Keyboard layout: arrows = d-pad, Z = cross, X = circle, A = square, S = triangle, Q/W = L1/R1, E/R = L2/R2, Enter = start, RShift = select.
struct KeyMap { SDL_Scancode key; int bit; };
const KeyMap kKeys[] = {
    {SDL_SCANCODE_UP, 4}, {SDL_SCANCODE_RIGHT, 5}, {SDL_SCANCODE_DOWN, 6}, {SDL_SCANCODE_LEFT, 7},
    {SDL_SCANCODE_Z, 14}, {SDL_SCANCODE_X, 13}, {SDL_SCANCODE_A, 15}, {SDL_SCANCODE_S, 12},
    {SDL_SCANCODE_Q, 10}, {SDL_SCANCODE_W, 11}, {SDL_SCANCODE_E, 8}, {SDL_SCANCODE_R, 9},
    {SDL_SCANCODE_RETURN, 3}, {SDL_SCANCODE_RSHIFT, 0}, {SDL_SCANCODE_BACKSPACE, 0},
};
struct PadMap { SDL_GameControllerButton button; int bit; };
const PadMap kPad[] = {
    {SDL_CONTROLLER_BUTTON_DPAD_UP, 4}, {SDL_CONTROLLER_BUTTON_DPAD_RIGHT, 5}, {SDL_CONTROLLER_BUTTON_DPAD_DOWN, 6},
    {SDL_CONTROLLER_BUTTON_DPAD_LEFT, 7}, {SDL_CONTROLLER_BUTTON_A, 14}, {SDL_CONTROLLER_BUTTON_B, 13},
    {SDL_CONTROLLER_BUTTON_X, 15}, {SDL_CONTROLLER_BUTTON_Y, 12}, {SDL_CONTROLLER_BUTTON_LEFTSHOULDER, 10},
    {SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, 11}, {SDL_CONTROLLER_BUTTON_START, 3}, {SDL_CONTROLLER_BUTTON_BACK, 0},
    {SDL_CONTROLLER_BUTTON_LEFTSTICK, 1}, {SDL_CONTROLLER_BUTTON_RIGHTSTICK, 2},
};
SDL_GameController* open_pad(int index) {
  SDL_GameController* pad = SDL_GameControllerOpen(index);
  if (pad) std::fprintf(stderr, "controller: %s\n", SDL_GameControllerName(pad));
  return pad;
}
}  // namespace

struct SdlFrontend::Impl {
  Machine& m;
  SDL_Window* window = nullptr;
  SDL_Renderer* renderer = nullptr;
  SDL_Texture* texture = nullptr;
  int tex_w = 0, tex_h = 0;
  SDL_GameController* pad = nullptr;
  SDL_AudioDeviceID audio = 0;
  std::mutex mu;
  std::vector<u32> frame;
  int fw = 0, fh = 0;
  bool fresh = false;
  explicit Impl(Machine& machine) : m(machine) {}
};

int SdlFrontend::pad_bit_for_name(const std::string& name) {
  for (const KeyMap& k : kKeys) if (name == SDL_GetScancodeName(k.key)) return k.bit;
  for (const PadMap& p : kPad) {
    const char* n = SDL_GameControllerGetStringForButton(p.button);
    if (n && name == n) return p.bit;
  }
  return -1;
}

SdlFrontend::SdlFrontend(Machine& machine, std::string title, int scale, bool fullscreen) : impl_(new Impl(machine)) {
  SDL_SetMainReady();
  if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMECONTROLLER) != 0) {
    std::fprintf(stderr, "SDL: %s\n", SDL_GetError());
    delete impl_;
    throw std::runtime_error("SDL_Init failed");
  }
  impl_->window = SDL_CreateWindow(title.c_str(), SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 320 * scale, 240 * scale,
                                   SDL_WINDOW_RESIZABLE | (fullscreen ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0));
  impl_->renderer = impl_->window ? SDL_CreateRenderer(impl_->window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC) : nullptr;
  if (!impl_->renderer && impl_->window) impl_->renderer = SDL_CreateRenderer(impl_->window, -1, SDL_RENDERER_SOFTWARE);
  if (!impl_->renderer) {
    std::fprintf(stderr, "SDL: %s\n", SDL_GetError());
    throw std::runtime_error("no window");
  }
  SDL_RenderSetLogicalSize(impl_->renderer, 4, 3);  // keep the 4:3 shape of the picture whatever its pixel size
  SDL_AudioSpec want{};
  want.freq = 44100;
  want.format = AUDIO_S16SYS;
  want.channels = 2;
  want.samples = 1024;
  want.userdata = impl_;
  want.callback = [](void* user, Uint8* stream, int len) {
    auto* self = static_cast<Impl*>(user);
    self->m.spu.render(reinterpret_cast<s16*>(stream), static_cast<u32>(len) / 4);
  };
  SDL_AudioSpec got{};
  impl_->audio = SDL_OpenAudioDevice(nullptr, 0, &want, &got, 0);
  if (impl_->audio) SDL_PauseAudioDevice(impl_->audio, 0);
  else std::fprintf(stderr, "SDL audio: %s (continuing without sound)\n", SDL_GetError());
  for (int i = 0; i < SDL_NumJoysticks(); ++i) {
    if (SDL_IsGameController(i) && (impl_->pad = open_pad(i))) break;
  }
}

SdlFrontend::~SdlFrontend() {
  if (impl_->audio) SDL_CloseAudioDevice(impl_->audio);
  if (impl_->pad) SDL_GameControllerClose(impl_->pad);
  if (impl_->texture) SDL_DestroyTexture(impl_->texture);
  if (impl_->renderer) SDL_DestroyRenderer(impl_->renderer);
  if (impl_->window) SDL_DestroyWindow(impl_->window);
  SDL_Quit();
  delete impl_;
}

void SdlFrontend::publish_frame() {
  std::vector<u32> pic;
  int w = 0, h = 0;
  if (!impl_->m.gpu.display(pic, w, h)) {
    pic.assign(320 * 240, 0xff000000u);
    w = 320;
    h = 240;
  }
  std::lock_guard<std::mutex> g(impl_->mu);
  impl_->frame.swap(pic);
  impl_->fw = w;
  impl_->fh = h;
  impl_->fresh = true;
}

void SdlFrontend::run(const std::atomic<bool>& stop) {
  Impl& s = *impl_;
  while (!stop) {
    SDL_Event e;
    while (SDL_PollEvent(&e)) {
      if (e.type == SDL_QUIT || (e.type == SDL_KEYDOWN && e.key.keysym.scancode == SDL_SCANCODE_ESCAPE)) return;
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
      if (e.type == SDL_KEYDOWN && e.key.keysym.scancode == SDL_SCANCODE_F9) swap_requested = true;
    }
    // Pad state: held keys and controller buttons (active low).
    u16 pad = 0xffff;
    const Uint8* keys = SDL_GetKeyboardState(nullptr);
    for (const KeyMap& k : kKeys) if (keys[k.key]) pad &= static_cast<u16>(~(1u << k.bit));
    u8 lx = 128, ly = 128, rx = 128, ry = 128;
    if (s.pad) {
      for (const PadMap& p : kPad) if (SDL_GameControllerGetButton(s.pad, p.button)) pad &= static_cast<u16>(~(1u << p.bit));
      auto axis = [&](SDL_GameControllerAxis a) { return static_cast<u8>((SDL_GameControllerGetAxis(s.pad, a) >> 8) + 128); };
      lx = axis(SDL_CONTROLLER_AXIS_LEFTX); ly = axis(SDL_CONTROLLER_AXIS_LEFTY);
      rx = axis(SDL_CONTROLLER_AXIS_RIGHTX); ry = axis(SDL_CONTROLLER_AXIS_RIGHTY);
      if (SDL_GameControllerGetAxis(s.pad, SDL_CONTROLLER_AXIS_TRIGGERLEFT) > 8000) pad &= static_cast<u16>(~(1u << 8));
      if (SDL_GameControllerGetAxis(s.pad, SDL_CONTROLLER_AXIS_TRIGGERRIGHT) > 8000) pad &= static_cast<u16>(~(1u << 9));
    }
    s.m.sio.set_pad(0, pad, rx, ry, lx, ly, true);  // always a DualShock: see runner.cpp

    std::vector<u32> pic;
    int w = 0, h = 0;
    bool fresh = false;
    {
      std::lock_guard<std::mutex> g(s.mu);
      if (s.fresh) {
        pic.swap(s.frame);
        w = s.fw;
        h = s.fh;
        s.fresh = false;
        fresh = true;
      }
    }
    if (fresh && w > 0 && h > 0) {
      if (!s.texture || s.tex_w != w || s.tex_h != h) {
        if (s.texture) SDL_DestroyTexture(s.texture);
        s.texture = SDL_CreateTexture(s.renderer, SDL_PIXELFORMAT_ABGR8888, SDL_TEXTUREACCESS_STREAMING, w, h);
        s.tex_w = w;
        s.tex_h = h;
      }
      SDL_UpdateTexture(s.texture, nullptr, pic.data(), w * 4);
    }
    if (s.texture) {
      SDL_RenderClear(s.renderer);
      SDL_RenderCopy(s.renderer, s.texture, nullptr, nullptr);
      SDL_RenderPresent(s.renderer);
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(8));
    }
  }
}

}  // namespace ps1rt
