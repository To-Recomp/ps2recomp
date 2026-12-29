// SPDX-License-Identifier: GPL-3.0-or-later
// The PSP SDL3 front end on SDL's offscreen video driver (an OpenGL context without a display), its dummy audio driver and a virtual game controller: what the
// controller does reaches the button word and the left stick that `SdlFrontend::run` hands to the game (PSP bit layout, stick 0..255 with 128 in the middle),
// with the default bindings of settings.toml (no data folder here). Exit 77: no window.
#include <SDL3/SDL.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <thread>

#include "sdl_frontend.hpp"

namespace {

int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

template <class F>
bool wait_for(F cond) {
  for (int i = 0; i < 400; ++i) {  // up to 4 s
    if (cond()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return cond();
}

}  // namespace

int main() {
  SDL_setenv_unsafe("SDL_VIDEODRIVER", "offscreen", 1);
  SDL_setenv_unsafe("SDL_AUDIODRIVER", "dummy", 1);
  SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
  if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMEPAD)) {
    std::fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
    return 77;
  }
  SDL_VirtualJoystickDesc desc;
  SDL_INIT_INTERFACE(&desc);
  desc.type = SDL_JOYSTICK_TYPE_GAMEPAD;
  desc.naxes = 6;
  desc.nbuttons = 15;
  desc.name = "Test pad";
  const SDL_JoystickID id = SDL_AttachVirtualJoystick(&desc);
  if (!id) {
    std::fprintf(stderr, "no virtual joystick: %s\n", SDL_GetError());
    return 1;
  }
  char guid[64];
  SDL_GUIDToString(SDL_GetJoystickGUIDForID(id), guid, sizeof guid);
  char mapping[512];
  std::snprintf(mapping, sizeof mapping,
                "%s,Test pad,a:b0,b:b1,x:b2,y:b3,back:b4,guide:b5,start:b6,leftstick:b7,rightstick:b8,leftshoulder:b9,rightshoulder:b10,dpup:b11,dpdown:b12,dpleft:b13,dpright:b14,"
                "leftx:a0,lefty:a1,rightx:a2,righty:a3,lefttrigger:a4,righttrigger:a5",
                guid);
  SDL_AddGamepadMapping(mapping);
  SDL_Joystick* js = SDL_OpenJoystick(id);
  if (!js || !SDL_IsGamepad(id)) {
    std::fprintf(stderr, "the virtual joystick is not a game controller: %s\n", SDL_GetError());
    return 1;
  }

  std::atomic<unsigned> buttons{0};
  std::atomic<int> lx{128}, ly{128};
  std::atomic<bool> stop{false};
  try {
    psprt::SdlFrontend fe("test", 1, false, false, false);  // opened after the controller exists
    std::thread driver([&] {
      const auto press = [&](int b, bool down) { SDL_SetJoystickVirtualButton(js, b, down); };
      CHECK(wait_for([&] { return buttons.load() == 0 && lx.load() == 128 && ly.load() == 128; }));
      // PSP bits: select 0x1, start 0x8, up 0x10, right 0x20, down 0x40, left 0x80, L 0x100, R 0x200, triangle 0x1000, circle 0x2000, cross 0x4000,
      // square 0x8000. The SDL controller layout is the Xbox one: A bottom (cross), B right (circle), X left (square), Y top (triangle).
      // Virtual button numbers follow the mapping above: a:b0 b:b1 x:b2 y:b3 back:b4 start:b6 lb:b9 rb:b10 dpad:b11..b14.
      const struct { int button; unsigned bit; } map[] = {
          {0, 0x4000}, {1, 0x2000}, {2, 0x8000}, {3, 0x1000}, {11, 0x10}, {14, 0x20}, {12, 0x40}, {13, 0x80}, {9, 0x100}, {10, 0x200}, {6, 0x8}, {4, 0x1},
      };
      for (const auto& m : map) {
        press(m.button, true);
        CHECK(wait_for([&] { return buttons.load() == m.bit; }));
        press(m.button, false);
        CHECK(wait_for([&] { return buttons.load() == 0; }));
      }
      // Two at once (a game that wants circle with a direction).
      press(1, true);
      press(13, true);
      CHECK(wait_for([&] { return buttons.load() == (0x2000u | 0x80u); }));
      press(1, false);
      press(13, false);
      CHECK(wait_for([&] { return buttons.load() == 0; }));
      // The left stick: full left/up and full right/down, back to the middle. A stick pressed far enough is also the D-pad (the default bindings).
      SDL_SetJoystickVirtualAxis(js, 0, -32768);
      SDL_SetJoystickVirtualAxis(js, 1, -32768);
      CHECK(wait_for([&] { return lx.load() == 0 && ly.load() == 0 && buttons.load() == (0x80u | 0x10u); }));
      SDL_SetJoystickVirtualAxis(js, 0, 32767);
      SDL_SetJoystickVirtualAxis(js, 1, 32767);
      CHECK(wait_for([&] { return lx.load() == 255 && ly.load() == 255 && buttons.load() == (0x20u | 0x40u); }));
      SDL_SetJoystickVirtualAxis(js, 0, 0);
      SDL_SetJoystickVirtualAxis(js, 1, 0);
      CHECK(wait_for([&] { return lx.load() == 128 && ly.load() == 128 && buttons.load() == 0; }));
      stop = true;
    });
    fe.run([&] { return stop.load(); }, [&](std::uint32_t b, std::uint8_t x, std::uint8_t y) {
      buttons = b;
      lx = x;
      ly = y;
    });
    driver.join();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "test_psp_frontend: no window (%s): skipped\n", e.what());
    return 77;
  }
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("psp front end controller tests passed");
  return 0;
}
