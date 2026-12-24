// SPDX-License-Identifier: GPL-3.0-or-later
// The PSP SDL front end with SDL's dummy video and audio drivers and a virtual game controller: what the controller does reaches the button
// word and the left stick that `SdlFrontend::run` hands to the game (PSP bit layout, stick 0..255 with 128 in the middle).
#define SDL_MAIN_HANDLED
#include <SDL.h>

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
  SDL_setenv("SDL_VIDEODRIVER", "dummy", 1);
  SDL_setenv("SDL_AUDIODRIVER", "dummy", 1);
  SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
  if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMECONTROLLER) != 0) {
    std::fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
    return 1;
  }
  const int index = SDL_JoystickAttachVirtual(SDL_JOYSTICK_TYPE_GAMECONTROLLER, SDL_CONTROLLER_AXIS_MAX, SDL_CONTROLLER_BUTTON_MAX, 0);
  if (index < 0) {
    std::fprintf(stderr, "no virtual joystick: %s\n", SDL_GetError());
    return 1;
  }
  char guid[64];
  SDL_JoystickGetGUIDString(SDL_JoystickGetDeviceGUID(index), guid, sizeof guid);
  char mapping[512];
  std::snprintf(mapping, sizeof mapping,
                "%s,Test pad,a:b0,b:b1,x:b2,y:b3,back:b4,guide:b5,start:b6,leftstick:b7,rightstick:b8,leftshoulder:b9,rightshoulder:b10,dpup:b11,dpdown:b12,dpleft:b13,dpright:b14,"
                "leftx:a0,lefty:a1,rightx:a2,righty:a3,lefttrigger:a4,righttrigger:a5",
                guid);
  SDL_GameControllerAddMapping(mapping);
  if (!SDL_IsGameController(index)) {
    std::fprintf(stderr, "the virtual joystick is not a game controller: %s\n", SDL_GetError());
    return 1;
  }
  SDL_Joystick* js = SDL_JoystickOpen(index);

  std::atomic<unsigned> buttons{0};
  std::atomic<int> lx{128}, ly{128};
  std::atomic<bool> stop{false};
  {
    psprt::SdlFrontend fe("test", 1, false);  // opened after the controller exists: the constructor takes the first game controller
    std::thread driver([&] {
      const auto press = [&](int b, bool down) { SDL_JoystickSetVirtualButton(js, b, down ? 1 : 0); };
      CHECK(wait_for([&] { return buttons.load() == 0 && lx.load() == 128 && ly.load() == 128; }));
      // PSP bits: select 0x1, start 0x8, up 0x10, right 0x20, down 0x40, left 0x80, L 0x100, R 0x200, triangle 0x1000, circle 0x2000, cross 0x4000,
      // square 0x8000. The SDL controller layout is the Xbox one: A bottom (cross), B right (circle), X left (square), Y top (triangle).
      const struct { int sdl; unsigned bit; } map[] = {
          {SDL_CONTROLLER_BUTTON_A, 0x4000},          {SDL_CONTROLLER_BUTTON_B, 0x2000},          {SDL_CONTROLLER_BUTTON_X, 0x8000},
          {SDL_CONTROLLER_BUTTON_Y, 0x1000},          {SDL_CONTROLLER_BUTTON_DPAD_UP, 0x10},      {SDL_CONTROLLER_BUTTON_DPAD_RIGHT, 0x20},
          {SDL_CONTROLLER_BUTTON_DPAD_DOWN, 0x40},    {SDL_CONTROLLER_BUTTON_DPAD_LEFT, 0x80},    {SDL_CONTROLLER_BUTTON_LEFTSHOULDER, 0x100},
          {SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, 0x200}, {SDL_CONTROLLER_BUTTON_START, 0x8},       {SDL_CONTROLLER_BUTTON_BACK, 0x1},
      };
      for (const auto& m : map) {
        press(m.sdl, true);
        CHECK(wait_for([&] { return buttons.load() == m.bit; }));
        press(m.sdl, false);
        CHECK(wait_for([&] { return buttons.load() == 0; }));
      }
      // Two at once (a game that wants circle with a direction).
      press(SDL_CONTROLLER_BUTTON_B, true);
      press(SDL_CONTROLLER_BUTTON_DPAD_LEFT, true);
      CHECK(wait_for([&] { return buttons.load() == (0x2000u | 0x80u); }));
      press(SDL_CONTROLLER_BUTTON_B, false);
      press(SDL_CONTROLLER_BUTTON_DPAD_LEFT, false);
      CHECK(wait_for([&] { return buttons.load() == 0; }));
      // The left stick: full left/up and full right/down, back to the middle.
      SDL_JoystickSetVirtualAxis(js, SDL_CONTROLLER_AXIS_LEFTX, -32768);
      SDL_JoystickSetVirtualAxis(js, SDL_CONTROLLER_AXIS_LEFTY, -32768);
      CHECK(wait_for([&] { return lx.load() == 0 && ly.load() == 0; }));
      SDL_JoystickSetVirtualAxis(js, SDL_CONTROLLER_AXIS_LEFTX, 32767);
      SDL_JoystickSetVirtualAxis(js, SDL_CONTROLLER_AXIS_LEFTY, 32767);
      CHECK(wait_for([&] { return lx.load() == 255 && ly.load() == 255; }));
      SDL_JoystickSetVirtualAxis(js, SDL_CONTROLLER_AXIS_LEFTX, 0);
      SDL_JoystickSetVirtualAxis(js, SDL_CONTROLLER_AXIS_LEFTY, 0);
      CHECK(wait_for([&] { return lx.load() == 128 && ly.load() == 128; }));
      CHECK(buttons.load() == 0);
      stop = true;
    });
    fe.run([&] { return stop.load(); }, [&](std::uint32_t b, std::uint8_t x, std::uint8_t y) {
      buttons = b;
      lx = x;
      ly = y;
    });
    driver.join();
  }
  SDL_JoystickClose(js);
  SDL_JoystickDetachVirtual(index);
  SDL_Quit();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("psp front end controller tests passed");
  return 0;
}
