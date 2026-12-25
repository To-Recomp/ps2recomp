// SPDX-License-Identifier: GPL-3.0-or-later
// The SDL front end with a game controller the kernel really has: window_pad.sh makes an Xbox 360 style pad through /dev/uinput
// (tests/devices/vpad.py), SDL opens it through its evdev backend (not SDL's software virtual joystick, which test_frontend.cpp uses) and
// the buttons, the D-pad, the stick and a trigger it sends must arrive in the pad word the IOP publishes.
//   test_frontend_uinput [VIDEO_DRIVER]
// Prints PAD once the window runs (the script then sends its events) and exits 0 only when every expected change was seen. Exit 77: no window.
#define SDL_MAIN_HANDLED
#include <SDL.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

#include "sdl_frontend.hpp"

namespace {
enum Bit { kSelect = 0, kL3, kR3, kStart, kUp, kRight, kDown, kLeft, kL2, kR2, kL1, kR1, kTriangle, kCircle, kCross, kSquare };
}

int main(int argc, char** argv) {
  const char* driver = argc > 1 ? argv[1] : "dummy";
  SDL_setenv("SDL_VIDEODRIVER", driver, 1);
  if (!SDL_getenv("SDL_AUDIODRIVER")) SDL_setenv("SDL_AUDIODRIVER", "dummy", 1);
  SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
  ps2rt::Gs gs;
  ps2rt::PadInput pad;
  ps2rt::FrontendOptions options;
  options.title = "uinput";
  std::atomic<bool> stop{false};
  std::atomic<std::uint16_t> seen{0};        // every pad bit that was ever down
  std::atomic<bool> left_full{false}, up_full{false};
  try {
    ps2rt::SdlFrontend fe(gs, pad, options);
    std::thread driver_thread([&] {
      std::printf("driver %s\nPAD\n", SDL_GetCurrentVideoDriver());
      std::fflush(stdout);
      const std::uint16_t want = (1u << kCircle) | (1u << kStart) | (1u << kR1) | (1u << kLeft) | (1u << kL2);
      for (int i = 0; i < 3000 && !stop; ++i) {  // 30 s
        seen |= static_cast<std::uint16_t>(~pad.buttons.load());
        if (pad.left_x.load() == 0xFF) left_full = true;   // stick right
        if (pad.left_y.load() == 0x00) up_full = true;     // stick up (raw -32767)
        if ((seen.load() & want) == want && left_full && up_full) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      stop = true;
    });
    fe.run(stop);
    driver_thread.join();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "test_frontend_uinput: no window (%s): skipped\n", e.what());
    return 77;
  }
  const struct { const char* name; bool ok; } checks[] = {{"B -> circle", (seen & (1u << kCircle)) != 0}, {"start", (seen & (1u << kStart)) != 0},
                                                          {"RB -> R1", (seen & (1u << kR1)) != 0},       {"hat left", (seen & (1u << kLeft)) != 0},
                                                          {"LT -> L2", (seen & (1u << kL2)) != 0},       {"stick right", left_full.load()},
                                                          {"stick up", up_full.load()}};
  int bad = 0;
  for (const auto& c : checks) {
    std::printf("%s: %s\n", c.name, c.ok ? "seen" : "MISSING");
    if (!c.ok) ++bad;
  }
  if (bad) return 1;
  std::puts("uinput pad reaches the pad word");
  return 0;
}
