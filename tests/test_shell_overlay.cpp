// SPDX-License-Identifier: GPL-3.0-or-later
// The window of the PS1 and PSP players with the settings overlay, driven by a game controller the kernel really has (window_overlay.sh makes it through
// /dev/uinput): Guide opens and closes the overlay, the pad navigates it (it does not reach the game while it is open), a slider changed there is written to
// settings.toml and applied to the window at once, a rebinding captured from the pad is written and used.
//   test_shell_overlay MANIFEST DATA_DIR [VIDEO_DRIVER]
// Prints one line "STATE visible=V actions=0xHHHH scale=N volume=X" each time one of them changes (the script reads them), "READY" once the window runs, and
// exits when the file DATA_DIR/stop appears. Exit 77: no window.
#include <SDL3/SDL.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <string>
#include <thread>

#include "shell.hpp"

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  SDL_setenv_unsafe("SDL_VIDEODRIVER", argc > 3 ? argv[3] : "offscreen", 1);
  if (!SDL_getenv("SDL_AUDIODRIVER")) SDL_setenv_unsafe("SDL_AUDIODRIVER", "dummy", 1);
  SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
  ps2rt::sdl3::ShellOptions o;
  o.title = "overlay test";
  o.width = 480;
  o.height = 272;
  o.aspect = 480.0 / 272.0;
  o.manifest = argv[1];
  o.data_dir = argv[2];
  const std::string stop = (std::filesystem::path(argv[2]) / "stop").string();
  try {
    ps2rt::sdl3::Shell shell(o, [](std::int16_t* out, std::uint32_t frames) { for (std::uint32_t i = 0; i < frames * 2; ++i) out[i] = 0; });
    std::printf("START scale=%d\nREADY\n", shell.settings().scale);
    std::fflush(stdout);
    bool visible = false;
    unsigned actions = 0xffff;
    int scale = -1;
    float volume = -1;
    std::string south;
    while (shell.poll()) {
      shell.present(nullptr, 0, 0);
      const bool v = shell.overlay_visible();
      const unsigned a = shell.pad().actions;
      const ps2rt::sdl3::Settings s = shell.settings();
      if (v != visible || a != actions || s.scale != scale || s.volume != volume || s.pad[ps2rt::sdl3::kSouth] != south) {
        visible = v;
        actions = a;
        scale = s.scale;
        volume = s.volume;
        south = s.pad[ps2rt::sdl3::kSouth];
        std::printf("STATE visible=%d actions=0x%04x scale=%d volume=%.2f south=%s\n", v, a, s.scale, static_cast<double>(s.volume), south.c_str());
        std::fflush(stdout);
      }
      if (std::filesystem::exists(stop)) break;
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "test_shell_overlay: no window (%s): skipped\n", e.what());
    return 77;
  }
  return 0;
}
