// SPDX-License-Identifier: GPL-3.0-or-later
// Window, keyboard/controller input and sound device of a recompiled PS1 game (SDL3 and OpenGL, optional; sdl3/shell.hpp does the window, the sound device, the
// bindings of settings.toml and the settings overlay). The game runs on its own thread; this class runs on the main thread: it shows the pictures the game thread
// publishes, turns input into pad state and feeds the sound device from Spu::render().
#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "ps1rt/machine.hpp"

namespace ps1rt {

class SdlFrontend {
public:
  // `scale` 0 and `fullscreen` false = what settings.toml says (the command line wins over it until the player changes that setting in the overlay).
  // Throws std::runtime_error when there is no window or no OpenGL 3.3.
  SdlFrontend(Machine& machine, std::string title, int scale, bool fullscreen, bool allow_restart);
  ~SdlFrontend();
  SdlFrontend(const SdlFrontend&) = delete;
  SdlFrontend& operator=(const SdlFrontend&) = delete;

  // Called on the game thread, once per video frame: copies the current picture for the window.
  void publish_frame();
  // Shows pictures and handles input until the window is closed or `stop` is set. Main thread only.
  void run(const std::atomic<bool>& stop);

  // Set by the F9 key (a disc swap request); the game thread takes it with exchange(false).
  std::atomic<bool> swap_requested{false};

  // Restart was confirmed in the overlay: `run` returned for that reason.
  bool restart_requested() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ps1rt
