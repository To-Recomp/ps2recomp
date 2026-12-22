// SPDX-License-Identifier: GPL-3.0-or-later
// Window, keyboard/controller input and sound device of a recompiled PS1 game (SDL2, optional). The game runs on its own thread; this
// class runs on the main thread: it shows the pictures the game thread publishes, turns input into pad state and feeds the sound device
// from Spu::render().
#pragma once

#include <atomic>
#include <string>
#include <vector>

#include "ps1rt/machine.hpp"

namespace ps1rt {

class SdlFrontend {
public:
  SdlFrontend(Machine& machine, std::string title, int scale, bool fullscreen);
  ~SdlFrontend();
  SdlFrontend(const SdlFrontend&) = delete;
  SdlFrontend& operator=(const SdlFrontend&) = delete;

  // Called on the game thread, once per video frame: copies the current picture for the window.
  void publish_frame();
  // Shows pictures and handles input until the window is closed or `stop` is set. Main thread only.
  void run(const std::atomic<bool>& stop);

  // Set by the F9 key (a disc swap request); the game thread takes it with exchange(false).
  std::atomic<bool> swap_requested{false};

  // The pad bit (0 = select ... 15 = square, as Sio::set_pad) of a key name or controller button name; -1 when unmapped.
  static int pad_bit_for_name(const std::string& name);

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps1rt
