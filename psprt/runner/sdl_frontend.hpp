// SPDX-License-Identifier: GPL-3.0-or-later
// Window, keyboard/controller input and sound device of a recompiled PSP game (SDL2, optional). The game runs on its own threads; this class
// runs on the main thread: it shows the pictures the game publishes at each vertical blank, turns input into Machine::pad_buttons and plays the
// samples the game sends to Machine::audio_sink.
#pragma once

#include <functional>
#include <string>
#include <vector>

#include "psprt/machine.hpp"

namespace psprt {

class SdlFrontend {
public:
  SdlFrontend(Machine& machine, std::string title, int scale, bool fullscreen);
  ~SdlFrontend();
  SdlFrontend(const SdlFrontend&) = delete;
  SdlFrontend& operator=(const SdlFrontend&) = delete;

  // Called on a game thread at every vertical blank: copies the current picture for the window.
  void publish_frame();
  // Called on a game thread for every block of mixed audio (44.1 kHz, 16-bit stereo).
  void queue_audio(const s16* stereo, u32 frames);
  // Shows pictures and handles input until the window is closed or `stop` is set. Main thread only.
  void run(const std::function<bool()>& stop);

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace psprt
