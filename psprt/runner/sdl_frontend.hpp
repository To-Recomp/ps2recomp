// SPDX-License-Identifier: GPL-3.0-or-later
// Window, keyboard/controller input and sound device of a recompiled PSP game (SDL2, optional). The game runs on its own threads; this class
// runs on the main thread: it shows the pictures the game presents at each vertical blank, reports input and plays the mixed audio.
#pragma once

#include <functional>
#include <string>
#include <vector>

#include "psprt/machine.hpp"

namespace psprt {

class SdlFrontend {
public:
  SdlFrontend(std::string title, int scale, bool fullscreen);
  ~SdlFrontend();
  SdlFrontend(const SdlFrontend&) = delete;
  SdlFrontend& operator=(const SdlFrontend&) = delete;

  // Called on a game thread at every vertical blank with the picture the display shows.
  void publish_frame(const Frame& frame);
  // Called on a game thread for every block of mixed audio (44.1 kHz, 16-bit stereo).
  void queue_audio(const s16* stereo, u32 frames);
  // Shows pictures and handles input until the window is closed or `stop` returns true. `input` receives the PSP button bits and the left
  // stick (0..255, 128 centred) every iteration. Main thread only.
  void run(const std::function<bool()>& stop, const std::function<void(u32 buttons, u8 lx, u8 ly)>& input);

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace psprt
