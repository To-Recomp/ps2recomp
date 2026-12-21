// SPDX-License-Identifier: GPL-3.0-or-later
// The window, the controller and the sound device of a recompiled game, on top of SDL2 (optional: built when SDL2 is found, see the
// top-level CMakeLists.txt). The emulated machine runs on its own threads; this class runs on the main thread, shows the picture of
// the GS, turns keyboard and game controller input into the pad state the IOP's pad server publishes and feeds the sound device.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

#include "ps2rt/gs.hpp"
#include "ps2rt/iop.hpp"

namespace ps2rt {

struct FrontendOptions {
  std::string title = "PS2";
  int scale = 1;           // window size = picture size * scale
  bool fullscreen = false;
};

class SdlFrontend {
public:
  SdlFrontend(Gs& gs, PadInput& pad, FrontendOptions options);
  ~SdlFrontend();
  SdlFrontend(const SdlFrontend&) = delete;
  SdlFrontend& operator=(const SdlFrontend&) = delete;

  // Called from the sound device's thread to fill `frames` stereo frames (interleaved int16, 48 kHz); returns how many were written, the
  // rest is silence.
  using AudioSource = std::function<std::size_t(std::int16_t* out, std::size_t frames)>;
  void set_audio_source(AudioSource source);

  // Shows the picture and handles input until the window is closed (returns true) or `stop` becomes true (returns false). Must be
  // called on the thread that constructed the object, which must be the main thread.
  bool run(const std::atomic<bool>& stop);

private:
  struct Impl;
  Impl* impl_;
};

// The pad word bit of a keyboard key or controller button name, exposed for the tests: bit order of the PS2 pad's 16-bit word,
// select l3 r3 start up right down left l2 r2 l1 r1 triangle circle cross square. Returns -1 for unmapped names.
int pad_bit_for_name(const std::string& name);

}  // namespace ps2rt
