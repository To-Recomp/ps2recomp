// SPDX-License-Identifier: GPL-3.0-or-later
// The window, the controller and the sound device of a recompiled game, on top of SDL2 (optional: built when SDL2 is found, see the
// top-level CMakeLists.txt). The emulated machine runs on its own threads; this class runs on the main thread, shows the picture of
// the GS, turns keyboard and game controller input into the pad state the IOP's pad server publishes and feeds the sound device.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "ps2rt/gs.hpp"
#include "ps2rt/iop.hpp"

namespace ps2rt {

struct FrontendOptions {
  std::string title = "PS2";
  int scale = 1;           // window size = picture size * scale
  bool fullscreen = false;
  // Called about once a second on the window's thread: a non-empty result becomes the window title (the runner puts the speed there).
  std::function<std::string()> status;
  // A window with an OpenGL 3.3 core context of its own, which the host GS backend draws with and presents on (take_gl_host()); the
  // constructor throws when the window or the context cannot be made, and the caller can try again without. Without it the window uses
  // SDL's renderer and shows pictures composed from local memory.
  bool opengl = false;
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

  // The window's context, for make_gl_backend(): the backend then draws on it and shows the picture straight from its own surfaces.
  // Null unless FrontendOptions::opengl was set; can be taken once. The context lives as long as the host (the backend that owns it);
  // the front end's destructor takes the backend away from the Gs it was built for before it closes the window.
  std::unique_ptr<GlHost> take_gl_host();

  // Distinct pictures composed and put on the screen so far (the window repeats the last one while the GS draws nothing new); read from
  // any thread.
  const std::atomic<std::uint64_t>& presented() const;

  // What the sound device did since it was opened, one line: the driver, the rate, how much sound it asked for in how much wall time and
  // how much of that the machine could not supply (played as silence). A device that takes samples at the rate is "asked for" = "run time".
  // Empty without a sound device. Read from any thread.
  std::string audio_report() const;

private:
  struct Impl;
  Impl* impl_;
};

// The pad word bit of a keyboard key or controller button name, exposed for the tests: bit order of the PS2 pad's 16-bit word,
// select l3 r3 start up right down left l2 r2 l1 r1 triangle circle cross square. Returns -1 for unmapped names.
int pad_bit_for_name(const std::string& name);

}  // namespace ps2rt
