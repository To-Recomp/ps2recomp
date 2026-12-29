// SPDX-License-Identifier: GPL-3.0-or-later
// Window, keyboard/controller input and sound device of a recompiled PSP game (SDL3 and OpenGL, optional; sdl3/shell.hpp does the window, the sound device, the bindings of settings.toml and the settings overlay). The game runs on its own threads; this class
// runs on the main thread: it shows the pictures the game presents at each vertical blank, reports input and plays the mixed audio.
#pragma once

#include <functional>
#include <utility>
#include <memory>
#include <string>
#include <vector>

#include "psprt/machine.hpp"

namespace psprt {

class SdlFrontend {
public:
  // `scale` 0 and `fullscreen` false = what settings.toml says (the command line wins over it until the player changes that setting in the overlay).
  // Throws std::runtime_error when there is no window or no OpenGL 3.3.
  SdlFrontend(std::string title, int scale, bool fullscreen, bool allow_restart, bool can_states);
  ~SdlFrontend();
  SdlFrontend(const SdlFrontend&) = delete;
  SdlFrontend& operator=(const SdlFrontend&) = delete;

  // Called on a game thread at every vertical blank with the picture the display shows.
  void publish_frame(const Frame& frame);
  // Called on a game thread for every block of mixed audio (44.1 kHz, 16-bit stereo).
  void queue_audio(const s16* stereo, u32 frames);
  // Called on the game thread once per frame after its sound was queued: waits until the next frame is due. The sound device's clock paces the
  // game while it plays; a wall clock at 59.94 frames per second does before the device starts and without one.
  void pace();
  // The player's own controls (sdl3/shell.hpp): the speed the game runs at now (1, 2 or 4) and whether the overlay holds the game still. Any thread.
  int speed() const;
  // Save states: see ps1rt's SdlFrontend. `job_pending` says a state action waits for the machine, which then runs on (and the pause goes on afterwards).
  using StateAct = std::function<std::pair<bool, std::string>(bool save, int slot, bool french)>;
  using StateInfo = std::function<std::pair<bool, std::string>(int slot, bool french)>;
  void set_state_hooks(StateAct act, StateInfo info);
  void set_job_pending(std::function<bool()> pending);
  int resolution() const;  // [video] resolution 1..4
  bool paused() const;
  // Shows pictures and handles input until the window is closed or `stop` returns true. `input` receives the PSP button bits and the left
  // stick (0..255, 128 centred) every iteration. Main thread only.
  void run(const std::function<bool()>& stop, const std::function<void(u32 buttons, u8 lx, u8 ly)>& input);
  // Restart was confirmed in the overlay: `run` returned for that reason.
  bool restart_requested() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace psprt
