// SPDX-License-Identifier: GPL-3.0-or-later
// The window of a recompiled PlayStation or PSP player, shared by both (SDL3, OpenGL 3.3): the window and its picture, the sound device, the keyboard and the
// controllers read through the bindings of settings.toml, and the To-Recomp settings overlay (F1 or the pad's Guide button) when it was built in and the
// player was given a manifest. The console front-ends (ps1rt/runner, psprt/runner) hold one Shell and add what is theirs: where the picture and the sound come
// from and what the pad word looks like. Everything but the game thread's `note_frame` and the audio callback runs on the thread that created it.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "settings.hpp"

namespace ps2rt::sdl3 {

struct ShellOptions {
  std::string title;
  int width = 320, height = 240;   // the picture's native size: the window is this times `scale`
  double aspect = 4.0 / 3.0;       // the shape the picture is shown in
  int cli_scale = 0;               // --scale N: wins over settings.toml until the player changes that setting in the overlay (0 = not given)
  bool cli_fullscreen = false;     // --fullscreen: the same
  bool allow_restart = false;      // the overlay offers Restart (the runner calls restart_self when restart_requested())
  std::string manifest;            // the game's recomplauncher.json; empty = $TOREC_MANIFEST; neither = no overlay
  std::string data_dir;            // where settings.toml lives; empty = $RECOMPLAUNCHER_DATA; neither = no settings file
  // What the console honours (overlay capabilities, torecomp::overlay::capability): a setting the console cannot honour is hidden in the overlay.
  bool can_speed = false, can_pause = false, can_states = false, can_resolution = false, can_widescreen = false;
};

// The outcome and the description of a save state slot, in the overlay's language (`french`).
struct StateReply {
  bool ok = false;
  std::string message;
};
struct StateSlotInfo {
  bool used = false;
  std::string when;
};

// One row of the detailed statistics a console adds (label and value are in the overlay's language: `french` tells).
struct StatRow {
  std::string label, value;
  float fraction = -1.0f;
};

class Shell {
public:
  // The sound device calls this (on its own thread) for `frames` stereo frames of 16-bit samples at 44.1 kHz. Throws std::runtime_error when there is
  // no window or no OpenGL; a sound device that cannot be opened is not fatal (`audio_open()` says).
  using AudioFill = std::function<void(std::int16_t* stereo, std::uint32_t frames)>;
  Shell(const ShellOptions& options, AudioFill fill);
  ~Shell();
  Shell(const Shell&) = delete;
  Shell& operator=(const Shell&) = delete;

  // What the pad of the console sees: one bit per Action (set = held), the sticks 0..255 with 128 in the middle, the stick clicks. All at rest while the overlay is open.
  struct Pad {
    std::uint16_t actions = 0;
    std::uint8_t lx = 128, ly = 128, rx = 128, ry = 128;
    bool l3 = false, r3 = false;
  };

  // Handles the events, applies the settings that changed (the overlay's and the launcher's), reads the pad. False when the window was closed, Escape was
  // pressed with the overlay closed, or Quit was confirmed in the overlay.
  bool poll();
  const Pad& pad() const;
  // F9 was pressed since the last call (PS1: a disc swap).
  bool take_swap_request();

  // Draws the picture (RGBA bytes, `w`x`h`; null = the last one again), then the overlay, then swaps. Blocks for the display's refresh when V-Sync works.
  void present(const std::uint32_t* rgba, int w, int h);
  // The game thread published one frame of its own (the rate the statistics show).
  void note_frame();

  bool audio_open() const;
  // The console's own rows of the detailed statistics (asked about four times a second); `french` is the overlay's language.
  void set_stats(std::function<void(std::vector<StatRow>&, bool french)> provider);

  // True after Restart was confirmed in the overlay (the window then closes: poll() returns false).
  bool restart_requested() const;
  bool overlay_visible() const;
  // The speed the game runs at now (1, 2 or 4): [emulation] speed, 4 while the fast-forward control is held and the overlay is closed. Any thread.
  int speed() const;
  // The overlay is open and [emulation] pause_in_menu is on: the game and its sound stand still (the console calls this between two frames). Any thread.
  bool paused() const;
  // Live copies of [video] resolution (1..4) and aspect (true = wide), applied at the console's next frame. Any thread.
  int resolution() const;
  bool wide() const;
  // The shape the picture is shown in (the console's own, or 16:9 when wide); changes at once.
  void set_aspect(double aspect);
  // Save states: the overlay's actions and the state_save / state_load controls call these on the main thread, in the player's language.
  using StateHandler = std::function<StateReply(bool save, int slot, bool french)>;
  using StateInfoFn = std::function<StateSlotInfo(int slot, bool french)>;
  void set_state_handlers(StateHandler act, StateInfoFn info);
  // What is in effect now (the file, the command line over it until the player changes that setting).
  Settings settings() const;

  // Test aid: while a file DIR/shot exists (DIR = $PS2RT_WINDOW_SHOT) the next present writes the window, overlay included, as DIR/shot-N.ppm and removes it.
  struct Impl;

private:
  std::unique_ptr<Impl> impl_;
};

// Starts the same program again with the same arguments, once the caller has written everything it keeps (POSIX: replaces the process and does not return on
// success; Windows: runs the new process to its end and returns its exit status). Returns -1 when it cannot.
int restart_self(char** argv);

}  // namespace ps2rt::sdl3
