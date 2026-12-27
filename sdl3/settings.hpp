// SPDX-License-Identifier: GPL-3.0-or-later
// The player's settings: <data>/settings.toml, the file the To-Recomp launcher and the in-game overlay edit (the keys are those of the manifest the
// archive carries, packaging/recomplauncher.json of top-recomp). No SDL here: the window layer (shell.cpp) applies what this reads.
#pragma once

#include <array>
#include <string>

namespace ps2rt::sdl3 {

// The controls of one list serve every console, by position: a console ignores the actions it lacks (PSP: l2, r2).
enum Action { kUp, kDown, kLeft, kRight, kSouth, kEast, kWest, kNorth, kL1, kR1, kL2, kR2, kStart, kSelect, kActionCount };
extern const char* const kActionNames[kActionCount];  // "up", "down", ... the key of [keys] and [pad]

struct Settings {
  bool fullscreen = false;            // [video] fullscreen
  int scale = 3;                      // [video] scale: the window is the picture times this (1..6)
  bool linear = false;                // [video] filter: "nearest" (false) or "linear"
  float volume = 1.0f;                // [audio] volume, 0..1 (the gain is its square)
  std::string device;                 // [audio] device: a playback device name, empty = the system's
  std::string language = "en";        // [overlay] language: "en" or "fr"
  std::array<std::string, kActionCount> keys;  // [keys] <action>: SDL key names joined by '|'
  std::array<std::string, kActionCount> pad;   // [pad] <action>: gamepad input names joined by '|'

  bool operator==(const Settings& o) const;
  bool operator!=(const Settings& o) const { return !(*this == o); }
};

// What the manifest says when the file lacks a key.
Settings default_settings();

// The settings of `text` (the content of a settings.toml) over the defaults. A value of the wrong type or out of range is left at its default and
// reported in `problems` (one line each); an unreadable line is skipped.
Settings parse_settings(const std::string& text, std::string* problems = nullptr);

// Reads `path`; a missing file gives the defaults.
Settings load_settings(const std::string& path, std::string* problems = nullptr);

}  // namespace ps2rt::sdl3
