// SPDX-License-Identifier: GPL-3.0-or-later
// settings.toml as the players read it: defaults, every key, a wrong value left at its default, the spellings the overlay and the launcher write.
#include <cstdio>
#include <string>

#include "settings.hpp"

using namespace ps2rt::sdl3;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

int main() {
  // The manifest's defaults (top-recomp packaging/recomplauncher.json).
  const Settings d = default_settings();
  CHECK(!d.fullscreen && d.scale == 3 && !d.linear && d.volume == 1.0f && d.device.empty() && d.language == "en");
  CHECK(d.keys[kSouth] == "Z" && d.keys[kSelect] == "Right Shift|Backspace" && d.pad[kSouth] == "A" && d.pad[kUp] == "D-pad Up|Left Stick Up");
  CHECK(parse_settings("") == d);

  std::string problems;
  const Settings s = parse_settings(
      "# the player's file\n[video]\nfullscreen = true # a comment\nscale = 5\nfilter = \"linear\"\nstats = \"fps\"\n"
      "[audio]\nvolume = 0.25\ndevice = \"Speakers (Realtek)\"\n[overlay]\nlanguage = \"fr\"\n"
      "[keys]\nsouth = \"Space|Z\"\nstart = \"\"\n[pad]\neast = [\"X\", \"Y\"]\n",
      &problems);
  CHECK(problems.empty());
  CHECK(s.fullscreen && s.scale == 5 && s.linear && s.volume == 0.25f && s.device == "Speakers (Realtek)" && s.language == "fr");
  CHECK(s.keys[kSouth] == "Space|Z");
  CHECK(s.keys[kStart].empty());  // an empty string means "not bound", not "the default"
  CHECK(s.keys[kEast] == "X");    // untouched
  CHECK(s.pad[kEast] == "X|Y");   // an array reads as the same list

  // A value that is the wrong type or out of range keeps its default and is reported; the rest of the file still counts.
  const Settings bad = parse_settings("[video]\nscale = 9\nfullscreen = \"yes\"\nfilter = \"cubic\"\n[audio]\nvolume = 1.5\n[keys]\nnorth = \"Q\"\n", &problems);
  CHECK(bad.scale == 3 && !bad.fullscreen && !bad.linear && bad.volume == 1.0f && bad.keys[kNorth] == "Q");
  CHECK(problems.find("video/scale") != std::string::npos && problems.find("video/fullscreen") != std::string::npos &&
        problems.find("video/filter") != std::string::npos && problems.find("audio/volume") != std::string::npos);

  // What the overlay writes for a key that is not a plain word is quoted; CRLF line ends and a missing file are fine.
  CHECK(parse_settings("[video]\r\nscale = 2\r\n").scale == 2);
  CHECK(load_settings("/nonexistent/settings.toml") == d);

  // The emulation keys (absent = the defaults the manifest gives), their ranges, and the player's own controls.
  CHECK(d.speed == 1 && d.pause_in_menu && d.state_slot == 1 && d.resolution == 1 && !d.wide);
  CHECK(d.hot_keys[kFastForward] == "Tab" && d.hot_keys[kStateSave] == "F5" && d.hot_keys[kStateLoad] == "F7" && d.hot_pad[kFastForward].empty());
  const Settings e = parse_settings(
      "[emulation]\nspeed = 4\npause_in_menu = false\nstate_slot = 3\n[video]\nresolution = 2\naspect = \"wide\"\n[keys]\nfast_forward = \"Shift|Space\"\nstate_load = \"F8\"\n[pad]\nstate_save = [\"LB\"]\n",
      &problems);
  CHECK(problems.empty());
  CHECK(e.speed == 4 && !e.pause_in_menu && e.state_slot == 3 && e.resolution == 2 && e.wide);
  CHECK(e.hot_keys[kFastForward] == "Shift|Space" && e.hot_keys[kStateSave] == "F5" && e.hot_keys[kStateLoad] == "F8" && e.hot_pad[kStateSave] == "LB");
  const Settings eb = parse_settings("[emulation]\nspeed = 3\nstate_slot = 5\n[video]\nresolution = 0\naspect = \"stretch\"\n", &problems);
  CHECK(eb.speed == 1 && eb.state_slot == 1 && eb.resolution == 1 && !eb.wide);
  CHECK(problems.find("emulation/speed") != std::string::npos && problems.find("emulation/state_slot") != std::string::npos &&
        problems.find("video/resolution") != std::string::npos && problems.find("video/aspect") != std::string::npos);

  if (g_failures) return 1;
  std::puts("settings tests passed");
  return 0;
}
