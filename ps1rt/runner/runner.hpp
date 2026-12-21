// SPDX-License-Identifier: GPL-3.0-or-later
// The program that runs a recompiled PlayStation 1 game: boots the executable from the player's disc image into a Machine, registers the
// generated code, and runs it, headless (frame limit, screenshots, scripted input) or with a window (front-end, when built).
#pragma once

namespace ps1rt {

// `register_game` is the generated `register_<ns>()`: it passes the function tables and overlays to ps1rt::register_functions /
// register_overlay. Arguments (all optional except --disc):
//   --disc IMAGE.cue          the player's disc image
//   --exe NAME                executable on the disc (default: the BOOT line of SYSTEM.CNF)
//   --memcard-a PATH, --memcard-b PATH   memory card images (created when missing)
//   --frames N                stop after N video frames (default: run until the game returns)
//   --shot PATH               write the final picture as PNG
//   --shot-every N:PREFIX     write PREFIX<frame>.png every N frames
//   --press FRAME:BUTTONS:HOLD   hold BUTTONS (names joined by '+': select l3 r3 start up right down left l2 r2 l1 r1 triangle circle
//                             cross square) for HOLD frames from frame FRAME; repeatable
//   --realtime                pace to 60 frames per second (always on with a window)
//   --no-window               headless even when built with SDL2 (a window is the default when it is)
// Returns the process exit status.
int run_game(int argc, char** argv, void (*register_game)());

}  // namespace ps1rt
