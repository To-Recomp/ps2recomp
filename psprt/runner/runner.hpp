// SPDX-License-Identifier: GPL-3.0-or-later
// The program that runs a recompiled PSP game: boots the module from the player's disc image into a Machine, registers the generated code,
// and runs it, headless (frame limit, screenshots, scripted input) or with a window (when built with SDL2).
#pragma once

namespace psprt {

// `register_game` is the generated `register_<ns>()`. Arguments (all optional except --disc):
//   --disc IMAGE.iso          the player's UMD image
//   --module PATH             the module on the disc (default PSP_GAME/SYSDIR/BOOT.BIN)
//   --module-file FILE        a host file holding the module instead (no disc needed; for plain ELF/PRX files kept outside the image)
//   --ms-root DIR             host directory standing for the memory stick (ms0:); save data lives in DIR/PSP/SAVEDATA
//   --frames N                stop after N video frames (default: run until the game exits)
//   --shot PATH               write the final picture as PNG
//   --shot-every N:PREFIX     write PREFIX<frame>.png every N frames (only from frame F on with --shot-from F)
//   --dump-ram PATH           write the RAM at the end
//   --press FRAME:BUTTONS:HOLD   hold BUTTONS (names joined by '+': select start up right down left l r triangle circle cross square) for HOLD
//                             frames from frame FRAME; repeatable
//   --poke FRAME:ADDR:HEXBYTES   write the bytes (e.g. 0000 for a halfword 0) at guest address ADDR (0x08... hex) when frame FRAME starts
//                             (test aid: cheats, forced game states); repeatable
//   --alias FROM=TO           serve the disc file TO whenever the game names a path ending in FROM (test aid, e.g. FROM=movie/op.pmf
//                             TO=PSP_GAME/USRDIR/movie/09.pmf); repeatable
//   --control                 play from stdin/stdout: one command per line (run N, press BUTTONS HOLD, shot PATH, peek/poke ADDR..., dump PATH,
//                             hash, quit), one answer line each; headless; see psprt/control.hpp
//   --hash-log                print "<frame> <hash>" of every displayed frame (differential checks)
//   --interpret               run everything in the interpreter instead of the generated code
//   --realtime                pace to 59.94 frames per second (always on with a window)
//   --no-window               headless even when built with SDL2
//   --window                  a window even with --frames (the run ends when the frame limit is reached or the window is closed)
//   --title TEXT              window title (default: `title` of run_game)
//   --scale N                 window size is N times 480x272 (default: `scale` of settings.toml, else 3); F11 or --fullscreen: full screen
//   --fullscreen
//   --wav PATH                write everything the game plays (44.1 kHz stereo, virtual time) as a .wav file
// Returns the process exit status.
int run_game(int argc, char** argv, void (*register_game)(), const char* title = nullptr);

}  // namespace psprt
