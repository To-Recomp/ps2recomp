// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The program that runs a generated PSP game: loads the module from the player's disc image, maps it, and runs the machine.
//   toe_psp --disc GAME.iso [--ms-dir DIR] [--frames N] [--shot PREFIX] [--shot-every N:PREFIX] [--press FRAME:BUTTONS:HOLD] [--no-window]
// Buttons: select start up right down left l r triangle circle cross square (joined with '+').
namespace psprt {
// `register_game` is the generated library's register_<ns>(); `module_path` the module's file on the disc.
int run_game(int argc, char** argv, void (*register_game)(), const char* module_path);
}  // namespace psprt
