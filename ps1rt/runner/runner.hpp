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
//   --shot-vram PATH          write the whole 1024x512 VRAM as PNG at the end
//   --dump-ram PATH           write the 2 MiB of main RAM at the end
//   --shot-every N:PREFIX     write PREFIX<frame>.png every N frames
//   --press FRAME:BUTTONS:HOLD   hold BUTTONS (names joined by '+': select l3 r3 start up right down left l2 r2 l1 r1 triangle circle
//                             cross square) for HOLD frames from frame FRAME; repeatable
//   --poke FRAME:ADDR:VALUE[:BYTES]   write VALUE (1, 2 or 4 bytes, default 4) to main RAM at the start of frame FRAME; repeatable (a cheat to
//                             reach a state)
//   --pc-ring FRAME           at frame FRAME print the addresses (with counts) of the last 4096 interpreted instructions and the registers; only
//                             code that runs in the interpreter is seen (use with --interpret); repeatable
//   --pc-hist FRAME:COUNT:PATH   count how often the interpreter ran each address during COUNT frames from FRAME and write "address count"
//                             lines to PATH (interpreted code only; PS1RT_INTERP_RANGE=0xLO-0xHI makes a range of the generated code interpreted)
//   --shot-at FRAME:PATH      write the picture of frame FRAME as PNG; repeatable
//   --dump-ram-at FRAME:PATH  write the 2 MiB of main RAM at frame FRAME; repeatable (diff two of them to find what a menu or a flag reads)
//   --watch ADDR[:LEN[:MODE]]   report every access to LEN bytes (default 4) of main RAM at ADDR on stderr, with frame, cycles, old->new value, ra and sp
//                             and, in the interpreter, the pc: MODE is any of r (loads), w (stores and DMA/kernel writes, default), c (stores that
//                             change the bytes); repeatable. Generated code reports no pc: run with --interpret for it (the two engines agree)
//   --watch-frames FIRST:LAST   only watch in those frames (default all); --watch-max N   print at most N hits (default 2000), then only count
//   --realtime                pace to 60 frames per second (always on with a window)
//   --trace                   print the interrupt controller and CPU state once per frame to stderr
//   --peek ADDR[:WORDS]       print WORDS words of memory at ADDR once per frame (repeatable)
//   --interpret               do not register the generated code: everything runs in the interpreter
//   --hash-log PATH           one line per frame (picture hash, audio hash of 735 frames, cycles, ra) for comparing two runs
//   --title TEXT              window title (default: `title` of run_game, else "PlayStation")
//   --wav PATH                headless: write the sound the game makes (44.1 kHz stereo, 735 frames per video frame) as a .wav file
//   --scale N                 window size is N times 320x240 (default: `scale` of settings.toml, else 3); F11 or --fullscreen: full screen
//   --serve PATH:FRAME        (POSIX) at the end of frame FRAME stop and listen on the Unix socket PATH. A client sends the arguments of one run
//                             (one per line, a blank line ends the request; "--stop" ends the server); the server forks and the child, whose output
//                             is the connection, continues from the machine as it is (a fork is a snapshot of the memory, every device and the native
//                             stack of generated code). Frame numbers stay absolute; --memcard-a/-b swap the card at the start of the child's run.
//   --data DIR                the data folder (default $RECOMPLAUNCHER_DATA): save states live in DIR/states/
//   --save-state FRAME:SLOT   at the end of frame FRAME write the machine to save state slot SLOT (1..4); repeatable
//   --load-state SLOT         start from save state SLOT instead of booting (a new process continues exactly where the state was taken)
//   --resolution N            internal render scale 1..4 for pictures, shots and hashes of a headless run (a window follows [video] resolution of settings.toml)
//   --fullscreen
//   --cpi N                   cycles charged per instruction (default 3)
//   --no-window               headless even when built with SDL2 (a window is the default when it is)
// Returns the process exit status.
int run_game(int argc, char** argv, void (*register_game)(), const char* title = nullptr);

}  // namespace ps1rt
