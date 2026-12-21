// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The whole emulated PSP: memory, the disc, display and controller state, and the kernel's objects (see kernel.hpp).
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "psprt/cpu.hpp"

namespace ps2rt { class Disc; }

namespace psprt {

struct Machine {
  std::vector<u8> ram, vram, scratch;
  ps2rt::Disc* disc = nullptr;
  std::string ms_dir;  // host directory behind ms0:/ (memory stick: saves)

  // Display (sceDisplay): what the game last set.
  u32 fb_addr = kVramBase, fb_stride = 512, fb_format = 3;
  int display_mode = 0, display_w = 480, display_h = 272;
  u64 vcount = 0;

  // Controller (sceCtrl), driven by the runner.
  u32 pad_buttons = 0;      // what the game sees: window_buttons plus the scripted presses (--press)
  u32 window_buttons = 0;   // keyboard / controller of the window
  u8 pad_lx = 128, pad_ly = 128;

  // Receives everything sceAudio plays: interleaved stereo s16 at 44.1 kHz, in virtual time order (see audio.hpp).
  std::function<void(const s16* stereo, u32 frames)> audio_sink;

  // Called at every vertical blank, on the thread that runs the kernel's clock.
  std::function<void(Machine&)> on_vblank;

  Machine();
};

extern Machine* g_machine;

}  // namespace psprt
