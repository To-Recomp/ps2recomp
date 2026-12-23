// SPDX-License-Identifier: GPL-3.0-or-later
// A line protocol to play a game headless and interactively: the runner's --control mode reads commands from stdin at frame boundaries and answers
// one line each on stdout, so a script (or a person) can look at the picture, press buttons, read and poke RAM, and decide what to do next.
//
//   run N                  run N frames, then "ok frame F"
//   press BUTTONS HOLD     hold BUTTONS (select start up right down left l r triangle circle cross square, joined by '+') for HOLD frames from now
//   shot PATH              write the current picture as PNG
//   peek ADDR LEN          "ok HEXBYTES" (guest address, 0x08... hex)
//   poke ADDR HEXBYTES     write bytes into guest memory
//   dump PATH              write the whole RAM (guest 0x08000000 on) to PATH
//   ring PATH [N]          write the last N (default 4096, at most 65536) basic blocks that ran, oldest first, one line each: the block's address and the 32
//                          registers at its entry, hex. Needs code generated with `psp-gen --trace-blocks` and PSPRT_BLOCK_RING=1; the difference between the
//                          blocks of two scenes shows which branch tells them apart (e.g. a greyed menu entry)
//   hash                   "ok HEX" picture hash
//   frame                  "ok frame F"
//   stats                  "ok name=value name=value ...": counters of the game so far (primitives drawn, the GE feature counts of PSPRT_STATS: a scene
//                          detector, e.g. `fog` grows only while a 3D map with fog is drawn)
//   quit                   end the game ("ok"); end of input does the same
// Errors answer "err MESSAGE" and the session goes on.
#pragma once
#include <iosfwd>
#include <string>
#include <utility>
#include <vector>

#include "psprt/types.hpp"

namespace psprt {

// PSP button bit for a name, 0 when unknown.
u32 button_bit(const std::string& name);

// What a control session needs from the game; Machine implements it in the runner, tests use a fake.
struct ControlHost {
  virtual ~ControlHost() = default;
  virtual u64 frame() const = 0;
  virtual void press(u32 mask, u64 hold) = 0;
  virtual bool shot(const std::string& path) = 0;
  virtual bool peek(u32 addr, u32 len, std::vector<u8>& out) = 0;
  virtual bool poke(u32 addr, const std::vector<u8>& bytes) = 0;
  virtual bool dump(const std::string& path) = 0;
  virtual bool ring(const std::string& path, u32 count) = 0;
  virtual u64 hash() = 0;
  virtual std::vector<std::pair<std::string, u64>> stats() = 0;
  virtual void quit() = 0;
};

class ControlSession {
 public:
  ControlSession(std::istream& in, std::ostream& out, ControlHost& host) : in_(in), out_(out), host_(host) {}
  // Called once per video frame (after it was shown): answers a finished `run`, then reads commands until one starts more frames or ends the game.
  void on_frame();

 private:
  void reply(const std::string& line);
  bool command(const std::string& line);  // true when frames must run before the next command
  std::istream& in_;
  std::ostream& out_;
  ControlHost& host_;
  u64 budget_ = 0;
  bool started_ = false, done_ = false;
};

}  // namespace psprt
