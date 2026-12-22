// SPDX-License-Identifier: GPL-3.0-or-later
// Scripted pad input for the runners: timed button holds and stick positions, read from a text file or the command line. Game
// agnostic; the scripts for a title belong with that title's configuration.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace ps2rt {

// One event per line, the same words as the runner's options and the 3DS runner's `--script` format:
//   press BUTTON AT DURATION         stick X Y AT DURATION         rstick X Y AT DURATION
// each optionally followed by `every PERIOD until END`: the event repeats at AT, AT + PERIOD, ... while its start is not after END.
// BUTTON is select l3 r3 start up right down left l2 r2 l1 r1 triangle circle cross square (any case). X and Y are -128..127 from the
// middle of the left (`stick`) or right (`rstick`) stick, y up (so `stick 0 127` pushes forward). A time is seconds ("12.5") or video
// frames ("300f", a frame is 1/59.94 s of the program's own time); every time of a line may use either. `#` starts a comment, blank
// lines are ignored.
class InputScript {
public:
  struct Pad {
    std::uint16_t buttons = 0xFFFF;  // active low, the pad's 16-bit word
    std::uint8_t left_x = 0x80, left_y = 0x80, right_x = 0x80, right_y = 0x80;
    bool operator==(const Pad& o) const {
      return buttons == o.buttons && left_x == o.left_x && left_y == o.left_y && right_x == o.right_x && right_y == o.right_y;
    }
  };

  // Adds the lines of a script. On a malformed line nothing of the text is kept and `error` says which ("line N: ...").
  bool parse(const std::string& text, std::string& error);
  // The same event as the command-line `--press BUTTON AT HOLD`; false for an unknown button name.
  bool add_press(const std::string& button, double at, double hold);
  bool empty() const { return events_.empty(); }
  // What is held at `seconds`: an event holds from its start up to, not including, start + duration. Buttons of overlapping events are
  // OR-ed; of overlapping sticks the one that started last wins.
  Pad at(double seconds) const;
  // Every moment the held input may change (starts and ends of every repetition), sorted, without duplicates.
  std::vector<double> times() const;
  // Parses "12.5" or "300f"; false when the text is not a time.
  static bool parse_time(const std::string& text, double& seconds);

private:
  enum class Kind { Button, Left, Right };
  struct Event {
    Kind kind;
    int bit;
    int x, y;
    double at, duration;
  };
  std::vector<Event> events_;
};

}  // namespace ps2rt
