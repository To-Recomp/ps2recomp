// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/input_script.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <sstream>

namespace ps2rt {

namespace {

constexpr double kFrameSeconds = 1.0 / 59.94;
constexpr std::size_t kMaxEvents = 1u << 22;  // a script that repeats a tap every millisecond for hours is a typo

int button_bit(const std::string& name) {
  static const char* const names[16] = {"select", "l3", "r3", "start", "up", "right", "down", "left", "l2", "r2", "l1", "r1", "triangle", "circle", "cross", "square"};
  std::string lower = name;
  for (char& c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  for (int b = 0; b < 16; ++b) {
    if (lower == names[b]) return b;
  }
  return -1;
}

bool parse_int(const std::string& text, int lo, int hi, int& out) {
  char* end = nullptr;
  const long v = std::strtol(text.c_str(), &end, 10);
  if (text.empty() || *end != 0 || v < lo || v > hi) return false;
  out = static_cast<int>(v);
  return true;
}

std::uint8_t axis(int v) { return static_cast<std::uint8_t>(std::min(255, std::max(0, 0x80 + v))); }

}  // namespace

bool InputScript::parse_time(const std::string& text, double& seconds) {
  if (text.empty()) return false;
  char* end = nullptr;
  const double v = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || v < 0 || v != v) return false;
  if (*end == 'f' && end[1] == 0) {
    seconds = v * kFrameSeconds;
    return true;
  }
  if (*end != 0) return false;
  seconds = v;
  return true;
}

bool InputScript::add_press(const std::string& button, double at, double hold) {
  const int bit = button_bit(button);
  if (bit < 0) return false;
  events_.push_back({Kind::Button, bit, 0, 0, at, hold});
  return true;
}

bool InputScript::parse(const std::string& text, std::string& error) {
  std::vector<Event> added;
  std::istringstream in(text);
  std::string line;
  int number = 0;
  const auto fail = [&](const std::string& why) {
    error = "line " + std::to_string(number) + ": " + why;
    return false;
  };
  while (std::getline(in, line)) {
    ++number;
    const std::size_t hash = line.find('#');
    if (hash != std::string::npos) line.resize(hash);
    std::istringstream words(line);
    std::vector<std::string> w;
    for (std::string s; words >> s;) w.push_back(s);
    if (w.empty()) continue;
    std::string cmd = w[0];
    for (char& c : cmd) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    Event e{};
    std::size_t next;
    if (cmd == "press") {
      if (w.size() < 4) return fail("press BUTTON AT DURATION");
      e.kind = Kind::Button;
      e.bit = button_bit(w[1]);
      if (e.bit < 0) return fail("unknown button " + w[1]);
      next = 4;
    } else if (cmd == "stick" || cmd == "rstick") {
      if (w.size() < 5) return fail(cmd + " X Y AT DURATION");
      e.kind = cmd == "stick" ? Kind::Left : Kind::Right;
      int y;
      if (!parse_int(w[1], -128, 127, e.x) || !parse_int(w[2], -128, 127, y)) return fail("stick positions are -128..127");
      e.y = -y;  // y up on the command line, down on the pad
      next = 5;
    } else {
      return fail("unknown command " + w[0]);
    }
    if (!parse_time(w[next - 2], e.at) || !parse_time(w[next - 1], e.duration)) return fail("bad time");
    double period = 0, until = 0;
    if (w.size() > next) {
      if (w.size() != next + 4 || w[next] != "every" || w[next + 2] != "until") return fail("expected `every PERIOD until END`");
      if (!parse_time(w[next + 1], period) || !parse_time(w[next + 3], until)) return fail("bad time");
      if (period <= 0) return fail("the period must be positive");
    }
    if (period > 0) {
      for (std::size_t k = 0;; ++k) {
        const double start = e.at + static_cast<double>(k) * period;
        if (start > until) break;
        if (added.size() >= kMaxEvents) return fail("too many repetitions");
        Event r = e;
        r.at = start;
        added.push_back(r);
      }
    } else {
      added.push_back(e);
    }
  }
  events_.insert(events_.end(), added.begin(), added.end());
  return true;
}

InputScript::Pad InputScript::at(double t) const {
  Pad p;
  double left_start = -1, right_start = -1;
  for (const Event& e : events_) {
    if (!(t >= e.at && t < e.at + e.duration)) continue;
    switch (e.kind) {
      case Kind::Button: p.buttons = static_cast<std::uint16_t>(p.buttons & ~(1u << e.bit)); break;
      case Kind::Left:
        if (e.at >= left_start) { left_start = e.at; p.left_x = axis(e.x); p.left_y = axis(e.y); }
        break;
      case Kind::Right:
        if (e.at >= right_start) { right_start = e.at; p.right_x = axis(e.x); p.right_y = axis(e.y); }
        break;
    }
  }
  return p;
}

std::vector<double> InputScript::times() const {
  std::vector<double> t;
  t.reserve(events_.size() * 2);
  for (const Event& e : events_) {
    t.push_back(e.at);
    t.push_back(e.at + e.duration);
  }
  std::sort(t.begin(), t.end());
  t.erase(std::unique(t.begin(), t.end()), t.end());
  return t;
}

}  // namespace ps2rt
