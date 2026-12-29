// SPDX-License-Identifier: GPL-3.0-or-later
#include "settings.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace ps2rt::sdl3 {

const char* const kActionNames[kActionCount] = {"up", "down", "left", "right", "south", "east", "west", "north", "l1", "r1", "l2", "r2", "start", "select"};

const char* const kHotkeyNames[kHotkeyCount] = {"fast_forward", "state_save", "state_load"};

bool Settings::operator==(const Settings& o) const {
  return fullscreen == o.fullscreen && scale == o.scale && linear == o.linear && volume == o.volume && device == o.device && language == o.language &&
         keys == o.keys && pad == o.pad && hot_keys == o.hot_keys && hot_pad == o.hot_pad && speed == o.speed && pause_in_menu == o.pause_in_menu &&
         state_slot == o.state_slot && resolution == o.resolution && wide == o.wide;
}

Settings default_settings() {
  Settings s;
  s.keys = {"Up", "Down", "Left", "Right", "Z", "X", "A", "S", "Q", "W", "E", "R", "Return", "Right Shift|Backspace"};
  s.pad = {"D-pad Up|Left Stick Up", "D-pad Down|Left Stick Down", "D-pad Left|Left Stick Left", "D-pad Right|Left Stick Right", "A", "B", "X", "Y", "LB", "RB", "LT", "RT", "Start", "Back"};
  s.hot_keys = {"Tab", "F5", "F7"};
  s.hot_pad = {"", "", ""};
  return s;
}

namespace {

std::string trim(const std::string& s) {
  size_t a = 0, b = s.size();
  while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r')) ++a;
  while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r')) --b;
  return s.substr(a, b - a);
}

// A TOML string at the start of `v` ("basic" with escapes or 'literal'); advances `i` past it.
bool read_string(const std::string& v, size_t& i, std::string& out) {
  if (i >= v.size() || (v[i] != '"' && v[i] != '\'')) return false;
  const char q = v[i++];
  out.clear();
  while (i < v.size() && v[i] != q) {
    if (q == '"' && v[i] == '\\' && i + 1 < v.size()) {
      const char c = v[++i];
      switch (c) {
        case 'n': out += '\n'; break;
        case 't': out += '\t'; break;
        case 'r': out += '\r'; break;
        case 'u': {  // \uXXXX as UTF-8
          unsigned cp = 0;
          for (int k = 0; k < 4 && i + 1 < v.size(); ++k) cp = cp * 16 + static_cast<unsigned>(std::strtol(std::string(1, v[++i]).c_str(), nullptr, 16));
          if (cp < 0x80) out += static_cast<char>(cp);
          else if (cp < 0x800) { out += static_cast<char>(0xC0 | (cp >> 6)); out += static_cast<char>(0x80 | (cp & 0x3F)); }
          else { out += static_cast<char>(0xE0 | (cp >> 12)); out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F)); out += static_cast<char>(0x80 | (cp & 0x3F)); }
          break;
        }
        default: out += c; break;
      }
    } else {
      out += v[i];
    }
    ++i;
  }
  if (i >= v.size()) return false;
  ++i;
  return true;
}

// The value of a line as text: a string without its quotes, an array of strings joined by '|', anything else as written (comment removed).
std::string value_text(const std::string& raw, bool& is_string) {
  const std::string v = trim(raw);
  is_string = false;
  size_t i = 0;
  std::string out;
  if (!v.empty() && (v[0] == '"' || v[0] == '\'')) {
    is_string = read_string(v, i, out);
    return out;
  }
  if (!v.empty() && v[0] == '[') {
    is_string = true;
    std::string joined;
    ++i;
    while (i < v.size() && v[i] != ']') {
      if (v[i] == '"' || v[i] == '\'') {
        if (!read_string(v, i, out)) break;
        joined += (joined.empty() ? "" : "|") + out;
      } else {
        ++i;
      }
    }
    return joined;
  }
  const size_t hash = v.find('#');
  return trim(hash == std::string::npos ? v : v.substr(0, hash));
}

bool as_bool(const std::string& t, bool& out) {
  if (t == "true") out = true;
  else if (t == "false") out = false;
  else return false;
  return true;
}

bool as_number(const std::string& t, double& out) {
  if (t.empty()) return false;
  char* end = nullptr;
  out = std::strtod(t.c_str(), &end);
  return end && *end == 0 && std::isfinite(out);
}

}  // namespace

Settings parse_settings(const std::string& text, std::string* problems) {
  Settings s = default_settings();
  std::string note;
  auto bad = [&](const std::string& key, const std::string& why) { note += key + ": " + why + "\n"; };
  std::string table;
  std::istringstream in(text);
  std::string line;
  while (std::getline(in, line)) {
    line = trim(line);
    if (line.empty() || line[0] == '#') continue;
    if (line[0] == '[') {
      const size_t close = line.find(']');
      table = close == std::string::npos ? std::string() : trim(line.substr(1, close - 1));
      continue;
    }
    // key = value; the key is bare or quoted
    std::string key;
    size_t i = 0;
    if (line[0] == '"' || line[0] == '\'') {
      if (!read_string(line, i, key)) continue;
    } else {
      const size_t eq = line.find('=');
      if (eq == std::string::npos) continue;
      key = trim(line.substr(0, eq));
      i = eq;
    }
    const size_t eq = line.find('=', i);
    if (eq == std::string::npos) continue;
    bool is_string = false;
    const std::string v = value_text(line.substr(eq + 1), is_string);
    const std::string full = table + "/" + key;
    double n = 0;
    bool b = false;
    if (full == "video/fullscreen") {
      if (as_bool(v, b)) s.fullscreen = b; else bad(full, "expected true or false");
    } else if (full == "video/scale") {
      if (as_number(v, n) && n >= 1 && n <= 6 && n == std::floor(n)) s.scale = static_cast<int>(n); else bad(full, "expected a whole number from 1 to 6");
    } else if (full == "video/filter") {
      if (is_string && (v == "nearest" || v == "linear")) s.linear = v == "linear"; else bad(full, "expected \"nearest\" or \"linear\"");
    } else if (full == "audio/volume") {
      if (as_number(v, n) && n >= 0 && n <= 1) s.volume = static_cast<float>(n); else bad(full, "expected a number from 0 to 1");
    } else if (full == "audio/device") {
      if (is_string) s.device = v; else bad(full, "expected a string");
    } else if (full == "overlay/language") {
      if (is_string) s.language = v == "fr" ? "fr" : "en"; else bad(full, "expected \"en\" or \"fr\"");
    } else if (full == "emulation/speed") {
      if (as_number(v, n) && (n == 1 || n == 2 || n == 4)) s.speed = static_cast<int>(n); else bad(full, "expected 1, 2 or 4");
    } else if (full == "emulation/pause_in_menu") {
      if (as_bool(v, b)) s.pause_in_menu = b; else bad(full, "expected true or false");
    } else if (full == "emulation/state_slot") {
      if (as_number(v, n) && n >= 1 && n <= 4 && n == std::floor(n)) s.state_slot = static_cast<int>(n); else bad(full, "expected a whole number from 1 to 4");
    } else if (full == "video/resolution") {
      if (as_number(v, n) && n >= 1 && n <= 4 && n == std::floor(n)) s.resolution = static_cast<int>(n); else bad(full, "expected a whole number from 1 to 4");
    } else if (full == "video/aspect") {
      if (is_string && (v == "original" || v == "wide")) s.wide = v == "wide"; else bad(full, "expected \"original\" or \"wide\"");
    } else if (table == "keys" || table == "pad") {
      const auto hot = std::find(std::begin(kHotkeyNames), std::end(kHotkeyNames), key);
      if (hot != std::end(kHotkeyNames)) {
        if (!is_string) { bad(full, "expected a string of names joined by |"); continue; }
        (table == "keys" ? s.hot_keys : s.hot_pad)[static_cast<size_t>(hot - std::begin(kHotkeyNames))] = v;
        continue;
      }
      const auto it = std::find(std::begin(kActionNames), std::end(kActionNames), key);
      if (it == std::end(kActionNames)) continue;
      if (!is_string) { bad(full, "expected a string of names joined by |"); continue; }
      (table == "keys" ? s.keys : s.pad)[static_cast<size_t>(it - std::begin(kActionNames))] = v;
    }
  }
  if (problems) *problems = note;
  return s;
}

Settings load_settings(const std::string& path, std::string* problems) {
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    if (problems) problems->clear();
    return default_settings();
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return parse_settings(ss.str(), problems);
}

}  // namespace ps2rt::sdl3
