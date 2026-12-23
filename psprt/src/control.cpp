// SPDX-License-Identifier: GPL-3.0-or-later
#include "psprt/control.hpp"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <sstream>

namespace psprt {

u32 button_bit(const std::string& n) {
  static const struct { const char* name; u32 bit; } k[] = {
      {"select", 0x1}, {"start", 0x8}, {"up", 0x10}, {"right", 0x20}, {"down", 0x40}, {"left", 0x80}, {"l", 0x100}, {"r", 0x200},
      {"triangle", 0x1000}, {"circle", 0x2000}, {"cross", 0x4000}, {"square", 0x8000}};
  for (const auto& e : k)
    if (n == e.name) return e.bit;
  return 0;
}

void ControlSession::reply(const std::string& line) { out_ << line << std::endl; }

namespace {
bool parse_u(const std::string& s, u64& v) {
  if (s.empty()) return false;
  char* end = nullptr;
  v = std::strtoull(s.c_str(), &end, 0);
  return *end == 0;
}
bool parse_hex(const std::string& s, std::vector<u8>& out) {
  if (s.empty() || s.size() % 2) return false;
  out.clear();
  for (size_t i = 0; i < s.size(); i += 2) {
    if (!std::isxdigit(static_cast<unsigned char>(s[i])) || !std::isxdigit(static_cast<unsigned char>(s[i + 1]))) return false;
    out.push_back(static_cast<u8>(std::strtoul(s.substr(i, 2).c_str(), nullptr, 16)));
  }
  return true;
}
}  // namespace

bool ControlSession::command(const std::string& line) {
  std::istringstream ss(line);
  std::string cmd, a, b;
  ss >> cmd >> a >> b;
  if (cmd.empty()) return false;
  if (cmd == "run") {
    u64 n;
    if (!parse_u(a, n) || n == 0) { reply("err run needs a positive frame count"); return false; }
    budget_ = n;
    return true;
  }
  if (cmd == "press") {
    u32 mask = 0;
    u64 hold;
    bool ok = parse_u(b, hold) && hold > 0 && !a.empty();
    for (size_t pos = 0; ok && pos <= a.size();) {
      const auto plus = a.find('+', pos);
      const u32 bit = button_bit(a.substr(pos, plus == std::string::npos ? std::string::npos : plus - pos));
      if (!bit) ok = false;
      mask |= bit;
      if (plus == std::string::npos) break;
      pos = plus + 1;
    }
    if (!ok) { reply("err press BUTTONS HOLD (buttons joined by +)"); return false; }
    host_.press(mask, hold);
    reply("ok");
  } else if (cmd == "shot") {
    reply(!a.empty() && host_.shot(a) ? "ok" : "err cannot write the picture");
  } else if (cmd == "peek") {
    u64 addr, len;
    std::vector<u8> bytes;
    if (!parse_u(a, addr) || !parse_u(b, len) || len == 0 || len > (1u << 20) || !host_.peek(static_cast<u32>(addr), static_cast<u32>(len), bytes)) {
      reply("err peek ADDR LEN (main RAM or VRAM, at most 1 MiB)");
      return false;
    }
    static const char* digits = "0123456789abcdef";
    std::string hex = "ok ";
    for (u8 v : bytes) { hex += digits[v >> 4]; hex += digits[v & 15]; }
    reply(hex);
  } else if (cmd == "poke") {
    u64 addr;
    std::vector<u8> bytes;
    reply(parse_u(a, addr) && parse_hex(b, bytes) && host_.poke(static_cast<u32>(addr), bytes) ? "ok" : "err poke ADDR HEXBYTES (main RAM or VRAM)");
  } else if (cmd == "dump") {
    reply(!a.empty() && host_.dump(a) ? "ok" : "err cannot write the dump");
  } else if (cmd == "ring") {
    u64 n = 4096;
    std::string extra;
    ss >> extra;
    if (!b.empty() && !parse_u(b, n)) n = 0;
    reply(!a.empty() && n > 0 && n <= 65536 && extra.empty() && host_.ring(a, static_cast<u32>(n)) ? "ok"
                                                                                                   : "err ring PATH [N]: needs PSPRT_BLOCK_RING=1 and code from psp-gen --trace-blocks");
  } else if (cmd == "hash") {
    char buf[32];
    std::snprintf(buf, sizeof buf, "ok %016llx", static_cast<unsigned long long>(host_.hash()));
    reply(buf);
  } else if (cmd == "stats") {
    std::string line = "ok";
    for (const auto& [name, n] : host_.stats()) {
      std::string key = name;
      for (char& c : key)
        if (c == ' ') c = '_';
      line += " " + key + "=" + std::to_string(n);
    }
    reply(line);
  } else if (cmd == "frame") {
    reply("ok frame " + std::to_string(host_.frame()));
  } else if (cmd == "quit") {
    host_.quit();
    done_ = true;
    reply("ok");
    return true;
  } else {
    reply("err unknown command " + cmd);
  }
  return false;
}

void ControlSession::on_frame() {
  if (done_) return;
  if (budget_ > 0 && --budget_ > 0) return;
  if (started_) reply("ok frame " + std::to_string(host_.frame()));
  started_ = true;
  std::string line;
  while (std::getline(in_, line)) {
    if (command(line)) return;
  }
  host_.quit();  // end of input
  done_ = true;
}

}  // namespace psprt
