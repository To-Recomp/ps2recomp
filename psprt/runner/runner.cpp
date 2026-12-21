// SPDX-License-Identifier: GPL-3.0-or-later
#include "runner.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include "psprt/audio.hpp"
#include "psprt/machine.hpp"
#ifdef PSPRT_SDL
#include "sdl_frontend.hpp"
#endif

namespace psprt {

namespace {

u32 button_bit(const std::string& n) {
  static const struct { const char* name; u32 bit; } k[] = {
      {"select", 0x1}, {"start", 0x8}, {"up", 0x10}, {"right", 0x20}, {"down", 0x40}, {"left", 0x80}, {"l", 0x100}, {"r", 0x200},
      {"triangle", 0x1000}, {"circle", 0x2000}, {"cross", 0x4000}, {"square", 0x8000}};
  for (const auto& e : k)
    if (n == e.name) return e.bit;
  return 0;
}

bool parse_press(const std::string& s, Press& out) {
  const auto a = s.find(':'), b = s.rfind(':');
  if (a == std::string::npos || a == b) return false;
  out.frame = std::strtoull(s.substr(0, a).c_str(), nullptr, 10);
  out.hold = std::strtoull(s.substr(b + 1).c_str(), nullptr, 10);
  out.mask = 0;
  const std::string names = s.substr(a + 1, b - a - 1);
  for (std::size_t pos = 0; pos <= names.size();) {
    const auto plus = names.find('+', pos);
    const u32 bit = button_bit(names.substr(pos, plus == std::string::npos ? std::string::npos : plus - pos));
    if (!bit) return false;
    out.mask |= bit;
    if (plus == std::string::npos) break;
    pos = plus + 1;
  }
  return true;
}

}  // namespace

int run_game(int argc, char** argv, void (*register_game)()) {
  Options o;
  bool window = true;
  std::string wav_path;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
    const char* v = nullptr;
    if (a == "--disc" && (v = next())) o.disc = v;
    else if (a == "--module" && (v = next())) o.module_path = v;
    else if (a == "--module-file" && (v = next())) o.module_file = v;
    else if (a == "--ms-root" && (v = next())) o.ms_root = v;
    else if (a == "--wav" && (v = next())) wav_path = v;
    else if (a == "--frames" && (v = next())) o.frames = std::strtoull(v, nullptr, 10);
    else if (a == "--shot" && (v = next())) o.shot = v;
    else if (a == "--dump-ram" && (v = next())) o.dump_ram = v;
    else if (a == "--shot-every" && (v = next())) {
      const std::string s = v;
      const auto c = s.find(':');
      if (c == std::string::npos) { std::fprintf(stderr, "bad --shot-every\n"); return 2; }
      o.shot_every = std::strtoull(s.substr(0, c).c_str(), nullptr, 10);
      o.shot_prefix = s.substr(c + 1);
    } else if (a == "--press" && (v = next())) {
      Press p;
      if (!parse_press(v, p)) { std::fprintf(stderr, "bad --press %s\n", v); return 2; }
      o.presses.push_back(p);
    } else if (a == "--hash-log") o.hash_log = true;
    else if (a == "--interpret") o.interpret = true;
    else if (a == "--realtime") o.realtime = true;
    else if (a == "--no-window") window = false;
    else {
      std::fprintf(stderr, "unknown or incomplete argument: %s\n", a.c_str());
      return 2;
    }
  }
  if (o.disc.empty() && o.module_file.empty()) {
    std::fprintf(stderr, "usage: %s --disc GAME.iso [--frames N] [--shot out.png] [--press FRAME:BUTTONS:HOLD]...\n", argv[0]);
    return 2;
  }
  hle_init_all();
  register_game();
  (void)window;
  // --wav: everything the game plays, mixed to 44.1 kHz stereo in virtual time, up to the machine's final clock.
  WavWriter wav;
  AudioStream audio([&wav](const s16* pcm, u32 frames) { wav.write(pcm, frames); }, [] { return g_machine ? g_machine->now_us() : 0; });
  if (!wav_path.empty()) {
    if (!wav.open(wav_path)) { std::fprintf(stderr, "cannot write %s\n", wav_path.c_str()); return 2; }
    o.audio_sink = audio.sink();
  }
  Machine machine(o);
  int status;
#ifdef PSPRT_SDL
  if (window) status = run_with_window(machine);
  else
#endif
    status = machine.run();
  if (!wav_path.empty()) {
    audio.update();
    wav.close();
  }
  return status;
}

}  // namespace psprt
