// SPDX-License-Identifier: GPL-3.0-or-later
#include "runner.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cctype>
#include <cstring>
#include <memory>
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

bool parse_poke(const std::string& s, Poke& out) {
  const auto a = s.find(':'), b = s.rfind(':');
  if (a == std::string::npos || a == b || b + 1 >= s.size() || (s.size() - b - 1) % 2) return false;
  out.frame = std::strtoull(s.substr(0, a).c_str(), nullptr, 10);
  out.addr = static_cast<u32>(std::strtoul(s.substr(a + 1, b - a - 1).c_str(), nullptr, 0));
  out.bytes.clear();
  for (std::size_t i = b + 1; i < s.size(); i += 2) {
    const std::string h = s.substr(i, 2);
    if (!std::isxdigit(static_cast<unsigned char>(h[0])) || !std::isxdigit(static_cast<unsigned char>(h[1]))) return false;
    out.bytes.push_back(static_cast<u8>(std::strtoul(h.c_str(), nullptr, 16)));
  }
  return !out.bytes.empty();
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

int run_game(int argc, char** argv, void (*register_game)(), const char* title) {
  Options o;
  bool window = true, force_window = false, fullscreen = false;
  int scale = 2;
  std::string window_title = title ? title : "PlayStation Portable";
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
    } else if (a == "--shot-from" && (v = next())) {
      o.shot_from = std::strtoull(v, nullptr, 10);
    } else if (a == "--press" && (v = next())) {
      Press p;
      if (!parse_press(v, p)) { std::fprintf(stderr, "bad --press %s\n", v); return 2; }
      o.presses.push_back(p);
    } else if (a == "--poke" && (v = next())) {
      Poke k;
      if (!parse_poke(v, k)) { std::fprintf(stderr, "bad --poke %s\n", v); return 2; }
      o.pokes.push_back(std::move(k));
    } else if (a == "--alias" && (v = next())) {
      const std::string s = v;
      const auto eq = s.find('=');
      if (eq == std::string::npos || eq == 0 || eq + 1 == s.size()) { std::fprintf(stderr, "bad --alias %s\n", v); return 2; }
      o.aliases.emplace_back(s.substr(0, eq), s.substr(eq + 1));
    } else if (a == "--hash-log") o.hash_log = true;
    else if (a == "--interpret") o.interpret = true;
    else if (a == "--realtime") o.realtime = true;
    else if (a == "--no-window") window = false;
    else if (a == "--window") force_window = true;
    else if (a == "--fullscreen") fullscreen = true;
    else if (a == "--scale" && (v = next())) scale = std::max(1, std::atoi(v));
    else if (a == "--title" && (v = next())) window_title = v;
    else {
      std::fprintf(stderr, "unknown or incomplete argument: %s\n", a.c_str());
      return 2;
    }
  }
  if (o.disc.empty() && o.module_file.empty()) {
    std::fprintf(stderr, "usage: %s --disc GAME.iso [--frames N] [--shot out.png] [--press FRAME:BUTTONS:HOLD]...\n", argv[0]);
    return 2;
  }
  const auto t0 = std::chrono::steady_clock::now();
  hle_init_all();
  register_game();
  // --wav: everything the game plays, mixed to 44.1 kHz stereo in virtual time, up to the machine's final clock.
  WavWriter wav;
  bool use_window = false;
#ifdef PSPRT_SDL
  std::unique_ptr<SdlFrontend> ui;
  if (window && (!o.frames || force_window)) {  // a run with a frame limit is a test run: no window unless --window
    try {
      ui = std::make_unique<SdlFrontend>(window_title, scale, fullscreen);
      use_window = true;
      o.realtime = true;
    } catch (const std::exception& e) {
      std::fprintf(stderr, "no window: %s\n", e.what());
    }
  }
#else
  (void)window;
#endif
  AudioStream audio(
      [&](const s16* pcm, u32 frames) {
        if (!wav_path.empty()) wav.write(pcm, frames);
#ifdef PSPRT_SDL
        if (ui) ui->queue_audio(pcm, frames);
#endif
      },
      [] { return g_machine ? g_machine->now_us() : 0; });
  if (!wav_path.empty() && !wav.open(wav_path)) { std::fprintf(stderr, "cannot write %s\n", wav_path.c_str()); return 2; }
  if (!wav_path.empty() || use_window) o.audio_sink = audio.sink();
  Machine machine(o);
  int status = 0;
#ifdef PSPRT_SDL
  if (ui) {
    machine.present = [&](const Frame& f) {
      ui->publish_frame(f);
      audio.update();
    };
    std::atomic<bool> finished{false};
    std::thread game([&] {
      status = machine.run();
      finished = true;
    });
    ui->run([&] { return finished.load(); }, [&](u32 buttons, u8 lx, u8 ly) {
      machine.pad_buttons = buttons;
      machine.pad_lx = lx;
      machine.pad_ly = ly;
    });
    if (!finished) {  // the window was closed: stop the machine and wait for it
      machine.stop_flag = true;
      game.join();
    } else {
      game.join();
    }
  } else
#endif
    status = machine.run();
  if (o.realtime) {
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::fprintf(stderr, "ran %.2f s, %llu frames (%.2f frames per second)\n", secs, static_cast<unsigned long long>(machine.frames_shown),
                 secs > 0 ? static_cast<double>(machine.frames_shown) / secs : 0.0);
  }
  if (!wav_path.empty()) {
    audio.update();
    wav.close();
  }
  return status;
}

}  // namespace psprt
