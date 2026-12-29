// SPDX-License-Identifier: GPL-3.0-or-later
#include "runner.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cctype>
#include <condition_variable>
#include <cstring>
#include <iostream>
#include <mutex>
#include <memory>
#include <string>
#include <thread>

#include "psprt/audio.hpp"
#include "psprt/control.hpp"
#include "psprt/ge.hpp"
#include "psprt/machine.hpp"
#include "ps2rt/state_file.hpp"
#ifdef PSPRT_SDL
#include "sdl_frontend.hpp"
#include "shell.hpp"
#endif

namespace psprt {

namespace {

constexpr u32 kStateVersion = 1;  // the layout Machine::sync writes: bump with every change to it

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

// Everything of a run; `restart` is set when the player confirmed Restart in the overlay (run_game then starts the program again, once every local is gone).
static int run_once(int argc, char** argv, void (*register_game)(), const char* title, bool& restart) {
  Options o;
  bool window = true, force_window = false, fullscreen = false;
  int scale = 0;  // 0: what settings.toml says (video/scale)
  std::string window_title = title ? title : "PlayStation Portable";
  std::string wav_path;
  bool control = false;
  std::string data_dir;
  int load_slot = 0;
  std::vector<std::pair<u64, int>> save_states;  // --save-state FRAME:SLOT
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
    else if (a == "--resolution" && (v = next())) o.resolution = std::max(1, std::min(4, std::atoi(v)));
    else if (a == "--interpret") o.interpret = true;
    else if (a == "--data" && (v = next())) data_dir = v;
    else if (a == "--load-state" && (v = next())) load_slot = std::atoi(v);
    else if (a == "--save-state" && (v = next())) {
      const std::string s = v;
      const auto c = s.find(':');
      if (c == std::string::npos) { std::fprintf(stderr, "bad --save-state (FRAME:SLOT)\n"); return 2; }
      save_states.emplace_back(std::strtoull(s.substr(0, c).c_str(), nullptr, 10), std::atoi(s.c_str() + c + 1));
    }
    else if (a == "--control") control = true;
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
  if (control && !force_window) window = false;  // a session is driven by commands, not by a person at a window
  const auto t0 = std::chrono::steady_clock::now();
  hle_init_all();
  register_game();
  // Save states: <data>/states/psp-slot<N>.state, written and loaded at the machine's service points (see docs/adr/0013).
  if (data_dir.empty())
    if (const char* d = std::getenv("RECOMPLAUNCHER_DATA")) data_dir = d;
  const ModuleDesc* module = registered_module();
  const ps2rt::StateFiles states(data_dir, "psp", module ? module->text_hash : 0, kStateVersion);
  if (load_slot) {
    std::vector<u8> payload;
    const ps2rt::StateRead r = states.read(load_slot, payload);
    if (r != ps2rt::StateRead::Ok) {
      std::fprintf(stderr, "--load-state %d: %s\n", load_slot,
                   ps2rt::state_message_text(r == ps2rt::StateRead::Missing ? ps2rt::StateMessage::Empty : r == ps2rt::StateRead::OtherGame ? ps2rt::StateMessage::OtherGame : r == ps2rt::StateRead::OtherVersion ? ps2rt::StateMessage::OtherVersion : ps2rt::StateMessage::Corrupt, load_slot, false).c_str());
      return 1;
    }
    o.load_state = std::move(payload);
  }
  // --wav: everything the game plays, mixed to 44.1 kHz stereo in virtual time, up to the machine's final clock.
  WavWriter wav;
  bool use_window = false, window_paced = false;
#ifdef PSPRT_SDL
  std::unique_ptr<SdlFrontend> ui;
  if (window && (!o.frames || force_window)) {  // a run with a frame limit is a test run: no window unless --window
    try {
      ui = std::make_unique<SdlFrontend>(window_title, scale, fullscreen, o.frames == 0, states.available());
      use_window = true;
      window_paced = true;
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
  struct MachineHost : ControlHost {
    Machine& m;
    explicit MachineHost(Machine& mm) : m(mm) {}
    u64 frame() const override { return m.frames_shown; }
    void press(u32 mask, u64 hold) override {
      // expired presses are dropped so a long session does not scan an ever longer list every frame
      auto& v = m.opt.presses;
      v.erase(std::remove_if(v.begin(), v.end(), [&](const Press& p) { return p.frame + p.hold <= m.frames_shown; }), v.end());
      v.push_back(Press{m.frames_shown, mask, hold});
    }
    bool shot(const std::string& path) override { m.write_shot(path); return true; }
    bool peek(u32 addr, u32 len, std::vector<u8>& out) override {
      const u8* p = m.host_ptr(addr, len);
      if (!p) return false;
      out.assign(p, p + len);
      return true;
    }
    bool poke(u32 addr, const std::vector<u8>& b) override {
      u8* p = m.host_ptr(addr, static_cast<u32>(b.size()));
      if (!p) return false;
      std::memcpy(p, b.data(), b.size());
      return true;
    }
    bool dump(const std::string& path) override {
      std::FILE* f = std::fopen(path.c_str(), "wb");
      if (!f) return false;
      const bool ok = std::fwrite(m.ram.data(), 1, m.ram.size(), f) == m.ram.size();
      return std::fclose(f) == 0 && ok;
    }
    bool ring(const std::string& path, u32 count) override {
      if (!g_block_ring) return false;
      std::FILE* f = std::fopen(path.c_str(), "w");
      if (!f) return false;
      count = std::min<u32>(count, kBlockRing);
      for (u32 k = count; k > 0; --k) {
        const PcSnapshot& s = g_block_ring[(g_block_ring_pos - k) & (kBlockRing - 1)];
        std::fprintf(f, "%08x", s.pc);
        for (u32 r : s.r) std::fprintf(f, " %x", r);
        std::fputc('\n', f);
      }
      return std::fclose(f) == 0;
    }
    u64 hash() override { return m.frame_hash(); }
    std::vector<std::pair<std::string, u64>> stats() override {
      std::vector<std::pair<std::string, u64>> v{{"frames", m.frames_shown}, {"prims", m.ge->prims}, {"triangles", m.ge->triangles}, {"sprites", m.ge->sprites}};
      for (const auto& [name, n] : m.ge->features) v.emplace_back(name, n);
      return v;
    }
    void quit() override { m.quitting = true; m.stop_flag = true; }
  } host(machine);
  // State jobs: the menu's and the controls' (main thread, which waits), --save-state (the frame hook). The machine's thread takes one at its next service
  // point where the state is safe (Machine::state_safe) and answers.
  struct Job {
    bool pending = false, done = false, save = false, scripted = false, ok = false;
    int slot = 1;
    ps2rt::StateMessage msg = ps2rt::StateMessage::NotNow;
  } job;
  std::mutex job_mu;
  std::condition_variable job_cv;
  machine.sync_extra = [&](Ar& ar) { audio.sync(ar); };
  machine.state_hook = [&](bool idle) {
    {
      std::lock_guard<std::mutex> g(job_mu);
      if (!job.pending) return;
    }
    if (!machine.state_safe(idle)) return;
    Job j;
    {
      std::lock_guard<std::mutex> g(job_mu);
      j = job;
      job.pending = false;
    }
    ps2rt::StateMessage msg = ps2rt::StateMessage::NotNow;
    bool ok = false;
    std::vector<u8> payload;
    bool loaded = false;
    if (j.save) {
      std::string err;
      if (machine.save_state(payload, idle)) {
        ok = states.write(j.slot, payload, err);
        msg = ok ? ps2rt::StateMessage::Saved : ps2rt::StateMessage::WriteFailed;
        if (!ok) std::fprintf(stderr, "save state: %s\n", err.c_str());
      }
    } else {
      switch (states.read(j.slot, payload)) {
        case ps2rt::StateRead::Ok: ok = loaded = true; msg = ps2rt::StateMessage::Loaded; break;
        case ps2rt::StateRead::Missing: msg = ps2rt::StateMessage::Empty; break;
        case ps2rt::StateRead::OtherGame: msg = ps2rt::StateMessage::OtherGame; break;
        case ps2rt::StateRead::OtherVersion: msg = ps2rt::StateMessage::OtherVersion; break;
        case ps2rt::StateRead::Corrupt: msg = ps2rt::StateMessage::Corrupt; break;
      }
    }
    if (j.scripted) std::fprintf(stderr, "[frame %llu] %s\n", static_cast<unsigned long long>(machine.frames_shown), ps2rt::state_message_text(msg, j.slot, false).c_str());
    {
      std::lock_guard<std::mutex> g(job_mu);
      job.done = true;
      job.ok = ok;
      job.msg = msg;
    }
    job_cv.notify_all();
    if (loaded) machine.request_load(std::move(payload));  // does not return
  };
  auto post_scripted = [&](int slot) {
    std::lock_guard<std::mutex> g(job_mu);
    job = Job{};
    job.pending = job.save = job.scripted = true;
    job.slot = slot;
  };
  auto prev_frame_hook = machine.frame_hook;
  machine.frame_hook = [&, prev_frame_hook] {
    for (const auto& s : save_states)
      if (s.first == machine.frames_shown) post_scripted(s.second);
    if (prev_frame_hook) prev_frame_hook();
  };
#ifdef PSPRT_SDL
  if (ui) {
    ui->set_job_pending([&] {
      std::lock_guard<std::mutex> g(job_mu);
      return job.pending;
    });
    ui->set_state_hooks(
        [&](bool save, int slot, bool french) -> std::pair<bool, std::string> {
          std::unique_lock<std::mutex> lk(job_mu);
          job = Job{};
          job.pending = true;
          job.save = save;
          job.slot = slot;
          // The machine's thread takes it at its next service point where the state is safe; a machine that never gets there answers "not now".
          if (!job_cv.wait_for(lk, std::chrono::seconds(3), [&] { return job.done; })) {
            job.pending = false;
            return {false, ps2rt::state_message_text(ps2rt::StateMessage::NotNow, slot, french)};
          }
          return {job.ok, ps2rt::state_message_text(job.msg, slot, french)};
        },
        [&](int slot, bool french) -> std::pair<bool, std::string> {
          const ps2rt::StateSlotStat st = states.stat(slot);
          return {st.used, st.used ? ps2rt::state_time_text(st.when, french) : std::string()};
        });
  }
#endif
  ControlSession session(std::cin, std::cout, host);
  if (control) {
    auto base = machine.frame_hook;
    machine.frame_hook = [&, base] {
      if (base) base();
      session.on_frame();
    };
  }
#ifdef PSPRT_SDL
  if (ui) {
    machine.present = [&](const Frame& f) {
      machine.ge->set_scale(ui->resolution());  // between two frames (this runs on the machine's thread at the vertical blank)
      ui->publish_frame(f);
      {
        prof::Scope stage(prof::kAudio);
        audio.update();
      }
      ui->pace();  // the machine itself does not sleep with a window (opt.realtime stays off)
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
    restart = ui->restart_requested();
    if (!finished) {  // the window was closed: stop the machine and wait for it
      machine.stop_flag = true;
      game.join();
    } else {
      game.join();
    }
  } else
#endif
    status = machine.run();
  if (o.realtime || window_paced) {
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

int run_game(int argc, char** argv, void (*register_game)(), const char* title) {
  bool restart = false;
  const int status = run_once(argc, argv, register_game, title, restart);
#ifdef PSPRT_SDL
  if (restart) {
    std::fflush(stderr);
    const int again = ps2rt::sdl3::restart_self(argv);
    std::fprintf(stderr, "restart failed\n");
    return again < 0 ? 1 : again;
  }
#endif
  return status;
}

}  // namespace psprt
