// SPDX-License-Identifier: GPL-3.0-or-later
#include "runner.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#ifndef _WIN32
#include <signal.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

#include "ps1rt/dispatch.hpp"
#include "ps1rt/watch.hpp"
#include "ps1rt/machine.hpp"
#include "ps2rt/disc.hpp"
#include "ps2rt/state_file.hpp"
#include <condition_variable>
#include <mutex>
#include <atomic>
#ifdef PS1RT_SDL
#include "sdl_frontend.hpp"
#include "shell.hpp"
#endif

namespace ps1rt {

namespace {

struct Press { u64 frame; u16 mask; u64 hold; };
struct Poke { u64 frame; u32 addr, value, bytes; };           // --poke FRAME:ADDR:VALUE[:BYTES]
struct ShotAt { u64 frame; std::string path; };                // --shot-at FRAME:PATH
struct WatchSpec { u32 addr, len; bool reads, writes, changes_only; };  // --watch ADDR[:LEN[:MODE]]

struct Options {
  std::string disc, exe, memcard_a, memcard_b, shot, shot_vram, shot_prefix, dump_ram, hash_log, wav, title = "PlayStation";
  u64 frames = 0, shot_every = 0, shot_from = 0, serve_frame = 0;
  std::string serve_path;  // --serve PATH:FRAME
  int scale = 3;
  bool scale_given = false;
  bool realtime = false, window = true, fullscreen = false, trace = false, interpret = false;
  u32 cpi = 0;
  std::vector<Press> presses;
  std::vector<std::pair<u32, u32>> peeks;  // --peek ADDR[:WORDS]
  std::vector<Poke> pokes;
  std::vector<WatchSpec> watches;
  u64 watch_from = 0, watch_to = ~0ull, watch_max = 2000;  // --watch-frames FIRST:LAST, --watch-max N
  std::vector<u64> pc_rings;  // --pc-ring FRAME
  struct Hist { u64 first, frames; std::string path; };
  std::vector<Hist> pc_hists;  // --pc-hist FRAME:COUNT:PATH
  std::vector<ShotAt> shots_at;
  std::vector<ShotAt> ram_at;  // --dump-ram-at FRAME:PATH
  std::vector<ShotAt> swaps;   // --swap-disc FRAME:IMAGE: open the lid at FRAME, close it with IMAGE 3 seconds later
  std::vector<std::string> next_discs;  // --next-disc IMAGE: the discs F9 puts in, in order
  std::string data_dir;                 // --data DIR
  std::vector<std::pair<u64, int>> save_states;  // --save-state FRAME:SLOT
  int load_state = 0;                   // --load-state SLOT
  int resolution = 1;                   // --resolution N
};

// Thrown by the frame hook once a save state replaced the machine: it unwinds the generated code's host stack, and run_program resumes from the state.
struct StateLoaded {};

constexpr u32 kStateVersion = 1;  // the layout Machine::sync writes: bump with every change to it

int button_bit(const std::string& n) {
  static const char* names[16] = {"select", "l3", "r3", "start", "up", "right", "down", "left", "l2", "r2", "l1", "r1", "triangle", "circle", "cross", "square"};
  for (int i = 0; i < 16; ++i) if (n == names[i]) return i;
  return -1;
}

bool parse_press(const std::string& s, Press& out) {
  const auto a = s.find(':'), b = s.rfind(':');
  if (a == std::string::npos || a == b) return false;
  out.frame = std::strtoull(s.substr(0, a).c_str(), nullptr, 10);
  out.hold = std::strtoull(s.substr(b + 1).c_str(), nullptr, 10);
  out.mask = 0;
  std::string names = s.substr(a + 1, b - a - 1);
  for (std::size_t pos = 0; pos <= names.size();) {
    const auto plus = names.find('+', pos);
    const std::string n = names.substr(pos, plus == std::string::npos ? std::string::npos : plus - pos);
    const int bit = button_bit(n);
    if (bit < 0) return false;
    out.mask |= static_cast<u16>(1u << bit);
    if (plus == std::string::npos) break;
    pos = plus + 1;
  }
  return true;
}

// Streams 16-bit stereo 44.1 kHz PCM into a .wav file; the header is patched every second so a killed run still leaves a playable file.
class WavFile {
 public:
  ~WavFile() { close(); }
  bool open(const std::string& path) {
    f_ = std::fopen(path.c_str(), "wb");
    if (!f_) return false;
    patch();
    return true;
  }
  void write(const s16* stereo, u32 frames) {
    if (!f_) return;
    std::fwrite(stereo, 4, frames, f_);
    frames_ += frames;
    if (frames_ - patched_ >= 44100) patch();
  }
  void close() {
    if (!f_) return;
    patch();
    std::fclose(f_);
    f_ = nullptr;
  }

 private:
  void patch() {
    auto le = [](u32 v) { return std::array<unsigned char, 4>{static_cast<unsigned char>(v), static_cast<unsigned char>(v >> 8), static_cast<unsigned char>(v >> 16), static_cast<unsigned char>(v >> 24)}; };
    const u32 bytes = static_cast<u32>(frames_ * 4);
    unsigned char h[44] = {'R', 'I', 'F', 'F', 0, 0, 0, 0, 'W', 'A', 'V', 'E', 'f', 'm', 't', ' ', 16, 0, 0, 0, 1, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0, 16, 0, 'd', 'a', 't', 'a'};
    const auto riff = le(36 + bytes), rate = le(44100), brate = le(44100 * 4), data = le(bytes);
    std::memcpy(h + 4, riff.data(), 4);
    std::memcpy(h + 24, rate.data(), 4);
    std::memcpy(h + 28, brate.data(), 4);
    std::memcpy(h + 40, data.data(), 4);
    const long at = std::ftell(f_);
    std::fseek(f_, 0, SEEK_SET);
    std::fwrite(h, 1, 44, f_);
    std::fseek(f_, at, SEEK_SET);
    patched_ = frames_;
  }
  std::FILE* f_ = nullptr;
  u64 frames_ = 0, patched_ = 0;
};

bool parse(int argc, char** argv, Options& o) {
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
    const char* v = nullptr;
    if (a == "--disc" && (v = next())) o.disc = v;
    else if (a == "--exe" && (v = next())) o.exe = v;
    else if (a == "--memcard-a" && (v = next())) o.memcard_a = v;
    else if (a == "--memcard-b" && (v = next())) o.memcard_b = v;
    else if (a == "--frames" && (v = next())) o.frames = std::strtoull(v, nullptr, 10);
    else if (a == "--shot" && (v = next())) o.shot = v;
    else if (a == "--shot-vram" && (v = next())) o.shot_vram = v;
    else if (a == "--dump-ram" && (v = next())) o.dump_ram = v;
    else if (a == "--shot-every" && (v = next())) {
      const std::string s = v;
      const auto c = s.find(':');
      if (c == std::string::npos) return false;
      o.shot_every = std::strtoull(s.substr(0, c).c_str(), nullptr, 10);
      o.shot_prefix = s.substr(c + 1);
    } else if (a == "--shot-from" && i + 1 < argc) {
      o.shot_from = std::strtoull(argv[++i], nullptr, 10);
    } else if (a == "--swap-disc" && (v = next())) {
      const std::string t = v;
      const auto c = t.find(':');
      if (c == std::string::npos) return false;
      o.swaps.push_back({std::strtoull(t.substr(0, c).c_str(), nullptr, 10), t.substr(c + 1)});
    } else if (a == "--next-disc" && (v = next())) {
      o.next_discs.push_back(v);
    } else if (a == "--press" && (v = next())) {
      Press p;
      if (!parse_press(v, p)) {
        std::fprintf(stderr, "bad --press %s (FRAME:BUTTON[+BUTTON]:HOLD)\n", v);
        return false;
      }
      o.presses.push_back(p);
    } else if (a == "--realtime") o.realtime = true;
    else if (a == "--no-window") o.window = false;
    else if (a == "--data" && (v = next())) o.data_dir = v;
    else if (a == "--resolution" && (v = next())) o.resolution = std::max(1, std::min(4, std::atoi(v)));
    else if (a == "--load-state" && (v = next())) o.load_state = std::atoi(v);
    else if (a == "--save-state" && (v = next())) {
      const std::string t = v;
      const auto c = t.find(':');
      if (c == std::string::npos) return false;
      o.save_states.emplace_back(std::strtoull(t.substr(0, c).c_str(), nullptr, 10), std::atoi(t.c_str() + c + 1));
    }
    else if (a == "--serve" && (v = next())) {
      const std::string t = v;
      const auto c = t.rfind(':');
      if (c == std::string::npos) return false;
      o.serve_path = t.substr(0, c);
      o.serve_frame = std::strtoull(t.c_str() + c + 1, nullptr, 10);
    }
    else if (a == "--wav" && (v = next())) o.wav = v;
    else if (a == "--scale" && (v = next())) { o.scale = std::max(1, std::atoi(v)); o.scale_given = true; }
    else if (a == "--fullscreen") o.fullscreen = true;
    else if (a == "--trace") o.trace = true;
    else if (a == "--interpret") o.interpret = true;
    else if (a == "--hash-log" && (v = next())) o.hash_log = v;
    else if (a == "--title" && (v = next())) o.title = v;
    else if (a == "--cpi" && (v = next())) o.cpi = static_cast<u32>(std::strtoul(v, nullptr, 10));
    else if (a == "--pc-ring" && (v = next())) o.pc_rings.push_back(std::strtoull(v, nullptr, 10));
    else if (a == "--pc-hist" && (v = next())) {
      const std::string t = v;
      const auto c1 = t.find(':'), c2 = t.find(':', c1 == std::string::npos ? 0 : c1 + 1);
      if (c1 == std::string::npos || c2 == std::string::npos) return false;
      o.pc_hists.push_back({std::strtoull(t.substr(0, c1).c_str(), nullptr, 10), std::strtoull(t.substr(c1 + 1, c2 - c1 - 1).c_str(), nullptr, 10), t.substr(c2 + 1)});
    }
    else if (a == "--watch" && (v = next())) {
      // ADDR[:LEN[:MODE]]: MODE is any of r (reads), w (writes), c (writes that change the bytes); default w
      std::vector<std::string> f;
      for (std::string t = v;;) {
        const auto c = t.find(':');
        f.push_back(t.substr(0, c));
        if (c == std::string::npos) break;
        t = t.substr(c + 1);
      }
      if (f.size() > 3) return false;
      WatchSpec w{static_cast<u32>(std::strtoul(f[0].c_str(), nullptr, 0)), f.size() > 1 ? static_cast<u32>(std::strtoul(f[1].c_str(), nullptr, 0)) : 4u, false, false, false};
      const std::string mode = f.size() > 2 ? f[2] : "w";
      for (const char ch : mode) {
        if (ch == 'r') w.reads = true;
        else if (ch == 'w') w.writes = true;
        else if (ch == 'c') w.writes = w.changes_only = true;
        else return false;
      }
      if (mode.empty() || w.len == 0) return false;
      o.watches.push_back(w);
    } else if (a == "--watch-frames" && (v = next())) {
      const std::string t = v;
      const auto c = t.find(':');
      if (c == std::string::npos) return false;
      o.watch_from = std::strtoull(t.substr(0, c).c_str(), nullptr, 10);
      o.watch_to = std::strtoull(t.c_str() + c + 1, nullptr, 10);
    } else if (a == "--watch-max" && (v = next())) o.watch_max = std::strtoull(v, nullptr, 10);
    else if (a == "--poke" && (v = next())) {
      // FRAME:ADDR:VALUE[:BYTES]: write VALUE (1, 2 or 4 bytes, default 4) to main RAM at the start of frame FRAME, a cheat for reaching a state.
      std::vector<std::string> f;
      for (std::string t = v;;) {
        const auto c = t.find(':');
        f.push_back(t.substr(0, c));
        if (c == std::string::npos) break;
        t = t.substr(c + 1);
      }
      if (f.size() < 3 || f.size() > 4) return false;
      Poke p{std::strtoull(f[0].c_str(), nullptr, 10), static_cast<u32>(std::strtoul(f[1].c_str(), nullptr, 0)), static_cast<u32>(std::strtoul(f[2].c_str(), nullptr, 0)),
             f.size() == 4 ? static_cast<u32>(std::strtoul(f[3].c_str(), nullptr, 0)) : 4u};
      if (p.bytes != 1 && p.bytes != 2 && p.bytes != 4) return false;
      o.pokes.push_back(p);
    } else if (a == "--shot-at" && (v = next())) {
      const std::string t = v;
      const auto c = t.find(':');
      if (c == std::string::npos) return false;
      o.shots_at.push_back({std::strtoull(t.substr(0, c).c_str(), nullptr, 10), t.substr(c + 1)});
    } else if (a == "--dump-ram-at" && (v = next())) {
      const std::string t = v;
      const auto c = t.find(':');
      if (c == std::string::npos) return false;
      o.ram_at.push_back({std::strtoull(t.substr(0, c).c_str(), nullptr, 10), t.substr(c + 1)});
    } else if (a == "--peek" && (v = next())) {
      const std::string t = v;
      const auto c = t.find(':');
      o.peeks.emplace_back(static_cast<u32>(std::strtoul(t.c_str(), nullptr, 0)), c == std::string::npos ? 1u : static_cast<u32>(std::strtoul(t.c_str() + c + 1, nullptr, 0)));
    }
    else {
      std::fprintf(stderr, "unknown or incomplete argument: %s\n", a.c_str());
      return false;
    }
  }
  if (o.disc.empty()) {
    std::fputs("usage: <game> --disc IMAGE.cue [--exe NAME] [--memcard-a P] [--memcard-b P] [--frames N] [--shot PNG] [--shot-every N:PREFIX] [--swap-disc FRAME:IMAGE] [--next-disc IMAGE]\n"
               "              [--press FRAME:BUTTONS:HOLD]... [--poke FRAME:ADDR:VALUE[:BYTES]]... [--shot-at FRAME:PNG]... [--dump-ram-at FRAME:PATH]... [--watch ADDR[:LEN[:rwc]]]... [--realtime] [--wav OUT.wav] [--no-window] [--scale N] [--fullscreen]\n", stderr);
    return false;
  }
  return true;
}

// The boot executable named by SYSTEM.CNF ("BOOT = cdrom:\SLPS_030.50;1").
std::string boot_name(ps2rt::Disc& disc) {
  std::vector<std::uint8_t> cnf;
  if (!disc.read_file("SYSTEM.CNF", cnf)) return {};
  const std::string text(cnf.begin(), cnf.end());
  const auto at = text.find("BOOT");
  if (at == std::string::npos) return {};
  auto eq = text.find('=', at);
  if (eq == std::string::npos) return {};
  std::string v = text.substr(eq + 1, text.find_first_of("\r\n", eq) - eq - 1);
  const auto colon = v.find(':');
  if (colon != std::string::npos) v = v.substr(colon + 1);
  while (!v.empty() && (v.front() == ' ' || v.front() == '\\' || v.front() == '/')) v.erase(v.begin());
  const auto semi = v.find(';');
  if (semi != std::string::npos) v.resize(semi);
  while (!v.empty() && v.back() == ' ') v.pop_back();
  return v;
}

u32 le32(const std::vector<std::uint8_t>& b, std::size_t at) { return b[at] | (b[at + 1] << 8) | (b[at + 2] << 16) | (static_cast<u32>(b[at + 3]) << 24); }

}  // namespace

int run_game(int argc, char** argv, void (*register_game)(), const char* title) {
  Options o;
  if (title) o.title = title;
  if (!parse(argc, argv, o)) return 2;

  ps2rt::Disc disc;
  if (!disc.open(o.disc)) {
    std::fprintf(stderr, "cannot read %s as an ISO 9660 disc image\n", o.disc.c_str());
    return 1;
  }
  const std::string exe_name = o.exe.empty() ? boot_name(disc) : o.exe;
  std::vector<std::uint8_t> exe;
  if (exe_name.empty() || !disc.read_file(exe_name, exe) || exe.size() < 0x800 || std::memcmp(exe.data(), "PS-X EXE", 8) != 0) {
    std::fprintf(stderr, "no PS-X EXE '%s' on the disc\n", exe_name.c_str());
    return 1;
  }
  const u32 pc = le32(exe, 0x10), gp = le32(exe, 0x14), addr = le32(exe, 0x18), size = le32(exe, 0x1c);
  const u32 sp_base = le32(exe, 0x30), sp_off = le32(exe, 0x34);
  const u32 phys = addr & 0x1fffff;
  if (size > exe.size() - 0x800 || phys + size > 0x200000) {
    std::fputs("executable header does not fit the file or RAM\n", stderr);
    return 1;
  }

  Machine m;
  if (!o.interpret) register_game();
  std::string err;
  if (!m.cdrom.open(o.disc, &err)) {
    std::fprintf(stderr, "cdrom: %s\n", err.c_str());
    return 1;
  }
  if (!o.memcard_a.empty()) m.sio.set_memcard(0, o.memcard_a);
  if (!o.memcard_b.empty()) m.sio.set_memcard(1, o.memcard_b);
  // Always a DualShock (it answers the configuration commands a newer libpad needs) that starts in digital mode, as on the console.
  m.sio.set_pad(0, 0xffff, 128, 128, 128, 128, true);
  m.spu.cd_audio = [&m](s16& l, s16& r) { return m.cdrom.audio_frame(l, r); };

  std::memcpy(m.ram.data() + phys, exe.data() + 0x800, size);
  const u32 sp = (sp_base ? sp_base + sp_off : 0x801fff00u);
  m.kernel.set_rom_region(m.cdrom.disc_region() ? m.cdrom.disc_region() : 'A');
  m.kernel.boot(sp, gp);
  Cpu& c = m.cpu;
  c.r[28] = gp;
  c.r[29] = c.r[30] = sp;
  c.r[31] = 0;
  c.ovl_dirty = true;
  if (o.cpi) c.cycles_per_instruction = o.cpi;

  // Save states (menu actions, the state_save / state_load controls, --save-state / --load-state): files under <data>/states/, taken and loaded by the game
  // thread at a frame boundary, where the machine is at a block entry outside the HLE kernel (Machine::state_safe).
  if (o.data_dir.empty())
    if (const char* d = std::getenv("RECOMPLAUNCHER_DATA")) o.data_dir = d;
  const ps2rt::StateFiles states(o.data_dir, "ps1", fnv1a(exe.data(), exe.size()) ^ (static_cast<u64>(c.cycles_per_instruction) << 56), kStateVersion);
  struct Job {
    bool pending = false, done = false, save = false, scripted = false;
    int slot = 1;
    bool ok = false;
    ps2rt::StateMessage msg = ps2rt::StateMessage::NotNow;
  } job;
  std::mutex job_mu;
  std::condition_variable job_cv;
  bool start_from_state = false;
  if (o.load_state) {
    std::vector<u8> payload;
    const ps2rt::StateRead r = states.read(o.load_state, payload);
    if (r != ps2rt::StateRead::Ok || !m.load_state(payload.data(), payload.size())) {
      std::fprintf(stderr, "--load-state %d: %s\n", o.load_state, r == ps2rt::StateRead::Ok ? "the state does not fit this machine" : ps2rt::state_message_text(r == ps2rt::StateRead::Missing ? ps2rt::StateMessage::Empty : r == ps2rt::StateRead::OtherGame ? ps2rt::StateMessage::OtherGame : r == ps2rt::StateRead::OtherVersion ? ps2rt::StateMessage::OtherVersion : ps2rt::StateMessage::Corrupt, o.load_state, false).c_str());
      return 1;
    }
    start_from_state = true;
  }

  // Frame-driven work: input script, screenshots, frame limit, real-time pacing.
  u64 last_frame = start_from_state ? m.gpu.frames() : 0;
  bool pace_init = false;
  int pace_speed = 1;
  auto pace_next = std::chrono::steady_clock::now();
  std::atomic<bool> quit_requested{false}, restart_after{false}, frames_stopped{false};
  const auto start = std::chrono::steady_clock::now();
#ifdef PS1RT_SDL
  std::unique_ptr<SdlFrontend> window;
  if (o.window) {
    try {
      window = std::make_unique<SdlFrontend>(m, o.title, o.scale_given ? o.scale : 0, o.fullscreen, o.frames == 0, states.available());
      window->set_state_hooks(
          [&](bool save, int slot, bool french) -> std::pair<bool, std::string> {
            std::unique_lock<std::mutex> lk(job_mu);
            job = Job{};
            job.pending = true;
            job.save = save;
            job.slot = slot;
            // The game thread takes it at its next frame boundary (a paused game polls); a machine that never gets to a safe point answers "not now".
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
    } catch (const std::exception& e) {
      std::fprintf(stderr, "no window: %s\n", e.what());
      return 1;
    }
    o.realtime = true;
  }
#endif
  PcRing ring;
  std::vector<u32> pc_hist;
  if (!o.pc_rings.empty()) g_pc_ring = &ring;
  // Memory watchpoints (--watch): one line per access on stderr, up to --watch-max, then a count. The generated code reports no pc.
  Watch watch;
  u64 watch_hits = 0;
  auto install_watch = [&] {
    watch = Watch{};
    watch_hits = 0;
    for (const WatchSpec& w : o.watches) watch.add(w.addr, w.len, w.reads, w.writes, w.changes_only);
    watch.enabled = false;  // switched on by the frame loop inside --watch-frames
    watch.on_hit = [&](Cpu& cpu, const WatchHit& h) {
      ++watch_hits;
      if (watch_hits > o.watch_max) return;
      std::fprintf(stderr, "[watch f=%llu cyc=%llu] %s%u %08x", static_cast<unsigned long long>(m.gpu.frames()), static_cast<unsigned long long>(cpu.cycles), h.external ? "X" : h.write ? "W" : "R", h.size, h.addr);
      if (h.external) std::fprintf(stderr, " now %08x", h.value);
      else if (h.write) std::fprintf(stderr, " %0*x->%0*x%s", static_cast<int>(2 * h.size), h.old_value, static_cast<int>(2 * h.size), h.value, h.old_value == h.value ? " (same)" : "");
      else std::fprintf(stderr, " =%0*x", static_cast<int>(2 * h.size), h.value);
      if (h.pc) std::fprintf(stderr, " pc=%08x", h.pc);
      std::fprintf(stderr, " ra=%08x sp=%08x\n", h.ra, h.sp);
      if (watch_hits == o.watch_max) std::fprintf(stderr, "[watch] --watch-max reached, later hits are only counted\n");
    };
    g_watch = o.watches.empty() ? nullptr : &watch;
  };
  install_watch();
  WavFile wav;
  if (!o.wav.empty() && !wav.open(o.wav)) {
    std::fprintf(stderr, "cannot write %s\n", o.wav.c_str());
    return 1;
  }
  std::FILE* hash_file = o.hash_log.empty() ? nullptr : std::fopen(o.hash_log.c_str(), "wb");
  if (!o.hash_log.empty() && !hash_file) {
    std::fprintf(stderr, "cannot write %s\n", o.hash_log.c_str());
    return 1;
  }
  // Disc changes: the lid opens, and closes with the new image 180 frames later (the player takes a few seconds as well).
  u64 lid_closes_at = 0;
  std::string lid_path;
  std::size_t next_disc = 0;
  auto change_disc = [&](u64 f, const std::string& path) {
    std::fprintf(stderr, "[frame %llu] disc change: lid open, then %s\n", static_cast<unsigned long long>(f), path.c_str());
    m.cdrom.open_lid();
    lid_closes_at = f + 180;
    lid_path = path;
  };
  // --serve PATH:FRAME: at the end of frame FRAME the process stops and listens on a Unix socket. A client sends the arguments of a run
  // (--press, --poke, --shot-at, --frames, --hash-log, --wav, --memcard-a, ... one per line, a blank line ends the request); the server forks, and the
  // child (its standard output and error are the connection) carries on from the machine as it is, so a state that took a long script to reach
  // is reused by any number of runs. A fork is a snapshot of every device, the memory and the native call stack of generated code, which a file
  // cannot hold. Frame numbers stay absolute; scripted events of frame FRAME itself and before are not replayed.
  auto serve = [&]() -> bool {
#ifndef _WIN32
    const int ls = ::socket(AF_UNIX, SOCK_STREAM, 0);
    sockaddr_un sa{};
    sa.sun_family = AF_UNIX;
    if (ls < 0 || o.serve_path.size() >= sizeof sa.sun_path) return false;
    std::memcpy(sa.sun_path, o.serve_path.c_str(), o.serve_path.size() + 1);
    ::unlink(o.serve_path.c_str());
    if (::bind(ls, reinterpret_cast<sockaddr*>(&sa), sizeof sa) != 0 || ::listen(ls, 8) != 0) {
      std::fprintf(stderr, "cannot listen on %s\n", o.serve_path.c_str());
      return false;
    }
    ::signal(SIGCHLD, SIG_IGN);
    std::fprintf(stderr, "serving %s at frame %llu\n", o.serve_path.c_str(), static_cast<unsigned long long>(o.serve_frame));
    std::fflush(stderr);
    for (;;) {
      const int cs = ::accept(ls, nullptr, nullptr);
      if (cs < 0) continue;
      std::string req;
      char ch;
      while (::read(cs, &ch, 1) == 1) {
        req.push_back(ch);
        if (req.size() >= 2 && req[req.size() - 1] == '\n' && req[req.size() - 2] == '\n') break;
      }
      if (req.empty() || req == "\n") { ::close(cs); continue; }  // a client that only probes
      std::vector<std::string> args{"serve"};
      for (std::size_t pos = 0; pos < req.size();) {
        const auto nl = req.find('\n', pos);
        if (nl > pos) args.push_back(req.substr(pos, nl - pos));
        pos = nl + 1;
      }
      if (args.size() == 2 && args[1] == "--stop") { ::close(cs); ::unlink(o.serve_path.c_str()); std::_Exit(0); }
      const pid_t pid = ::fork();
      if (pid != 0) { ::close(cs); continue; }
      ::close(ls);
      ::dup2(cs, 1);
      ::dup2(cs, 2);
      ::close(cs);
      Options n = o;
      n.watches.clear(); n.watch_from = 0; n.watch_to = ~0ull; n.watch_max = 2000;
      n.presses.clear(); n.pokes.clear(); n.peeks.clear(); n.pc_rings.clear(); n.pc_hists.clear(); n.shots_at.clear(); n.ram_at.clear();
      n.swaps.clear(); n.shot.clear(); n.shot_vram.clear(); n.dump_ram.clear(); n.hash_log.clear(); n.wav.clear(); n.memcard_a.clear(); n.memcard_b.clear();
      n.shot_every = n.shot_from = n.frames = 0; n.trace = false; n.serve_frame = 0;
      std::vector<char*> av;
      for (std::string& a : args) av.push_back(a.data());
      if (!parse(static_cast<int>(av.size()), av.data(), n)) std::_Exit(2);
      o = n;
      install_watch();
      if (!o.memcard_a.empty()) m.sio.set_memcard(0, o.memcard_a);
      if (!o.memcard_b.empty()) m.sio.set_memcard(1, o.memcard_b);
      if (!o.wav.empty() && !wav.open(o.wav)) { std::fprintf(stderr, "cannot write %s\n", o.wav.c_str()); std::_Exit(1); }
      hash_file = o.hash_log.empty() ? nullptr : std::fopen(o.hash_log.c_str(), "wb");
      if (!o.hash_log.empty() && !hash_file) { std::fprintf(stderr, "cannot write %s\n", o.hash_log.c_str()); std::_Exit(1); }
      return true;
    }
#else
    return false;
#endif
  };
  auto service_job = [&] {
    std::unique_lock<std::mutex> lk(job_mu);
    if (!job.pending || !m.state_safe()) return;  // not at a block entry of the program (a BIOS call is being served): the next frame boundary
    const Job j = job;
    job.pending = false;
    lk.unlock();
    ps2rt::StateMessage msg = ps2rt::StateMessage::NotNow;
    bool ok = false, loaded = false;
    if (j.save) {
      std::vector<u8> payload;
      std::string err;
      if (m.save_state(payload)) {
        ok = states.write(j.slot, payload, err);
        msg = ok ? ps2rt::StateMessage::Saved : ps2rt::StateMessage::WriteFailed;
        if (!ok) std::fprintf(stderr, "save state: %s\n", err.c_str());
      }
    } else {
      std::vector<u8> payload;
      switch (states.read(j.slot, payload)) {
        case ps2rt::StateRead::Ok:
          if (m.load_state(payload.data(), payload.size())) {
            ok = loaded = true;
            msg = ps2rt::StateMessage::Loaded;
          } else {
            std::fprintf(stderr, "ps1rt: a state that passed its checksum does not fit this machine: restart the game\n");
            std::abort();
          }
          break;
        case ps2rt::StateRead::Missing: msg = ps2rt::StateMessage::Empty; break;
        case ps2rt::StateRead::OtherGame: msg = ps2rt::StateMessage::OtherGame; break;
        case ps2rt::StateRead::OtherVersion: msg = ps2rt::StateMessage::OtherVersion; break;
        case ps2rt::StateRead::Corrupt: msg = ps2rt::StateMessage::Corrupt; break;
      }
    }
    if (j.scripted) std::fprintf(stderr, "[frame %llu] %s\n", static_cast<unsigned long long>(m.gpu.frames()), ps2rt::state_message_text(msg, j.slot, false).c_str());
    {
      std::lock_guard<std::mutex> g(job_mu);
      job.done = true;
      job.ok = ok;
      job.msg = msg;
    }
    job_cv.notify_all();
    if (loaded) {
      last_frame = m.gpu.frames();
#ifdef PS1RT_SDL
      if (window) window->publish_frame();
#endif
      throw StateLoaded{};
    }
  };
  m.on_event = [&] {
    const u64 f = m.gpu.frames();
    if (f == last_frame) {
      service_job();  // a job waiting for a safe block entry
      return;
    }
    last_frame = f;
#ifdef PS1RT_SDL
    m.gpu.set_scale(window ? window->resolution() : o.resolution);  // between two frames
#else
    m.gpu.set_scale(o.resolution);
#endif
    for (const ShotAt& sw : o.swaps)
      if (sw.frame == f && !lid_closes_at) change_disc(f, sw.path);
#ifdef PS1RT_SDL
    if (window && window->swap_requested.exchange(false) && !lid_closes_at && next_disc < o.next_discs.size()) change_disc(f, o.next_discs[next_disc++]);
#endif
    if (lid_closes_at && f >= lid_closes_at) {
      lid_closes_at = 0;
      std::string e2;
      if (!m.cdrom.close_lid(lid_path, &e2)) std::fprintf(stderr, "[frame %llu] disc change failed: %s\n", static_cast<unsigned long long>(f), e2.c_str());
    }
    u16 held = 0;
    for (const Press& p : o.presses) if (f >= p.frame && f < p.frame + p.hold) held |= p.mask;
    if (o.trace)
      std::fprintf(stderr, "[frame %llu] cycles=%llu I_STAT=%03x I_MASK=%03x SR=%08x CAUSE=%08x ra=%08x sp=%08x\n", static_cast<unsigned long long>(f),
                   static_cast<unsigned long long>(m.cpu.cycles), m.i_stat, m.i_mask, m.cpu.cop0[12], m.cpu.cop0[13], m.cpu.r[31], m.cpu.r[29]);
    for (const auto& pk : o.peeks) {
      std::fprintf(stderr, "[frame %llu] %08x:", static_cast<unsigned long long>(f), pk.first);
      for (u32 k = 0; k < pk.second; ++k) std::fprintf(stderr, " %08x", rd32(m.cpu, pk.first + 4 * k));
      std::fputc('\n', stderr);
    }
    for (const Options::Hist& h : o.pc_hists) {
      if (f == h.first) {
        pc_hist.assign(0x80000, 0);
        g_pc_hist = &pc_hist;
      } else if (f == h.first + h.frames && g_pc_hist == &pc_hist) {
        g_pc_hist = nullptr;
        if (std::FILE* out = std::fopen(h.path.c_str(), "w")) {
          for (std::size_t k = 0; k < pc_hist.size(); ++k)
            if (pc_hist[k]) std::fprintf(out, "%08x %u\n", 0x80000000u + static_cast<u32>(k) * 4, pc_hist[k]);
          std::fclose(out);
        } else {
          std::fprintf(stderr, "cannot write %s\n", h.path.c_str());
        }
      }
    }
    for (const u64 pf : o.pc_rings) {
      if (pf != f) continue;
      // The addresses of the last 4096 interpreted instructions with how often each ran, then the registers and the interrupt state.
      std::map<u32, u32> hist;
      for (const u32 pc : ring.pcs) ++hist[pc];
      std::fprintf(stderr, "[frame %llu] pc ring (interpreter only): %zu distinct addresses in the last 4096 instructions\n", static_cast<unsigned long long>(f), hist.size());
      for (const auto& h : hist) std::fprintf(stderr, "  %08x x%u\n", h.first, h.second);
      std::fprintf(stderr, "  last 24 in order:");
      for (u32 k = 24; k > 0; --k) std::fprintf(stderr, " %08x", ring.pcs[(ring.head - k) & 4095]);
      std::fputc('\n', stderr);
      for (int k = 0; k < 32; k += 8)
        std::fprintf(stderr, "  r%-2d %08x %08x %08x %08x %08x %08x %08x %08x\n", k, m.cpu.r[k], m.cpu.r[k + 1], m.cpu.r[k + 2], m.cpu.r[k + 3], m.cpu.r[k + 4], m.cpu.r[k + 5], m.cpu.r[k + 6], m.cpu.r[k + 7]);
      std::fprintf(stderr, "  SR=%08x CAUSE=%08x EPC=%08x I_STAT=%03x I_MASK=%03x\n", m.cpu.cop0[12], m.cpu.cop0[13], m.cpu.cop0[14], m.i_stat, m.i_mask);
    }
    watch.enabled = f >= o.watch_from && f <= o.watch_to;
    for (const Poke& p : o.pokes) {
      if (p.frame != f) continue;
      const bool was_enabled = watch.enabled;
      watch.enabled = false;  // a poke is the script's write, not the game's
      if (p.bytes == 1) wr8(m.cpu, p.addr, static_cast<u8>(p.value));
      else if (p.bytes == 2) wr16(m.cpu, p.addr, static_cast<u16>(p.value));
      else wr32(m.cpu, p.addr, p.value);
      m.ram_written(p.addr, p.bytes);
      watch.enabled = was_enabled;
    }
    for (const ShotAt& s : o.shots_at)
      if (s.frame == f && !m.gpu.save_png(s.path)) std::fprintf(stderr, "cannot write %s\n", s.path.c_str());
    for (const ShotAt& d : o.ram_at) {
      if (d.frame != f) continue;
      if (std::FILE* out = std::fopen(d.path.c_str(), "wb")) {
        std::fwrite(m.ram.data(), 1, m.ram.size(), out);
        std::fclose(out);
      } else {
        std::fprintf(stderr, "cannot write %s\n", d.path.c_str());
      }
    }
    if (!o.presses.empty()) m.sio.set_pad(0, static_cast<u16>(~held), 128, 128, 128, 128, true);  // scripted input; a window feeds the pad itself
#ifdef PS1RT_SDL
    if (window) window->publish_frame();
#endif
    if (quit_requested) {  // the window was closed: leave between two frames so the memory card is written whole
      m.sio.flush();
      const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      std::fprintf(stderr, "window closed after %llu frames (%.2f s, %.2f frames per second)\n", static_cast<unsigned long long>(f), secs, secs > 0 ? static_cast<double>(f) / secs : 0.0);
      std::fflush(stderr);
      if (restart_after) {  // Restart in the overlay: the card is written, the main thread starts the program again
        frames_stopped = true;
        for (;;) std::this_thread::sleep_for(std::chrono::hours(1));
      }
      std::_Exit(0);
    }
    if (hash_file || !o.wav.empty()) {
      // One line per frame: the picture, the 735 audio frames of the frame period, the cycle count and the CPU state.
      std::vector<u32> px;
      int w = 0, h = 0;
      u64 vh = 0xcbf29ce484222325ull;
      if (hash_file && m.gpu.display(px, w, h)) vh = fnv1a(reinterpret_cast<const u8*>(px.data()), px.size() * 4) ^ (static_cast<u64>(w) << 32 | static_cast<u32>(h));
      std::vector<s16> audio(735 * 2);
      m.spu.render(audio.data(), 735);
      if (!o.wav.empty()) wav.write(audio.data(), 735);
      if (hash_file) std::fprintf(hash_file, "%llu video=%016llx audio=%016llx cycles=%llu pc_ra=%08x\n", static_cast<unsigned long long>(f), static_cast<unsigned long long>(vh),
                   static_cast<unsigned long long>(fnv1a(reinterpret_cast<const u8*>(audio.data()), audio.size() * 2)), static_cast<unsigned long long>(m.cpu.cycles), m.cpu.r[31]);
    }
    for (const auto& s : o.save_states) {
      if (s.first != f) continue;
      std::lock_guard<std::mutex> g(job_mu);
      job = Job{};
      job.pending = job.save = job.scripted = true;
      job.slot = s.second;
    }
    service_job();
    if (f % 120 == 0) m.sio.flush();  // a save reaches the card file within two seconds, not only when the game ends (a kill or a crash must not lose it)
    if (o.shot_every && f >= o.shot_from && f % o.shot_every == 0) m.gpu.save_png(o.shot_prefix + std::to_string(f) + ".png");
#ifdef PS1RT_SDL
    if (window) {
      // Pause (the overlay is open): the game and the sound stand still between two frames; the pace starts over when it goes on.
      if (window->paused()) {
        while (window->paused() && !quit_requested) {
          service_job();
          // A state action that cannot be done here (a BIOS call is being served at this frame boundary) lets the game run on to a place where it can,
          // and the pause goes on at the next frame.
          {
            std::lock_guard<std::mutex> g(job_mu);
            if (job.pending) break;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        pace_init = false;
      }
    }
    if (o.realtime) {
      const int sp = window ? window->speed() : 1;
      const auto now = std::chrono::steady_clock::now();
      if (!pace_init || sp != pace_speed || pace_next + std::chrono::milliseconds(100) < now) {
        pace_init = true;
        pace_speed = sp;
        pace_next = now;
      }
      pace_next += std::chrono::microseconds(1000000 / 60 / sp);
      std::this_thread::sleep_until(pace_next);
    }
#else
    if (o.realtime) {
      pace_next += std::chrono::microseconds(1000000 / 60);
      std::this_thread::sleep_until(pace_next);
    }
#endif
    if (o.serve_frame && f == o.serve_frame && !serve()) std::_Exit(1);
    if (o.frames && f >= o.frames) {
      if (!o.shot.empty() && !m.gpu.save_png(o.shot)) std::fprintf(stderr, "cannot write %s\n", o.shot.c_str());
      if (!o.shot_vram.empty() && !m.gpu.save_png(o.shot_vram, true)) std::fprintf(stderr, "cannot write %s\n", o.shot_vram.c_str());
      if (!o.dump_ram.empty()) {
        std::FILE* f = std::fopen(o.dump_ram.c_str(), "wb");
        if (f) {
          std::fwrite(m.ram.data(), 1, m.ram.size(), f);
          std::fclose(f);
        } else {
          std::fprintf(stderr, "cannot write %s\n", o.dump_ram.c_str());
        }
      }
      m.sio.flush();
      if (hash_file) std::fclose(hash_file);
      wav.close();
      const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      if (!o.watches.empty()) std::fprintf(stderr, "[watch] %llu hits\n", static_cast<unsigned long long>(watch_hits));
      std::fprintf(stderr, "stopped after %llu frames (%llu cycles, %.2f s, %.2f frames per second)\n", static_cast<unsigned long long>(f), static_cast<unsigned long long>(m.cpu.cycles), secs,
                   secs > 0 ? static_cast<double>(f) / secs : 0.0);
      std::exit(0);
    }
  };

  // The program's entry (or the state's block) with everything above it on the host's stack; a loaded state ends that stack with StateLoaded and
  // continues from the state's block in the interpreter.
  auto run_program = [&] {
    bool resume = start_from_state;
    for (;;) {
      try {
        if (resume) m.resume();
        else call(c, pc);
        return;
      } catch (const StateLoaded&) {
        resume = true;
      }
    }
  };

#ifdef PS1RT_SDL
  if (window) {
    // The game runs on its own thread; this one shows the window until it is closed (the process then ends with the game thread).
    std::atomic<bool> game_done{false};
    std::thread game([&] {
      run_program();
      game_done = true;
    });
    window->run(game_done);
    // Window closed: the game thread stops between two frames (flushing the memory card); a game stuck inside a frame is cut off after a second.
    const bool restart = window->restart_requested();
    restart_after = restart;
    quit_requested = true;
    for (int i = 0; i < 200 && !game_done && !frames_stopped; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    m.sio.flush();
    std::fflush(stderr);
    if (restart) {
      window.reset();  // the window and the sound device are gone before the new program opens its own
      const int status = ps2rt::sdl3::restart_self(argv);
      std::fprintf(stderr, "restart failed\n");
      std::_Exit(status < 0 ? 1 : status);
    }
    std::_Exit(0);
  }
#endif
  run_program();
  m.sio.flush();
  std::fputs("the game returned from its entry point\n", stderr);
  return 0;
}

}  // namespace ps1rt
