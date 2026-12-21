// SPDX-License-Identifier: GPL-3.0-or-later
#include "psprt/runner.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "ps2recomp/elf.hpp"
#include "ps2recomp/psp_module.hpp"
#include "ps2rt/disc.hpp"
#include "psprt/audio.hpp"
#include "psprt/kernel.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

struct Press {
  u64 frame;
  u32 buttons;
  u64 hold;
};

u32 button_mask(const std::string& names) {
  static const struct { const char* n; u32 m; } kButtons[] = {
      {"select", 0x1}, {"start", 0x8}, {"up", 0x10}, {"right", 0x20}, {"down", 0x40}, {"left", 0x80}, {"l", 0x100}, {"r", 0x200},
      {"triangle", 0x1000}, {"circle", 0x2000}, {"cross", 0x4000}, {"square", 0x8000}};
  u32 m = 0;
  size_t i = 0;
  while (i <= names.size()) {
    size_t j = names.find('+', i);
    if (j == std::string::npos) j = names.size();
    const std::string n = names.substr(i, j - i);
    for (const auto& b : kButtons)
      if (n == b.n) m |= b.m;
    i = j + 1;
  }
  return m;
}

// Writes an RGBA image as a PNG (stored deflate blocks: no compression library needed).
bool write_png(const std::string& path, const std::vector<u32>& rgba, int w, int h) {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  static u32 table[256];
  if (!table[1]) {
    for (u32 n = 0; n < 256; ++n) {
      u32 c = n;
      for (int k = 0; k < 8; ++k) c = c & 1 ? 0xedb88320u ^ (c >> 1) : c >> 1;
      table[n] = c;
    }
  }
  auto crc = [&](const u8* p, size_t n, u32 c = 0xffffffffu) {
    for (size_t i = 0; i < n; ++i) c = table[(c ^ p[i]) & 255] ^ (c >> 8);
    return c;
  };
  auto be32 = [](u32 v) { return std::vector<u8>{static_cast<u8>(v >> 24), static_cast<u8>(v >> 16), static_cast<u8>(v >> 8), static_cast<u8>(v)}; };
  auto chunk = [&](const char* type, const std::vector<u8>& data) {
    std::vector<u8> body(type, type + 4);
    body.insert(body.end(), data.begin(), data.end());
    const auto len = be32(static_cast<u32>(data.size()));
    std::fwrite(len.data(), 1, 4, f);
    std::fwrite(body.data(), 1, body.size(), f);
    const auto cr = be32(~crc(body.data(), body.size()));
    std::fwrite(cr.data(), 1, 4, f);
  };
  static const u8 sig[8] = {0x89, 'P', 'N', 'G', 13, 10, 26, 10};
  std::fwrite(sig, 1, 8, f);
  std::vector<u8> ihdr = be32(static_cast<u32>(w));
  const auto hh = be32(static_cast<u32>(h));
  ihdr.insert(ihdr.end(), hh.begin(), hh.end());
  ihdr.insert(ihdr.end(), {8, 6, 0, 0, 0});
  chunk("IHDR", ihdr);
  std::vector<u8> raw;
  for (int y = 0; y < h; ++y) {
    raw.push_back(0);
    for (int x = 0; x < w; ++x) {
      const u32 p = rgba[static_cast<size_t>(y) * w + x];
      raw.push_back(static_cast<u8>(p));
      raw.push_back(static_cast<u8>(p >> 8));
      raw.push_back(static_cast<u8>(p >> 16));
      raw.push_back(static_cast<u8>(p >> 24));
    }
  }
  std::vector<u8> z = {0x78, 0x01};
  u32 a = 1, b = 0;
  for (size_t i = 0; i < raw.size(); i += 65535) {
    const size_t n = std::min<size_t>(65535, raw.size() - i);
    z.push_back(i + n >= raw.size());
    z.push_back(static_cast<u8>(n));
    z.push_back(static_cast<u8>(n >> 8));
    z.push_back(static_cast<u8>(~n));
    z.push_back(static_cast<u8>((~n) >> 8));
    z.insert(z.end(), raw.begin() + i, raw.begin() + i + n);
  }
  for (u8 v : raw) {
    a = (a + v) % 65521;
    b = (b + a) % 65521;
  }
  const auto ad = be32((b << 16) | a);
  z.insert(z.end(), ad.begin(), ad.end());
  chunk("IDAT", z);
  chunk("IEND", {});
  std::fclose(f);
  return true;
}

// 44.1 kHz 16-bit stereo WAV written as the audio arrives; the header is patched on `sync`, so the file is valid whenever the run ends.
class WavWriter {
 public:
  bool open(const std::string& path) {
    f_ = std::fopen(path.c_str(), "wb");
    if (!f_) return false;
    sync();
    return true;
  }
  ~WavWriter() {
    if (f_) {
      sync();
      std::fclose(f_);
    }
  }
  void write(const s16* stereo, u32 frames) {
    if (!f_) return;
    std::fseek(f_, 0, SEEK_END);
    std::fwrite(stereo, 4, frames, f_);
    bytes_ += static_cast<u64>(frames) * 4;
  }
  void sync() {
    if (!f_) return;
    auto le32 = [](u32 v) { return std::vector<u8>{static_cast<u8>(v), static_cast<u8>(v >> 8), static_cast<u8>(v >> 16), static_cast<u8>(v >> 24)}; };
    std::vector<u8> h;
    auto put = [&](const void* p, size_t n) { h.insert(h.end(), static_cast<const u8*>(p), static_cast<const u8*>(p) + n); };
    auto put32 = [&](u32 v) { const auto b = le32(v); h.insert(h.end(), b.begin(), b.end()); };
    auto put16 = [&](u32 v) { h.push_back(static_cast<u8>(v)); h.push_back(static_cast<u8>(v >> 8)); };
    put("RIFF", 4);
    put32(static_cast<u32>(36 + bytes_));
    put("WAVEfmt ", 8);
    put32(16);
    put16(1);
    put16(2);
    put32(kAudioRate);
    put32(kAudioRate * 4);
    put16(4);
    put16(16);
    put("data", 4);
    put32(static_cast<u32>(bytes_));
    std::fseek(f_, 0, SEEK_SET);
    std::fwrite(h.data(), 1, h.size(), f_);
    std::fflush(f_);
  }

 private:
  std::FILE* f_ = nullptr;
  u64 bytes_ = 0;
};

// The frame buffer the game last set, as RGBA.
std::vector<u32> read_display(Machine& m, int& w, int& h) {
  w = 480;
  h = 272;
  std::vector<u32> out(static_cast<size_t>(w) * h, 0xff000000u);
  const u32 p = m.fb_addr & 0x3fffffffu;
  const u8* base = nullptr;
  if (p - kVramBase < 0x00800000u) base = m.vram.data() + ((p - kVramBase) & (kVramSize - 1));
  else if (p - kRamBase < kRamSize) base = m.ram.data() + (p - kRamBase);
  if (!base) return out;
  const unsigned bpp = m.fb_format == 3 ? 4 : 2;
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const size_t off = (static_cast<size_t>(y) * m.fb_stride + x) * bpp;
      if (base + off + bpp > m.vram.data() + m.vram.size() && p - kVramBase < 0x00800000u) continue;
      u32 r, g, bl;
      if (bpp == 4) {
        u32 v;
        std::memcpy(&v, base + off, 4);
        r = v & 255; g = (v >> 8) & 255; bl = (v >> 16) & 255;
      } else {
        u16 v;
        std::memcpy(&v, base + off, 2);
        switch (m.fb_format) {
          case 0: r = (v & 31) * 255 / 31; g = ((v >> 5) & 63) * 255 / 63; bl = ((v >> 11) & 31) * 255 / 31; break;
          case 1: r = (v & 31) * 255 / 31; g = ((v >> 5) & 31) * 255 / 31; bl = ((v >> 10) & 31) * 255 / 31; break;
          default: r = (v & 15) * 17; g = ((v >> 4) & 15) * 17; bl = ((v >> 8) & 15) * 17; break;
        }
      }
      out[static_cast<size_t>(y) * w + x] = 0xff000000u | (bl << 16) | (g << 8) | r;
    }
  return out;
}

}  // namespace

int run_game(int argc, char** argv, void (*register_game)(), const char* module_path) {
  std::string disc_path, ms_dir, shot_prefix, shot_every_prefix, wav_path;
  u64 frames = 0, shot_every = 0;
  std::vector<Press> presses;
  std::vector<std::pair<u32, u32>> peeks;  // --peek ADDR[:WORDS]: guest memory printed when the frame limit is reached
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : std::string(); };
    if (a == "--disc") disc_path = next();
    else if (a == "--ms-dir") ms_dir = next();
    else if (a == "--wav") wav_path = next();
    else if (a == "--frames") frames = std::strtoull(next().c_str(), nullptr, 10);
    else if (a == "--shot") shot_prefix = next();
    else if (a == "--shot-every") {
      const std::string v = next();
      const auto colon = v.find(':');
      shot_every = std::strtoull(v.c_str(), nullptr, 10);
      if (colon != std::string::npos) shot_every_prefix = v.substr(colon + 1);
    } else if (a == "--press") {
      const std::string v = next();
      const auto c1 = v.find(':'), c2 = v.rfind(':');
      if (c1 == std::string::npos || c1 == c2) {
        std::fprintf(stderr, "--press FRAME:BUTTONS:HOLD\n");
        return 2;
      }
      presses.push_back({std::strtoull(v.c_str(), nullptr, 10), button_mask(v.substr(c1 + 1, c2 - c1 - 1)), std::strtoull(v.c_str() + c2 + 1, nullptr, 10)});
    } else if (a == "--peek") {
      const std::string v = next();
      const auto colon = v.find(':');
      peeks.push_back({static_cast<u32>(std::strtoul(v.c_str(), nullptr, 0)), colon == std::string::npos ? 1u : static_cast<u32>(std::strtoul(v.c_str() + colon + 1, nullptr, 0))});
    } else if (a == "--no-window") {
    } else {
      std::fprintf(stderr, "unknown option %s\n", a.c_str());
      return 2;
    }
  }
  if (disc_path.empty()) {
    std::fputs("usage: --disc GAME.iso [--ms-dir DIR] [--wav FILE] [--frames N] [--shot PREFIX] [--shot-every N:PREFIX] [--press FRAME:BUTTONS:HOLD]\n", stderr);
    return 2;
  }
  ps2rt::Disc disc;
  if (!disc.open(disc_path)) {
    std::fprintf(stderr, "cannot read %s as a disc image\n", disc_path.c_str());
    return 1;
  }
  std::vector<u8> bytes;
  if (!disc.read_file(module_path, bytes)) {
    std::fprintf(stderr, "%s is not on the disc\n", module_path);
    return 1;
  }
  Machine machine;
  machine.disc = &disc;
  machine.ms_dir = ms_dir;
  ps2recomp::Elf elf;
  try {
    elf = ps2recomp::Elf::from_prx(bytes, 0x08804000);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "cannot load the module: %s\n", e.what());
    return 1;
  }
  u32 image_end = 0;
  for (const auto& s : elf.segments()) {
    if (s.vaddr - kRamBase >= kRamSize || s.mem_size > kRamSize - (s.vaddr - kRamBase)) {
      std::fprintf(stderr, "module segment outside RAM\n");
      return 1;
    }
    std::memcpy(machine.ram.data() + (s.vaddr - kRamBase), s.data.data(), s.data.size());
    image_end = std::max(image_end, s.vaddr + s.mem_size);
  }
  const ps2recomp::psp::ModuleInfo mod = ps2recomp::psp::read_module(elf);
  register_game();

  g_machine = &machine;
  WavWriter wav;
  if (!wav_path.empty()) {
    if (!wav.open(wav_path)) {
      std::fprintf(stderr, "cannot write %s\n", wav_path.c_str());
      return 1;
    }
    machine.audio_sink = [&wav](const s16* stereo, u32 frames) { wav.write(stereo, frames); };
  }
  u64 frame = 0;
  machine.on_vblank = [&](Machine& m) {
    ++frame;
    if (!wav_path.empty()) {
      audio_update(m);
      wav.sync();
    }
    u32 buttons = 0;
    for (const auto& p : presses)
      if (frame >= p.frame && frame < p.frame + p.hold) buttons |= p.buttons;
    m.pad_buttons = buttons;
    auto shot = [&](const std::string& path) {
      int w, h;
      const auto img = read_display(m, w, h);
      if (!write_png(path, img, w, h)) std::fprintf(stderr, "cannot write %s\n", path.c_str());
    };
    if (shot_every && frame % shot_every == 0) shot(shot_every_prefix + std::to_string(frame) + ".png");
    if (frames && frame >= frames) {
      if (!shot_prefix.empty()) shot(shot_prefix + ".png");
      if (!wav_path.empty()) {
        audio_drain(m);
        wav.sync();
      }
      if (std::getenv("PSPRT_DUMP_THREADS")) dump_threads();
      for (const auto& [at, n] : peeks) {
        for (u32 k = 0; k < n; ++k) {
          const u32 a = at + 4 * k;
          if (k % 8 == 0) std::fprintf(stderr, "%s[peek] %08x:", k ? "\n" : "", a);
          const u32 p = a & 0x3fffffffu;
          u32 v = 0;
          if (p >= kRamBase && p - kRamBase < kRamSize) std::memcpy(&v, m.ram.data() + (p - kRamBase), 4);
          std::fprintf(stderr, " %08x", v);
        }
        std::fputc('\n', stderr);
      }
      std::fprintf(stderr, "stopped after %llu frames (%llu cycles)\n", static_cast<unsigned long long>(frame), static_cast<unsigned long long>(g_cycles));
      std::fflush(stderr);
      std::_Exit(0);
    }
  };
  return run_machine(machine, elf.entry(), mod.gp, image_end, std::string("disc0:/") + module_path);
}

}  // namespace psprt
