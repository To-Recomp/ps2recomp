// SPDX-License-Identifier: GPL-3.0-or-later
// psp-movie-audio: runs the soundtrack of PSMF movies (.pmf) through the same MpegPlayer / ATRAC3plus path as sceMpegAtracDecode and
// reports what comes out: streams, frame counts, peak and RMS per second, silent frames. Game independent.
//   psp-movie-audio [--wav out.wav] [--at3 out.at3] [--seconds] movie.pmf...      (--wav and --at3 take one movie)
// --at3 writes the undecoded frames as an ATRAC3plus RIFF file, so another decoder (FFmpeg) can be compared with this one.
// --y4m out.y4m decodes the picture stream instead and writes it as YUV4MPEG2 (4:2:0, one frame per access unit, in the order they come out of the
// decoder), so FFmpeg's `-f rawvideo` decode of the same file can be compared with it; the line it prints counts frames and time stamps.
// Exit status 1 when a movie has no audio stream, no decodable frame, or only silence.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "mpeg_player.hpp"
#include "psprt/audio.hpp"

using namespace psprt;

static void put16(std::vector<u8>& v, u32 x) { v.push_back(u8(x)); v.push_back(u8(x >> 8)); }
static void put32(std::vector<u8>& v, u32 x) { put16(v, x & 0xffff); put16(v, x >> 16); }

// RIFF/WAVE_FORMAT_EXTENSIBLE with the ATRAC3plus sub-format, as the .at3 files of the PSP.
static bool write_at3(const std::string& path, const std::vector<std::vector<u8>>& frames, int channels) {
  if (frames.empty()) return false;
  static const u8 guid[16] = {0xbf, 0xaa, 0x23, 0xe9, 0x58, 0xcb, 0x71, 0x44, 0xa1, 0x19, 0xff, 0xfa, 0x01, 0xe4, 0xce, 0x62};
  const u32 block = static_cast<u32>(frames[0].size());
  std::vector<u8> fmt;
  put16(fmt, 0xFFFE); put16(fmt, channels); put32(fmt, 44100); put32(fmt, block * 44100 / 2048); put16(fmt, block); put16(fmt, 0);
  put16(fmt, 34); put16(fmt, 0); put32(fmt, channels == 2 ? 3 : 4);
  fmt.insert(fmt.end(), guid, guid + 16);
  put16(fmt, 1); put16(fmt, 0); put32(fmt, 0); put32(fmt, 0);  // version, parameter word (unused by FFmpeg), reserved
  std::vector<u8> out;
  const u32 data_size = static_cast<u32>(frames.size() * block);
  out.insert(out.end(), {'R', 'I', 'F', 'F'}); put32(out, 4 + 8 + u32(fmt.size()) + 8 + data_size);
  out.insert(out.end(), {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '}); put32(out, u32(fmt.size()));
  out.insert(out.end(), fmt.begin(), fmt.end());
  out.insert(out.end(), {'d', 'a', 't', 'a'}); put32(out, data_size);
  for (const auto& f : frames) out.insert(out.end(), f.begin(), f.end());
  std::ofstream o(path, std::ios::binary);
  o.write(reinterpret_cast<const char*>(out.data()), std::streamsize(out.size()));
  return bool(o);
}

// Decodes every access unit of the movie; writes a Y4M file when `y4m_path` is not empty.
static bool analyse_video(const std::string& path, const std::string& y4m_path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    std::printf("%s: cannot open\n", path.c_str());
    return false;
  }
  std::vector<u8> file((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  Psmf info;
  if (!info.open(file.data(), file.size()) || !info.video_stream()) {
    std::printf("%s: not a PSMF with video\n", path.c_str());
    return false;
  }
  MpegPlayer player;
  player.reset();
  player.select(true, false);
  player.feed(file.data(), file.size());
  player.end_of_data();
  std::ofstream out;
  if (!y4m_path.empty()) out.open(y4m_path, std::ios::binary);
  if (!y4m_path.empty() && !out) {
    std::printf("  cannot write %s\n", y4m_path.c_str());
    return false;
  }
  unsigned units = 0, pictures = 0, missing = 0, backwards = 0;
  s64 last_pts = -1;
  Psmf::AccessUnit au;
  h264::Frame fr;
  while (player.next_video(au)) {
    ++units;
    if (!player.decode_video(au, fr)) {
      ++missing;
      continue;
    }
    if (fr.pts < last_pts) ++backwards;
    last_pts = fr.pts;
    if (!y4m_path.empty()) {
      if (pictures == 0) {
        char head[96];
        std::snprintf(head, sizeof head, "YUV4MPEG2 W%d H%d F30000:1001 Ip A1:1 C420jpeg\n", fr.w, fr.h);
        out << head;
      }
      out << "FRAME\n";
      out.write(reinterpret_cast<const char*>(fr.y.data()), std::streamsize(fr.y.size()));
      out.write(reinterpret_cast<const char*>(fr.u.data()), std::streamsize(fr.u.size()));
      out.write(reinterpret_cast<const char*>(fr.v.data()), std::streamsize(fr.v.size()));
    }
    ++pictures;
  }
  std::printf("%s: %u access units, %u pictures, %u without a picture, %u time stamps going backwards, %dx%d\n", path.c_str(), units, pictures,
              missing, backwards, fr.w, fr.h);
  return pictures != 0;
}

static bool analyse(const std::string& path, const std::string& wav_path, const std::string& at3_path, bool per_second) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    std::printf("%s: cannot open\n", path.c_str());
    return false;
  }
  std::vector<u8> file((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  Psmf info;
  if (!info.open(file.data(), file.size())) {
    std::printf("%s: not a PSMF\n", path.c_str());
    return false;
  }
  const Psmf::Stream* a = info.audio_stream();
  const Psmf::Stream* v = info.video_stream();
  std::printf("%s: version %s, %dx%d, %.1f s, audio %s\n", path.c_str(), info.version().c_str(), v ? v->width : 0, v ? v->height : 0,
              info.duration_pts() / 90000.0, a ? "present" : "ABSENT");
  if (!a) return false;

  MpegPlayer player;
  player.reset();
  player.select(false, true);
  player.feed(file.data(), file.size());
  player.end_of_data();

  WavWriter wav;
  if (!wav_path.empty() && !wav.open(wav_path)) {
    std::printf("  cannot write %s\n", wav_path.c_str());
    return false;
  }
  unsigned frames = 0, silent = 0;
  double sum2 = 0, sec2 = 0;
  int peak = 0, sec_peak = 0, channels = 0;
  u64 samples = 0, sec_samples = 0;
  std::vector<s16> pcm(kMpegAtracOutBytes / 2);
  Psmf::AudioUnit au;
  std::vector<std::vector<u8>> raw;
  while (player.next_audio(au)) {
    channels = au.channels;
    if (!at3_path.empty()) raw.push_back(au.data);
    player.decode_audio(au, pcm.data());
    int fpeak = 0;
    for (s16 s : pcm) {
      const int m = std::abs(static_cast<int>(s));
      fpeak = std::max(fpeak, m);
      sum2 += double(s) * s;
      sec2 += double(s) * s;
    }
    peak = std::max(peak, fpeak);
    sec_peak = std::max(sec_peak, fpeak);
    samples += pcm.size();
    sec_samples += pcm.size();
    ++frames;
    if (fpeak == 0) ++silent;
    wav.write(pcm.data(), 2048);
    if (per_second && sec_samples >= 2u * 44100) {
      std::printf("  t=%3llus  peak %5d  rms %7.1f\n", static_cast<unsigned long long>(samples / 2 / 44100), sec_peak,
                  std::sqrt(sec2 / double(sec_samples)));
      sec2 = 0;
      sec_peak = 0;
      sec_samples = 0;
    }
  }
  const double rms = samples ? std::sqrt(sum2 / double(samples)) : 0;
  std::printf("  %u frames (%d ch, %.1f s), %u silent, peak %d, rms %.1f\n", frames, channels, frames * 2048.0 / 44100, silent, peak, rms);
  if (!at3_path.empty() && !write_at3(at3_path, raw, channels)) {
    std::printf("  cannot write %s\n", at3_path.c_str());
    return false;
  }
  return frames != 0 && peak != 0;
}

int main(int argc, char** argv) {
  std::string wav, at3, y4m;
  bool video = false, per_second = false;
  std::vector<std::string> files;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--wav") && i + 1 < argc) wav = argv[++i];
    else if (!std::strcmp(argv[i], "--at3") && i + 1 < argc) at3 = argv[++i];
    else if (!std::strcmp(argv[i], "--y4m") && i + 1 < argc) y4m = argv[++i], video = true;
    else if (!std::strcmp(argv[i], "--video")) video = true;
    else if (!std::strcmp(argv[i], "--seconds")) per_second = true;
    else files.push_back(argv[i]);
  }
  if (files.empty() || ((!wav.empty() || !at3.empty() || !y4m.empty()) && files.size() != 1)) {
    std::fprintf(stderr, "usage: psp-movie-audio [--wav out.wav] [--at3 out.at3] [--y4m out.y4m] [--video] [--seconds] movie.pmf...   (--wav, --at3 and --y4m take one movie)\n");
    return 2;
  }
  bool ok = true;
  for (const auto& f : files) ok = (video ? analyse_video(f, y4m) : analyse(f, wav, at3, per_second)) && ok;
  return ok ? 0 : 1;
}
