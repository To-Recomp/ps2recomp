// SPDX-License-Identifier: GPL-3.0-or-later
// psp-movie-audio: runs the soundtrack of PSMF movies (.pmf) through the same MpegPlayer / ATRAC3plus path as sceMpegAtracDecode and
// reports what comes out: streams, frame counts, peak and RMS per second, silent frames. Game independent.
//   psp-movie-audio [--wav out.wav] [--seconds] movie.pmf...      (--wav takes one movie)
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

static bool analyse(const std::string& path, const std::string& wav_path, bool per_second) {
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
  while (player.next_audio(au)) {
    channels = au.channels;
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
  return frames != 0 && peak != 0;
}

int main(int argc, char** argv) {
  std::string wav;
  bool per_second = false;
  std::vector<std::string> files;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--wav") && i + 1 < argc) wav = argv[++i];
    else if (!std::strcmp(argv[i], "--seconds")) per_second = true;
    else files.push_back(argv[i]);
  }
  if (files.empty() || (!wav.empty() && files.size() != 1)) {
    std::fprintf(stderr, "usage: psp-movie-audio [--wav out.wav] [--seconds] movie.pmf...   (--wav takes one movie)\n");
    return 2;
  }
  bool ok = true;
  for (const auto& f : files) ok = analyse(f, wav, per_second) && ok;
  return ok ? 0 : 1;
}
