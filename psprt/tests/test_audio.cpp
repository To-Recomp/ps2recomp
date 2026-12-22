// SPDX-License-Identifier: GPL-3.0-or-later
// Audio: the sceAudio mixer and stream, WAV output, ATRAC3plus positions/loops over a fake frame decoder, VAG decoding, SAS envelopes and mixing.
// Everything runs on synthetic data; set TOE_AT3 to an extracted .at3 file for the additional real-data check.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "psprt/atrac3plus.hpp"
#include "psprt/audio.hpp"
#include "test_util.hpp"

using namespace psprt;

#define CHECK_EQ(a, b)                                                                                  \
  do {                                                                                                  \
    const long long va = (long long)(a), vb = (long long)(b);                                           \
    if (va != vb) {                                                                                     \
      std::printf("FAIL %s:%d: %s = %lld, expected %lld\n", __FILE__, __LINE__, #a, va, vb);            \
      g_failures++;                                                                                         \
    }                                                                                                   \
  } while (0)

namespace {

// ---- sceAudio ---------------------------------------------------------------------------------------------------------------------------
struct Collect {
  std::vector<s16> pcm;
  AudioSink sink() {
    return [this](const s16* s, u32 n) { pcm.insert(pcm.end(), s, s + n * 2); };
  }
  s16 l(size_t f) const { return pcm[f * 2]; }
  s16 r(size_t f) const { return pcm[f * 2 + 1]; }
};

std::vector<s16> stereo_const(u32 frames, s16 l, s16 r) {
  std::vector<s16> v(frames * 2);
  for (u32 i = 0; i < frames; ++i) v[i * 2] = l, v[i * 2 + 1] = r;
  return v;
}

void test_mixer() {
  AudioMixer m;
  Collect out;
  m.queue(0, 100, stereo_const(50, 1000, -1000), 0x8000, 0x8000);
  m.queue(1, 120, stereo_const(10, 200, 200), 0x4000, 0x2000);  // half left, quarter right
  m.render_until(90, out.sink());
  CHECK_EQ(out.pcm.size(), 180);
  CHECK_EQ(m.rendered(), 90);
  CHECK_EQ(m.end_frame(), 150);
  m.render_until(200, out.sink());
  CHECK_EQ(out.pcm.size(), 400);
  CHECK_EQ(out.l(99), 0);
  CHECK_EQ(out.l(100), 1000);
  CHECK_EQ(out.r(100), -1000);
  CHECK_EQ(out.l(119), 1000);
  CHECK_EQ(out.l(120), 1100);  // 1000 + 200/2
  CHECK_EQ(out.r(120), -950);  // -1000 + 200/4
  CHECK_EQ(out.l(130), 1000);
  CHECK_EQ(out.l(149), 1000);
  CHECK_EQ(out.l(150), 0);

  // Saturation and amplification (0xffff is nearly 2x).
  AudioMixer m2;
  Collect o2;
  m2.queue(0, 0, stereo_const(4, 30000, -30000), 0x8000, 0x8000);
  m2.queue(1, 0, stereo_const(4, 30000, -30000), 0x8000, 0x8000);
  m2.queue(2, 4, stereo_const(2, 20000, 20000), 0xffff, 0);
  m2.render_until(6, o2.sink());
  CHECK_EQ(o2.l(0), 32767);
  CHECK_EQ(o2.r(0), -32768);
  CHECK_EQ(o2.l(4), 32767);  // 20000 * 0xffff / 0x8000 = 39998 clips
  CHECK_EQ(o2.r(4), 0);

  // A volume change reaches buffers that are still queued.
  AudioMixer m3;
  Collect o3;
  m3.queue(3, 10, stereo_const(10, 8000, 8000), 0x8000, 0x8000);
  m3.set_volume(3, 0x4000, 0x4000);
  m3.render_until(20, o3.sink());
  CHECK_EQ(o3.l(10), 4000);
  // Long runs are delivered in order without losing frames (chunking).
  AudioMixer m4;
  Collect o4;
  std::vector<s16> ramp(5000 * 2);
  for (u32 i = 0; i < 5000; ++i) ramp[i * 2] = ramp[i * 2 + 1] = static_cast<s16>(i);
  m4.queue(0, 0, std::move(ramp), 0x8000, 0x8000);
  m4.render_until(5000, o4.sink());
  CHECK_EQ(o4.pcm.size(), 10000);
  bool ok = true;
  for (u32 i = 0; i < 5000; ++i) ok &= o4.l(i) == static_cast<s16>(i);
  CHECK(ok);
}

// Buffers arrive per channel with the machine's clock: a buffer starts when handed over or when the channel's previous one ends.
void test_stream() {
  u64 now_us = 0;
  Collect out;
  AudioStream st(out.sink(), [&] { return now_us; });
  const std::vector<s16> a = stereo_const(441, 1000, 1000);  // 10 ms
  st.push(0, a.data(), 441, 0x8000, 0x8000);
  now_us = 4000;  // the next buffer on the channel is queued while the first still plays: it follows it
  st.push(0, a.data(), 441, 0x8000, 0x8000);
  now_us = 5000;
  const std::vector<s16> b = stereo_const(441, 50, 50);
  st.push(1, b.data(), 441, 0x4000, 0x8000);  // another channel starts at once
  now_us = 100000;  // a late buffer after silence
  st.push(0, b.data(), 441, 0x8000, 0x8000);
  st.update();
  const u64 f5 = 5000ull * kAudioRate / 1000000, f100 = 100000ull * kAudioRate / 1000000;
  CHECK_EQ(out.pcm.size() / 2, f100);  // gap free up to now
  CHECK_EQ(out.l(0), 1000);
  CHECK_EQ(out.l(440 + 441), 1000);  // the second buffer is contiguous with the first
  CHECK_EQ(out.l(441 * 2), 0);
  CHECK_EQ(out.l(f5), 1000 + 25);  // channel 1 at half volume on the left
  CHECK_EQ(out.r(f5), 1000 + 50);
  now_us = 120000;
  st.update();
  CHECK_EQ(out.l(f100), 50);
  CHECK_EQ(out.l(f100 + 441), 0);

  // Out-of-range channels are ignored.
  st.push(8, a.data(), 441, 0x8000, 0x8000);
  st.push(-1, a.data(), 441, 0x8000, 0x8000);
  now_us = 200000;
  st.update();
  CHECK_EQ(out.l(120000ull * kAudioRate / 1000000 + 10), 0);
}

void test_wav() {
  const std::string path = "test_audio_out.wav";
  {
    WavWriter w;
    CHECK(w.open(path));
    std::vector<s16> pcm(kAudioRate * 2, 0x0102);  // one second: the header is patched while writing
    w.write(pcm.data(), kAudioRate);
    w.write(pcm.data(), 10);
    CHECK_EQ(w.frames(), kAudioRate + 10);
  }
  std::ifstream in(path, std::ios::binary);
  std::vector<u8> f((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  in.close();
  std::remove(path.c_str());
  CHECK_EQ(f.size(), 44 + (kAudioRate + 10) * 4);
  CHECK(std::memcmp(f.data(), "RIFF", 4) == 0 && std::memcmp(f.data() + 8, "WAVEfmt ", 8) == 0 && std::memcmp(f.data() + 36, "data", 4) == 0);
  auto rd32 = [&](size_t o) { return f[o] | (f[o + 1] << 8) | (f[o + 2] << 16) | (static_cast<u32>(f[o + 3]) << 24); };
  CHECK_EQ(rd32(4), f.size() - 8);
  CHECK_EQ(rd32(24), kAudioRate);
  CHECK_EQ(rd32(40), (kAudioRate + 10) * 4);
  CHECK_EQ(f[44], 0x02);
  CHECK_EQ(f[45], 0x01);
}

// __sceSasCoreWithMix keeps what the game put in the buffer (a movie's audio decoded by the game) and adds the voices, then applies the volumes.
void test_sas_with_mix() {
  s16 io[8] = {100, -100, 20000, -20000, 5, 5, 7, 7};
  const s16 voices[8] = {50, 50, 20000, -20000, 1, 2, 3, 4};
  sas_mix_with_input(io, voices, 4, 0x1000, 0x1000);
  CHECK_EQ(io[0], 150);
  CHECK_EQ(io[1], -50);
  CHECK_EQ(io[2], 32767);   // clamped
  CHECK_EQ(io[3], -32768);
  s16 half[4] = {1000, 1000, 1000, 1000};
  const s16 none[4] = {};
  sas_mix_with_input(half, none, 2, 0x800, 0x400);
  CHECK_EQ(half[0], 500);
  CHECK_EQ(half[1], 250);
  CHECK_EQ(half[2], 500);
  CHECK_EQ(half[3], 250);
}

// The imported functions: a voice that was never keyed on reads as ended (the game polls this), a keyed one does not.
void test_hle() {
  Env e;
  constexpr u32 core = 0x08900000, pcm = 0x08910000;
  CHECK_EQ(e.hle("sceSasCore", "__sceSasInit", {core, 256, 32, 0, 44100}), 0);
  CHECK_EQ(e.hle("sceSasCore", "__sceSasGetEndFlag", {core}), 0xffffffffu);
  s16* p = reinterpret_cast<s16*>(e.m.host_ptr(pcm, 2048));
  for (int i = 0; i < 1024; ++i) p[i] = 1000;
  CHECK_EQ(e.hle("sceSasCore", "__sceSasSetVoicePCM", {core, 3, pcm, 1024, 0xffffffffu}), 0);
  CHECK_EQ(e.hle("sceSasCore", "__sceSasSetPitch", {core, 3, 0x1000}), 0);
  CHECK_EQ(e.hle("sceSasCore", "__sceSasSetVolume", {core, 3, 0x1000, 0x1000, 0, 0}), 0);
  CHECK_EQ(e.hle("sceSasCore", "__sceSasSetKeyOn", {core, 3}), 0);
  CHECK_EQ((e.hle("sceSasCore", "__sceSasGetEndFlag", {core}) >> 3) & 1, 0);
  CHECK_EQ((e.hle("sceSasCore", "__sceSasGetEndFlag", {core}) >> 2) & 1, 1);
  CHECK_EQ(e.hle("sceSasCore", "__sceSasSetPitch", {core, 40, 0x1000}), kSasErrVoice);
  // The mode given to __sceSasInit and the heights of all voices in one call (the same values as the single-voice query).
  CHECK_EQ(e.hle("sceSasCore", "__sceSasGetOutputmode", {core}), 0);
  constexpr u32 heights = 0x08930000;
  CHECK_EQ(e.hle("sceSasCore", "__sceSasGetAllEnvelopeHeights", {core, heights}), 0);
  const u32* hp = reinterpret_cast<const u32*>(e.m.host_ptr(heights, kSasMaxVoices * 4));
  for (u32 v = 0; v < kSasMaxVoices; ++v) CHECK_EQ(hp[v], e.hle("sceSasCore", "__sceSasGetEnvelopeHeight", {core, v}));
  // A buffer that is not ATRAC3plus is refused with the format error, not an id.
  CHECK_EQ(e.hle("sceAtrac3plus", "sceAtracSetDataAndGetID", {pcm, 2048}), kAtracErrUnknownFormat);
  CHECK_EQ(e.hle("sceAtrac3plus", "sceAtracReleaseAtracID", {5}), kAtracErrBadId);
}

// ---- sceAtrac3plus ----------------------------------------------------------------------------------------------------------------------
// Sample value = position in the stream (low 15 bits) on the left, its negative on the right.
struct FakeDecoder : AtracFrameDecoder {
  unsigned channels;
  std::vector<std::string>* log;
  FakeDecoder(unsigned ch, std::vector<std::string>* l) : channels(ch), log(l) {}
  void reset() override {
    if (log) log->push_back("reset");
  }
  bool decode(u32 frame, s16* out) override {
    if (log) log->push_back(std::to_string(frame));
    for (u32 i = 0; i < kAtracSamples; ++i) {
      const s16 v = static_cast<s16>((frame * kAtracSamples + i) & 0x7fff);
      if (channels == 1) out[i] = v;
      else out[i * 2] = v, out[i * 2 + 1] = static_cast<s16>(-v);
    }
    return true;
  }
};

AtracTrack make_track(u32 frames, u32 first_valid, u32 end_sample, u32 loop_start = 0, u32 loop_end = 0) {
  AtracTrack t;
  t.channels = 2;
  t.frame_count = frames;
  t.first_valid = first_valid;
  t.end_sample = end_sample;
  t.loop_start = loop_start;
  t.loop_end = loop_end;
  return t;
}

void test_atrac_container() {
  At3File f;
  f.channels = 2;
  f.frame_count = 10;
  f.total_samples = 15000;
  f.start_offset = 1024;
  f.loops.push_back({3000, 9000, 0});
  const AtracTrack t = AtracTrack::from_file(f);
  CHECK_EQ(t.first_valid, 1024 + 0x170);
  CHECK_EQ(t.end_sample, 15000 + 1024 + 0x170 - 1);
  CHECK_EQ(t.loop_start, 3000 + 0x170);
  CHECK_EQ(t.loop_end, 9000 + 0x170);
  f.total_samples = 0;  // unknown length: every frame counts
  CHECK_EQ(AtracTrack::from_file(f).end_sample, 10 * 2048 - 1);
  f.total_samples = 100000;  // more than the data holds: clipped
  CHECK_EQ(AtracTrack::from_file(f).end_sample, 10 * 2048 - 1);
  f.loops[0].end = 1000000;
  CHECK_EQ(AtracTrack::from_file(f).loop_end, 10 * 2048 - 1);
}

void test_atrac_stream() {
  std::vector<std::string> log;
  // 3 frames, signal from 0x170 to the 100th sample of frame 2.
  AtracPlayer p(make_track(3, 0x170, 2 * 2048 + 99), std::make_unique<FakeDecoder>(2, &log));
  std::vector<s16> out(2048 * 2);
  u32 n, fin;
  CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
  CHECK_EQ(n, 2048 - 0x170);  // the codec delay is not played
  CHECK_EQ(fin, 0);
  CHECK_EQ(out[0], 0x170);
  CHECK_EQ(out[1], -0x170);
  CHECK_EQ(out[(n - 1) * 2], 2047);
  CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
  CHECK_EQ(n, 2048);
  CHECK_EQ(out[0], 2048);
  CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
  CHECK_EQ(n, 100);  // the last block ends with the signal
  CHECK_EQ(fin, 1);
  CHECK_EQ(out[99 * 2], 2 * 2048 + 99);
  CHECK_EQ(p.decode(out.data(), &n, &fin), kAtracErrAllDataDecoded);
  CHECK_EQ(n, 0);
  CHECK_EQ(fin, 1);
  // Frames were decoded in order, none twice, no re-seek.
  CHECK(log == (std::vector<std::string>{"0", "1", "2"}));
  CHECK_EQ(p.set_loop_num(2), kAtracErrNoLoopInfo);

  // Mono is played on both sides.
  AtracTrack mt = make_track(1, 0, 2047);
  mt.channels = 1;
  AtracPlayer mp(mt, std::make_unique<FakeDecoder>(1, nullptr));
  CHECK_EQ(mp.decode(out.data(), &n, &fin), 0);
  CHECK_EQ(n, 2048);
  CHECK_EQ(fin, 1);
  CHECK_EQ(out[5 * 2], 5);
  CHECK_EQ(out[5 * 2 + 1], 5);
}

void test_atrac_loop() {
  std::vector<std::string> log;
  // Loop from position 2048+500 to 3*2048+999 (inclusive); the stream has 6 frames.
  const u32 ls = 2048 + 500, le = 3 * 2048 + 999;
  AtracPlayer p(make_track(6, 0, 6 * 2048 - 1, ls, le), std::make_unique<FakeDecoder>(2, &log));
  std::vector<s16> out(2048 * 2);
  u32 n, fin;
  CHECK_EQ(p.set_loop_num(1), 0);
  // frames 0..2 whole
  for (int i = 0; i < 3; ++i) {
    CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
    CHECK_EQ(n, 2048);
    CHECK_EQ(p.loop_num(), 1);
  }
  // frame 3 contains the loop end: it is played to its end, then the position jumps to the loop start
  CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
  CHECK_EQ(n, 2048);
  CHECK_EQ(p.loop_num(), 0);
  CHECK_EQ(p.position(), ls);
  // the jump lands in the middle of frame 1: a short block, then whole frames
  log.clear();
  CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
  CHECK_EQ(n, 2048 - 500);
  CHECK_EQ(out[0], static_cast<s16>(ls));
  CHECK_EQ(out[(n - 1) * 2], 2 * 2048 - 1);
  CHECK(log == (std::vector<std::string>{"reset", "0", "1"}));  // the decoder was re-primed with the frame before
  // ... and the loop is not taken again (count used up): the stream plays on to the end
  u32 blocks = 0, total = 0;
  do {
    CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
    total += n;
    ++blocks;
  } while (!fin && blocks < 20);
  CHECK_EQ(fin, 1);
  CHECK_EQ(blocks, 4);  // frames 2, 3, 4, 5
  CHECK_EQ(total, 4 * 2048);
  CHECK_EQ(p.decode(out.data(), &n, &fin), kAtracErrAllDataDecoded);

  // Forever: -1 never counts down and the end is never reached.
  AtracPlayer q(make_track(6, 0, 6 * 2048 - 1, ls, le), std::make_unique<FakeDecoder>(2, nullptr));
  CHECK_EQ(q.set_loop_num(-1), 0);
  u32 total_n = 0;
  for (int i = 0; i < 60; ++i) {
    CHECK_EQ(q.decode(out.data(), &n, &fin), 0);
    CHECK_EQ(fin, 0);
    total_n += n;
  }
  CHECK_EQ(q.loop_num(), -1);
  CHECK(total_n > 50 * 2048);

  // A loop that ends the stream: the finish flag is held back while loops remain, and set on the last pass.
  AtracPlayer r(make_track(2, 0, 2 * 2048 - 1, 0, 2 * 2048 - 1), std::make_unique<FakeDecoder>(2, nullptr));
  CHECK_EQ(r.set_loop_num(1), 0);
  for (int i = 0; i < 2; ++i) {
    CHECK_EQ(r.decode(out.data(), &n, &fin), 0);
    CHECK_EQ(fin, 0);
  }
  CHECK_EQ(r.position(), 0);
  CHECK_EQ(r.decode(out.data(), &n, &fin), 0);
  CHECK_EQ(r.decode(out.data(), &n, &fin), 0);
  CHECK_EQ(fin, 1);
}

void test_atrac_reset() {
  std::vector<std::string> log;
  AtracPlayer p(make_track(6, 0x170, 6 * 2048 - 1), std::make_unique<FakeDecoder>(2, &log));
  std::vector<s16> out(2048 * 2);
  u32 n, fin;
  for (int i = 0; i < 4; ++i) CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
  // Reset to sample 3000 of the signal: decoding goes on from exactly there, as after a fresh start at that position.
  CHECK(p.reset_position(3000));
  CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
  const u32 pos = 0x170 + 3000;
  CHECK_EQ(n, 2048 - pos % 2048);
  CHECK_EQ(out[0], static_cast<s16>(pos));
  CHECK_EQ(out[1], static_cast<s16>(-static_cast<int>(pos)));
  AtracPlayer q(make_track(6, 0x170, 6 * 2048 - 1), std::make_unique<FakeDecoder>(2, nullptr));
  CHECK(q.reset_position(3000));
  std::vector<s16> out2(2048 * 2);
  u32 n2;
  CHECK_EQ(q.decode(out2.data(), &n2, &fin), 0);
  CHECK_EQ(n2, n);
  CHECK(std::equal(out.begin(), out.begin() + n * 2, out2.begin()));
  CHECK_EQ(p.position(), q.position());
  // The overlap frames before the target were rebuilt after the jump (reset, frame 0, then frame 1 itself).
  CHECK(log[log.size() - 3] == "reset");
  CHECK(!p.reset_position(6 * 2048 - 0x170));  // past the end
  CHECK(p.reset_position(6 * 2048 - 0x170 - 1));
}

void test_atrac_buffer_info() {
  // Sample 5000 + first_valid 0x170 lies in frame 2; the file has 100 bytes of header, 376-byte frames, 8 of them.
  const AtracTrack t = make_track(8, 0x170, 8 * 2048 - 1);
  AtracBufferInfo bi;
  CHECK(atrac_buffer_info(t, 0x08900000, 100 + 8 * 376, 100, 376, 5000, &bi));
  CHECK_EQ(bi.write_pos_first, 0x08900000);
  CHECK_EQ(bi.writable_first, 100 + 8 * 376);
  CHECK_EQ(bi.read_pos_first, 100 + 2 * 376);
  CHECK_EQ(bi.min_write_first, 100 + 3 * 376);
  CHECK_EQ(bi.write_pos_second + bi.writable_second + bi.min_write_second + bi.read_pos_second, 0);
  CHECK(atrac_buffer_info(t, 0x08900000, 100 + 8 * 376, 100, 376, 8 * 2048 - 0x170 - 1, &bi));
  CHECK_EQ(bi.min_write_first, 100 + 8 * 376);  // clamped to the buffer
  CHECK(!atrac_buffer_info(t, 0x08900000, 100 + 8 * 376, 100, 376, 8 * 2048 - 0x170, &bi));
}

void test_atrac_real() {
  const char* path = std::getenv("TOE_AT3");
  if (!path) return;
  std::ifstream in(path, std::ios::binary);
  std::vector<u8> file((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  At3File f;
  CHECK(f.parse(file));
  if (f.frame_count == 0) return;
  struct Real : AtracFrameDecoder {
    const std::vector<u8>& file;
    const At3File& f;
    Atrac3plusDecoder dec;
    Real(const std::vector<u8>& fl, const At3File& af) : file(fl), f(af) { dec.init(af.channels, af.block_align); }
    void reset() override { dec.reset(); }
    bool decode(u32 frame, s16* out) override {
      return dec.decode_frame(file.data() + f.frame_offset(frame), f.block_align, out) == 2048;
    }
  };
  const AtracTrack t = AtracTrack::from_file(f);
  AtracPlayer p(t, std::make_unique<Real>(file, f));
  std::vector<s16> out(2048 * 2);
  u32 n, fin = 0;
  u64 total = 0;
  int guard = 0;
  while (!fin && guard++ < 100000) {
    CHECK_EQ(p.decode(out.data(), &n, &fin), 0);
    total += n;
  }
  CHECK_EQ(total, t.end_sample + 1 - t.first_valid);
  std::printf("real at3: %llu samples, %u frames, loop %u..%u\n", static_cast<unsigned long long>(total), f.frame_count, t.loop_start, t.loop_end);
  if (t.loop_end) {
    AtracPlayer q(t, std::make_unique<Real>(file, f));
    CHECK_EQ(q.set_loop_num(2), 0);
    guard = 0;
    fin = 0;
    while (!fin && guard++ < 100000) CHECK_EQ(q.decode(out.data(), &n, &fin), 0);
    CHECK_EQ(q.loop_num(), 0);
  }
}

// ---- sceSasCore -------------------------------------------------------------------------------------------------------------------------
struct Mem {
  std::vector<u8> bytes = std::vector<u8>(0x10000);
  SasMemory fn() {
    return [this](u32 addr, u32 len) -> const u8* { return addr + len <= bytes.size() ? bytes.data() + addr : nullptr; };
  }
};

void test_vag_decode() {
  s32 h1 = 0, h2 = 0;
  s16 out[28];
  u8 b[16] = {};
  // Predictor 0, shift 8: nibble 7 -> 0x7000 >> 8 = 112, nibble 8 -> -32768 >> 8 = -128.
  b[0] = 0x08;
  b[2] = 0x87;
  b[3] = 0xf1;  // nibbles: 1 (low) then f (high) -> 16, -1*16 ... (0xf000 as s16 = -4096 >> 8 = -16)
  VagDecoder::decode_block(b, h1, h2, out);
  CHECK_EQ(out[0], 112);
  CHECK_EQ(out[1], -128);
  CHECK_EQ(out[2], 16);
  CHECK_EQ(out[3], -16);
  CHECK_EQ(out[4], 0);

  // Predictor 1 (60/64 of the previous sample): 112, then 0 + (60*112+32)>>6 = 105, then (60*105+32)>>6 = 98.
  h1 = h2 = 0;
  u8 c[16] = {};
  c[0] = 0x18;
  c[2] = 0x07;
  VagDecoder::decode_block(c, h1, h2, out);
  CHECK_EQ(out[0], 112);
  CHECK_EQ(out[1], 105);
  CHECK_EQ(out[2], 98);
  CHECK_EQ(h1, out[27]);
  CHECK_EQ(h2, out[26]);

  // Predictor 2: (115*h1 - 52*h2 + 32) >> 6 with h1 = 100, h2 = 50 -> (11500 - 2600 + 32) >> 6 = 139.
  h1 = 100;
  h2 = 50;
  u8 d[16] = {};
  d[0] = 0x2c;  // predictor 2, shift 12: nibble 0 adds nothing
  VagDecoder::decode_block(d, h1, h2, out);
  CHECK_EQ(out[0], 139);
  // Clipping to 16 bits: nibble 7 at shift 0 -> 0x7000, plus the prediction of a full-scale history.
  h1 = 32767;
  h2 = 0;
  u8 e[16] = {};
  e[0] = 0x10;
  e[2] = 0x07;
  VagDecoder::decode_block(e, h1, h2, out);
  CHECK_EQ(out[0], 32767);

  // Blocks, loop flags and end marker through the stream interface. Constant levels per block (predictor 0, shift 12 -> nibble value).
  Mem m;
  auto block = [&](u32 i, u8 flags, u8 nib) {
    u8* p = m.bytes.data() + 0x100 + i * 16;
    p[0] = 0x0c;
    p[1] = flags;
    for (int k = 2; k < 16; ++k) p[k] = static_cast<u8>(nib | (nib << 4));
  };
  block(0, 0x04, 1);  // loop start
  block(1, 0x00, 2);
  block(2, 0x03, 3);  // loop end + repeat
  VagDecoder v;
  s16 s;
  // not looping: three blocks, then the end
  v.start(0x100, 48, false);
  u32 count = 0;
  std::vector<s16> seen;
  while (v.next(m.fn(), &s)) seen.push_back(s), ++count;
  CHECK_EQ(count, 84);
  CHECK_EQ(seen[0], 1);
  CHECK_EQ(seen[28], 2);
  CHECK_EQ(seen[83], 3);
  CHECK(v.ended());
  // looping: back to the loop start block after the last one, for ever
  v.start(0x100, 48, true);
  seen.clear();
  for (int i = 0; i < 84 * 3; ++i) {
    CHECK(v.next(m.fn(), &s));
    seen.push_back(s);
  }
  CHECK_EQ(seen[84], 1);
  CHECK_EQ(seen[84 + 28], 2);
  CHECK_EQ(seen[84 + 56], 3);
  CHECK_EQ(seen[168 + 83], 3);
  // a loop that restarts in the middle: flags 4 on block 1
  block(0, 0x00, 1);
  block(1, 0x04, 2);
  v.start(0x100, 48, true);
  for (int i = 0; i < 84; ++i) CHECK(v.next(m.fn(), &s));
  CHECK(v.next(m.fn(), &s));
  CHECK_EQ(s, 2);
  // end marker (flags 7): stops before that block
  block(0, 0x00, 1);
  block(1, 0x07, 9);
  v.start(0x100, 32, true);
  count = 0;
  while (v.next(m.fn(), &s)) ++count;
  CHECK_EQ(count, 28);
}

void test_envelope() {
  const s32 kMax = kSasMaxHeight;
  SasEnvelope e;
  CHECK_EQ(SasEnvelope::simple_rate(0), 7 << 26);
  CHECK_EQ(SasEnvelope::simple_rate(4), 7 << 25);
  CHECK_EQ(SasEnvelope::simple_rate(1), 6 << 26);
  CHECK_EQ(SasEnvelope::simple_rate(0x7f), 1);

  // Linear attack in 4 steps, then decay to the sustain level, hold, release to the end.
  e.set_curve(0xf, static_cast<s32>(SasCurve::LinearIncrease), static_cast<s32>(SasCurve::LinearDecrease), static_cast<s32>(SasCurve::LinearIncrease),
              static_cast<s32>(SasCurve::LinearDecrease));
  e.set_rate(0xf, kMax / 4, kMax / 16, 0, kMax / 8);
  e.set_sustain_level(7);  // (7 + 1) / 16 = half
  CHECK(e.ended());
  e.key_on();
  CHECK(e.state() == SasEnvelope::State::Attack);
  CHECK_EQ(e.height(), 0);
  for (int i = 1; i <= 3; ++i) {
    e.step();
    CHECK_EQ(e.height(), (kMax / 4) * i);
  }
  e.step();
  CHECK_EQ(e.height(), kMax);
  CHECK(e.state() == SasEnvelope::State::Decay);
  s32 prev = e.height();
  int decay_steps = 0;
  while (e.state() == SasEnvelope::State::Decay) {
    e.step();
    CHECK(e.height() < prev);
    prev = e.height();
    CHECK(++decay_steps < 100);
  }
  CHECK_EQ(decay_steps, 8);
  CHECK_EQ(e.height(), kMax / 2);
  for (int i = 0; i < 1000; ++i) e.step();  // sustain rate 0: holds
  CHECK_EQ(e.height(), kMax / 2);
  CHECK(e.state() == SasEnvelope::State::Sustain);
  e.key_off();
  int rel = 0;
  while (!e.ended() && rel < 100) e.step(), ++rel;
  CHECK_EQ(rel, 4);
  CHECK_EQ(e.height(), 0);

  // Exponential decay: strictly decreasing, geometric (each step removes the same fraction).
  SasEnvelope x;
  x.set_curve(2, 0, static_cast<s32>(SasCurve::ExponentDecrease), 0, 0);
  x.set_rate(2, 0, kMax >> 3, 0, 0);  // 1/8 per sample
  x.set_sustain_level(0);             // 1/16 of full scale
  x.key_on();
  x.step();  // attack: the default is instant
  CHECK_EQ(x.height(), kMax);
  x.step();
  CHECK_EQ(x.height(), kMax - (kMax >> 3));
  x.step();
  const s32 h2 = kMax - (kMax >> 3);
  CHECK_EQ(x.height(), h2 - static_cast<s32>(((s64)h2 * (kMax >> 3)) >> 30));
  s32 last = x.height();
  for (int i = 0; i < 1000 && x.state() == SasEnvelope::State::Decay; ++i) {
    x.step();
    CHECK(x.height() < last);
    last = x.height();
  }
  CHECK(x.state() == SasEnvelope::State::Sustain);
  CHECK_EQ(x.height(), kMax >> 4);

  // Simple ADSR registers: attack rate 0 (7/16 of full scale per sample: 3 steps), sustain level 0xa held (rate 0x7f), release shift 3 (linear).
  SasEnvelope s;
  s.set_simple(0x000a, (0x7f << 6) | 0x0003);
  s.key_on();
  s.step();
  s.step();
  CHECK(s.state() == SasEnvelope::State::Attack);
  s.step();
  CHECK(s.state() == SasEnvelope::State::Decay);
  for (int i = 0; i < 20; ++i) s.step();
  CHECK(s.state() == SasEnvelope::State::Sustain);
  CHECK(std::abs(s.height() - (11 << 26)) < 100);  // the sustain rate 0x7f adds 1 per sample
  s.key_off();
  int r2 = 0;
  while (!s.ended() && r2 < 100) s.step(), ++r2;
  CHECK_EQ(r2, 12);  // 11/16 of full scale at 1/16 per sample (2^-(3+1))
}

SasEngine make_sas(u32 grain = 64) {
  SasEngine s;
  CHECK_EQ(s.init(grain, 32, 0, 44100), 0);
  return s;
}

void test_sas_mix() {
  CHECK_EQ(SasEngine().init(0x41, 32, 0, 44100), kSasErrGrain);
  CHECK_EQ(SasEngine().init(64, 0, 0, 44100), kSasErrMaxVoices);
  CHECK_EQ(SasEngine().init(64, 32, 2, 44100), kSasErrOutputMode);
  CHECK_EQ(SasEngine().init(64, 32, 0, 48000), kSasErrSampleRate);

  Mem m;
  // A PCM ramp: sample i = 100 * i, 1000 samples.
  for (u32 i = 0; i < 1000; ++i) {
    const s16 v = static_cast<s16>(100 * i % 20000);
    std::memcpy(&m.bytes[0x1000 + i * 2], &v, 2);
  }
  s16 out[64 * 2];
  {
    SasEngine s = make_sas();
    CHECK_EQ(s.end_flags(), 0xffffffffu);
    CHECK_EQ(s.set_voice_pcm(0, 0x1000, 1000, -1), 0);
    CHECK_EQ(s.key_on(0), 0);
    CHECK_EQ(s.key_on(0), kSasErrVoicePaused);
    CHECK_EQ(s.end_flags(), 0xfffffffeu);
    s.mix(out, m.fn());
    CHECK_EQ(out[0], 0);  // sample 0 at unity
    CHECK_EQ(out[2], 100);
    CHECK_EQ(out[2 * 10 + 1], 1000);  // both sides
    CHECK_EQ(s.voice(0).env.height(), kSasMaxHeight);
  }
  {  // volume and panning: 0x800 is half, separate sides
    SasEngine s = make_sas();
    s.set_voice_pcm(1, 0x1000, 1000, -1);
    s.voice(1).vol_l = 0x800;
    s.voice(1).vol_r = 0x400;
    s.key_on(1);
    s.mix(out, m.fn());
    CHECK_EQ(out[2 * 10], 500);
    CHECK_EQ(out[2 * 10 + 1], 250);
  }
  {  // pitch: 0x2000 plays every other sample, 0x800 interpolates between samples
    SasEngine s = make_sas();
    s.set_voice_pcm(0, 0x1000, 1000, -1);
    s.voice(0).pitch = 0x2000;
    s.key_on(0);
    s.mix(out, m.fn());
    CHECK_EQ(out[2 * 5], 1000);  // sample 10
    s.set_voice_pcm(2, 0x1000, 1000, -1);
    s.voice(2).pitch = 0x800;
    s.key_on(2);
    SasEngine h = make_sas();
    h.set_voice_pcm(2, 0x1000, 1000, -1);
    h.voice(2).pitch = 0x800;
    h.key_on(2);
    h.mix(out, m.fn());
    CHECK_EQ(out[2 * 20], 1000);  // 20 outputs = 10 source samples
    CHECK_EQ(out[2 * 21], 1050);  // halfway to sample 11
  }
  {  // a sample that ends: the voice stops, the end flag is set, and a looped one keeps going
    SasEngine s = make_sas();
    for (u32 i = 0; i < 100; ++i) {
      const s16 v = 1000;
      std::memcpy(&m.bytes[0x4000 + i * 2], &v, 2);
    }
    s.set_voice_pcm(3, 0x4000, 100, -1);
    s.key_on(3);
    s.mix(out, m.fn());
    CHECK(s.voice(3).playing);
    CHECK_EQ(out[2 * 63], 1000);
    s.mix(out, m.fn());
    CHECK(!s.voice(3).playing);
    CHECK_EQ(out[2 * 35], 1000);  // the 100th and last sample
    CHECK_EQ(out[2 * 36], 0);     // then silence
    CHECK((s.end_flags() >> 3) & 1);
    SasEngine l = make_sas();
    l.set_voice_pcm(4, 0x4000, 100, 0);
    l.key_on(4);
    for (int i = 0; i < 5; ++i) l.mix(out, m.fn());
    CHECK(l.voice(4).playing);
    CHECK_EQ(out[2 * 63], 1000);
  }
  {  // key off releases and ends the voice; sums and clipping
    SasEngine s = make_sas();
    s.set_voice_pcm(0, 0x4000, 100, 0);
    s.set_voice_pcm(1, 0x4000, 100, 0);
    s.voice(0).vol_l = s.voice(1).vol_l = 0x1000;
    s.key_on(0);
    s.key_on(1);
    s.mix(out, m.fn());
    CHECK_EQ(out[2 * 30], 2000);
    s.voice(0).env.set_rate(8, 0, 0, 0, kSasMaxHeight / 32);
    CHECK_EQ(s.key_off(0), 0);
    CHECK_EQ(s.key_off(0), kSasErrVoicePaused);
    s.mix(out, m.fn());
    CHECK(!s.voice(0).playing);  // released within the grain
    CHECK(s.voice(1).playing);
    CHECK_EQ(out[2 * 63], 1000);
    CHECK(out[0] > 1000 && out[0] < 2000);  // voice 1 plus voice 0 in its release
    for (u32 i = 0; i < 100; ++i) {
      const s16 v = 30000;
      std::memcpy(&m.bytes[0x5000 + i * 2], &v, 2);
    }
    SasEngine c = make_sas();
    c.set_voice_pcm(0, 0x5000, 100, 0);
    c.set_voice_pcm(1, 0x5000, 100, 0);
    c.key_on(0);
    c.key_on(1);
    c.mix(out, m.fn());
    CHECK_EQ(out[10], 32767);
  }
  {  // VAG voice through SetVoice: loops, keyoff before the key on is refused
    auto* p = &m.bytes[0x6000];
    for (int b = 0; b < 3; ++b) {
      p[b * 16] = 0x0c;
      p[b * 16 + 1] = b == 0 ? 4 : (b == 2 ? 3 : 0);
      for (int k = 2; k < 16; ++k) p[b * 16 + k] = 0x44;  // nibble 4 at shift 12: 4
    }
    SasEngine s = make_sas();
    CHECK_EQ(s.set_voice(0, 0x6000, 0, 1), kSasErrParameter);
    CHECK_EQ(s.set_voice(0, 0x6000, 40, 1), kSasErrParameter);
    CHECK_EQ(s.set_voice(0, 0x6000, 48, 2), kSasErrLoopPos);
    CHECK_EQ(s.set_voice(40, 0x6000, 48, 1), kSasErrVoice);
    CHECK_EQ(s.set_voice(0, 0x6000, 48, 1), 0);
    CHECK_EQ(s.key_off(0), kSasErrVoicePaused);
    CHECK_EQ(s.key_on(0), 0);
    for (int i = 0; i < 10; ++i) s.mix(out, m.fn());
    CHECK(s.voice(0).playing);
    CHECK_EQ(out[2 * 10], 4);
  }
  {  // noise: non-silent, bounded
    SasEngine s = make_sas();
    s.set_noise(5, 40);
    s.key_on(5);
    s.mix(out, m.fn());
    int nonzero = 0;
    for (int i = 0; i < 64; ++i) nonzero += out[i * 2] != 0;
    CHECK(nonzero > 32);
  }
}

}  // namespace

int main() {
  test_mixer();
  test_stream();
  test_wav();
  test_hle();
  test_sas_with_mix();
  test_atrac_container();
  test_atrac_stream();
  test_atrac_loop();
  test_atrac_reset();
  test_atrac_buffer_info();
  test_atrac_real();
  test_vag_decode();
  test_envelope();
  test_sas_mix();
  return finish();
}
