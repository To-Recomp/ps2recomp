// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Audio of the PSP: the mixer behind sceAudio (the buffers the machine hands to `Options::audio_sink`, mixed into one 44.1 kHz stereo stream),
// the ATRAC3plus player behind sceAtrac3plus (positions, loops and partial frames over a frame decoder) and the software synthesizer
// behind sceSasCore (VAG ADPCM / PCM / noise voices with envelopes). All of it is independent of the guest CPU so it can be tested alone;
// hle_audio.cpp, hle_atrac.cpp and hle_sas.cpp are the thin sceXxx layers.
#include <algorithm>
#include <array>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "psprt/at3.hpp"
#include "psprt/state.hpp"
#include "psprt/types.hpp"

namespace psprt {

constexpr u32 kAudioRate = 44100;

// Receives interleaved stereo s16 frames, in virtual time order, without gaps (silence is delivered as zeros).
using AudioSink = std::function<void(const s16* stereo, u32 frames)>;

// ---- sceAudio ---------------------------------------------------------------------------------------------------------------------------
constexpr s32 kAudioUnityVolume = 0x8000;  // 0x8000 is full scale; up to 0xffff amplifies

// Sums the buffers queued on the channels. Time is counted in output frames from the start of the machine.
class AudioMixer {
 public:
  static constexpr unsigned kChannels = 8;

  // Queues interleaved stereo frames on `channel` starting at output frame `start`. Volumes apply when mixing (0x8000 = unity).
  void queue(unsigned channel, u64 start, std::vector<s16>&& stereo, s32 vol_l, s32 vol_r);
  // Changes the volume of the buffers of `channel` that have not finished playing.
  void set_volume(unsigned channel, s32 vol_l, s32 vol_r);
  // Mixes and delivers the frames [rendered(), frame) to the sink (a null sink discards them).
  void render_until(u64 frame, const AudioSink& sink);
  u64 rendered() const { return rendered_; }
  // Moves the delivered position forward to `frame` without delivering anything (what was queued before it is dropped).
  void skip_to(u64 frame) {
    if (rendered_ >= frame) return;
    rendered_ = frame;
    segments_.erase(std::remove_if(segments_.begin(), segments_.end(), [&](const Segment& s) { return s.start + s.frames() <= rendered_; }), segments_.end());
  }
  // End of the last queued buffer.
  u64 end_frame() const { return end_; }
  void sync(Ar& ar) {  // save state: the buffers still to be played
    ar(rendered_)(end_);
    u32 n = static_cast<u32>(segments_.size());
    ar(n);
    if (!ar.saving()) segments_.assign(n, Segment{});
    for (Segment& s : segments_) ar(s.channel)(s.start)(s.pcm)(s.vol_l)(s.vol_r);
  }

 private:
  struct Segment {
    unsigned channel;
    u64 start;
    std::vector<s16> pcm;
    s32 vol_l, vol_r;
    u64 frames() const { return pcm.size() / 2; }
  };
  std::vector<Segment> segments_;
  u64 rendered_ = 0, end_ = 0;
};

// Connects Options::audio_sink (one call per buffer the game plays, on the channel it plays on) to a stereo stream: each buffer starts when
// the machine's clock says it was handed over or, when the channel is still busy, when the previous buffer of the channel ends. The
// mixed stream is delivered to `out` in virtual time order without gaps. Single threaded: the sink runs under the scheduler's baton.
class AudioStream {
 public:
  using NowUs = std::function<u64()>;  // the machine's virtual time in microseconds
  AudioStream(AudioSink out, NowUs now_us) : out_(std::move(out)), now_us_(std::move(now_us)) {}

  // The function to store in Options::audio_sink.
  std::function<void(int, const s16*, u32, s32, s32)> sink();
  // One buffer of interleaved stereo frames; the volumes are 0x8000 = unity.
  void push(int channel, const s16* stereo, u32 frames, s32 vol_l, s32 vol_r);
  // Delivers everything up to the current virtual time.
  void update() { mixer_.render_until(frame_now(), out_); }
  AudioMixer& mixer() { return mixer_; }
  void sync(Ar& ar) {
    mixer_.sync(ar);
    ar(channel_end_);
    // A state saved by a run without a sound sink never delivered anything: its position is 0, and delivering "up to now" would play minutes of silence.
    if (!ar.saving()) mixer_.skip_to(frame_now());
  }

 private:
  u64 frame_now() const { return now_us_() * kAudioRate / 1000000u; }
  AudioMixer mixer_;
  AudioSink out_;
  NowUs now_us_;
  u64 channel_end_[AudioMixer::kChannels] = {};
};

// Streams 16-bit stereo 44.1 kHz PCM into a .wav file. The header is patched every second of audio and when the file is closed, so a run that
// is killed still leaves a playable file.
class WavWriter {
 public:
  WavWriter() = default;
  ~WavWriter() { close(); }
  WavWriter(const WavWriter&) = delete;
  WavWriter& operator=(const WavWriter&) = delete;
  bool open(const std::string& path);
  void write(const s16* stereo, u32 frames);
  void close();
  u64 frames() const { return frames_; }

 private:
  void patch_header();
  std::FILE* f_ = nullptr;
  u64 frames_ = 0, patched_ = 0;
};

// ---- sceAtrac3plus ----------------------------------------------------------------------------------------------------------------------
constexpr u32 kAtracErrApiFail = 0x80630002, kAtracErrNoId = 0x80630003, kAtracErrBadId = 0x80630005, kAtracErrUnknownFormat = 0x80630006,
              kAtracErrBadCodecParams = 0x80630008, kAtracErrNoLoopInfo = 0x80630021, kAtracErrAllDataDecoded = 0x80630024;
constexpr u32 kAtracSamples = 2048;

// Decodes the frames of the stream (frame n holds output samples [2048n, 2048n + 2048)).
class AtracFrameDecoder {
 public:
  virtual ~AtracFrameDecoder() = default;
  virtual void reset() = 0;  // forgets the overlap with the previous frame
  // Decodes frame `frame` into 2048 * channels interleaved s16; false when it cannot be decoded.
  virtual bool decode(u32 frame, s16* out) = 0;
};

// Positions in the decoded stream: the signal starts at `first_valid` (the codec delay and the start offset of the file are in front of it).
struct AtracTrack {
  unsigned channels = 2;
  u32 frame_count = 0;      // frames available
  u32 end_sample = 0;       // last position of the signal (inclusive)
  u32 first_valid = 0;      // first position of the signal
  u32 loop_start = 0, loop_end = 0;  // loop_end == 0: the file has no loop; both are positions (loop_end inclusive)
  static AtracTrack from_file(const At3File& f);
};

// SceAtracBufferInfo as filled by sceAtracGetBufferInfoForResetting for a file that sits completely in one buffer (no second buffer).
struct AtracBufferInfo {
  u32 write_pos_first, writable_first, min_write_first, read_pos_first;
  u32 write_pos_second, writable_second, min_write_second, read_pos_second;
};
// `sample` is a position of the signal; the buffer holds the file at [addr, addr + size), the frames start at `data_offset`.
// False when `sample` lies past the end.
bool atrac_buffer_info(const AtracTrack& t, u32 addr, u32 size, u32 data_offset, u32 block_align, u32 sample, AtracBufferInfo* out);

class AtracPlayer {
 public:
  AtracPlayer(const AtracTrack& t, std::unique_ptr<AtracFrameDecoder> dec);
  // Decodes the next block into `out` (stereo, mono is duplicated; room for 2048 frames). `*samples` frames are written: a whole frame,
  // less at the start (the codec delay is skipped), after a loop jump into the middle of a frame and at the end. `*finish` is set on
  // the block that ends the stream. Returns 0 or an kAtracErr* code (kAtracErrAllDataDecoded once the stream is over).
  u32 decode(s16* out, u32* samples, u32* finish);
  // n > 0: n more passes through the loop, -1: forever, 0: none.
  u32 set_loop_num(s32 n);
  s32 loop_num() const { return loop_num_; }
  u32 position() const { return pos_; }  // next position to decode (stream coordinates)
  // Seeks to `sample` of the signal (the codec delay is not counted); the overlap is rebuilt by the next decode(). False when it lies past the end.
  bool reset_position(u32 sample);
  const AtracTrack& track() const { return t_; }
  // The position and loop count of a saved player; the overlap with the previous frames is rebuilt by the next decode() as after a jump.
  void restore(u32 pos, s32 loop_num) { pos_ = pos; loop_num_ = loop_num; next_frame_ = ~0u; }

 private:
  AtracTrack t_;
  std::unique_ptr<AtracFrameDecoder> dec_;
  std::vector<s16> tmp_;
  u32 pos_;
  u32 next_frame_ = 0;
  s32 loop_num_ = 0;
};

// ---- sceSasCore -------------------------------------------------------------------------------------------------------------------------
constexpr u32 kSasMaxVoices = 32;
constexpr s32 kSasMaxHeight = 0x40000000;  // envelope height at full scale

constexpr u32 kSasErrGrain = 0x80420001, kSasErrMaxVoices = 0x80420002, kSasErrOutputMode = 0x80420003, kSasErrSampleRate = 0x80420004,
              kSasErrBadAddress = 0x80420005, kSasErrVoice = 0x80420010, kSasErrNoiseFreq = 0x80420011, kSasErrPitch = 0x80420012,
              kSasErrCurveMode = 0x80420013, kSasErrParameter = 0x80420014, kSasErrLoopPos = 0x80420015, kSasErrVoicePaused = 0x80420016,
              kSasErrVolume = 0x80420018, kSasErrAdsrRate = 0x80420019, kSasErrPcmSize = 0x8042001a, kSasErrRevType = 0x80420020,
              kSasErrRevFeedback = 0x80420021, kSasErrRevDelay = 0x80420022, kSasErrRevVolume = 0x80420023;

// Guest memory as the synthesizer sees it: host pointer for len bytes at a guest address, or null.
using SasMemory = std::function<const u8*(u32 addr, u32 len)>;

enum class SasCurve : int { LinearIncrease = 0, LinearDecrease = 1, LinearBent = 2, ExponentRev = 3, ExponentDecrease = 4, Direct = 5 };

// Attack -> decay (to the sustain level) -> sustain -> release (after key off); the height runs 0..kSasMaxHeight and is advanced once per
// output sample. Rates are heights per sample (the exponential curves: a fraction of kSasMaxHeight per sample).
class SasEnvelope {
 public:
  enum class State { Off, Attack, Decay, Sustain, Release };

  SasEnvelope();
  void set_rate(int flag, s32 a, s32 d, s32 s, s32 r);     // sceSasSetADSR: bit0 attack, bit1 decay, bit2 sustain, bit3 release
  void set_curve(int flag, s32 a, s32 d, s32 s, s32 r);    // sceSasSetADSRmode
  void set_simple(u32 env1, u32 env2);                     // sceSasSetSimpleADSR (the SPU's ADSR registers)
  void set_sustain_level(s32 level);                       // 0..15
  void key_on();
  void key_off();
  void step();
  s32 height() const { return height_ > 0 ? height_ : 0; }
  State state() const { return state_; }
  bool ended() const { return state_ == State::Off; }
  // Rate of the SPU's ADSR registers for the 7-bit value n.
  static s32 simple_rate(int n);

 private:
  void walk(SasCurve type, s32 rate);
  State state_ = State::Off;
  s32 height_ = 0, sustain_level_ = kSasMaxHeight;
  SasCurve type_[4];
  s32 rate_[4];
};

// PSX ADPCM: 16-byte blocks (predictor/shift, flags, 28 samples); flags bit0 = end, bit1 = repeat, bit2 = loop start; 7 = end marker.
class VagDecoder {
 public:
  void start(u32 addr, u32 size, bool loop);
  // Next sample, or false at the end of the data.
  bool next(const SasMemory& mem, s16* out);
  bool ended() const { return ended_; }

  // Decodes one block (the 14 data bytes after the two header bytes) with the filter state `h1`, `h2`; exposed for tests.
  static void decode_block(const u8* block, s32& h1, s32& h2, s16* out28);

 private:
  u32 addr_ = 0, blocks_ = 0, cur_ = 0, loop_block_ = 0;
  bool loop_ = false, ended_ = true;
  s32 h1_ = 0, h2_ = 0;
  s16 buf_[28] = {};
  unsigned idx_ = 28;
};

enum class SasVoiceType { Off, Vag, Pcm, Noise };

struct SasVoice {
  SasVoiceType type = SasVoiceType::Off;
  bool on = false, playing = false, loop = false;
  s32 pitch = 0x1000;  // 0x1000 = 44100 Hz
  s32 vol_l = 0x1000, vol_r = 0x1000, eff_l = 0, eff_r = 0;  // 0x1000 = unity
  u32 addr = 0, size = 0;
  u32 pcm_loop = 0, pcm_pos = 0;
  s32 noise_freq = 0;
  u32 noise_lfsr = 0x7fffffffu;
  s32 noise_hold = 0;
  s16 noise_val = 0;
  SasEnvelope env;
  VagDecoder vag;
  // Resampler: output = s0 + (s1 - s0) * frac / 4096.
  s32 s0 = 0, s1 = 0, frac = 0;
  int ended_reads = 0;
  bool primed = false;
};

// __sceSasCoreWithMix: `io` (interleaved stereo, `frames` frames) holds the sound the game put there; the mix of the voices is added, then each
// channel is scaled by its volume (0x1000 = unity) and clamped.
void sas_mix_with_input(s16* io, const s16* voices, u32 frames, s32 vol_l, s32 vol_r);

class SasEngine {
 public:
  SasEngine();
  u32 init(u32 grain, u32 max_voices, u32 output_mode, u32 sample_rate);
  u32 grain() const { return grain_; }
  u32 output_mode() const { return output_mode_; }
  SasVoice& voice(u32 i) { return voices_[i]; }
  u32 end_flags() const;  // bit n set when voice n is not playing
  void sync(Ar& ar) { ar(grain_)(output_mode_)(voices_)(acc_); }  // save state

  u32 set_voice(u32 v, u32 addr, s32 size, s32 loop);
  u32 set_voice_pcm(u32 v, u32 addr, s32 size, s32 loop_pos);
  u32 key_on(u32 v);
  u32 key_off(u32 v);
  void set_noise(u32 v, s32 freq);

  // Mixes one grain of all voices into `out` (grain * 2 interleaved s16).
  void mix(s16* out, const SasMemory& mem);

 private:
  bool fetch(SasVoice& v, const SasMemory& mem, s32* out);
  bool source_next(SasVoice& v, const SasMemory& mem, s32* out);
  void restart(SasVoice& v);
  u32 grain_ = 256, output_mode_ = 0;
  std::array<SasVoice, kSasMaxVoices> voices_;
  std::vector<s32> acc_;
};

}  // namespace psprt
