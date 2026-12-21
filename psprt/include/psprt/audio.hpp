// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Audio of the PSP: the mixer behind sceAudio (8 PCM channels mixed into the 44.1 kHz stereo output the machine's `audio_sink` receives),
// the ATRAC3plus player behind sceAtrac3plus (positions, loops and partial frames over a frame decoder) and the software synthesizer
// behind sceSasCore (VAG ADPCM / PCM / noise voices with envelopes). All of it is independent of the guest CPU so it can be tested alone;
// hle_audio.cpp, hle_atrac.cpp and hle_sas.cpp are the thin sceXxx layers.
#include <array>
#include <functional>
#include <memory>
#include <vector>

#include "psprt/at3.hpp"
#include "psprt/types.hpp"

namespace psprt {

struct Machine;

constexpr u32 kAudioRate = 44100;

// Receives interleaved stereo s16 frames, in virtual time order, without gaps (silence is delivered as zeros).
using AudioSink = std::function<void(const s16* stereo, u32 frames)>;

// ---- sceAudio ---------------------------------------------------------------------------------------------------------------------------
constexpr u32 kAudioErrNotInit = 0x80260001, kAudioErrBusy = 0x80260002, kAudioErrInvalidChannel = 0x80260003, kAudioErrNoChannels = 0x80260004,
              kAudioErrNotAligned = 0x80260005, kAudioErrInvalidFormat = 0x80260006, kAudioErrNotReserved = 0x80260007,
              kAudioErrInvalidVolume = 0x8026000b;
constexpr u32 kAudioFormatStereo = 0x00, kAudioFormatMono = 0x10;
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
  // End of the last queued buffer.
  u64 end_frame() const { return end_; }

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

// The channel bookkeeping of sceAudio. Every call takes the current time `now` (output frames). A channel holds one buffer that plays
// for sample_count frames; a blocking output on a busy channel parks the caller until that buffer has been consumed.
class AudioDevice {
 public:
  struct Channel {
    bool reserved = false;
    u32 sample_count = 0, format = kAudioFormatStereo;
    s32 vol_l = 0, vol_r = 0;
    u64 accept = 0;    // when the last queued buffer starts playing
    u64 play_end = 0;  // when it has been played
  };

  AudioMixer mixer;
  Channel chan[AudioMixer::kChannels];

  // Return the channel, or an error code.
  u32 reserve(s32 channel, u32 sample_count, u32 format);
  u32 release(u32 channel);
  u32 set_sample_count(u32 channel, u32 count);
  u32 change_format(u32 channel, u32 format, u64 now);
  u32 change_volume(u32 channel, s32 vol_l, s32 vol_r);
  // Hands over sample_count frames (`data` in the channel's format; null plays silence). A negative volume leaves that side unchanged.
  // Returns sample_count or an error code. For a blocking call on a busy channel `*resume_at` is the frame the caller must sleep until
  // (otherwise it is `now`).
  u32 output(u32 channel, s32 vol_l, s32 vol_r, const u8* data, u64 now, bool blocking, u64* resume_at);
  // Frames of the channel still to be played (a parked caller counts as one more buffer).
  u32 rest_length(u32 channel, u64 now) const;
};

// The machine's audio device (hle_audio.cpp).
AudioDevice& audio_device();
// Mixes everything up to the current virtual time into the machine's sink.
void audio_update(Machine& m);
// Same, then also the buffers that are queued ahead (end of the run).
void audio_drain(Machine& m);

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
  const AtracTrack& track() const { return t_; }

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

class SasEngine {
 public:
  SasEngine();
  u32 init(u32 grain, u32 max_voices, u32 output_mode, u32 sample_rate);
  u32 grain() const { return grain_; }
  u32 output_mode() const { return output_mode_; }
  SasVoice& voice(u32 i) { return voices_[i]; }
  u32 end_flags() const;  // bit n set when voice n is not playing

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
