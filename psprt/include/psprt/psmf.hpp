// SPDX-License-Identifier: GPL-3.0-or-later
// Reader of PSMF movies (.pmf, the format of PSP games and of sceMpeg/scePsmf): a 0x800 byte PSMF header followed by an MPEG-2 program
// stream with 2048 byte packs. Video is H.264 (PES stream 0xE0, one access unit per PES that carries a time stamp), audio is ATRAC3plus in
// private stream 1 (0xBD) with a 4 byte header per packet and an 8 byte header per audio frame. Time stamps are in 90 kHz units.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "psprt/types.hpp"

namespace psprt {

class Psmf {
public:
  enum StreamKind { kOther = 0, kVideoAvc = 1, kAudioAtrac3plus = 2, kAudioPcm = 3 };

  struct Stream {
    StreamKind kind = kOther;
    int stream_id = 0;   // MPEG-PS stream id (0xE0.. video, 0xBD private stream 1)
    int private_id = 0;  // sub stream id in private stream 1
    int width = 0, height = 0;  // video
    int channels = 0;           // audio (from the stream table; the frame headers give the exact value)
  };

  // One video access unit: annex-B NAL units (AUD, SPS/PPS on key frames, SEI, slices) as stored, ready for h264::Decoder::decode.
  // The movie stream carries a time stamp only for the first access unit that starts in some PES packets (about one in fifteen); the
  // others get pts and dts extrapolated with the frame duration (has_timestamp is false for them).
  struct AccessUnit {
    std::vector<u8> data;
    s64 pts = 0;
    s64 dts = 0;
    bool has_timestamp = false;
  };

  // One ATRAC3plus frame without its 8 byte stream header: exactly the block (frame_size bytes) the ATRAC3plus decoder takes.
  struct AudioUnit {
    std::vector<u8> data;
    s64 pts = 0;
    int channels = 0;
    int sample_rate = 0;
  };

  // The buffer (the whole .pmf file) must stay alive and unchanged while the Psmf is used. False when it is not a PSMF file.
  bool open(const u8* data, size_t size);
  bool is_open() const { return data_ != nullptr; }

  const std::string& version() const { return version_; }  // "0012" ...
  u32 stream_offset() const { return stream_offset_; }      // byte offset of the program stream
  u32 stream_size() const { return stream_size_; }
  s64 start_pts() const { return start_pts_; }
  s64 end_pts() const { return end_pts_; }
  s64 duration_pts() const { return end_pts_ - start_pts_; }
  const std::vector<Stream>& streams() const { return streams_; }
  const Stream* video_stream() const;
  const Stream* audio_stream() const;
  int width() const;
  int height() const;

  // Streaming use (sceMpeg): the program stream arrives in pieces. open_stream() takes the PSMF header when there is one (else the usual
  // video 0xE0 + audio 0xBD layout is assumed); append() adds program stream bytes (the first byte is the start of a pack, the
  // header itself is not appended); end_of_data() says that nothing more will come. next_video/next_audio return false while the
  // access unit or frame needs bytes that have not arrived yet.
  bool open_stream(const u8* header, size_t size);
  void append(const u8* data, size_t size);
  void end_of_data() { final_ = true; }
  // Offset in the appended bytes below which the demuxing of a selected stream has gone (the bytes are copied, so they are free for the ring).
  size_t consumed(bool video, bool audio) const;

  // Duration of one video frame in 90 kHz ticks as seen in the stream (3003 for 29.97 Hz).
  s64 frame_duration() const { return frame_dur_; }

  // The next access unit / audio frame, false at the end of the stream. Video and audio have independent positions.
  bool next_video(AccessUnit& out);
  bool next_audio(AudioUnit& out);
  // Back to the start (both).
  void rewind();

private:
  struct Packet {
    size_t start = 0;
    size_t payload = 0;  // offset of the elementary stream bytes
    size_t len = 0;      // their count
    int id = 0;
    bool has_pts = false, has_dts = false;
    s64 pts = 0, dts = 0;
  };
  // Finds the next PES packet of stream id `want` (0xE0..0xEF or 0xBD) at or after pos; false at the end of the stream.
  bool parse_header(const u8* data, size_t size, bool need_body);
  bool find_packet(size_t& pos, int want, Packet& out) const;

  std::vector<u8> own_;  // the appended bytes in streaming mode
  bool streaming_ = false, final_ = true;
  const u8* data_ = nullptr;
  size_t size_ = 0;
  std::string version_;
  u32 stream_offset_ = 0, stream_size_ = 0;
  s64 start_pts_ = 0, end_pts_ = 0;
  std::vector<Stream> streams_;
  size_t end_ = 0;  // end of the program stream inside the buffer

  // video state: the payload bytes of the video packets are concatenated in vbuf_ (consumed up to voff_) and cut at the AUD NAL units
  size_t vpos_ = 0;
  std::vector<u8> vbuf_;
  size_t voff_ = 0;
  size_t vbase_ = 0;   // stream offset (over the video payload) of vbuf_[voff_]
  size_t vtotal_ = 0;  // video payload bytes loaded so far
  bool v_eof_ = false;
  struct VMark {
    size_t begin, end;  // payload range of the PES packet in the stream offsets
    s64 pts, dts;
    bool has_dts;
  };
  std::vector<VMark> vmarks_;
  s64 frame_dur_ = 3003;
  bool v_have_ts_ = false;
  s64 v_last_dts_ = 0, v_pts_off_ = 0;
  bool load_video_packet();
  bool pull_video(AccessUnit& out);

  // audio state: the payload bytes of the audio packets are concatenated in abuf_ (consumed up to aoff_)
  size_t apos_ = 0;
  std::vector<u8> abuf_;
  size_t aoff_ = 0;
  size_t abase_ = 0;   // stream offset (over the audio payload) of abuf_[aoff_]
  size_t atotal_ = 0;  // audio payload bytes loaded so far
  struct PtsMark {
    size_t offset;  // stream offset of the first frame that starts in a packet
    s64 pts;
  };
  std::vector<PtsMark> amarks_;
  s64 a_base_pts_ = 0;
  s64 a_k_ = 0;  // frames since the last time stamp
  bool a_have_pts_ = false;
  bool load_audio_packet();
};

}  // namespace psprt
