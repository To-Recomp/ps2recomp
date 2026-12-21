// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// The media side of sceMpeg, independent of the guest CPU: the movie arrives as the 2048 byte packets the game reads into its ring buffer,
// the PSMF header may be the first packet, access units and ATRAC3plus frames come out as the program stream allows, pictures are decoded
// with the H.264 decoder and converted to the pixel format the game asked for.
#include <cstddef>
#include <vector>

#include "psprt/atrac3plus.hpp"
#include "psprt/dispatch.hpp"
#include "psprt/h264.hpp"
#include "psprt/psmf.hpp"

namespace psprt {

// The sceMpeg HLE function called `name` (for tests: the import path needs a running kernel), or nullptr.
Fn mpeg_hle_function(const char* name);

constexpr u32 kMpegPacketSize = 2048;
constexpr u32 kMpegAtracOutBytes = 2048 * 4;  // one decoded frame: 2048 stereo s16 samples

class MpegPlayer {
 public:
  // A new movie: forgets the stream and the decoders.
  void reset();
  // The PSMF header the game showed to sceMpegQueryStreamOffset/Size; used when the ring buffer data does not start with it.
  void remember_header(const u8* data, size_t len);
  // Bytes of ring buffer packets in order of arrival. The PSMF header (when the data starts with one) is recognised and skipped.
  void feed(const u8* data, size_t len);
  void end_of_data();
  // Which streams the game has registered (decides when ring buffer packets count as consumed).
  void select(bool video, bool audio) {
    video_ = video;
    audio_ = audio;
  }
  // Packets (counted from the first fed byte, the header included) the demuxer is done with.
  size_t packets_consumed() const;
  size_t packets_fed() const { return (fed_ + kMpegPacketSize - 1) / kMpegPacketSize; }

  bool next_video(Psmf::AccessUnit& au);  // pts is made strictly increasing
  bool next_audio(Psmf::AudioUnit& au);

  // Decodes one access unit; false when no picture came out.
  bool decode_video(const Psmf::AccessUnit& au, h264::Frame& out);
  // Decodes one ATRAC3plus frame into kMpegAtracOutBytes bytes (silence on a bitstream error).
  void decode_audio(const Psmf::AudioUnit& au, s16* out);

  // pixel_format as sceDisplay: 0 RGB565, 1 ABGR5551, 2 ABGR4444, 3 ABGR8888 (bytes R G B A). Converts one row of `w` RGBA pixels.
  static u32 bytes_per_pixel(u32 pixel_format) { return pixel_format == 3 ? 4 : 2; }
  static void convert_row(const u8* rgba, int w, u32 pixel_format, u8* dst);

 private:
  Psmf demux_;
  bool started_ = false;
  std::vector<u8> first_;     // bytes before the header was recognised
  std::vector<u8> cached_header_;
  size_t header_bytes_ = 0;
  size_t fed_ = 0;
  bool video_ = true, audio_ = false;
  s64 last_pts_ = -1;
  h264::Decoder dec_;
  Atrac3plusDecoder atrac_;
  unsigned atrac_channels_ = 0, atrac_block_ = 0;
  std::vector<u8> rgba_;
};

}  // namespace psprt
