// SPDX-License-Identifier: GPL-3.0-or-later
#include "mpeg_player.hpp"

#include <algorithm>
#include <cstring>

#include "psprt/profile.hpp"

namespace psprt {

namespace {
inline u32 be32(const u8* p) { return (u32(p[0]) << 24) | (u32(p[1]) << 16) | (u32(p[2]) << 8) | p[3]; }
}  // namespace

void MpegPlayer::reset() {
  ended_ = false;
  started_ = false;
  first_.clear();
  header_bytes_ = 0;
  fed_ = 0;
  last_pts_ = -1;
  dec_.reset();
  atrac_channels_ = atrac_block_ = 0;
  demux_ = Psmf();
}

void MpegPlayer::remember_header(const u8* data, size_t len) {
  if (len >= 0x84 && std::memcmp(data, "PSMF", 4) == 0) cached_header_.assign(data, data + std::min<size_t>(len, 0x1000));
}

void MpegPlayer::feed(const u8* data, size_t len) {
  if (!len) return;
  ended_ = false;
  const size_t before = fed_;
  fed_ += len;
  (void)before;
  if (started_) {
    demux_.append(data, len);
    return;
  }
  first_.insert(first_.end(), data, data + len);
  if (first_.size() < 4) return;
  if (std::memcmp(first_.data(), "PSMF", 4) == 0) {
    if (first_.size() < 16) return;
    const size_t hs = be32(first_.data() + 8);
    if (hs < 0x84 || hs > 0x10000) {  // not a usable header: the data is taken as the program stream
      demux_.open_stream(nullptr, 0);
    } else {
      if (first_.size() < hs) return;
      if (!demux_.open_stream(first_.data(), hs)) demux_.open_stream(nullptr, 0);
      header_bytes_ = hs;
    }
  } else if (!cached_header_.empty() && demux_.open_stream(cached_header_.data(), cached_header_.size())) {
  } else {
    demux_.open_stream(nullptr, 0);
  }
  started_ = true;
  demux_.append(first_.data() + header_bytes_, first_.size() - header_bytes_);
  first_.clear();
  first_.shrink_to_fit();
}

void MpegPlayer::end_of_data() {
  ended_ = true;
  if (started_) demux_.end_of_data();
}

size_t MpegPlayer::packets_consumed() const {
  if (!started_) return 0;
  return std::min(packets_fed(), (header_bytes_ + demux_.consumed(video_, audio_)) / kMpegPacketSize);
}

bool MpegPlayer::next_video(Psmf::AccessUnit& au) {
  if (!started_ || !demux_.next_video(au)) return false;
  if (au.pts <= last_pts_) au.pts = last_pts_ + 1;
  last_pts_ = au.pts;
  return true;
}

bool MpegPlayer::next_audio(Psmf::AudioUnit& au) { return started_ && demux_.next_audio(au); }

bool MpegPlayer::decode_video(const Psmf::AccessUnit& au, h264::Frame& out) {
  prof::Scope stage(prof::kVideo);
  dec_.decode(au.data.data(), au.data.size(), au.pts);
  return dec_.next_frame(out);
}

void MpegPlayer::decode_audio(const Psmf::AudioUnit& au, s16* out) {
  prof::Scope stage(prof::kAtrac);
  const unsigned ch = static_cast<unsigned>(std::clamp(au.channels, 1, 2));
  const unsigned block = static_cast<unsigned>(au.data.size());
  if (ch != atrac_channels_ || block != atrac_block_) {
    if (!atrac_.init(ch, block)) {
      atrac_channels_ = atrac_block_ = 0;
      std::memset(out, 0, kMpegAtracOutBytes);
      return;
    }
    atrac_channels_ = ch;
    atrac_block_ = block;
  }
  s16 pcm[2048 * 2];
  if (atrac_.decode_frame(au.data.data(), au.data.size(), pcm) != 2048) {
    std::memset(out, 0, kMpegAtracOutBytes);
    return;
  }
  if (ch == 2) {
    std::memcpy(out, pcm, kMpegAtracOutBytes);
  } else {
    for (int i = 0; i < 2048; ++i) out[2 * i] = out[2 * i + 1] = pcm[i];
  }
}

void MpegPlayer::convert_row(const u8* p, int w, u32 fmt, u8* dst) {
  if (fmt == 3) {
    std::memcpy(dst, p, static_cast<size_t>(w) * 4);
    return;
  }
  for (int x = 0; x < w; ++x, p += 4, dst += 2) {
    const u32 r = p[0], g = p[1], b = p[2];
    u32 v;
    if (fmt == 0) v = (r >> 3) | ((g >> 2) << 5) | ((b >> 3) << 11);
    else if (fmt == 1) v = (r >> 3) | ((g >> 3) << 5) | ((b >> 3) << 10) | 0x8000;
    else v = (r >> 4) | ((g >> 4) << 4) | ((b >> 4) << 8) | 0xf000;
    dst[0] = static_cast<u8>(v);
    dst[1] = static_cast<u8>(v >> 8);
  }
}

}  // namespace psprt
