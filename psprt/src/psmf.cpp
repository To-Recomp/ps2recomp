// SPDX-License-Identifier: GPL-3.0-or-later
#include "psprt/psmf.hpp"

#include <algorithm>
#include <cstring>

namespace psprt {

namespace {

inline u32 be32(const u8* p) { return (u32(p[0]) << 24) | (u32(p[1]) << 16) | (u32(p[2]) << 8) | p[3]; }
inline u32 be16(const u8* p) { return (u32(p[0]) << 8) | p[1]; }

inline s64 read_ts(const u8* p) {
  return (s64(p[0] >> 1 & 7) << 30) | (s64(p[1]) << 22) | (s64(p[2] >> 1) << 15) | (s64(p[3]) << 7) | (p[4] >> 1);
}

constexpr int kSamplesPerFrame = 2048;  // ATRAC3plus
const int kSampleRates[8] = {32000, 44100, 48000, 88200, 96000, 0, 0, 0};

}  // namespace

bool Psmf::open(const u8* data, size_t size) {
  data_ = nullptr;
  streams_.clear();
  if (!data || size < 0x84 || std::memcmp(data, "PSMF", 4) != 0) return false;
  version_.assign(reinterpret_cast<const char*>(data) + 4, 4);
  stream_offset_ = be32(data + 8);
  stream_size_ = be32(data + 12);
  if (stream_offset_ < 0x84 || stream_offset_ >= size) return false;
  start_pts_ = be32(data + 0x56);
  end_pts_ = be32(data + 0x5c);
  u32 n = be16(data + 0x80);
  for (u32 i = 0; i < n && i < 32; ++i) {
    size_t e = 0x82 + size_t(i) * 16;
    if (e + 16 > stream_offset_) break;
    Stream s;
    s.stream_id = data[e];
    s.private_id = data[e + 1];
    if (s.stream_id >= 0xE0 && s.stream_id <= 0xEF) {
      s.kind = kVideoAvc;
      s.width = data[e + 0xC] * 16;
      s.height = data[e + 0xD] * 16;
    } else if (s.stream_id == 0xBD) {
      s.kind = s.private_id == 0 ? kAudioAtrac3plus : s.private_id == 1 ? kAudioPcm : kOther;
      s.channels = data[e + 0xE];
    }
    streams_.push_back(s);
  }
  data_ = data;
  size_ = size;
  size_t end = stream_size_ ? size_t(stream_offset_) + stream_size_ : size;
  end_ = std::min(size, end);
  rewind();
  return true;
}

const Psmf::Stream* Psmf::video_stream() const {
  for (const Stream& s : streams_)
    if (s.kind == kVideoAvc) return &s;
  return nullptr;
}

const Psmf::Stream* Psmf::audio_stream() const {
  for (const Stream& s : streams_)
    if (s.kind == kAudioAtrac3plus) return &s;
  return nullptr;
}

int Psmf::width() const {
  const Stream* v = video_stream();
  return v ? v->width : 0;
}

int Psmf::height() const {
  const Stream* v = video_stream();
  return v ? v->height : 0;
}

void Psmf::rewind() {
  vpos_ = apos_ = stream_offset_;
  v_have_next_ = false;
  abuf_.clear();
  aoff_ = 0;
  abase_ = 0;
  atotal_ = 0;
  amarks_.clear();
  a_base_pts_ = 0;
  a_k_ = 0;
  a_have_pts_ = false;
}

bool Psmf::find_packet(size_t& pos, int want, Packet& out) const {
  const u8* d = data_;
  const size_t end = end_;
  for (;;) {
    if (pos + 4 > end) return false;
    if (!(d[pos] == 0 && d[pos + 1] == 0 && d[pos + 2] == 1)) {
      // lost sync: look for the next start code
      size_t k = pos + 1;
      while (k + 3 <= end && !(d[k] == 0 && d[k + 1] == 0 && d[k + 2] == 1)) ++k;
      if (k + 3 > end) return false;
      pos = k;
      continue;
    }
    const int id = d[pos + 3];
    if (id == 0xB9) return false;
    if (id == 0xBA) {
      if (pos + 14 <= end && (d[pos + 4] >> 6) == 1) pos += 14 + (d[pos + 13] & 7);
      else pos += 12;
      continue;
    }
    if (id < 0xBB) {
      pos += 4;
      continue;
    }
    if (pos + 6 > end) return false;
    const u32 plen = be16(d + pos + 4);
    size_t next;
    if (plen == 0) {
      // unbounded PES packet: up to the next pack or packet start code
      size_t k = pos + 6;
      while (k + 4 <= end && !(d[k] == 0 && d[k + 1] == 0 && d[k + 2] == 1 && d[k + 3] >= 0xB9)) ++k;
      next = k + 4 <= end ? k : end;
    } else {
      next = std::min(pos + 6 + plen, end);
    }
    const bool match = want == 0xBD ? id == 0xBD : id == want;
    if (match) {
      if (next >= pos + 9 && (d[pos + 6] >> 6) == 2) {
        const u8 flags = d[pos + 7];
        const size_t hl = d[pos + 8];
        const size_t payload = pos + 9 + hl;
        if (payload <= next) {
          Packet p;
          p.start = pos;
          p.id = id;
          p.payload = payload;
          p.len = next - payload;
          if ((flags & 0x80) && hl >= 5) {
            p.has_pts = true;
            p.pts = read_ts(d + pos + 9);
            if ((flags & 0x40) && hl >= 10) {
              p.has_dts = true;
              p.dts = read_ts(d + pos + 14);
            }
          }
          pos = next;
          out = p;
          return true;
        }
      }
    }
    pos = next;
  }
}

bool Psmf::next_video(AccessUnit& out) {
  if (!data_) return false;
  const Stream* vs = video_stream();
  const int vid = vs ? vs->stream_id : 0xE0;
  Packet first;
  if (v_have_next_) {
    first = v_next_;
    v_have_next_ = false;
  } else {
    for (;;) {
      if (!find_packet(vpos_, vid, first)) return false;
      if (first.has_pts) break;  // bytes before the first time stamp belong to no access unit
    }
  }
  out.pts = first.pts;
  out.dts = first.has_dts ? first.dts : first.pts;
  out.data.assign(data_ + first.payload, data_ + first.payload + first.len);
  for (;;) {
    Packet q;
    if (!find_packet(vpos_, vid, q)) {
      vpos_ = end_;
      break;
    }
    if (q.has_pts) {
      v_next_ = q;
      v_have_next_ = true;
      break;
    }
    out.data.insert(out.data.end(), data_ + q.payload, data_ + q.payload + q.len);
  }
  return true;
}

bool Psmf::load_audio_packet() {
  const Stream* as = audio_stream();
  const int priv = as ? as->private_id : 0;
  for (;;) {
    Packet p;
    if (!find_packet(apos_, 0xBD, p)) return false;
    if (p.len < 4 || data_[p.payload] != priv) continue;
    const u8* hdr = data_ + p.payload;
    const size_t n = p.len - 4;
    const size_t first_au = be16(hdr + 2);
    if (p.has_pts && first_au < n) amarks_.push_back({atotal_ + first_au, p.pts});
    if (aoff_ > (size_t(1) << 16) && aoff_ * 2 > abuf_.size()) {
      abuf_.erase(abuf_.begin(), abuf_.begin() + aoff_);
      aoff_ = 0;
    }
    abuf_.insert(abuf_.end(), hdr + 4, hdr + 4 + n);
    atotal_ += n;
    return true;
  }
}

bool Psmf::next_audio(AudioUnit& out) {
  if (!data_ || !audio_stream()) return false;
  for (;;) {
    size_t have = abuf_.size() - aoff_;
    if (have < 8) {
      if (!load_audio_packet()) return false;
      continue;
    }
    const u8* h = abuf_.data() + aoff_;
    if (h[0] != 0x0F || h[1] != 0xD0) {
      // out of step: continue at the next frame start announced by a packet, else byte by byte
      size_t skip = 1;
      for (const PtsMark& m : amarks_)
        if (m.offset > abase_) {
          skip = std::min(have, m.offset - abase_);
          break;
        }
      aoff_ += skip;
      abase_ += skip;
      continue;
    }
    const u32 params = be16(h + 2);
    const size_t frame = size_t(params & 0x3FF) * 8 + 8;
    if (have < frame + 8) {
      if (!load_audio_packet()) return false;
      continue;
    }
    int rate = kSampleRates[(params >> 13) & 7];
    if (rate == 0) rate = 44100;
    // time stamp of this frame
    auto it = amarks_.begin();
    while (it != amarks_.end() && it->offset < abase_) ++it;
    amarks_.erase(amarks_.begin(), it);
    if (!amarks_.empty() && amarks_.front().offset == abase_) {
      a_base_pts_ = amarks_.front().pts;
      a_k_ = 0;
      a_have_pts_ = true;
      amarks_.erase(amarks_.begin());
    } else if (a_have_pts_) {
      ++a_k_;
    }
    out.pts = a_base_pts_ + (a_k_ * kSamplesPerFrame * 90000) / rate;
    out.channels = int((params >> 10) & 7);
    out.sample_rate = rate;
    out.data.assign(h + 8, h + 8 + frame);
    aoff_ += frame + 8;
    abase_ += frame + 8;
    return true;
  }
}

}  // namespace psprt
