// SPDX-License-Identifier: GPL-3.0-or-later
// sceMpeg tests on a synthetic PSMF movie (H.264 pictures made of I_PCM macroblocks, fake ATRAC3plus frames): the streaming player fed in
// ring buffer sized pieces, the pixel format conversion, and the HLE calls driven the way the game drives them (ring buffer with a guest
// callback, access units, AvcDecode into guest memory).
#include <cstdlib>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "../src/mpeg_player.hpp"
#include "test_util.hpp"

using namespace psprt;

namespace {

constexpr int kW = 64, kH = 48, kMbw = 4, kMbh = 3;

class BW {
public:
  void put(u64 v, int n) {
    for (int i = n - 1; i >= 0; --i) {
      if ((nbits_ & 7) == 0) b_.push_back(0);
      if ((v >> i) & 1) b_.back() = static_cast<u8>(b_.back() | (0x80 >> (nbits_ & 7)));
      ++nbits_;
    }
  }
  void flag(bool f) { put(f, 1); }
  void ue(u32 v) {
    u64 x = u64(v) + 1;
    int len = 0;
    while ((x >> len) > 1) ++len;
    put(0, len);
    put(x, len + 1);
  }
  void se(int v) { ue(v > 0 ? 2 * v - 1 : -2 * v); }
  void align_zero() {
    while (nbits_ & 7) put(0, 1);
  }
  void trailing() {
    put(1, 1);
    align_zero();
  }
  const std::vector<u8>& data() const { return b_; }

private:
  std::vector<u8> b_;
  size_t nbits_ = 0;
};

void append_nal(std::vector<u8>& out, int ref_idc, int type, const std::vector<u8>& rbsp) {
  out.insert(out.end(), {0, 0, 0, 1, static_cast<u8>((ref_idc << 5) | type)});
  int zeros = 0;
  for (u8 b : rbsp) {
    if (zeros >= 2 && b <= 3) {
      out.push_back(3);
      zeros = 0;
    }
    out.push_back(b);
    zeros = b == 0 ? zeros + 1 : 0;
  }
}

// One access unit: AUD, (SPS + PPS), an IDR slice whose macroblocks are all I_PCM. `pcm` holds 384 bytes per macroblock.
std::vector<u8> make_au(bool with_ps, const std::vector<u8>& pcm, int idr_id) {
  std::vector<u8> au;
  append_nal(au, 0, 9, {0x10});
  if (with_ps) {
    BW s;
    s.put(66, 8);
    s.put(0, 8);
    s.put(30, 8);
    s.ue(0);
    s.ue(0);
    s.ue(2);
    s.ue(1);
    s.flag(false);
    s.ue(kMbw - 1);
    s.ue(kMbh - 1);
    s.flag(true);
    s.flag(true);
    s.flag(false);
    s.flag(false);
    s.trailing();
    append_nal(au, 3, 7, s.data());
    BW p;
    p.ue(0);
    p.ue(0);
    p.flag(false);
    p.flag(false);
    p.ue(0);
    p.ue(0);
    p.ue(0);
    p.flag(false);
    p.put(0, 2);
    p.se(0);
    p.se(0);
    p.se(0);
    p.flag(true);  // deblocking_filter_control_present_flag
    p.flag(false);
    p.flag(false);
    p.trailing();
    append_nal(au, 3, 8, p.data());
  }
  BW w;
  w.ue(0);
  w.ue(7);
  w.ue(0);
  w.put(0, 4);
  w.ue(idr_id);
  w.flag(false);
  w.flag(false);
  w.se(0);
  w.ue(1);  // deblocking off
  for (int mb = 0; mb < kMbw * kMbh; ++mb) {
    w.ue(25);
    w.align_zero();
    for (int i = 0; i < 384; ++i) w.put(pcm[size_t(mb) * 384 + i], 8);
  }
  w.trailing();
  append_nal(au, 3, 5, w.data());
  return au;
}

h264::Frame frame_of(const std::vector<u8>& pcm) {
  h264::Frame f;
  f.w = kW;
  f.h = kH;
  f.y.resize(size_t(kW) * kH);
  f.u.resize(size_t(kW / 2) * (kH / 2));
  f.v.resize(size_t(kW / 2) * (kH / 2));
  for (int mb = 0; mb < kMbw * kMbh; ++mb) {
    const u8* d = &pcm[size_t(mb) * 384];
    const int mx = mb % kMbw, my = mb / kMbw;
    for (int y = 0; y < 16; ++y) std::memcpy(&f.y[size_t(my * 16 + y) * kW + mx * 16], d + y * 16, 16);
    for (int c = 0; c < 2; ++c)
      for (int y = 0; y < 8; ++y) std::memcpy(&(c ? f.v : f.u)[size_t(my * 8 + y) * (kW / 2) + mx * 8], d + 256 + c * 64 + y * 8, 8);
  }
  return f;
}

void put_ts(std::vector<u8>& v, int marker, s64 ts) {
  v.push_back(static_cast<u8>((marker << 4) | (((ts >> 30) & 7) << 1) | 1));
  v.push_back(static_cast<u8>(ts >> 22));
  v.push_back(static_cast<u8>((((ts >> 15) & 0x7f) << 1) | 1));
  v.push_back(static_cast<u8>(ts >> 7));
  v.push_back(static_cast<u8>(((ts & 0x7f) << 1) | 1));
}

void pes(std::vector<u8>& out, int id, const std::vector<u8>& payload, s64 pts, s64 dts) {
  std::vector<u8> ts;
  int flags = 0;
  if (pts >= 0) {
    flags = dts >= 0 ? 0xC0 : 0x80;
    put_ts(ts, dts >= 0 ? 3 : 2, pts);
    if (dts >= 0) put_ts(ts, 1, dts);
  }
  size_t len = 3 + ts.size() + payload.size();
  out.insert(out.end(), {0, 0, 1, static_cast<u8>(id), static_cast<u8>(len >> 8), static_cast<u8>(len), 0x80, static_cast<u8>(flags), static_cast<u8>(ts.size())});
  out.insert(out.end(), ts.begin(), ts.end());
  out.insert(out.end(), payload.begin(), payload.end());
}

struct Movie {
  std::vector<u8> file;               // PSMF header (0x800) + program stream
  std::vector<std::vector<u8>> pcm;   // the pictures
  std::vector<s64> pts;               // their time stamps
  std::vector<std::vector<u8>> audio; // the fake ATRAC3plus frames (payload without header)
};

Movie make_movie(unsigned seed, int pictures, int audio_frames, int audio_from = 0) {
  std::mt19937 rng(seed);
  Movie m;
  std::vector<u8> ps;
  auto pack = [&](const std::vector<u8>& pes_bytes) {
    std::vector<u8> pk = {0, 0, 1, 0xBA, 0x44, 0x00, 0x14, 0x14, 0x25, 0xB9, 0x01, 0x86, 0xA3, 0xF8};
    pk.insert(pk.end(), pes_bytes.begin(), pes_bytes.end());
    size_t room = 2048 - pk.size();
    if (room >= 6) {
      pk.insert(pk.end(), {0, 0, 1, 0xBE, static_cast<u8>((room - 6) >> 8), static_cast<u8>(room - 6)});
    }
    pk.resize(2048, 0xFF);
    ps.insert(ps.end(), pk.begin(), pk.end());
  };
  const s64 base = 90000;
  int ai = 0;
  for (int i = 0; i < pictures; ++i) {
    std::vector<u8> pcm(size_t(kMbw) * kMbh * 384);
    int v0 = rng() % 200;
    for (u8& b : pcm) b = static_cast<u8>(std::min(255, v0 + int(rng() % 50)));
    std::vector<u8> au = make_au(i == 0, pcm, i & 1);
    m.pcm.push_back(pcm);
    m.pts.push_back(base + i * 3003);
    for (size_t pos = 0; pos < au.size();) {
      size_t n = std::min<size_t>(au.size() - pos, 1800);
      std::vector<u8> chunk(au.begin() + pos, au.begin() + pos + n), p;
      pes(p, 0xE0, chunk, pos == 0 ? base + i * 3003 : -1, pos == 0 ? base + i * 3003 - 3003 : -1);
      pack(p);
      pos += n;
    }
    // some audio between the pictures: frames of 568 bytes each (8 byte header + 560), 3 per packet
    for (int k = 0; k < 2 && ai < audio_frames && i >= audio_from; ++k, ++ai) {
      std::vector<u8> payload(560);
      for (u8& b : payload) b = static_cast<u8>(rng());
      m.audio.push_back(payload);
      std::vector<u8> a = {0, 0, 0, 0, 0x0F, 0xD0, 0x28, 0x45, 0, 0, 0, 0};
      a.insert(a.end(), payload.begin(), payload.end());
      std::vector<u8> p;
      pes(p, 0xBD, a, base - 3000 + ai * 4180, -1);
      pack(p);
    }
  }
  // the header: PSMF0012, stream offset 0x800, stream size, two stream entries
  m.file.assign(0x800, 0);
  std::memcpy(m.file.data(), "PSMF0012", 8);
  auto put32 = [&](size_t at, u32 v) {
    for (int i = 0; i < 4; ++i) m.file[at + i] = static_cast<u8>(v >> (24 - 8 * i));
  };
  put32(8, 0x800);
  put32(12, static_cast<u32>(ps.size()));
  put32(0x56, base);
  put32(0x5c, base + pictures * 3003);
  m.file[0x81] = 2;
  const u8 v[] = {0xE0, 0, 0x21, 0xEF, 0, 0, 0, 0, 0, 0, 0, 0, kW / 16, kH / 16, 0, 0};
  const u8 a[] = {0xBD, 0, 0x20, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2};
  std::memcpy(&m.file[0x82], v, 16);
  std::memcpy(&m.file[0x92], a, 16);
  m.file.insert(m.file.end(), ps.begin(), ps.end());
  return m;
}

// ---------------------------------------------------------------------------------------------------------------------------------
void test_convert() {
  const u8 px[8] = {255, 128, 0, 255, 16, 200, 80, 255};
  u8 out[8];
  MpegPlayer::convert_row(px, 2, 3, out);
  CHECK(std::memcmp(out, px, 8) == 0);
  MpegPlayer::convert_row(px, 2, 0, out);  // RGB565
  const u16 p0 = static_cast<u16>(out[0] | (out[1] << 8)), p1 = static_cast<u16>(out[2] | (out[3] << 8));
  CHECK(p0 == (31 | (32 << 5) | (0 << 11)));
  CHECK(p1 == (2 | (50 << 5) | (10 << 11)));
  MpegPlayer::convert_row(px, 2, 1, out);  // ABGR1555 with the alpha bit set
  CHECK((out[0] | (out[1] << 8)) == (31 | (16 << 5) | (0 << 10) | 0x8000));
  MpegPlayer::convert_row(px, 2, 2, out);  // ABGR4444
  CHECK((out[0] | (out[1] << 8)) == (15 | (8 << 4) | (0 << 8) | 0xf000));
  CHECK(MpegPlayer::bytes_per_pixel(3) == 4 && MpegPlayer::bytes_per_pixel(0) == 2);
}

void test_player() {
  Movie m = make_movie(1, 7, 12);
  for (int variant = 0; variant < 4; ++variant) {
    MpegPlayer p;
    p.reset();
    p.select(true, true);
    const size_t header = 0x800;
    size_t pos = variant & 1 ? 0 : header;  // with the header as the first packet, or without (then it was shown to QueryStreamOffset)
    if (!(variant & 1)) p.remember_header(m.file.data(), header);
    std::mt19937 rng(variant);
    size_t pictures = 0, frames = 0, last_consumed = 0;
    Psmf::AccessUnit au;
    Psmf::AudioUnit a;
    h264::Frame f;
    // nothing before the first data
    CHECK(!p.next_video(au));
    while (pos < m.file.size() || true) {
      const size_t packets = 1 + rng() % 7;
      size_t n = std::min(packets * 2048, m.file.size() - pos);
      if (n) p.feed(&m.file[pos], n);
      pos += n;
      CHECK(p.packets_consumed() >= last_consumed && p.packets_consumed() <= p.packets_fed());
      last_consumed = p.packets_consumed();
      while (p.next_video(au)) {
        CHECK(au.pts == m.pts[pictures]);
        CHECK(p.decode_video(au, f));
        h264::Frame e = frame_of(m.pcm[pictures]);
        CHECK(f.w == kW && f.h == kH && f.y == e.y && f.u == e.u && f.v == e.v);
        ++pictures;
      }
      while (p.next_audio(a)) {
        CHECK(a.data == m.audio[frames]);
        CHECK(a.sample_rate == 44100 && a.channels == 2);
        s16 pcm[4096];
        p.decode_audio(a, pcm);
        ++frames;
      }
      if (pos >= m.file.size()) {
        if (pictures == m.pcm.size() - 0 && frames == m.audio.size()) break;
        // the last access unit is complete only once the end of the data is known
        p.end_of_data();
        while (p.next_video(au)) {
          CHECK(au.pts == m.pts[pictures]);
          CHECK(p.decode_video(au, f));
          ++pictures;
        }
        while (p.next_audio(a)) ++frames;
        break;
      }
    }
    CHECK(pictures == m.pcm.size());
    CHECK(frames == m.audio.size());
    CHECK(!p.next_video(au) && !p.next_audio(a));
    CHECK(p.packets_consumed() == p.packets_fed());
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// The HLE calls, as the game makes them
// ---------------------------------------------------------------------------------------------------------------------------------
const Movie* g_movie = nullptr;
size_t g_file_pos = 0;
int g_callbacks = 0;

// The guest callback of the ring buffer: reads the next packets of the movie into the ring (what the game does with sceIoRead).
void ring_callback(Cpu& c) {
  const u32 dst = c.r[4], packets = c.r[5];
  ++g_callbacks;
  const size_t want = size_t(packets) * 2048;
  const size_t n = std::min(want, g_movie->file.size() - g_file_pos);
  if (n) std::memcpy(g_machine->host_ptr(dst, static_cast<u32>(n)), &g_movie->file[g_file_pos], n);
  g_file_pos += n;
  c.r[2] = static_cast<u32>(n / 2048);
}

Cpu* g_cpu = nullptr;

u32 hle(Cpu& c, const char* name, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0, u32 a4 = 0, u32 a5 = 0, u32 a6 = 0) {
  const HleEntry* e = hle_find("sceMpeg", name);
  if (!e) {
    std::printf("FAIL: no HLE function %s\n", name);
    ++g_failures;
    return 0;
  }
  c.r[4] = a0;
  c.r[5] = a1;
  c.r[6] = a2;
  c.r[7] = a3;
  c.r[8] = a4;
  c.r[9] = a5;
  c.r[10] = a6;
  e->fn(c);
  return c.r[2];
}

u32 rd(Cpu&, u32 a) { return g_machine->rd32g(a); }
void wr(Cpu&, u32 a, u32 v) { g_machine->wr32g(a, v); }

void test_hle() {
  // The guest callback is a "generated function" at the start of a one-function module.
  static const FuncEntry fe[] = {{0x08900000u, ring_callback}};
  static const ModuleDesc md = {"test", 0x08900000u, 0x08900000u, 0x08900010u, 0, 0, 0, 0, 0, 0, fe, 1, nullptr, 0};
  register_module(md);

  Env env;
  Machine& m = env.m;
  g_machine = &m;
  Cpu& c = env.c;
  c.r[29] = kRamBase + 0x100000;
  u8* const vram = m.vram.data();

  Movie movie = make_movie(3, 9, 8);
  g_movie = &movie;
  g_file_pos = 0;

  const u32 ring = 0x08c00000, ring_data = 0x08d00000, mpeg_data = 0x08e00000, mpeg_ptr = 0x08c01000, hdr = 0x08c02000, out_off = 0x08c03000;
  const u32 au_v = 0x08c04000, au_a = 0x08c04100, attr = 0x08c04200, mode = 0x08c04300, status = 0x08c04400, bufptr = 0x08c04500;
  const u32 frame_buf = 0x04100000, audio_buf = 0x08c10000;
  const u32 kPackets = 20;

  CHECK(hle(c, "sceMpegInit") == 0);
  CHECK(hle(c, "sceMpegQueryMemSize", 0) == 0x10000);
  CHECK(hle(c, "sceMpegRingbufferQueryMemSize", kPackets) == kPackets * (2048 + 104));
  CHECK(hle(c, "sceMpegRingbufferConstruct", ring, kPackets, ring_data, kPackets * 2048 - 1, 0x08900000, 0x1234) == 0x80618001);  // ring too small
  CHECK(hle(c, "sceMpegRingbufferConstruct", ring, kPackets, ring_data, kPackets * 2048, 0x08900000, 0x1234) == 0);
  CHECK(rd(c, ring) == kPackets && rd(c, ring + 12) == kPackets && rd(c, ring + 16) == 2048 && rd(c, ring + 20) == ring_data &&
        rd(c, ring + 24) == 0x08900000 && rd(c, ring + 28) == 0x1234 && rd(c, ring + 32) == ring_data + kPackets * 2048);
  CHECK(hle(c, "sceMpegCreate", mpeg_ptr, mpeg_data, 0x1000, ring, 512, 0, 0) == 0x80618001);  // too little memory
  CHECK(hle(c, "sceMpegCreate", mpeg_ptr, mpeg_data, 0x10000, ring, 512, 0, 0) == 0);
  const u32 handle = rd(c, mpeg_ptr);
  CHECK(handle != 0 && std::memcmp(m.host_ptr(handle, 8), "LIBMPEG", 7) == 0);
  CHECK(rd(c, ring + 40) == handle);
  wr(c, mode, 0);
  wr(c, mode + 4, 3);
  CHECK(hle(c, "sceMpegAvcDecodeMode", handle, mode) == 0);
  wr(c, mode + 4, 9);
  CHECK(hle(c, "sceMpegAvcDecodeMode", handle, mode) == 0x806101fe);
  wr(c, mode + 4, 3);

  // the header, as the game reads it: 0x800 bytes, then the stream offset and size
  std::memcpy(m.host_ptr(hdr, 0x800), movie.file.data(), 0x800);
  CHECK(hle(c, "sceMpegQueryStreamOffset", handle, hdr, out_off) == 0 && rd(c, out_off) == 0x800);
  CHECK(hle(c, "sceMpegQueryStreamSize", hdr, out_off) == 0 && rd(c, out_off) == movie.file.size() - 0x800);
  m.host_ptr(hdr, 16)[15] |= 0x01;  // a size that is not a multiple of 2048 is refused
  CHECK(hle(c, "sceMpegQueryStreamSize", hdr, out_off) == 0x806101fe);
  m.host_ptr(hdr, 1)[0] = 'X';
  CHECK(hle(c, "sceMpegQueryStreamOffset", handle, hdr, out_off) == 0x806101fe);
  g_file_pos = 0x800;  // the game seeks behind the header and reads the packets

  const u32 vid = hle(c, "sceMpegRegistStream", handle, 0, 0);
  const u32 aud = hle(c, "sceMpegRegistStream", handle, 1, 0);
  CHECK(vid != 0 && aud != 0 && vid != aud);
  CHECK(hle(c, "sceMpegInitAu", handle, 0x08c20000, au_v) == 0);
  CHECK(static_cast<s32>(rd(c, au_v)) == -1 && static_cast<s32>(rd(c, au_v + 4)) == -1 && rd(c, au_v + 16) == 0x08c20000 && rd(c, au_v + 20) == 0);
  CHECK(hle(c, "sceMpegInitAu", handle, 0x08c30000, au_a) == 0);
  CHECK(hle(c, "sceMpegQueryAtracEsSize", handle, out_off, out_off + 4) == 0 && rd(c, out_off) == 2112 && rd(c, out_off + 4) == 8192);

  // nothing has arrived yet
  CHECK(hle(c, "sceMpegGetAvcAu", handle, vid, au_v, attr) == 0x80610087);
  CHECK(hle(c, "sceMpegGetAtracAu", handle, aud, au_a, attr) == 0x80610087);
  CHECK(hle(c, "sceMpegRingbufferAvailableSize", ring) == kPackets);

  // play it
  size_t pictures = 0, audios = 0;
  int loops = 0;
  while (pictures < movie.pcm.size() && loops++ < 2000) {
    const u32 avail = hle(c, "sceMpegRingbufferAvailableSize", ring);
    CHECK(avail <= kPackets);
    if (avail > 0) {
      u32 n = hle(c, "sceMpegRingbufferPut", ring, std::min<u32>(avail, 6), avail);
      CHECK(n <= std::min<u32>(avail, 6));
      CHECK(rd(c, ring + 8) >= rd(c, ring + 4));
      CHECK(rd(c, ring + 12) == kPackets - (rd(c, ring + 8) - rd(c, ring + 4)));
    }
    if (hle(c, "sceMpegGetAvcAu", handle, vid, au_v, attr) == 0) {
      // time stamps are two words, most significant first
      CHECK(rd(c, au_v + 4) == u32(movie.pts[pictures]) && rd(c, au_v) == 0);
      CHECK(rd(c, au_v + 12) == u32(movie.pts[pictures] - 3003) && rd(c, au_v + 8) == 0);
      CHECK(rd(c, au_v + 20) > 0 && rd(c, attr) == 1);
      std::memset((vram + (frame_buf - kVramBase)), 0, 512 * 4 * kH);
      wr(c, bufptr, frame_buf);
      wr(c, status, 77);
      CHECK(hle(c, "sceMpegAvcDecode", handle, au_v, 512, bufptr, status) == 0);
      CHECK(rd(c, status) == 1);
      // the picture as 8888 rows of 512 pixels
      h264::Frame e = frame_of(movie.pcm[pictures]);
      std::vector<u8> rgba(size_t(kW) * kH * 4);
      h264::yuv420_to_rgba(e, rgba.data(), size_t(kW) * 4);
      bool same = true;
      for (int y = 0; y < kH; ++y) same &= std::memcmp((vram + (frame_buf - kVramBase)) + size_t(y) * 512 * 4, &rgba[size_t(y) * kW * 4], kW * 4) == 0;
      CHECK(same);
      // nothing is written beyond the picture
      CHECK(vram[(frame_buf - kVramBase) + size_t(kW) * 4 + 3] == 0);
      ++pictures;
    }
    while (hle(c, "sceMpegGetAtracAu", handle, aud, au_a, attr) == 0) {
      CHECK(rd(c, au_a + 20) == 560);
      CHECK(std::memcmp(m.host_ptr(rd(c, au_a + 16), 560), movie.audio[audios].data(), 560) == 0);  // the frame lands in the game's ES buffer
      std::memset(m.host_ptr(audio_buf, 8192 + 16), 0xAA, 8192 + 16);
      CHECK(hle(c, "sceMpegAtracDecode", handle, au_a, audio_buf, 1) == 0);
      CHECK(m.host_ptr(audio_buf, 8192 + 16)[8192] == 0xAA);  // exactly 8192 bytes written
      ++audios;
    }
  }
  CHECK(pictures == movie.pcm.size());
  CHECK(audios >= movie.audio.size() - 4);
  // the end of the file: the callback returns less than asked for, then nothing; the last pictures still come out and then NO_DATA
  for (int i = 0; i < 50; ++i) {
    u32 avail = hle(c, "sceMpegRingbufferAvailableSize", ring);
    if (avail) hle(c, "sceMpegRingbufferPut", ring, avail, avail);
    if (hle(c, "sceMpegGetAvcAu", handle, vid, au_v, attr) == 0) ++pictures;
    while (hle(c, "sceMpegGetAtracAu", handle, aud, au_a, attr) == 0) ++audios;
  }
  CHECK(audios == movie.audio.size());
  CHECK(hle(c, "sceMpegGetAvcAu", handle, vid, au_v, attr) == 0x80618001);  // the movie is over, not "more to come"
  CHECK(hle(c, "sceMpegGetAtracAu", handle, aud, au_a, attr) == 0x80618001);
  CHECK(hle(c, "sceMpegAvcDecode", handle, au_v, 512, bufptr, status) == 0 && rd(c, status) == 0);  // nothing left to decode
  CHECK(g_callbacks > 0);
  CHECK(hle(c, "sceMpegAvcDecodeStop", handle, 512, bufptr, status) == 0 && rd(c, status) == 0);
  CHECK(hle(c, "sceMpegUnRegistStream", handle, vid) == 0);
  CHECK(hle(c, "sceMpegDelete", handle) == 0);
  CHECK(hle(c, "sceMpegRingbufferDestruct", ring) == 0);
  CHECK(hle(c, "sceMpegFinish") == 0);

  // a second run with 16 bit output: RGB565 rows of 480 pixels
  {
    g_file_pos = 0x800;
    CHECK(hle(c, "sceMpegRingbufferConstruct", ring, kPackets, ring_data, kPackets * 2048, 0x08900000, 0) == 0);
    CHECK(hle(c, "sceMpegCreate", mpeg_ptr, mpeg_data, 0x10000, ring, 480, 0, 0) == 0);
    const u32 h2 = rd(c, mpeg_ptr);
    wr(c, mode + 4, 0);
    CHECK(hle(c, "sceMpegAvcDecodeMode", h2, mode) == 0);
    const u32 v2 = hle(c, "sceMpegRegistStream", h2, 0, 0);
    hle(c, "sceMpegInitAu", h2, 0x08c20000, au_v);
    for (int i = 0; i < 100; ++i) {
      u32 avail = hle(c, "sceMpegRingbufferAvailableSize", ring);
      if (avail) hle(c, "sceMpegRingbufferPut", ring, avail, avail);
      if (hle(c, "sceMpegGetAvcAu", h2, v2, au_v, attr) == 0) break;
    }
    wr(c, bufptr, frame_buf);
    CHECK(hle(c, "sceMpegAvcDecode", h2, au_v, 480, bufptr, status) == 0 && rd(c, status) == 1);
    h264::Frame e = frame_of(movie.pcm[0]);
    std::vector<u8> rgba(size_t(kW) * kH * 4), row(kW * 2);
    h264::yuv420_to_rgba(e, rgba.data(), size_t(kW) * 4);
    bool same = true;
    for (int y = 0; y < kH; ++y) {
      MpegPlayer::convert_row(&rgba[size_t(y) * kW * 4], kW, 0, row.data());
      same &= std::memcmp((vram + (frame_buf - kVramBase)) + size_t(y) * 480 * 2, row.data(), kW * 2) == 0;
    }
    CHECK(same);
  }
}

// TOE_MPEG=<file.pmf>: plays a real movie through the HLE the way the game does (ring buffer + callback, 480x272 ABGR8888 into VRAM,
// ATRAC3plus into a buffer) and writes the first, middle and last picture as PPM files into TOE_PMF_OUT (default /tmp).
void test_real_hle(const char* path) {
  Movie movie;
  {
    std::FILE* f = std::fopen(path, "rb");
    if (!f) {
      std::printf("FAIL: cannot open %s\n", path);
      ++g_failures;
      return;
    }
    std::fseek(f, 0, SEEK_END);
    movie.file.resize(static_cast<size_t>(std::ftell(f)));
    std::fseek(f, 0, SEEK_SET);
    if (std::fread(movie.file.data(), 1, movie.file.size(), f) != movie.file.size()) ++g_failures;
    std::fclose(f);
  }
  const char* out_dir = std::getenv("TOE_PMF_OUT");
  const std::string out = out_dir ? out_dir : "/tmp";
  static const FuncEntry fe[] = {{0x08900000u, ring_callback}};
  static const ModuleDesc md = {"test", 0x08900000u, 0x08900000u, 0x08900010u, 0, 0, 0, 0, 0, 0, fe, 1, nullptr, 0};
  register_module(md);
  Env env;
  Machine& m = env.m;
  g_machine = &m;
  Cpu& c = env.c;
  g_movie = &movie;
  g_file_pos = 0x800;
  const u32 ring = 0x08c00000, ring_data = 0x08d00000, mpeg_data = 0x08e00000, mpeg_ptr = 0x08c01000, hdr = 0x08c02000, tmp = 0x08c03000;
  const u32 au_v = 0x08c04000, au_a = 0x08c04100, attr = 0x08c04200, mode = 0x08c04300, status = 0x08c04400, bufptr = 0x08c04500;
  const u32 frame_buf = 0x04100000, audio_buf = 0x08c10000, kPackets = 32;
  std::memcpy(m.host_ptr(hdr, 0x800), movie.file.data(), 0x800);
  CHECK(hle(c, "sceMpegQueryStreamOffset", 0, hdr, tmp) == 0 && rd(c, tmp) == 0x800);
  CHECK(hle(c, "sceMpegRingbufferConstruct", ring, kPackets, ring_data, kPackets * 2048, 0x08900000, 0) == 0);
  CHECK(hle(c, "sceMpegCreate", mpeg_ptr, mpeg_data, 0x10000, ring, 512, 0, 0) == 0);
  const u32 handle = rd(c, mpeg_ptr);
  wr(c, mode, 0);
  wr(c, mode + 4, 3);
  CHECK(hle(c, "sceMpegAvcDecodeMode", handle, mode) == 0);
  const u32 vid = hle(c, "sceMpegRegistStream", handle, 0, 0), aud = hle(c, "sceMpegRegistStream", handle, 1, 0);
  const u32 es_v = hle(c, "sceMpegMallocAvcEsBuf", handle);
  CHECK(es_v != 0);
  hle(c, "sceMpegInitAu", handle, es_v, au_v);
  hle(c, "sceMpegInitAu", handle, 0x08c30000, au_a);
  size_t pictures = 0, audios = 0, nonzero = 0;
  s64 last_pts = -1;
  std::vector<std::vector<u8>> shots;
  for (int loops = 0; loops < 200000; ++loops) {
    const u32 avail = hle(c, "sceMpegRingbufferAvailableSize", ring);
    if (avail > 0) hle(c, "sceMpegRingbufferPut", ring, avail, avail);
    bool progress = false;
    if (hle(c, "sceMpegGetAvcAu", handle, vid, au_v, attr) == 0) {
      progress = true;
      const s64 pts = static_cast<s64>(rd(c, au_v + 4)) | (static_cast<s64>(rd(c, au_v)) << 32);
      CHECK(pts > last_pts);
      last_pts = pts;
      wr(c, bufptr, frame_buf);
      CHECK(hle(c, "sceMpegAvcDecode", handle, au_v, 512, bufptr, status) == 0);
      if (rd(c, status) == 1) {
        if (pictures % 100 == 0) {
          std::vector<u8> img(480 * 272 * 3);
          const u8* v = m.host_ptr(frame_buf, 512 * 4 * 272);
          for (int y = 0; y < 272; ++y)
            for (int x = 0; x < 480; ++x) std::memcpy(&img[(size_t(y) * 480 + x) * 3], v + (size_t(y) * 512 + x) * 4, 3);
          shots.push_back(std::move(img));
        }
        ++pictures;
      }
    }
    while (hle(c, "sceMpegGetAtracAu", handle, aud, au_a, attr) == 0) {
      progress = true;
      hle(c, "sceMpegAtracDecode", handle, au_a, audio_buf, 1);
      const s16* pcm = reinterpret_cast<const s16*>(m.host_ptr(audio_buf, 8192));
      for (int i = 0; i < 4096; ++i) nonzero += pcm[i] != 0;
      ++audios;
    }
    if (!progress && avail == 0) break;
    if (!progress && g_file_pos >= movie.file.size() && loops > 100) break;
  }
  std::printf("%s: %zu pictures, %zu audio frames (%zu non-zero samples), last pts %lld\n", path, pictures, audios, nonzero, static_cast<long long>(last_pts));
  CHECK(pictures > 0 && audios > 0 && nonzero > 0);
  for (size_t i = 0; i < shots.size(); ++i) {
    const std::string name = out + "/toe_hle_" + std::to_string(i) + ".ppm";
    if (std::FILE* f = std::fopen(name.c_str(), "wb")) {
      std::fprintf(f, "P6\n480 272\n255\n");
      std::fwrite(shots[i].data(), 1, shots[i].size(), f);
      std::fclose(f);
    }
  }
}

// The YCbCr path: AvcDecodeYCbCr + AvcCsc must give the same pixels as AvcDecode, for the whole picture and for a rectangle.
void test_ycbcr() {
  static const FuncEntry fe[] = {{0x08900000u, ring_callback}};
  static const ModuleDesc md = {"test", 0x08900000u, 0x08900000u, 0x08900010u, 0, 0, 0, 0, 0, 0, fe, 1, nullptr, 0};
  register_module(md);
  Env env;
  Machine& m = env.m;
  g_machine = &m;
  Cpu& c = env.c;
  Movie movie = make_movie(5, 3, 2);
  g_movie = &movie;
  g_file_pos = 0x800;
  const u32 ring = 0x08c00000, ring_data = 0x08d00000, mpeg_data = 0x08e00000, mpeg_ptr = 0x08c01000, tmp = 0x08c03000, au_v = 0x08c04000,
            attr = 0x08c04200, mode = 0x08c04300, status = 0x08c04400, bufptr = 0x08c04500, range = 0x08c04600, ycc = 0x08c20000;
  const u32 rgb_buf = 0x04100000, csc_buf = 0x04180000, kPackets = 20;
  CHECK(hle(c, "sceMpegRingbufferConstruct", ring, kPackets, ring_data, kPackets * 2048, 0x08900000, 0) == 0);
  CHECK(hle(c, "sceMpegCreate", mpeg_ptr, mpeg_data, 0x10000, ring, 512, 0, 0) == 0);
  const u32 handle = rd(c, mpeg_ptr);
  const u32 vid = hle(c, "sceMpegRegistStream", handle, 0, 0);
  hle(c, "sceMpegInitAu", handle, 0x08c30000, au_v);

  CHECK(hle(c, "sceMpegAvcQueryYCbCrSize", handle, 0, 480, 272, tmp) == 0 && rd(c, tmp) == 240 * 136 * 6 + 128);
  CHECK(hle(c, "sceMpegAvcQueryYCbCrSize", handle, 0, 481, 272, tmp) == 0x806101fe);
  CHECK(hle(c, "sceMpegAvcInitYCbCr", handle, 0, kW, kH, ycc) == 0);

  for (u32 format = 0; format < 4; ++format) {
    wr(c, mode, 0);
    wr(c, mode + 4, format);
    CHECK(hle(c, "sceMpegAvcDecodeMode", handle, mode) == 0);
    // two pictures: the first through AvcDecode, the same one again through YCbCr (the player restarts with the ring)
    for (int pass = 0; pass < 2; ++pass) {
      g_file_pos = 0x800;
      hle(c, "sceMpegRingbufferConstruct", ring, kPackets, ring_data, kPackets * 2048, 0x08900000, 0);
      hle(c, "sceMpegCreate", mpeg_ptr, mpeg_data, 0x10000, ring, 512, 0, 0);
      const u32 h2 = rd(c, mpeg_ptr);
      hle(c, "sceMpegAvcDecodeMode", h2, mode);
      const u32 v2 = hle(c, "sceMpegRegistStream", h2, 0, 0);
      bool have = false;
      for (int i = 0; i < 100 && !have; ++i) {
        const u32 avail = hle(c, "sceMpegRingbufferAvailableSize", ring);
        if (avail) hle(c, "sceMpegRingbufferPut", ring, avail, avail);
        have = hle(c, "sceMpegGetAvcAu", h2, v2, au_v, attr) == 0;
      }
      CHECK(have);
      const u32 bpp = format == 3 ? 4 : 2;
      std::memset(m.host_ptr(pass ? csc_buf : rgb_buf, 512 * 4 * kH), 0, 512 * 4 * kH);
      if (pass == 0) {
        wr(c, bufptr, rgb_buf);
        CHECK(hle(c, "sceMpegAvcDecode", h2, au_v, 512, bufptr, status) == 0 && rd(c, status) == 1);
      } else {
        wr(c, status, 77);
        // the game's argument structure (here at `ycc`) is not ours to write to
        std::memset(m.host_ptr(ycc, 64), 0x5a, 64);
        CHECK(hle(c, "sceMpegAvcDecodeYCbCr", h2, au_v, ycc, status) == 0 && rd(c, status) == 1);
        for (int i = 0; i < 64; ++i) CHECK(m.host_ptr(ycc, 64)[i] == 0x5a);
        wr(c, range, 0);
        wr(c, range + 4, 0);
        wr(c, range + 8, kW);
        wr(c, range + 12, kH);
        CHECK(hle(c, "sceMpegAvcCsc", h2, ycc, range, 512, csc_buf) == 0);
        for (int y = 0; y < kH; ++y)
          CHECK(std::memcmp(m.host_ptr(rgb_buf + y * 512 * bpp, kW * bpp), m.host_ptr(csc_buf + y * 512 * bpp, kW * bpp), kW * bpp) == 0);
        // a rectangle lands at the top left of the destination
        std::memset(m.host_ptr(csc_buf, 512 * 4 * kH), 0, 512 * 4 * kH);
        wr(c, range, 16);
        wr(c, range + 4, 8);
        wr(c, range + 8, 32);
        wr(c, range + 12, 16);
        CHECK(hle(c, "sceMpegAvcCsc", h2, ycc, range, 512, csc_buf) == 0);
        for (int y = 0; y < 16; ++y)
          CHECK(std::memcmp(m.host_ptr(rgb_buf + ((8 + y) * 512 + 16) * bpp, 32 * bpp), m.host_ptr(csc_buf + y * 512 * bpp, 32 * bpp), 32 * bpp) == 0);
        wr(c, range, kW);  // starting outside the picture
        CHECK(hle(c, "sceMpegAvcCsc", h2, ycc, range, 512, csc_buf) == 0x806101fe);
        CHECK(hle(c, "sceMpegAvcDecodeStopYCbCr", h2, ycc, status) == 0 && rd(c, status) == 0);
      }
    }
  }
  (void)vid;
}

// A game-style polling loop (Narikiri Dungeon X): two video AUs, then only the audio is polled every "frame", the ring is refilled with
// RingbufferPut only while AvailableSize > 0. The first audio comes after more video than the ring holds, so the free space must grow
// although the video is not being fetched.
void test_poll_loop() {
  static const FuncEntry fe[] = {{0x08900000u, ring_callback}};
  static const ModuleDesc md = {"test", 0x08900000u, 0x08900000u, 0x08900010u, 0, 0, 0, 0, 0, 0, fe, 1, nullptr, 0};
  register_module(md);
  Env env;
  Machine& m = env.m;
  g_machine = &m;
  Cpu& c = env.c;
  Movie movie = make_movie(9, 14, 8, 10);
  g_movie = &movie;
  g_file_pos = 0x800;
  const u32 ring = 0x08c00000, ring_data = 0x08d00000, mpeg_data = 0x08e00000, mpeg_ptr = 0x08c01000, au_v = 0x08c04000, au_a = 0x08c04100,
            attr = 0x08c04200, kPackets = 8;
  CHECK(hle(c, "sceMpegRingbufferConstruct", ring, kPackets, ring_data, kPackets * 2048, 0x08900000, 0) == 0);
  CHECK(hle(c, "sceMpegCreate", mpeg_ptr, mpeg_data, 0x10000, ring, 512, 0, 0) == 0);
  const u32 h = rd(c, mpeg_ptr);
  const u32 vid = hle(c, "sceMpegRegistStream", h, 0, 0), aud = hle(c, "sceMpegRegistStream", h, 1, 0);
  hle(c, "sceMpegInitAu", h, 0x08c20000, au_v);
  hle(c, "sceMpegInitAu", h, 0x08c30000, au_a);
  int video_aus = 0, polls = 0;
  bool audio = false;
  for (; polls < 300 && !audio; ++polls) {
    const u32 avail = hle(c, "sceMpegRingbufferAvailableSize", ring);
    if (avail > 0) hle(c, "sceMpegRingbufferPut", ring, avail, avail);
    if (video_aus < 2 && hle(c, "sceMpegGetAvcAu", h, vid, au_v, attr) == 0) ++video_aus;
    if (video_aus == 2) audio = hle(c, "sceMpegGetAtracAu", h, aud, au_a, attr) == 0;
  }
  CHECK(video_aus == 2);
  CHECK(audio);
  if (audio) CHECK(std::memcmp(m.host_ptr(rd(c, au_a + 16), 560), movie.audio[0].data(), 560) == 0);
}

// The end of the movie as a game polls it: it keeps calling RingbufferPut (whose callback now returns 0 packets) and both GetAu calls.
// Before the end they say "not yet" (0x80610087), once the ring callback has run dry and the stream is drained they say "end" (0x80618001).
void test_end_of_stream() {
  static const FuncEntry fe[] = {{0x08900000u, ring_callback}};
  static const ModuleDesc md = {"test", 0x08900000u, 0x08900000u, 0x08900010u, 0, 0, 0, 0, 0, 0, fe, 1, nullptr, 0};
  register_module(md);
  Env env;
  Machine& m = env.m;
  g_machine = &m;
  Cpu& c = env.c;
  Movie movie = make_movie(4, 5, 6);
  g_movie = &movie;
  g_file_pos = 0x800;
  const u32 ring = 0x08c00000, ring_data = 0x08d00000, mpeg_data = 0x08e00000, mpeg_ptr = 0x08c01000, au_v = 0x08c04000, au_a = 0x08c04100,
            attr = 0x08c04200, kPackets = 6;
  CHECK(hle(c, "sceMpegRingbufferConstruct", ring, kPackets, ring_data, kPackets * 2048, 0x08900000, 0) == 0);
  CHECK(hle(c, "sceMpegCreate", mpeg_ptr, mpeg_data, 0x10000, ring, 512, 0, 0) == 0);
  const u32 h = rd(c, mpeg_ptr);
  const u32 vid = hle(c, "sceMpegRegistStream", h, 0, 0), aud = hle(c, "sceMpegRegistStream", h, 1, 0);
  hle(c, "sceMpegInitAu", h, 0x08c20000, au_v);
  hle(c, "sceMpegInitAu", h, 0x08c30000, au_a);
  size_t pictures = 0, audios = 0;
  u32 last_v = 0, last_a = 0;
  bool seen_not_yet = false, put_zero_after_eof = false;
  for (int frame = 0; frame < 400; ++frame) {
    const u32 avail = hle(c, "sceMpegRingbufferAvailableSize", ring);
    if (avail > 0) {
      const u32 n = hle(c, "sceMpegRingbufferPut", ring, std::min<u32>(avail, 2), avail);
      if (g_file_pos >= movie.file.size() && n == 0) put_zero_after_eof = true;
    }
    last_a = hle(c, "sceMpegGetAtracAu", h, aud, au_a, attr);
    if (last_a == 0) ++audios;
    last_v = hle(c, "sceMpegGetAvcAu", h, vid, au_v, attr);
    if (last_v == 0) ++pictures;
    if (last_v == 0x80610087 || last_a == 0x80610087) seen_not_yet = true;
    if (last_v == 0x80618001 && last_a == 0x80618001) break;
    CHECK(last_v == 0 || last_v == 0x80610087 || last_v == 0x80618001);
  }
  CHECK(seen_not_yet);
  CHECK(put_zero_after_eof);
  CHECK(last_v == 0x80618001 && last_a == 0x80618001);
  CHECK(pictures == movie.pcm.size() && audios == movie.audio.size());
  // and it stays the end
  CHECK(hle(c, "sceMpegGetAvcAu", h, vid, au_v, attr) == 0x80618001);
  CHECK(hle(c, "sceMpegGetAtracAu", h, aud, au_a, attr) == 0x80618001);
}

}  // namespace

int main() {
  test_convert();
  test_player();
  test_hle();
  test_ycbcr();
  test_poll_loop();
  test_end_of_stream();
  if (const char* real = std::getenv("TOE_MPEG")) test_real_hle(real);
  return finish();
}
