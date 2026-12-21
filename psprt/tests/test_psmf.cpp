// SPDX-License-Identifier: GPL-3.0-or-later
// PSMF demultiplexer tests on synthetic movies (header, MPEG-2 program stream packs, video access units cut at AUD NAL units with sparse
// time stamps, ATRAC3plus frames spanning packets), corrupt input, and optionally real movies: TOE_PMF=<file.pmf | directory | a:b:c>
// demuxes and decodes them (H.264 through psprt::h264::Decoder), checks the frame count against the duration and writes pictures as PNG
// files to TOE_PMF_OUT (default /var/tmp) so that they can be looked at.
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <vector>

#include "psprt/h264.hpp"
#include "psprt/psmf.hpp"

using namespace psprt;

static int g_failures = 0;
#define CHECK(cond)                                                      \
  do {                                                                   \
    if (!(cond)) {                                                       \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
      ++g_failures;                                                      \
    }                                                                    \
  } while (0)

namespace {

void put32(std::vector<u8>& v, size_t at, u32 x) {
  v[at] = static_cast<u8>(x >> 24);
  v[at + 1] = static_cast<u8>(x >> 16);
  v[at + 2] = static_cast<u8>(x >> 8);
  v[at + 3] = static_cast<u8>(x);
}

void put_ts(std::vector<u8>& v, int marker, s64 ts) {
  v.push_back(static_cast<u8>((marker << 4) | (((ts >> 30) & 7) << 1) | 1));
  v.push_back(static_cast<u8>(ts >> 22));
  v.push_back(static_cast<u8>((((ts >> 15) & 0x7f) << 1) | 1));
  v.push_back(static_cast<u8>(ts >> 7));
  v.push_back(static_cast<u8>(((ts & 0x7f) << 1) | 1));
}

// A PES packet. `pts < 0`: none.
void pes(std::vector<u8>& out, int id, const std::vector<u8>& payload, s64 pts, s64 dts = -1, size_t extra_header = 0) {
  std::vector<u8> hdr;
  int flags = 0;
  if (pts >= 0) flags |= 0x80;
  if (pts >= 0 && dts >= 0) flags |= 0xC0;
  std::vector<u8> ts;
  if (pts >= 0) put_ts(ts, dts >= 0 ? 3 : 2, pts);
  if (pts >= 0 && dts >= 0) put_ts(ts, 1, dts);
  for (size_t i = 0; i < extra_header; ++i) ts.push_back(0xFF);
  size_t len = 3 + ts.size() + payload.size();
  out.insert(out.end(), {0, 0, 1, static_cast<u8>(id), static_cast<u8>(len >> 8), static_cast<u8>(len), 0x80, static_cast<u8>(flags),
                         static_cast<u8>(ts.size())});
  out.insert(out.end(), ts.begin(), ts.end());
  out.insert(out.end(), payload.begin(), payload.end());
}

void pack_header(std::vector<u8>& out, int stuffing = 0) {
  const u8 h[] = {0, 0, 1, 0xBA, 0x44, 0x00, 0x14, 0x14, 0x25, 0xB9, 0x01, 0x86, 0xA3, static_cast<u8>(0xF8 | stuffing)};
  out.insert(out.end(), h, h + 14);
  for (int i = 0; i < stuffing; ++i) out.push_back(0xFF);
}

struct VideoAu {
  std::vector<u8> data;
  bool stamped = false;
  s64 pts = 0, dts = 0;
};

struct AudioFrame {
  std::vector<u8> payload;  // without the 8 byte header
  int params = 0;
};

struct Movie {
  std::vector<u8> file;
  std::vector<VideoAu> video;
  std::vector<AudioFrame> audio;
  s64 start_pts = 0, end_pts = 0;
  s64 frame_dur = 3003;
  std::vector<s64> audio_pts;  // expected time stamp of each audio frame
};

Movie build_movie(unsigned seed, int nvideo, int naudio, bool big_pts = false) {
  std::mt19937 rng(seed);
  Movie m;
  m.frame_dur = 3003;
  const s64 base = big_pts ? (s64(1) << 32) + 5000 : 90000;
  // access units: AUD + a slice NAL with arbitrary bytes that never contain a start code
  for (int i = 0; i < nvideo; ++i) {
    VideoAu au;
    au.data = {0, 0, 0, 1, 0x09, 0x10};
    if (i % 7 == 0) au.data.insert(au.data.end(), {0, 0, 0, 1, 0x67, 0x4d, 0x40, 0x15, 0, 0, 0, 1, 0x68, 0xee, 0x3c, 0x80});
    au.data.insert(au.data.end(), {0, 0, 0, 1, static_cast<u8>(i % 7 == 0 ? 0x65 : 0x41)});
    size_t n = 10 + rng() % (i % 5 == 0 ? 6000 : 700);
    for (size_t k = 0; k < n; ++k) au.data.push_back(static_cast<u8>(2 + rng() % 250));
    m.video.push_back(std::move(au));
  }
  std::vector<u8> es;
  std::vector<size_t> au_start;
  for (const VideoAu& au : m.video) {
    au_start.push_back(es.size());
    es.insert(es.end(), au.data.begin(), au.data.end());
  }
  // cut the elementary stream into PES packets; a packet carries a time stamp when an access unit marked as stamped starts in it
  std::vector<std::vector<u8>> vpes;
  size_t pos = 0;
  size_t next_au = 0;
  int stamp_every = 4;
  while (pos < es.size()) {
    size_t n = std::min<size_t>(es.size() - pos, 900 + rng() % 1100);
    // an access unit starts where its start code prefix 00 00 01 begins, one byte after the zero_byte of the 4 byte form
    while (next_au < au_start.size() && au_start[next_au] + 1 < pos) ++next_au;
    // sometimes end the packet right after the zero_byte: the next packet then begins with 00 00 01
    if (next_au < au_start.size() && rng() % 4 == 0 && au_start[next_au] + 1 > pos + 1 && au_start[next_au] + 1 < pos + 2000) n = au_start[next_au] + 1 - pos;
    s64 pts = -1, dts = -1;
    if (next_au < au_start.size() && au_start[next_au] + 1 >= pos && au_start[next_au] + 1 < pos + n) {
      VideoAu& au = m.video[next_au];
      au.dts = base - 3003 + s64(next_au) * 3003;
      au.pts = au.dts + 3003;
      if (next_au % stamp_every == 0) {
        au.stamped = true;
        pts = au.pts;
        dts = au.dts;
      }
    }
    std::vector<u8> chunk(es.begin() + pos, es.begin() + pos + n);
    std::vector<u8> p;
    pes(p, 0xE0, chunk, pts, dts);
    vpes.push_back(std::move(p));
    pos += n;
  }
  for (size_t i = 0; i < m.video.size(); ++i) {
    m.video[i].dts = base - 3003 + s64(i) * 3003;
    m.video[i].pts = m.video[i].dts + 3003;
  }
  // audio: frames of 3 sizes, 44.1 kHz stereo; packets carry the 4 byte private header with the first access unit pointer
  std::vector<u8> astream;
  std::vector<size_t> a_start;
  const int kParams[3] = {0x2800 | 0x45, 0x2800 | 0x31, 0x2800 | 0x5a};  // (params & 0x3ff) * 8 + 8 bytes of frame
  for (int i = 0; i < naudio; ++i) {
    AudioFrame f;
    f.params = kParams[rng() % 3];
    size_t fs = size_t(f.params & 0x3ff) * 8 + 8;
    for (size_t k = 0; k < fs; ++k) f.payload.push_back(static_cast<u8>(rng()));
    a_start.push_back(astream.size());
    astream.insert(astream.end(), {0x0F, 0xD0, static_cast<u8>(f.params >> 8), static_cast<u8>(f.params), 0, 0, 0, 0});
    astream.insert(astream.end(), f.payload.begin(), f.payload.end());
    m.audio.push_back(std::move(f));
  }
  std::vector<std::vector<u8>> apes;
  pos = 0;
  size_t next_a = 0;
  const s64 a_base = base - 4000;
  const s64 a_dur_num = 2048 * 90000;
  std::vector<s64> frame_pts(naudio);
  s64 cur_base = 0, cur_k = 0;
  bool have = false;
  std::vector<std::pair<size_t, s64>> marks;  // first AU of each packet and its time stamp
  while (pos < astream.size()) {
    size_t n = std::min<size_t>(astream.size() - pos, 1700 + rng() % 200);
    while (next_a < a_start.size() && a_start[next_a] < pos) ++next_a;
    std::vector<u8> payload = {0x00, 0x00, 0x00, 0x00};
    s64 pts = -1;
    if (next_a < a_start.size() && a_start[next_a] < pos + n) {
      size_t ptr = a_start[next_a] - pos;
      payload[2] = static_cast<u8>(ptr >> 8);
      payload[3] = static_cast<u8>(ptr);
      pts = a_base + s64(next_a) * 4180 + (rng() % 3);  // the stream's own stamps are not exactly on the frame grid
      marks.push_back({next_a, pts});
    }
    payload.insert(payload.end(), astream.begin() + pos, astream.begin() + pos + n);
    std::vector<u8> p;
    pes(p, 0xBD, payload, pts, -1, rng() % 2 ? 3 : 0);
    apes.push_back(std::move(p));
    pos += n;
  }
  for (int i = 0; i < naudio; ++i) {
    for (auto& mk : marks)
      if (mk.first == size_t(i)) {
        cur_base = mk.second;
        cur_k = 0;
        have = true;
      }
    if (!have) cur_base = 0;
    frame_pts[i] = cur_base + (cur_k * a_dur_num) / 44100;
    ++cur_k;
  }
  m.audio_pts = frame_pts;

  // the program stream: 2048 byte packs, video and audio interleaved
  std::vector<u8> ps;
  size_t vi = 0, ai = 0;
  bool first = true;
  int pack_no = 0;
  while (vi < vpes.size() || ai < apes.size()) {
    std::vector<u8> pk;
    pack_header(pk, pack_no % 3 == 0 ? 0 : 1);
    if (first) {
      const u8 sys[] = {0, 0, 1, 0xBB, 0, 12, 0x80, 0xc3, 0x51, 0x40, 0xf0, 0x7f, 0xb9, 0xe1, 0xef, 0xbd, 0xe0, 0x04};
      pk.insert(pk.end(), sys, sys + 18);
      // private stream 2 with navigation data, as in the real files
      pk.insert(pk.end(), {0, 0, 1, 0xBF, 0, 20});
      for (int i = 0; i < 20; ++i) pk.push_back(static_cast<u8>(i));
      first = false;
    }
    bool want_audio = ai < apes.size() && (vi >= vpes.size() || pack_no % 3 == 1);
    const std::vector<u8>& src = want_audio ? apes[ai] : vpes[vi];
    if (pk.size() + src.size() <= 2048) {
      pk.insert(pk.end(), src.begin(), src.end());
      (want_audio ? ai : vi)++;
    }
    // padding packet up to 2048 bytes
    size_t room = 2048 - pk.size();
    if (room >= 6) {
      pk.insert(pk.end(), {0, 0, 1, 0xBE, static_cast<u8>((room - 6) >> 8), static_cast<u8>(room - 6)});
      pk.resize(2048, 0xFF);
    } else {
      pk.resize(2048, 0xFF);  // cannot happen with these sizes, kept for safety
    }
    ps.insert(ps.end(), pk.begin(), pk.end());
    ++pack_no;
  }
  ps.insert(ps.end(), {0, 0, 1, 0xB9});

  m.start_pts = base;
  m.end_pts = base + s64(nvideo) * 3003;
  std::vector<u8>& f = m.file;
  f.assign(0x800, 0);
  std::memcpy(f.data(), "PSMF0012", 8);
  put32(f, 8, 0x800);
  put32(f, 12, static_cast<u32>(ps.size()));
  put32(f, 0x50, 0x4e);
  put32(f, 0x56, static_cast<u32>(m.start_pts));
  put32(f, 0x5c, static_cast<u32>(m.end_pts));
  f[0x80] = 0;
  f[0x81] = 2;
  const u8 v[] = {0xE0, 0x00, 0x21, 0xEF, 0, 0, 0, 0, 0, 0, 0, 0, 30, 17, 0, 0};
  const u8 a[] = {0xBD, 0x00, 0x20, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2};
  std::memcpy(&f[0x82], v, 16);
  std::memcpy(&f[0x92], a, 16);
  f.insert(f.end(), ps.begin(), ps.end());
  return m;
}

bool same(const std::vector<u8>& a, const std::vector<u8>& b) { return a == b; }

void test_synthetic() {
  for (unsigned seed = 1; seed <= 6; ++seed) {
    Movie m = build_movie(seed, 30 + 20 * seed, 40 + 15 * seed, seed == 5);
    Psmf p;
    CHECK(p.open(m.file.data(), m.file.size()));
    CHECK(p.version() == "0012");
    CHECK(p.stream_offset() == 0x800);
    CHECK(p.stream_size() == m.file.size() - 0x800);
    CHECK(p.start_pts() == (m.start_pts & 0xffffffffLL));
    CHECK(p.end_pts() == (m.end_pts & 0xffffffffLL));
    CHECK(p.streams().size() == 2);
    CHECK(p.video_stream() && p.video_stream()->kind == Psmf::kVideoAvc && p.video_stream()->stream_id == 0xE0);
    CHECK(p.audio_stream() && p.audio_stream()->kind == Psmf::kAudioAtrac3plus && p.audio_stream()->channels == 2);
    CHECK(p.width() == 480 && p.height() == 272);
    CHECK(p.frame_duration() == 3003);

    for (int pass = 0; pass < 2; ++pass) {  // the second pass after rewind(), audio before video
      Psmf::AccessUnit au;
      Psmf::AudioUnit a;
      auto check_audio = [&] {
        size_t n = 0;
        while (p.next_audio(a)) {
          if (n >= m.audio.size()) break;
          CHECK(same(a.data, m.audio[n].payload));
          CHECK(a.sample_rate == 44100 && a.channels == 2);
          if (a.pts != m.audio_pts[n]) {
            std::printf("  audio %zu: pts %lld expected %lld\n", n, (long long)a.pts, (long long)m.audio_pts[n]);
            CHECK(a.pts == m.audio_pts[n]);
            break;
          }
          ++n;
        }
        CHECK(n == m.audio.size());
        CHECK(!p.next_audio(a));
      };
      auto check_video = [&] {
        size_t n = 0;
        while (p.next_video(au)) {
          if (n >= m.video.size()) break;
          const VideoAu& e = m.video[n];
          CHECK(same(au.data, e.data));
          if (e.stamped) {
            CHECK(au.has_timestamp);
            CHECK(au.pts == e.pts && au.dts == e.dts);
          } else {
            CHECK(!au.has_timestamp);
            CHECK(au.dts == e.dts && au.pts == e.pts);  // extrapolated with the frame duration
          }
          ++n;
        }
        CHECK(n == m.video.size());
        CHECK(!p.next_video(au));
      };
      if (pass == 0) {
        check_video();
        check_audio();
      } else {
        p.rewind();
        check_audio();
        check_video();
      }
      p.rewind();
    }
    // interleaved reading keeps the two positions independent
    Psmf::AccessUnit au;
    Psmf::AudioUnit a;
    size_t nv = 0, na = 0;
    while (true) {
      bool v = p.next_video(au);
      bool au_ok = p.next_audio(a);
      nv += v;
      na += au_ok;
      if (!v && !au_ok) break;
    }
    CHECK(nv == m.video.size() && na == m.audio.size());
  }
}

void test_header_and_garbage() {
  Psmf p;
  CHECK(!p.open(nullptr, 0));
  u8 tiny[16] = {};
  CHECK(!p.open(tiny, sizeof(tiny)));
  std::vector<u8> notpsmf(0x1000, 0x55);
  CHECK(!p.open(notpsmf.data(), notpsmf.size()));
  Psmf::AccessUnit au;
  Psmf::AudioUnit a;
  CHECK(!p.next_video(au) && !p.next_audio(a));  // never opened

  Movie m = build_movie(9, 60, 80);
  std::mt19937 rng(7);
  for (int iter = 0; iter < 300; ++iter) {
    std::vector<u8> f = m.file;
    switch (iter % 4) {
      case 0:
        f.resize(0x84 + rng() % (f.size() - 0x84));
        break;
      case 1:
        for (int k = 1 + rng() % 30; k > 0; --k) f[0x800 + rng() % (f.size() - 0x800)] = static_cast<u8>(rng());
        break;
      case 2:
        for (int k = 1 + rng() % 10; k > 0; --k) f[rng() % 0x100] = static_cast<u8>(rng());
        break;
      default: {
        size_t at = 0x800 + rng() % (f.size() - 0x800), n = rng() % 5000;
        f.erase(f.begin() + at, f.begin() + std::min(f.size(), at + n));
        break;
      }
    }
    Psmf q;
    if (!q.open(f.data(), f.size())) continue;
    size_t n = 0;
    while (q.next_video(au) && n < 100000) ++n;
    n = 0;
    while (q.next_audio(a) && n < 100000) ++n;
    q.rewind();
    q.next_video(au);
  }
  // a truncated last packet still yields the bytes it has
  {
    std::vector<u8> f = m.file;
    f.resize(f.size() - 700);
    Psmf q;
    CHECK(q.open(f.data(), f.size()));
    size_t n = 0;
    while (q.next_video(au)) ++n;
    CHECK(n > 10);
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Real movies
// ---------------------------------------------------------------------------------------------------------------------------------
u32 crc32(const u8* p, size_t n, u32 crc = 0) {
  static u32 table[256];
  static bool init = false;
  if (!init) {
    for (u32 i = 0; i < 256; ++i) {
      u32 c = i;
      for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
      table[i] = c;
    }
    init = true;
  }
  crc = ~crc;
  for (size_t i = 0; i < n; ++i) crc = table[(crc ^ p[i]) & 255] ^ (crc >> 8);
  return ~crc;
}

// PNG without compression (stored deflate blocks): enough to look at a picture
bool write_png(const std::string& path, const u8* rgba, int w, int h) {
  std::vector<u8> raw;
  for (int y = 0; y < h; ++y) {
    raw.push_back(0);
    for (int x = 0; x < w; ++x) raw.insert(raw.end(), rgba + (size_t(y) * w + x) * 4, rgba + (size_t(y) * w + x) * 4 + 3);
  }
  std::vector<u8> z = {0x78, 0x01};
  u32 a = 1, b = 0;
  for (u8 c : raw) {
    a = (a + c) % 65521;
    b = (b + a) % 65521;
  }
  for (size_t pos = 0; pos < raw.size();) {
    size_t n = std::min<size_t>(65535, raw.size() - pos);
    z.push_back(pos + n == raw.size() ? 1 : 0);
    z.push_back(static_cast<u8>(n));
    z.push_back(static_cast<u8>(n >> 8));
    z.push_back(static_cast<u8>(~n));
    z.push_back(static_cast<u8>((~n) >> 8));
    z.insert(z.end(), raw.begin() + pos, raw.begin() + pos + n);
    pos += n;
  }
  u32 ad = (b << 16) | a;
  for (int i = 3; i >= 0; --i) z.push_back(static_cast<u8>(ad >> (8 * i)));
  std::vector<u8> out = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
  auto chunk = [&](const char* type, const std::vector<u8>& d) {
    for (int i = 3; i >= 0; --i) out.push_back(static_cast<u8>(d.size() >> (8 * i)));
    size_t at = out.size();
    out.insert(out.end(), type, type + 4);
    out.insert(out.end(), d.begin(), d.end());
    u32 c = crc32(out.data() + at, out.size() - at);
    for (int i = 3; i >= 0; --i) out.push_back(static_cast<u8>(c >> (8 * i)));
  };
  std::vector<u8> ihdr = {static_cast<u8>(w >> 24), static_cast<u8>(w >> 16), static_cast<u8>(w >> 8), static_cast<u8>(w),
                          static_cast<u8>(h >> 24), static_cast<u8>(h >> 16), static_cast<u8>(h >> 8), static_cast<u8>(h), 8, 2, 0, 0, 0};
  chunk("IHDR", ihdr);
  chunk("IDAT", z);
  chunk("IEND", {});
  std::ofstream f(path, std::ios::binary);
  f.write(reinterpret_cast<const char*>(out.data()), std::streamsize(out.size()));
  return bool(f);
}

std::vector<std::string> movie_list(const char* spec) {
  std::vector<std::string> out;
  std::string s = spec;
  size_t pos = 0;
  while (pos <= s.size()) {
    size_t e = s.find(':', pos);
    if (e == std::string::npos) e = s.size();
    std::string item = s.substr(pos, e - pos);
    pos = e + 1;
    if (item.empty()) continue;
    std::error_code ec;
    if (std::filesystem::is_directory(item, ec)) {
      std::vector<std::string> names;
      for (const auto& ent : std::filesystem::directory_iterator(item, ec)) {
        std::string n = ent.path().filename().string();
        std::string low = n;
        for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (low.size() > 4 && low.substr(low.size() - 4) == ".pmf") names.push_back(item + "/" + n);
      }
      std::sort(names.begin(), names.end());
      out.insert(out.end(), names.begin(), names.end());
    } else {
      out.push_back(item);
    }
  }
  return out;
}

void test_real_movies() {
  const char* spec = std::getenv("TOE_PMF");
  if (!spec) return;
  const char* outdir = std::getenv("TOE_PMF_OUT");
  std::string out = outdir ? outdir : "/var/tmp";
  int movies = 0;
  for (const std::string& path : movie_list(spec)) {
    std::ifstream in(path, std::ios::binary);
    std::vector<u8> d((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    Psmf p;
    if (!p.open(d.data(), d.size())) {
      std::printf("%s: not a PSMF file\n", path.c_str());
      CHECK(false);
      continue;
    }
    h264::Decoder dec;
    Psmf::AccessUnit au;
    size_t aus = 0, frames = 0, with_ts = 0;
    s64 last_pts = -1;
    int nonmono = 0;
    h264::Frame f;
    std::vector<h264::Frame> samples;
    double decode_sec = 0;
    std::vector<u8> rgba;
    auto handle = [&](const h264::Frame& fr) {
      if (fr.pts < last_pts) ++nonmono;  // equal values happen where the stream's own stamps jump (e.g. 03 / op)
      last_pts = fr.pts;
      ++frames;
      if (frames == 1 || frames == 150 || frames == 400 || frames == 800) samples.push_back(fr);
    };
    while (p.next_video(au)) {
      ++aus;
      with_ts += au.has_timestamp;
      auto t0 = std::chrono::steady_clock::now();
      dec.decode(au.data.data(), au.data.size(), au.pts);
      decode_sec += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      while (dec.next_frame(f)) handle(f);
    }
    dec.flush();
    while (dec.next_frame(f)) handle(f);
    // audio: frames, spacing
    Psmf::AudioUnit a;
    size_t na = 0;
    s64 apts_last = -1;
    int a_nonmono = 0;
    while (p.next_audio(a)) {
      ++na;
      if (a.pts < apts_last) ++a_nonmono;
      apts_last = a.pts;
    }
    double seconds = double(p.duration_pts()) / 90000.0;
    double expect_frames = double(p.duration_pts()) / double(p.frame_duration());
    std::printf("%s: %dx%d %.2f s, %zu access units (%zu with time stamp), %zu frames (header duration allows %.1f), %zu errors, %.1f ms/frame (%.0f fps), %zu audio frames (%.2f s)\n",
                path.c_str(), dec.width(), dec.height(), seconds, aus, with_ts, frames, expect_frames, dec.errors(), 1000.0 * decode_sec / std::max<size_t>(frames, 1),
                double(frames) / std::max(decode_sec, 1e-9), na, double(na) * 2048 / 44100);
    CHECK(dec.errors() == 0);
    CHECK(frames == aus);
    CHECK(std::fabs(double(frames) - expect_frames) <= 1.5);
    CHECK(nonmono == 0);
    CHECK(a_nonmono == 0);
    CHECK(dec.width() == p.width() && dec.height() == p.height());
    if (p.audio_stream()) CHECK(std::fabs(double(na) * 2048 / 44100 - seconds) < 1.0);
    std::string base = path.substr(path.find_last_of('/') + 1);
    for (size_t i = 0; i < samples.size(); ++i) {
      const h264::Frame& fr = samples[i];
      rgba.resize(size_t(fr.w) * fr.h * 4);
      h264::yuv420_to_rgba(fr, rgba.data(), size_t(fr.w) * 4);
      std::string name = out + "/toe_" + base + "_" + std::to_string(i) + ".png";
      CHECK(write_png(name, rgba.data(), fr.w, fr.h));
      std::printf("  wrote %s (pts %lld)\n", name.c_str(), (long long)fr.pts);
    }
    ++movies;
  }
  std::printf("decoded %d real movie(s)\n", movies);
}

}  // namespace

int main() {
  test_synthetic();
  test_header_and_garbage();
  test_real_movies();
  if (g_failures) {
    std::printf("%d check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("psmf: all tests passed\n");
  return 0;
}
