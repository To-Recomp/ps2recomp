// SPDX-License-Identifier: GPL-3.0-or-later
#include "cdrom_disc.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <sstream>

namespace ps1rt {
namespace {

u8 bcd(u32 v) { return static_cast<u8>(((v / 10) << 4) | (v % 10)); }

std::string upper(std::string s) {
  for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  return s;
}

// Splits a cue line into tokens; a double-quoted token may hold spaces.
std::vector<std::string> tokens(const std::string& line) {
  std::vector<std::string> out;
  size_t i = 0;
  while (i < line.size()) {
    while (i < line.size() && std::isspace(static_cast<unsigned char>(line[i]))) ++i;
    if (i >= line.size()) break;
    std::string t;
    if (line[i] == '"') {
      ++i;
      while (i < line.size() && line[i] != '"') t += line[i++];
      ++i;
    } else {
      while (i < line.size() && !std::isspace(static_cast<unsigned char>(line[i]))) t += line[i++];
    }
    out.push_back(t);
  }
  return out;
}

bool parse_msf(const std::string& s, u32& frames) {
  unsigned m = 0, sec = 0, f = 0;
  if (std::sscanf(s.c_str(), "%u:%u:%u", &m, &sec, &f) != 3) return false;
  frames = (m * 60 + sec) * 75 + f;
  return true;
}

std::string dir_of(const std::string& path) {
  const size_t p = path.find_last_of("/\\");
  return p == std::string::npos ? std::string() : path.substr(0, p + 1);
}

void put_msf(u8* p, u32 abs) {
  const u32 s = abs / 75;
  p[0] = bcd(s / 60);
  p[1] = bcd(s % 60);
  p[2] = bcd(abs % 75);
}

void synth_header(u8* out, u32 abs, u8 mode) {
  out[0] = 0;
  std::memset(out + 1, 0xff, 10);
  out[11] = 0;
  put_msf(out + 12, abs);
  out[15] = mode;
}

struct CueTrack {
  unsigned number = 0;
  std::string mode;
  u32 pregap = 0, i0 = 0, i1 = 0;
  bool has_i0 = false, has_i1 = false;
};
struct CueFile {
  std::string name;
  std::vector<CueTrack> tracks;
};

}  // namespace

bool Disc::open(const std::string& path, std::string* error) {
  tracks_.clear();
  segs_.clear();
  files_.clear();
  leadout_ = 0;
  const std::string ext = upper(path.size() >= 4 ? path.substr(path.size() - 4) : path);
  const bool ok = ext == ".CUE" ? load_cue(path, error) : load_single(path, error);
  if (!ok) {
    tracks_.clear();
    segs_.clear();
    files_.clear();
  }
  return ok;
}

bool Disc::load_single(const std::string& path, std::string* error) {
  auto f = std::make_unique<std::ifstream>(path, std::ios::binary);
  if (!*f) {
    if (error) *error = "cannot open " + path;
    return false;
  }
  f->seekg(0, std::ios::end);
  const u64 bytes = static_cast<u64>(f->tellg());
  const std::string ext = upper(path.size() >= 4 ? path.substr(path.size() - 4) : path);
  const bool iso_name = ext == ".ISO";
  u32 size = 0;
  if (iso_name && bytes % 2048 == 0) size = 2048;
  else if (bytes % kSectorRaw == 0) size = kSectorRaw;
  else if (bytes % 2048 == 0) size = 2048;
  if (size == 0 || bytes == 0) {
    if (error) *error = path + ": size is neither a multiple of 2352 nor 2048";
    return false;
  }
  Segment s;
  s.start = kLeadIn;
  s.end = kLeadIn + static_cast<u32>(bytes / size);
  s.file = 0;
  s.size = size;
  s.kind = size == 2048 ? Kind::Cooked2048 : Kind::Raw;
  s.track = 0;
  segs_.push_back(s);
  files_.push_back(std::move(f));
  Track t;
  t.number = 1;
  t.start = 0;
  t.index1 = kLeadIn;
  t.end = s.end;
  if (size == 2048) {
    t.mode2 = true;
  } else {
    u8 raw[kSectorRaw];
    files_[0]->seekg(0);
    files_[0]->read(reinterpret_cast<char*>(raw), kSectorRaw);
    t.mode2 = files_[0]->gcount() == kSectorRaw && raw[15] == 2;
  }
  tracks_.push_back(t);
  leadout_ = s.end;
  return true;
}

bool Disc::load_cue(const std::string& path, std::string* error) {
  std::ifstream cue(path);
  if (!cue) {
    if (error) *error = "cannot open " + path;
    return false;
  }
  std::vector<CueFile> cf;
  std::string line;
  while (std::getline(cue, line)) {
    auto tk = tokens(line);
    if (tk.empty()) continue;
    const std::string cmd = upper(tk[0]);
    if (cmd == "FILE" && tk.size() >= 2) {
      cf.push_back({tk[1], {}});
    } else if (cmd == "TRACK" && tk.size() >= 3 && !cf.empty()) {
      CueTrack t;
      t.number = static_cast<unsigned>(std::strtoul(tk[1].c_str(), nullptr, 10));
      t.mode = upper(tk[2]);
      cf.back().tracks.push_back(t);
    } else if ((cmd == "INDEX" || cmd == "PREGAP") && !cf.empty() && !cf.back().tracks.empty()) {
      CueTrack& t = cf.back().tracks.back();
      u32 fr = 0;
      if (cmd == "PREGAP") {
        if (tk.size() >= 2 && parse_msf(tk[1], fr)) t.pregap = fr;
      } else if (tk.size() >= 3 && parse_msf(tk[2], fr)) {
        if (tk[1] == "0" || tk[1] == "00") { t.i0 = fr; t.has_i0 = true; }
        else if (tk[1] == "1" || tk[1] == "01") { t.i1 = fr; t.has_i1 = true; }
      }
    }
  }
  const std::string base = dir_of(path);
  u32 cursor = kLeadIn;
  bool first_file = true;
  for (const CueFile& file : cf) {
    if (file.tracks.empty()) continue;
    std::string name = file.name;
    std::replace(name.begin(), name.end(), '\\', '/');
    auto f = std::make_unique<std::ifstream>(name.find('/') == 0 ? name : base + name, std::ios::binary);
    if (!*f) {
      if (error) *error = "cannot open track file " + base + name;
      return false;
    }
    f->seekg(0, std::ios::end);
    const u64 bytes = static_cast<u64>(f->tellg());
    const int fidx = static_cast<int>(files_.size());
    files_.push_back(std::move(f));

    const CueTrack& t0 = file.tracks.front();
    // Where frame 0 of this file lands on the disc. The first track's INDEX 01 must be at 00:02:00; a later file continues after the
    // previous one, preceded by the silent PREGAP the cue declares (those frames are not in any file).
    u32 file_abs;
    if (first_file) {
      file_abs = t0.i1 <= kLeadIn ? kLeadIn - t0.i1 : 0;
    } else {
      if (t0.pregap) {
        Segment sil;
        sil.start = cursor;
        sil.end = cursor + t0.pregap;
        sil.kind = Kind::Silence;
        sil.track = static_cast<int>(tracks_.size());
        segs_.push_back(sil);
        cursor += t0.pregap;
      }
      file_abs = cursor;
    }
    const u32 pregap_start = first_file ? 0 : cursor - t0.pregap;
    first_file = false;

    u32 file_end_abs = file_abs;
    for (size_t j = 0; j < file.tracks.size(); ++j) {
      const CueTrack& ct = file.tracks[j];
      Segment seg;
      seg.file = fidx;
      seg.track = static_cast<int>(tracks_.size());
      Track tr;
      tr.number = static_cast<u8>(ct.number ? ct.number : tracks_.size() + 1);
      if (ct.mode == "AUDIO") {
        seg.kind = Kind::Audio;
        seg.size = kSectorRaw;
        tr.audio = true;
      } else if (ct.mode == "MODE1/2352") {
        seg.kind = Kind::Raw;
        seg.size = kSectorRaw;
      } else if (ct.mode == "MODE2/2352") {
        seg.kind = Kind::Raw;
        seg.size = kSectorRaw;
        tr.mode2 = true;
      } else if (ct.mode == "MODE1/2048") {
        seg.kind = Kind::Cooked2048M1;
        seg.size = 2048;
      } else if (ct.mode == "MODE2/2048") {
        seg.kind = Kind::Cooked2048;
        seg.size = 2048;
        tr.mode2 = true;
      } else if (ct.mode == "MODE2/2336") {
        seg.kind = Kind::Cooked2336;
        seg.size = 2336;
        tr.mode2 = true;
      } else {
        if (error) *error = "unsupported track mode " + ct.mode;
        return false;
      }
      const u32 start_frame = j == 0 ? 0 : (ct.has_i0 ? ct.i0 : ct.i1);
      seg.start = file_abs + start_frame;
      seg.offset = static_cast<u64>(start_frame) * seg.size;
      if (seg.offset > bytes) {
        if (error) *error = "track file is shorter than the cue sheet says";
        return false;
      }
      seg.end = seg.start + static_cast<u32>((bytes - seg.offset) / seg.size);
      tr.index1 = file_abs + ct.i1;
      tr.start = j == 0 ? (pregap_start ? pregap_start : seg.start) : (ct.has_i0 ? file_abs + ct.i0 : tr.index1);
      if (!tracks_.empty() && j > 0) segs_.back().end = std::min(segs_.back().end, seg.start);
      file_end_abs = std::max(file_end_abs, seg.end);
      segs_.push_back(seg);
      tracks_.push_back(tr);
    }
    cursor = file_end_abs;
  }
  if (tracks_.empty()) {
    if (error) *error = path + ": no tracks in cue sheet";
    return false;
  }
  tracks_.front().start = 0;
  for (size_t i = 0; i < tracks_.size(); ++i) tracks_[i].end = i + 1 < tracks_.size() ? tracks_[i + 1].start : cursor;
  leadout_ = cursor;
  std::sort(segs_.begin(), segs_.end(), [](const Segment& a, const Segment& b) { return a.start < b.start; });
  return true;
}

const Disc::Segment* Disc::find(u32 abs) const {
  // A handful of segments: a linear scan beats anything cleverer.
  for (const Segment& s : segs_)
    if (abs >= s.start && abs < s.end) return &s;
  return nullptr;
}

bool Disc::is_audio(u32 abs) const {
  const Segment* s = find(abs);
  if (s) return s->kind == Kind::Audio || (s->kind == Kind::Silence && tracks_[static_cast<size_t>(s->track)].audio);
  return false;
}

bool Disc::read(u32 abs, u8* out) {
  if (abs >= leadout_) return false;
  const Segment* s = find(abs);
  if (!s) {
    std::memset(out, 0, kSectorRaw);
    return true;
  }
  if (s->kind == Kind::Silence) {
    std::memset(out, 0, kSectorRaw);
    return true;
  }
  std::ifstream& f = *files_[static_cast<size_t>(s->file)];
  f.clear();
  f.seekg(static_cast<std::streamoff>(s->offset + static_cast<u64>(abs - s->start) * s->size));
  switch (s->kind) {
    case Kind::Audio:
    case Kind::Raw:
      f.read(reinterpret_cast<char*>(out), kSectorRaw);
      return f.gcount() == static_cast<std::streamsize>(kSectorRaw);
    case Kind::Cooked2048:
    case Kind::Cooked2048M1: {
      const bool m1 = s->kind == Kind::Cooked2048M1;
      std::memset(out, 0, kSectorRaw);
      synth_header(out, abs, m1 ? 1 : 2);
      if (!m1) {
        out[18] = out[22] = 0x08;  // submode: data, Form 1
      }
      const u32 at = m1 ? 16 : 24;
      f.read(reinterpret_cast<char*>(out + at), 2048);
      return f.gcount() == 2048;
    }
    case Kind::Cooked2336:
      std::memset(out, 0, kSectorRaw);
      synth_header(out, abs, 2);
      f.read(reinterpret_cast<char*>(out + 16), 2336);
      return f.gcount() == 2336;
    default:
      return false;
  }
}

Disc::Q Disc::subq(u32 abs) const {
  Q q;
  if (abs >= leadout_) {
    q.track = 0xaa;
    q.index = 1;
    q.rel = abs - leadout_;
    return q;
  }
  size_t t = 0;
  for (size_t i = 0; i < tracks_.size(); ++i)
    if (abs >= tracks_[i].start) t = i;
  const Track& tr = tracks_[t];
  q.track = tr.number;
  if (abs >= tr.index1) {
    q.index = 1;
    q.rel = abs - tr.index1;
  } else {
    q.index = 0;
    q.rel = tr.index1 - abs - 1;  // the pregap counts down to 00:00:00 on its last frame
  }
  return q;
}

}  // namespace ps1rt
