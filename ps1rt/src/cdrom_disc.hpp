// SPDX-License-Identifier: GPL-3.0-or-later
// Private to the CD-ROM controller: the disc image (.cue with .bin files, or a single .bin/.iso) addressed by absolute frame.
#pragma once
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "ps1rt/types.hpp"

namespace ps1rt {

constexpr u32 kSectorRaw = 2352;
constexpr u32 kLeadIn = 150;  // absolute frame of logical block 0 (00:02:00): the two-second pregap of the first track

class Disc {
public:
  struct Track {
    u8 number = 0;
    bool audio = false;
    bool mode2 = false;  // data track in Mode 2 (XA); false = Mode 1
    u32 start = 0;       // first absolute frame that belongs to the track (its INDEX 00 pregap included)
    u32 index1 = 0;      // INDEX 01: what the TOC and Play refer to
    u32 end = 0;         // one past the last absolute frame
  };
  // What subchannel Q says about a frame: track (0xAA = lead-out), index (0 = pregap) and the time inside the track.
  struct Q {
    u8 track = 1, index = 1;
    u32 rel = 0;
  };

  bool open(const std::string& path, std::string* error);
  bool opened() const { return !tracks_.empty(); }
  void close() { tracks_.clear(); segs_.clear(); files_.clear(); leadout_ = 0; }
  const std::vector<Track>& tracks() const { return tracks_; }
  u32 leadout() const { return leadout_; }

  // The full 2352-byte sector at absolute frame `abs`. Cooked images (2048/2336 bytes per sector) get a synthesized sync, header and
  // Mode 2 Form 1 subheader. Frames before the first track read as silence; false past the lead-out or when the file is short.
  bool read(u32 abs, u8* out);
  bool is_audio(u32 abs) const;
  Q subq(u32 abs) const;
  const Track* track_by_number(unsigned n) const { return n >= 1 && n <= tracks_.size() ? &tracks_[n - 1] : nullptr; }

private:
  enum class Kind : u8 { Audio, Raw, Cooked2048, Cooked2048M1, Cooked2336, Silence };
  struct Segment {
    u32 start = 0, end = 0;  // absolute frames [start, end)
    int file = -1;
    u64 offset = 0;  // byte offset in the file of the first frame
    Kind kind = Kind::Silence;
    u32 size = kSectorRaw;
    int track = 0;  // index into tracks_ (for is_audio of silence segments)
  };
  const Segment* find(u32 abs) const;
  bool load_cue(const std::string& path, std::string* error);
  bool load_single(const std::string& path, std::string* error);

  std::vector<Track> tracks_;
  std::vector<Segment> segs_;
  std::vector<std::unique_ptr<std::ifstream>> files_;
  u32 leadout_ = 0;
};

}  // namespace ps1rt
