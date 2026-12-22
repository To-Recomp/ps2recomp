// SPDX-License-Identifier: GPL-3.0-or-later
// Capture files for replay checks: what the VU1 microprograms of a run were started with and produced, and the stream of GS register
// writes and image data with a snapshot of the GS before it. They exist to compare two implementations of the same unit on the same
// input (the interpreter and a translator, the software rasterizer and a host backend) by hash, quickly and without the game: a replay
// is the unit alone. The files contain what the program computed (microcode, geometry, textures): keep them out of any repository.
//
// A run captures by environment variable: PS2RT_CAPTURE_VU1=FILE[:SKIP[:COUNT]] writes COUNT microprogram runs after the first SKIP,
// PS2RT_CAPTURE_GS=FILE[:SKIP[:COUNT]] writes COUNT ops of the GS stream after the first SKIP (the snapshot is taken at the start of the
// batch that reaches SKIP). The `ps2-replay` tool reads them.
#pragma once

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "ps2rt/cpu.hpp"
#include "ps2rt/gs.hpp"

namespace ps2rt {
namespace replay {

// FNV-1a, 64 bit: the hash every check here uses.
inline std::uint64_t fnv(std::uint64_t h, const void* p, std::size_t n) {
  const std::uint8_t* b = static_cast<const std::uint8_t*>(p);
  for (std::size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ull;
  return h;
}
constexpr std::uint64_t kFnvBasis = 14695981039346656037ull;

// The state of a VU1 that survives from one microprogram run to the next (the pipelines are empty when a run ends).
struct Vu1Regs {
  Reg128 vf[32];
  std::uint16_t vi[16];
  float acc[4];
  float q, p, i;
  std::uint32_t r, status, mac, clip, tpc, top, itop, pad[2];
};
static_assert(sizeof(Vu1Regs) % 16 == 0);

// One microprogram run: the machine as the run started (micro memory only when it changed since the previous record) and what the
// interpreter that captured it left behind.
struct Vu1Record {
  std::uint32_t start = 0;
  Vu1Regs regs{};
  std::vector<std::uint8_t> data;   // 16 KiB
  std::vector<std::uint8_t> micro;  // 16 KiB, empty when unchanged since the previous record
  std::uint64_t state_hash = 0;     // after the run: data memory and Vu1Regs
  std::uint64_t packet_hash = 0;    // the XGKICK packets, in order (path, quadword count and data of each)
  std::uint32_t packets = 0;
};

class Vu1Writer {
public:
  explicit Vu1Writer(const std::string& path);
  ~Vu1Writer();
  bool ok() const { return f_ != nullptr; }
  void write(const Vu1Record& r);
  std::uint64_t count() const { return count_; }

private:
  std::FILE* f_ = nullptr;
  std::vector<std::uint8_t> last_micro_;
  std::uint64_t count_ = 0;
};

class Vu1Reader {
public:
  explicit Vu1Reader(const std::string& path);
  ~Vu1Reader();
  bool ok() const { return f_ != nullptr; }
  // The next record; the micro memory of `r` is the one in force (kept from the last record that had one).
  bool next(Vu1Record& r);

private:
  std::FILE* f_ = nullptr;
  std::vector<std::uint8_t> micro_;
};

// A GS capture: a snapshot (local memory and the register state), then blocks of ops.
class GsWriter {
public:
  explicit GsWriter(const std::string& path);
  ~GsWriter();
  bool ok() const { return f_ != nullptr; }
  void snapshot(const std::uint8_t* vram, std::size_t vram_bytes, const std::vector<std::uint8_t>& state);
  void ops(const Gs::Op* p, std::size_t n);

private:
  std::FILE* f_ = nullptr;
};

class GsReader {
public:
  explicit GsReader(const std::string& path);
  ~GsReader();
  bool ok() const { return f_ != nullptr; }
  bool snapshot(std::vector<std::uint8_t>& vram, std::vector<std::uint8_t>& state);
  // The next block of ops (empty at the end of the file).
  bool ops(std::vector<Gs::Op>& out);

private:
  std::FILE* f_ = nullptr;
};

// Parses "FILE[:SKIP[:COUNT]]" (COUNT 0 or absent: no limit).
struct CaptureSpec {
  std::string path;
  std::uint64_t skip = 0, count = 0;
  bool parse(const char* env);
};

}  // namespace replay
}  // namespace ps2rt
