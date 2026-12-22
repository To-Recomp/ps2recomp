// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/replay.hpp"

#include <cstdlib>
#include <cstring>

namespace ps2rt {
namespace replay {

namespace {
constexpr char kVuMagic[8] = {'P', 'S', '2', 'V', 'U', '1', 'C', '1'};
constexpr char kGsMagic[8] = {'P', 'S', '2', 'G', 'S', 'C', 'A', '1'};
constexpr std::size_t kMem = 16384;

bool put(std::FILE* f, const void* p, std::size_t n) { return std::fwrite(p, 1, n, f) == n; }
bool get(std::FILE* f, void* p, std::size_t n) { return std::fread(p, 1, n, f) == n; }
}  // namespace

bool CaptureSpec::parse(const char* env) {
  if (!env || !*env) return false;
  std::string s = env;
  std::size_t c1 = s.find(':');
  path = s.substr(0, c1);
  skip = count = 0;
  if (c1 != std::string::npos) {
    skip = std::strtoull(s.c_str() + c1 + 1, nullptr, 0);
    const std::size_t c2 = s.find(':', c1 + 1);
    if (c2 != std::string::npos) count = std::strtoull(s.c_str() + c2 + 1, nullptr, 0);
  }
  return !path.empty();
}

// ---------------------------------------------------------------------------------------------------------------------------------
// VU1

Vu1Writer::Vu1Writer(const std::string& path) {
  f_ = std::fopen(path.c_str(), "wb");
  if (f_) put(f_, kVuMagic, sizeof kVuMagic);
}
Vu1Writer::~Vu1Writer() {
  if (f_) std::fclose(f_);
}

void Vu1Writer::write(const Vu1Record& r) {
  if (!f_) return;
  const bool micro = !r.micro.empty() && r.micro != last_micro_;
  const std::uint32_t head[2] = {micro ? 1u : 0u, r.start};
  put(f_, head, sizeof head);
  put(f_, &r.regs, sizeof r.regs);
  put(f_, r.data.data(), kMem);
  if (micro) {
    put(f_, r.micro.data(), kMem);
    last_micro_ = r.micro;
  }
  const std::uint64_t tail[3] = {r.state_hash, r.packet_hash, r.packets};
  put(f_, tail, sizeof tail);
  ++count_;
}

Vu1Reader::Vu1Reader(const std::string& path) {
  f_ = std::fopen(path.c_str(), "rb");
  char m[8];
  if (f_ && (!get(f_, m, 8) || std::memcmp(m, kVuMagic, 8) != 0)) {
    std::fclose(f_);
    f_ = nullptr;
  }
  micro_.assign(kMem, 0);
}
Vu1Reader::~Vu1Reader() {
  if (f_) std::fclose(f_);
}

bool Vu1Reader::next(Vu1Record& r) {
  if (!f_) return false;
  std::uint32_t head[2];
  if (!get(f_, head, sizeof head)) return false;
  r.start = head[1];
  if (!get(f_, &r.regs, sizeof r.regs)) return false;
  r.data.resize(kMem);
  if (!get(f_, r.data.data(), kMem)) return false;
  if (head[0] & 1) {
    if (!get(f_, micro_.data(), kMem)) return false;
  }
  r.micro = micro_;
  std::uint64_t tail[3];
  if (!get(f_, tail, sizeof tail)) return false;
  r.state_hash = tail[0];
  r.packet_hash = tail[1];
  r.packets = static_cast<std::uint32_t>(tail[2]);
  return true;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// GS

namespace {
void put_op(std::FILE* f, const Gs::Op& o) {
  std::uint8_t b[24] = {};
  std::memcpy(b, &o.a, 8);
  std::memcpy(b + 8, &o.b, 8);
  b[16] = o.kind;
  b[17] = o.reg;
  put(f, b, sizeof b);
}
}  // namespace

GsWriter::GsWriter(const std::string& path) {
  f_ = std::fopen(path.c_str(), "wb");
  if (f_) put(f_, kGsMagic, sizeof kGsMagic);
}
GsWriter::~GsWriter() {
  if (f_) std::fclose(f_);
}

void GsWriter::snapshot(const std::uint8_t* vram, std::size_t vram_bytes, const std::vector<std::uint8_t>& state) {
  if (!f_) return;
  const std::uint64_t n[2] = {vram_bytes, state.size()};
  put(f_, n, sizeof n);
  put(f_, vram, vram_bytes);
  put(f_, state.data(), state.size());
}

void GsWriter::ops(const Gs::Op* p, std::size_t n) {
  if (!f_ || !n) return;
  const std::uint64_t cnt = n;
  put(f_, &cnt, 8);
  for (std::size_t i = 0; i < n; ++i) put_op(f_, p[i]);
}

GsReader::GsReader(const std::string& path) {
  f_ = std::fopen(path.c_str(), "rb");
  char m[8];
  if (f_ && (!get(f_, m, 8) || std::memcmp(m, kGsMagic, 8) != 0)) {
    std::fclose(f_);
    f_ = nullptr;
  }
}
GsReader::~GsReader() {
  if (f_) std::fclose(f_);
}

bool GsReader::snapshot(std::vector<std::uint8_t>& vram, std::vector<std::uint8_t>& state) {
  if (!f_) return false;
  std::uint64_t n[2];
  if (!get(f_, n, sizeof n)) return false;
  vram.resize(n[0]);
  state.resize(n[1]);
  return get(f_, vram.data(), vram.size()) && get(f_, state.data(), state.size());
}

bool GsReader::ops(std::vector<Gs::Op>& out) {
  out.clear();
  if (!f_) return false;
  std::uint64_t cnt;
  if (!get(f_, &cnt, 8)) return false;
  out.resize(cnt);
  for (std::uint64_t i = 0; i < cnt; ++i) {
    std::uint8_t b[24];
    if (!get(f_, b, sizeof b)) return false;
    std::memcpy(&out[i].a, b, 8);
    std::memcpy(&out[i].b, b + 8, 8);
    out[i].kind = b[16];
    out[i].reg = b[17];
  }
  return true;
}

}  // namespace replay
}  // namespace ps2rt
