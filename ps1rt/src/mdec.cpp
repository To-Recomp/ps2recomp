// SPDX-License-Identifier: GPL-3.0-or-later
// MDEC: run-length decoder, dequantiser, matrix IDCT and YCbCr->RGB, following psx-spx "Macroblock Decoder (MDEC)".
//
// The machine's DMA completes instantly, so a macroblock is decoded as soon as its last halfword has been written and its pixels are
// queued for dma_read()/the data register. Output is always a raster-ordered 16x16 macroblock (colour) or 8x8 block (4/8-bit), i.e.
// what DMA1 produces after its own 8x8 -> 16x16 reordering.
#include <algorithm>
#include <cstddef>
#include <cstring>
#include <vector>

#include "ps1rt/mdec.hpp"

namespace ps1rt {

namespace {

// Zigzag index -> row-major position (psx-spx "zagzig").
constexpr u8 kZagZig[64] = {0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
                            41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
                            30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};

// The standard IDCT scale matrix a game normally uploads with MDEC(3) (psx-spx: 0x5A82, 0x7D8A, ...), used until it does. Entry
// [k][x] is 2*cos((2x+1)k*pi/16) in 2.14 fixed point, floored (row 0 is sqrt(2)). A literal table: computing it with the C library's cos
// could round an entry differently on another platform.
constexpr s16 kStandardScale[64] = {
    23170, 23170,  23170,  23170,  23170,  23170,  23170,  23170,  //
    32138, 27245,  18204,  6392,   -6393,  -18205, -27246, -32139, //
    30273, 12539,  -12540, -30274, -30274, -12540, 12539,  30273,  //
    27245, -6393,  -32139, -18205, 18204,  32138,  6392,   -27246, //
    23170, -23171, -23171, 23170,  23170,  -23171, -23171, 23170,  //
    18204, -32139, 6392,   27245,  -27246, -6393,  32138,  -18205, //
    12539, -30274, 30273,  -12540, -12540, 30273,  -30274, 12539,  //
    6392,  -18205, 27245,  -32139, 32138,  -27246, 18204,  -6393,  //
};

// YCbCr -> RGB: the chroma terms of the hardware's matrix as single precision products (1.402 R, -0.3437 B, -0.7143 R, 1.772 B) of the 9-bit
// chroma values, looked up so that every product is rounded on its own and only then added: an FMA-contracting compiler cannot fuse a sum
// with a product it reads from memory, and the truncated result does not depend on the CPU the player is built for.
struct ChromaTables {
  float r_cr[512], g_cb[512], g_cr[512], b_cb[512];
  ChromaTables() {
    for (int i = 0; i < 512; ++i) {
      const float c = static_cast<float>(i - 256);  // sx9 range -256..255
      r_cr[i] = 1.402f * c;
      g_cb[i] = -0.3437f * c;
      g_cr[i] = -0.7143f * c;
      b_cb[i] = 1.772f * c;
    }
  }
};
const ChromaTables& chroma_tables() {
  static const ChromaTables t;
  return t;
}

constexpr u16 kEob = 0xFE00;

inline s32 sx10(u32 v) { return static_cast<s32>((v & 0x3ff) ^ 0x200) - 0x200; }
inline s32 sx9(s32 v) { return ((v & 0x1ff) ^ 0x100) - 0x100; }
inline s32 clamp8(s32 v) { return v < -128 ? -128 : (v > 127 ? 127 : v); }

enum class Decode { Ok, NeedMore };

}  // namespace

struct Mdec::Impl {
  Machine& m;
  // command state
  u32 cmd_ = 0;           // last command word (status bits 26..23 and the remaining-count field derive from it)
  u32 cmd_id_ = 0;
  u32 params_left_ = 0;   // parameter words still expected by the current command
  u16 remaining_ = 0xffff;
  bool in_enable_ = false, out_enable_ = false;
  // tables
  u8 qt_y_[64] = {}, qt_uv_[64] = {};
  s16 scale_[64];
  bool set_color_ = false;
  u32 table_fill_ = 0;    // bytes/halfwords received for a table command
  u8 table_bytes_[128] = {};
  // macroblock input
  std::vector<u16> halves_;
  size_t start_ = 0;
  // output
  std::vector<u32> out_;
  size_t out_head_ = 0;
  u32 out_pos_ = 0;       // words consumed of the current macroblock (for the status block field)
  u32 out_mb_words_ = 0;  // words per macroblock of the active output format

  explicit Impl(Machine& machine) : m(machine) { std::memcpy(scale_, kStandardScale, sizeof(scale_)); }

  size_t out_avail() const { return out_.size() - out_head_; }

  void reset() {
    cmd_ = 0;
    cmd_id_ = 0;
    params_left_ = 0;
    remaining_ = 0;
    halves_.clear();
    start_ = 0;
    out_.clear();
    out_head_ = 0;
    out_pos_ = 0;
    table_fill_ = 0;
  }

  u32 status() const {
    u32 s = (cmd_ >> 25 & 0xf) << 23;
    s |= remaining_;
    if (out_avail() == 0) s |= 1u << 31;
    if (params_left_ != 0) s |= 1u << 29;
    if (in_enable_) s |= 1u << 28;
    if (out_enable_ && out_avail() != 0) s |= 1u << 27;
    u32 blk = 4;
    if (out_avail() != 0) {
      const bool colour = ((cmd_ >> 27) & 3) >= 2;
      blk = colour && out_mb_words_ ? (out_pos_ * 4 / out_mb_words_) & 3 : 4;
    }
    s |= blk << 16;
    return s;
  }

  // psx-spx rl_decode_block + real_idct_core. Returns NeedMore if the halfwords are not all present (`final` supplies EOB codes once the
  // parameter stream has ended).
  Decode block(size_t& pos, bool final, const u8* qt, s32 out[64]) {
    s32 blk[64] = {};
    auto get = [&](u32& n) {
      if (pos < halves_.size()) {
        n = halves_[pos++];
        return true;
      }
      if (!final) return false;
      n = kEob;
      return true;
    };
    u32 n;
    do {  // FE00 at the start of a block is padding
      if (pos >= halves_.size()) return Decode::NeedMore;
      n = halves_[pos++];
    } while (n == kEob);
    const s32 qs = (n >> 10) & 0x3f;
    s32 val = sx10(n) * qt[0];
    u32 k = 0;
    for (;;) {
      if (qs == 0) val = sx10(n) * 2;
      val = std::clamp(val, -0x400, 0x3ff);
      if (qs > 0) blk[kZagZig[k]] = val; else blk[k] = val;
      if (!get(n)) return Decode::NeedMore;
      k += ((n >> 10) & 0x3f) + 1;
      if (k > 63) break;
      val = (sx10(n) * qt[k] * qs + 4) / 8;
    }
    // Two matrix passes with the transposed-source convention; the table's low 3 bits are not used by the hardware.
    s32 tmp[64];
    for (int pass = 0; pass < 2; ++pass) {
      const s32* src = pass == 0 ? blk : tmp;
      s32* dst = pass == 0 ? tmp : out;
      for (int x = 0; x < 8; ++x)
        for (int y = 0; y < 8; ++y) {
          s32 sum = 0;
          for (int z = 0; z < 8; ++z) sum += src[y + z * 8] * (scale_[x + z * 8] >> 3);
          dst[x + y * 8] = (sum + 0xfff) >> 13;
        }
    }
    for (int i = 0; i < 64; ++i) out[i] = sx9(out[i]);
    return Decode::Ok;
  }

  void emit_colour(const s32* cr, const s32* cb, const s32 y[4][64], u32 depth, bool sgn, bool bit15) {
    u8 px[16 * 16][3];
    const ChromaTables& T = chroma_tables();
    for (int by = 0; by < 16; ++by)
      for (int bx = 0; bx < 16; ++bx) {
        const int c = (bx / 2) + (by / 2) * 8;
        const s32 R = cr[c], B = cb[c];
        const s32 g = static_cast<s32>(T.g_cb[B + 256] + T.g_cr[R + 256]);
        const s32 r = static_cast<s32>(T.r_cr[R + 256]);
        const s32 b = static_cast<s32>(T.b_cb[B + 256]);
        const s32 Y = y[(bx / 8) + (by / 8) * 2][(bx & 7) + (by & 7) * 8];
        u8* p = px[bx + by * 16];
        const u8 x = sgn ? 0 : 0x80;
        p[0] = static_cast<u8>(clamp8(Y + r)) ^ x;
        p[1] = static_cast<u8>(clamp8(Y + g)) ^ x;
        p[2] = static_cast<u8>(clamp8(Y + b)) ^ x;
      }
    if (depth == 2) {  // 24-bit: R,G,B bytes in raster order
      const u8* b = &px[0][0];
      for (int i = 0; i < 192; ++i) out_.push_back(b[i * 4] | b[i * 4 + 1] << 8 | b[i * 4 + 2] << 16 | static_cast<u32>(b[i * 4 + 3]) << 24);
      out_mb_words_ = 192;
    } else {
      auto p15 = [&](const u8* p) -> u32 {
        return (p[0] >> 3) | (p[1] >> 3) << 5 | (p[2] >> 3) << 10 | (bit15 ? 0x8000u : 0u);
      };
      for (int i = 0; i < 128; ++i) out_.push_back(p15(px[i * 2]) | p15(px[i * 2 + 1]) << 16);
      out_mb_words_ = 128;
    }
  }

  void emit_mono(const s32* y, u32 depth, bool sgn) {
    u8 v[64];
    for (int i = 0; i < 64; ++i) v[i] = static_cast<u8>(clamp8(y[i])) ^ (sgn ? 0 : 0x80);
    if (depth == 1) {
      for (int i = 0; i < 16; ++i) out_.push_back(v[i * 4] | v[i * 4 + 1] << 8 | v[i * 4 + 2] << 16 | static_cast<u32>(v[i * 4 + 3]) << 24);
      out_mb_words_ = 16;
    } else {  // 4-bit: two pixels per byte, first pixel in the low nibble
      for (int i = 0; i < 8; ++i) {
        u32 w = 0;
        for (int j = 0; j < 8; ++j) w |= static_cast<u32>(v[i * 8 + j] >> 4) << (j * 4);
        out_.push_back(w);
      }
      out_mb_words_ = 8;
    }
  }

  void decode_pending(bool final) {
    const u32 depth = (cmd_ >> 27) & 3;
    const bool sgn = (cmd_ >> 26) & 1, bit15 = (cmd_ >> 25) & 1;
    const bool colour = depth >= 2;
    while (start_ < halves_.size()) {
      size_t pos = start_;
      s32 y[4][64], cr[64], cb[64];
      if (colour) {
        if (block(pos, final, qt_uv_, cr) != Decode::Ok || block(pos, final, qt_uv_, cb) != Decode::Ok) break;
        bool ok = true;
        for (int i = 0; i < 4 && ok; ++i) ok = block(pos, final, qt_y_, y[i]) == Decode::Ok;
        if (!ok) break;
        emit_colour(cr, cb, y, depth, sgn, bit15);
      } else {
        if (block(pos, final, qt_y_, y[0]) != Decode::Ok) break;
        emit_mono(y[0], depth, sgn);
      }
      start_ = pos;
    }
    if (start_ > 4096 || final) {
      halves_.erase(halves_.begin(), halves_.begin() + static_cast<std::ptrdiff_t>(start_));
      start_ = 0;
    }
    if (final) halves_.clear();
  }

  void finish_params() {
    if (cmd_id_ == 1) decode_pending(true);
    remaining_ = 0xffff;
  }

  void feed(u32 w) {
    if (params_left_ == 0) {  // command word
      cmd_ = w;
      cmd_id_ = w >> 29;
      halves_.clear();
      start_ = 0;
      table_fill_ = 0;
      switch (cmd_id_) {
        case 1:
          params_left_ = w & 0xffff;
          break;
        case 2:
          set_color_ = w & 1;
          params_left_ = set_color_ ? 32 : 16;
          break;
        case 3:
          params_left_ = 32;
          break;
        default:  // MDEC(0) and the invalid commands: no parameters, low 16 bits reflected into the status
          params_left_ = 0;
          remaining_ = static_cast<u16>(w);
          return;
      }
      if (params_left_ == 0) remaining_ = 0xffff; else remaining_ = static_cast<u16>(params_left_ - 1);
      return;
    }
    switch (cmd_id_) {
      case 1:
        halves_.push_back(static_cast<u16>(w));
        halves_.push_back(static_cast<u16>(w >> 16));
        --params_left_;
        if (params_left_ == 0) finish_params();
        else {
          remaining_ = static_cast<u16>(params_left_ - 1);
          decode_pending(false);
        }
        return;
      case 2: {
        const u32 base = table_fill_ * 4;
        for (int i = 0; i < 4; ++i) table_bytes_[base + i] = static_cast<u8>(w >> (8 * i));
        ++table_fill_;
        if (--params_left_ == 0) {
          std::memcpy(qt_y_, table_bytes_, 64);
          if (set_color_) std::memcpy(qt_uv_, table_bytes_ + 64, 64);
          remaining_ = 0xffff;
        } else {
          remaining_ = static_cast<u16>(params_left_ - 1);
        }
        return;
      }
      case 3: {
        scale_[table_fill_ * 2] = static_cast<s16>(w);
        scale_[table_fill_ * 2 + 1] = static_cast<s16>(w >> 16);
        ++table_fill_;
        if (--params_left_ == 0) remaining_ = 0xffff;
        else remaining_ = static_cast<u16>(params_left_ - 1);
        return;
      }
    }
  }

  u32 pop() {
    if (out_avail() == 0) return 0;
    const u32 w = out_[out_head_++];
    if (out_mb_words_ && ++out_pos_ >= out_mb_words_) out_pos_ = 0;
    if (out_head_ == out_.size()) {
      out_.clear();
      out_head_ = 0;
    }
    return w;
  }
};

void Mdec::sync(Ar& ar) {
  Impl& d = *impl_;
  ar.tag(0x4d444331);
  ar(d.cmd_)(d.cmd_id_)(d.params_left_)(d.remaining_)(d.in_enable_)(d.out_enable_)(d.qt_y_)(d.qt_uv_)(d.scale_)(d.set_color_)(d.table_fill_)(d.table_bytes_);
  ar(d.halves_)(d.start_)(d.out_)(d.out_head_)(d.out_pos_)(d.out_mb_words_);
}

Mdec::Mdec(Machine& machine) : impl_(new Impl(machine)) { impl_->reset(); }
Mdec::~Mdec() { delete impl_; }

u32 Mdec::read(u32 offset, unsigned size) {
  const u32 word = (offset & 4) ? impl_->status() : impl_->pop();
  return size >= 4 ? word : (word >> (8 * (offset & 3))) & (size == 2 ? 0xffffu : 0xffu);
}

void Mdec::write(u32 offset, unsigned size, u32 value) {
  if (size != 4) return;  // 32-bit registers
  if ((offset & 4) == 0) {
    impl_->feed(value);
    return;
  }
  if (value & (1u << 31)) impl_->reset();
  impl_->in_enable_ = value >> 30 & 1;
  impl_->out_enable_ = value >> 29 & 1;
}

void Mdec::dma_write(const u32* words, u32 count) {
  for (u32 i = 0; i < count; ++i) impl_->feed(words[i]);
}

void Mdec::dma_read(u32* out, u32 count) {
  for (u32 i = 0; i < count; ++i) out[i] = impl_->pop();
}

}  // namespace ps1rt
