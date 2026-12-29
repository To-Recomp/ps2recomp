// SPDX-License-Identifier: GPL-3.0-or-later
// Unit tests of the IPU with synthetic bitstreams only. Bitstreams are assembled bit by bit from the VLC strings of ISO/IEC 13818-2
// Annex B; expected values are worked out by hand (flat blocks, colour conversion, packing) or from a double-precision reference
// IDCT (AC coefficients, within +/-1).
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "ps2rt/gif.hpp"
#include "ps2rt/gs.hpp"
#include "ps2rt/hardware.hpp"
#include "ps2rt/iop.hpp"
#include "ps2rt/ipu.hpp"
#include "ps2rt/kernel.hpp"
#include "ps2rt/vif.hpp"

using namespace ps2rt;

static int g_failures = 0;
#define CHECK(cond)                                                                       \
  do {                                                                                    \
    if (!(cond)) {                                                                        \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);       \
      ++g_failures;                                                                       \
    }                                                                                     \
  } while (0)
#define CHECK_EQ(a, b)                                                                                                       \
  do {                                                                                                                       \
    unsigned long long a_ = static_cast<unsigned long long>(a), b_ = static_cast<unsigned long long>(b);                     \
    if (a_ != b_) {                                                                                                          \
      std::fprintf(stderr, "%s:%d: %s == %s failed: 0x%llx vs 0x%llx\n", __FILE__, __LINE__, #a, #b, a_, b_);               \
      ++g_failures;                                                                                                          \
    }                                                                                                                        \
  } while (0)

namespace {

constexpr u32 kCmd = 0x10002000, kCtrl = 0x10002010, kBp = 0x10002020, kTop = 0x10002030;
constexpr u32 kBusy = 0x80000000u;

s32 sys(Cpu& c, int nr, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0, u32 a3 = 0) {
  c.r[3].d[0] = static_cast<u64>(static_cast<s64>(nr));
  c.r[4].d[0] = a0;
  c.r[5].d[0] = a1;
  c.r[6].d[0] = a2;
  c.r[7].d[0] = a3;
  do_syscall(c, 0);
  return static_cast<s32>(c.r[2].d[0]);
}

// ---------------------------------------------------------------------------------------------------------------- helpers

// MSB-first bit writer.
struct Bits {
  std::vector<u8> b;
  unsigned n = 0;
  void bit(int x) {
    if (n % 8 == 0) b.push_back(0);
    if (x) b.back() = static_cast<u8>(b.back() | (0x80 >> (n % 8)));
    ++n;
  }
  void put(u32 v, unsigned bits) {
    for (unsigned i = bits; i-- > 0;) bit((v >> i) & 1);
  }
  void str(const char* s) {  // "0110 1" style; anything but 0 and 1 is ignored
    for (; *s; ++s) {
      if (*s == '0' || *s == '1') bit(*s == '1');
    }
  }
  void align() {
    while (n % 8) bit(0);
  }
  void pad_qword() {
    while (n % 128) bit(0);
  }
  std::vector<u8> bytes() {
    pad_qword();
    return b;
  }
};

constexpr u32 cmd_bclr(u32 bp) { return bp & 0x7F; }
constexpr u32 cmd_fdec(u32 fb) { return (4u << 28) | fb; }
constexpr u32 cmd_vdec(u32 tbl, u32 fb = 0) { return (3u << 28) | (tbl << 26) | fb; }
constexpr u32 cmd_idec(u32 ofm, u32 dte, u32 sgn, u32 dtd, u32 qsc, u32 fb = 0) {
  return (1u << 28) | (ofm << 27) | (dte << 26) | (sgn << 25) | (dtd << 24) | (qsc << 16) | fb;
}
constexpr u32 cmd_bdec(u32 mbi, u32 dcr, u32 dt, u32 qsc, u32 fb = 0) {
  return (2u << 28) | (mbi << 27) | (dcr << 26) | (dt << 25) | (qsc << 16) | fb;
}
constexpr u32 cmd_setiq(u32 nonintra, u32 fb = 0) { return (5u << 28) | (nonintra << 27) | fb; }
constexpr u32 cmd_setvq() { return 6u << 28; }
constexpr u32 cmd_csc(u32 ofm, u32 dte, u32 mbc) { return (7u << 28) | (ofm << 27) | (dte << 26) | mbc; }
constexpr u32 cmd_pack(u32 ofm, u32 dte, u32 mbc) { return (8u << 28) | (ofm << 27) | (dte << 26) | mbc; }
constexpr u32 cmd_setth(u32 th0, u32 th1) { return (9u << 28) | (th1 << 16) | th0; }
constexpr u32 ctrl_word(u32 idp, u32 as, u32 ivf, u32 qst, u32 mp1, u32 pct) {
  return (idp << 16) | (as << 20) | (ivf << 21) | (qst << 22) | (mp1 << 23) | (pct << 24);
}

struct Rig {
  Ipu ipu;
  int irqs = 0;
  Rig() { ipu.set_irq([this] { ++irqs; }); }
  void cmd(u32 c) { ipu.write32(kCmd, c); }
  // Offers all of `d` (padded to quadwords); returns false when the FIFO would not take it all.
  bool send(std::vector<u8> d) {
    while (d.size() % 16) d.push_back(0);
    const u32 q = static_cast<u32>(d.size() / 16);
    u32 off = 0;
    while (off < q) {
      const u32 took = ipu.dma_to_ipu(d.data() + static_cast<std::size_t>(off) * 16, q - off);
      if (!took) break;
      off += took;
    }
    return off == q;
  }
  std::vector<u8> drain() {
    std::vector<u8> out(static_cast<std::size_t>(ipu.output_qwords()) * 16);
    ipu.dma_from_ipu(out.data(), ipu.output_qwords());
    return out;
  }
  u32 data() { return ipu.read32(kCmd); }
  u32 ctrl() { return ipu.read32(kCtrl); }
  u32 bp() { return ipu.read32(kBp) & 0x7F; }
  u32 top() { return ipu.read32(kTop); }
  u32 busy_flag() { return ipu.read32(kCmd + 4) >> 31; }
};

u32 le32(const std::vector<u8>& v, std::size_t off) {
  u32 r;
  std::memcpy(&r, v.data() + off, 4);
  return r;
}
s16 le16s(const std::vector<u8>& v, std::size_t off) {
  s16 r;
  std::memcpy(&r, v.data() + off, 2);
  return r;
}

// DC differential of intra blocks: Tables B-12 / B-13 size codes (from the standard), then the differential bits.
void put_dc(Bits& w, bool luma, int diff) {
  static const char* const kLuma[12] = {"100", "00", "01", "101", "110", "1110", "11110", "111110", "1111110", "11111110", "111111110", "111111111"};
  static const char* const kChroma[12] = {"00", "01", "10", "110", "1110", "11110", "111110", "1111110", "11111110", "111111110", "1111111110", "1111111111"};
  const int mag = diff < 0 ? -diff : diff;
  unsigned size = 0;
  while ((1 << size) <= mag) ++size;
  w.str((luma ? kLuma : kChroma)[size]);
  if (size) w.put(static_cast<u32>(diff > 0 ? diff : diff + (1 << size) - 1), size);
}

// A few entries of Table B-14 (and B-15) as (run, level) -> code string, sign bit appended by the caller.
const char* vlc14(int run, int level) {
  if (run == 0 && level == 1) return "11";
  if (run == 0 && level == 2) return "0100";
  if (run == 0 && level == 3) return "00101";
  if (run == 0 && level == 4) return "0000110";
  if (run == 1 && level == 1) return "011";
  if (run == 1 && level == 2) return "000110";
  if (run == 2 && level == 1) return "0101";
  if (run == 3 && level == 1) return "00111";
  return nullptr;
}
const char* vlc15(int run, int level) {
  if (run == 0 && level == 1) return "10";
  if (run == 0 && level == 2) return "110";
  if (run == 1 && level == 1) return "010";
  return nullptr;
}

struct Coef {
  int run, level;
};
// Run/level pairs then end of block; uses the VLC when the pair is in the small tables above, the escape code otherwise.
void put_coefs(Bits& w, const std::vector<Coef>& cs, bool b15 = false, bool mpeg1 = false) {
  for (const Coef& c : cs) {
    const char* code = b15 ? vlc15(c.run, c.level < 0 ? -c.level : c.level) : vlc14(c.run, c.level < 0 ? -c.level : c.level);
    if (code) {
      w.str(code);
      w.bit(c.level < 0);
    } else {
      w.str("000001");
      w.put(static_cast<u32>(c.run), 6);
      if (mpeg1) w.put(static_cast<u32>(c.level) & 0xFF, 8);
      else w.put(static_cast<u32>(c.level) & 0xFFF, 12);
    }
  }
  w.str(b15 ? "0110" : "10");
}

// The six blocks of an intra macroblock after block 0: DC differential 0 and no coefficients (luma "100", chroma "00", EOB).
void put_flat_blocks(Bits& w, unsigned first, bool b15 = false) {
  for (unsigned b = first; b < 6; ++b) {
    put_dc(w, b < 4, 0);
    w.str(b15 ? "0110" : "10");
  }
}

// ---- double-precision reference ----

const int kZig[64] = {0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
                      41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
                      30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};
const int kAlt[64] = {0,  8,  16, 24, 1,  9,  2,  10, 17, 25, 32, 40, 48, 56, 57, 49, 41, 33, 26, 18, 3,  11,
                      4,  12, 19, 27, 34, 42, 50, 58, 35, 43, 51, 59, 20, 28, 5,  13, 6,  14, 21, 29, 36, 44,
                      52, 60, 37, 45, 53, 61, 22, 30, 7,  15, 23, 31, 38, 46, 54, 62, 39, 47, 55, 63};
const int kDefIntra[64] = {8,  16, 19, 22, 26, 27, 29, 34, 16, 16, 22, 24, 27, 29, 34, 37, 19, 22, 26, 27, 29, 34,
                           34, 38, 22, 22, 26, 27, 29, 34, 37, 40, 22, 26, 27, 29, 32, 35, 40, 48, 26, 27, 29, 32,
                           35, 40, 48, 58, 26, 27, 29, 34, 38, 46, 56, 69, 27, 29, 35, 38, 46, 56, 69, 83};

// Exact 2-D IDCT, rounded to nearest, saturated to the 9-bit range.
void ref_idct(const int* f, int* out) {
  const double pi = 3.14159265358979323846;
  for (int y = 0; y < 8; ++y) {
    for (int x = 0; x < 8; ++x) {
      double s = 0;
      for (int v = 0; v < 8; ++v) {
        for (int u = 0; u < 8; ++u) {
          const double cu = u == 0 ? std::sqrt(0.5) : 1.0, cv = v == 0 ? std::sqrt(0.5) : 1.0;
          s += cu * cv * f[v * 8 + u] * std::cos((2 * x + 1) * u * pi / 16) * std::cos((2 * y + 1) * v * pi / 16);
        }
      }
      int r = static_cast<int>(std::floor(s / 4 + 0.5));
      out[y * 8 + x] = r < -256 ? -256 : (r > 255 ? 255 : r);
    }
  }
}

struct RefParams {
  bool intra = true, mpeg1 = false, alt = false;
  int qscale = 2;
  const int* matrix = nullptr;  // raster order; nullptr: flat 16
  int idp = 0;
};
// Expected samples of a block: `dc` is the predicted DC (intra only), `cs` the run/level pairs.
void ref_block(const RefParams& p, int dc, const std::vector<Coef>& cs, int* samples) {
  int f[64] = {};
  int i = 0;
  if (p.intra) {
    f[0] = dc * (8 >> p.idp);
    i = 1;
  }
  for (const Coef& c : cs) {
    i += c.run;
    const int pos = p.alt ? kAlt[i] : kZig[i];
    ++i;
    const int w = p.matrix ? p.matrix[pos] : 16;
    int v;
    if (p.intra) {
      v = c.level * w * p.qscale / (p.mpeg1 ? 8 : 16);
    } else {
      const int sg = c.level > 0 ? 1 : -1;
      v = (2 * c.level + sg) * w * p.qscale / (p.mpeg1 ? 16 : 32);
    }
    if (p.mpeg1 && v != 0 && (v % 2) == 0) v += v > 0 ? -1 : 1;
    f[pos] = v < -2048 ? -2048 : (v > 2047 ? 2047 : v);
  }
  if (!p.mpeg1) {
    int sum = 0;
    for (int k = 0; k < 64; ++k) sum += f[k];
    if ((sum & 1) == 0) f[63] ^= 1;
  }
  int out[64];
  ref_idct(f, out);
  for (int k = 0; k < 64; ++k) {
    int v = out[k];
    if (p.intra) v = v < 0 ? 0 : (v > 255 ? 255 : v);
    samples[k] = v;
  }
}

// ---------------------------------------------------------------------------------------------------------------------- tests

void test_fifo_and_registers() {
  Rig r;
  // The FIFO holds 8 quadwords and the window two more: 16 offered, 10 accepted.
  std::vector<u8> d(16 * 16, 0xAA);
  r.cmd(cmd_bclr(0));
  CHECK_EQ(r.ipu.dma_to_ipu(d.data(), 16), 10);
  CHECK_EQ(r.ctrl() & 0xF, 8);  // IFC
  CHECK_EQ((r.ipu.read32(kBp) >> 8) & 0xF, 8);
  CHECK_EQ((r.ipu.read32(kBp) >> 16) & 3, 2);  // FP
  CHECK_EQ(r.bp(), 0);
  // IPU_CTRL: the picture parameters are writable, the status fields are not.
  r.ipu.write32(kCtrl, ctrl_word(2, 1, 1, 1, 0, 3) | 0xFFFF | (1u << 31));
  CHECK_EQ(r.ctrl() & ctrl_word(3, 1, 1, 1, 1, 7), ctrl_word(2, 1, 1, 1, 0, 3));
  CHECK_EQ(r.ctrl() & 0xF, 8);  // IFC unchanged
  CHECK_EQ(r.ctrl() & (1u << 14), 0);
  // RST clears FIFO, window and the written fields.
  r.ipu.write32(kCtrl, 1u << 30);
  CHECK_EQ(r.ctrl(), 0);
  CHECK_EQ(r.ipu.read32(kBp), 0);
  // 64-bit access: IPU_TOP's upper word carries the busy flag (no data in the FIFO).
  CHECK_EQ(r.ipu.read(kTop, 8) >> 63, 1);
  CHECK_EQ(r.ipu.read32(kTop + 4) >> 31, 1);
  // The output queue shows at most 8 in OFC.
  r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
  Bits w;
  put_dc(w, true, 0);
  w.str("10");
  for (int i = 1; i < 6; ++i) {
    put_dc(w, i < 4, 0);
    w.str("10");
  }
  r.cmd(cmd_bdec(1, 1, 0, 8));
  CHECK(r.send(w.bytes()));
  CHECK_EQ(r.ipu.output_qwords(), 48);
  CHECK_EQ((r.ctrl() >> 4) & 0xF, 8);
  CHECK_EQ(r.irqs, 2);  // BCLR and BDEC
}

// BCLR sets the bit position, FDEC skips bits and returns the next 32, IPU_BP follows the position across quadwords.
void test_bclr_fdec_bp_top() {
  Rig r;
  std::vector<u8> s = {0xA5, 0x5A, 0x0F, 0xF0, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0, 0x01, 0x02, 0x03, 0x04,
                       0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00};
  r.cmd(cmd_bclr(4));
  CHECK(r.send(s));
  CHECK_EQ(r.bp(), 4);
  CHECK_EQ(r.top(), 0x55A0FF01u);  // 0xA55A0FF0 and 0x12 shifted left by 4
  r.cmd(cmd_fdec(12));
  CHECK_EQ(r.data(), 0x0FF01234u);  // after skipping 12 bits (position 16): bytes 2..5
  CHECK_EQ(r.bp(), 16);
  CHECK_EQ(r.top(), 0x0FF01234u);  // FDEC does not consume the 32 bits it returns
  r.cmd(cmd_fdec(0));
  CHECK_EQ(r.bp(), 16);
  // Walk across the quadword boundary: 16 + 60 + 60 = 136 bits consumed.
  r.cmd(cmd_fdec(60));
  CHECK_EQ(r.bp(), 76);
  r.cmd(cmd_fdec(60));
  CHECK_EQ(r.bp(), 8);  // 136 - 128: the first quadword is gone
  CHECK_EQ(r.top(), 0x22334455u);  // bytes 17..20 of the stream (byte 16 is 0x11)
  CHECK_EQ(r.data(), 0x22334455u);
  CHECK_EQ(r.irqs, 5);  // every command ends with the IPU interrupt (BCLR included)
}

void test_stall_and_resume() {
  Rig r;
  std::vector<u8> a(16), b(16);
  for (int i = 0; i < 16; ++i) {
    a[static_cast<std::size_t>(i)] = static_cast<u8>(0x10 + i);
    b[static_cast<std::size_t>(i)] = static_cast<u8>(0x80 + i);
  }
  r.cmd(cmd_bclr(100));
  CHECK(r.send(a));  // 28 bits left: not enough for the 32 FDEC wants
  r.cmd(cmd_fdec(0));
  CHECK((r.ctrl() & kBusy) != 0);
  CHECK_EQ(r.busy_flag(), 1);
  CHECK_EQ(r.irqs, 1);          // only BCLR so far
  CHECK_EQ(r.bp(), 100);        // nothing consumed by the stalled command
  r.cmd(cmd_fdec(8));           // ignored: the IPU is busy
  CHECK_EQ(r.ipu.stats().dropped_commands, 1);
  CHECK(r.send(b));
  CHECK_EQ(r.ctrl() & kBusy, 0);
  CHECK_EQ(r.irqs, 2);
  // bits 100..131: low 28 bits of a[12..15] (0x1C 1D 1E 1F: low nibble of 0x1C is 0xC) then the top 4 bits of b[0]=0x80 -> 8
  CHECK_EQ(r.data(), 0xC1D1E1F8u);
  CHECK_EQ(r.ipu.stats().stalls, 1);
  // BCLR abandons a command that is waiting for data.
  Rig q;
  q.cmd(cmd_fdec(0));
  CHECK_EQ(q.busy_flag(), 1);
  q.cmd(cmd_bclr(0));
  CHECK_EQ(q.busy_flag(), 0);
}

void test_vdec() {
  Rig r;
  Bits w;
  // macroblock_address_increment: 1, 2, 10 (00001011), 33 (00000011000), then an escape (00000001000), 5 (0010), a stuffing code (00000001111) and 1
  w.str("1 011 00001011 00000011000 00000001000 0010 00000001111 1");
  // macroblock_type for I, P, B pictures
  w.str("01");                      // I: intra + quant = 17
  w.str("00011 1 00001");           // P: intra = 1; MC coded = 10; no MC, coded, quant = 18
  w.str("11 000010 010");           // B: interpolated, coded = 14; bwd, coded, quant = 22; bwd, not coded = 4
  // motion_code: 0, +1, -1, +4, -16, +16 and dmvector 0, +1, -1
  w.str("1 010 011 0000110 00000011001 00000011000");
  w.str("0 10 11");
  r.cmd(cmd_bclr(0));
  CHECK(r.send(w.bytes()));
  auto vdec = [&](u32 tbl, u32 value, u32 len) {
    r.cmd(cmd_vdec(tbl));
    CHECK_EQ(r.data(), (len << 16) | value);
  };
  vdec(0, 1, 1);
  vdec(0, 2, 3);
  vdec(0, 10, 8);
  vdec(0, 33, 11);
  vdec(0, 35, 11);  // the escape is one answer of its own (33 is added by the caller), not folded into the increment after it
  vdec(0, 5, 4);
  vdec(0, 34, 11);  // macroblock_stuffing
  vdec(0, 1, 1);
  r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
  vdec(1, 17, 2);
  r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 2));
  vdec(1, 1, 5);
  vdec(1, 10, 1);
  vdec(1, 18, 5);
  r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 3));
  vdec(1, 14, 2);
  vdec(1, 22, 6);
  vdec(1, 4, 3);
  vdec(2, 0, 1);
  vdec(2, 1, 3);
  vdec(2, 0xFFFF, 3);   // -1 as a 16-bit value
  vdec(2, 4, 7);
  vdec(2, 0xFFF0, 11);  // -16
  vdec(2, 16, 11);
  vdec(3, 0, 1);
  vdec(3, 1, 2);
  vdec(3, 0xFFFF, 2);
  // FB skips bits first: skip 3, then decode a motion code in "101 1 ..." -> after skipping, "1" = 0
  Rig s;
  Bits w2;
  w2.str("101 1");
  s.cmd(cmd_bclr(0));
  CHECK(s.send(w2.bytes()));
  s.cmd(cmd_vdec(2, 3));
  CHECK_EQ(s.data(), (1u << 16) | 0);
  CHECK_EQ(s.bp(), 4);
}

// One intra macroblock of flat blocks (DC only): all sample values worked out by hand.
//   the predictors start at 128 (idp 0) and a DC of pred*8 gives a flat block of value pred, so the differentials below walk the luma
//   predictor through the sample values 16, 235, 126, 128 and leave the chroma predictors at 128 (neutral).
std::vector<u8> gray_macroblock(int dct_type = -1, bool with_quant = false) {
  Bits w;
  w.str(with_quant ? "01" : "1");  // macroblock_type: intra (or intra + quant)
  if (dct_type >= 0) w.bit(dct_type);
  if (with_quant) w.str("00100");  // quantiser_scale_code 4
  put_dc(w, true, -112);     // pred 16 -> sample 16
  w.str("10");
  put_dc(w, true, 219);      // pred 235
  w.str("10");
  put_dc(w, true, -109);     // pred 126
  w.str("10");
  put_dc(w, true, 2);        // pred 128
  w.str("10");
  put_dc(w, false, 0);       // Cb 128
  w.str("10");
  put_dc(w, false, 0);       // Cr 128
  w.str("10");
  return w.bytes();
}

// ------------------------------------------------------------------------------------------------------- block decoding vs. reference

std::vector<u8> bdec_intra_stream(int dc_diff, const std::vector<Coef>& cs, bool b15, bool mpeg1) {
  Bits w;
  put_dc(w, true, dc_diff);
  put_coefs(w, cs, b15, mpeg1);
  put_flat_blocks(w, 1, b15);
  return w.bytes();
}

// Decodes an intra macroblock whose first block carries `cs` with BDEC and compares that block with the reference; returns the
// largest sample difference. `matrix_zz` (64 bytes in zig-zag order) is loaded with SETIQ first when given.
int run_intra_case(u32 ctrlw, RefParams p, int dc_diff, const std::vector<Coef>& cs, unsigned qsc, const std::vector<u8>* matrix_zz = nullptr) {
  Rig r;
  r.ipu.write32(kCtrl, ctrlw);
  r.cmd(cmd_bclr(0));
  if (matrix_zz) {
    r.cmd(cmd_setiq(0));
    CHECK(r.send(*matrix_zz));
  }
  r.cmd(cmd_bdec(1, 1, 0, qsc));
  CHECK(r.send(bdec_intra_stream(dc_diff, cs, (ctrlw >> 21) & 1, (ctrlw >> 23) & 1)));
  CHECK_EQ(r.busy_flag(), 0);
  const std::vector<u8> o = r.drain();
  CHECK_EQ(o.size(), 768);
  CHECK_EQ((r.ctrl() >> 8) & 0x3F, 0x3F);
  int expect[64];
  ref_block(p, (128 << p.idp) + dc_diff, cs, expect);
  int worst = 0;
  for (int k = 0; k < 64; ++k) {
    const int d = std::abs(le16s(o, static_cast<std::size_t>((k / 8) * 16 + k % 8) * 2) - expect[k]);
    worst = d > worst ? d : worst;
  }
  // The five flat blocks after it: DC differential 0 keeps the predictors (luma predictor was changed by block 0).
  return worst;
}

void test_blocks_against_reference() {
  const std::vector<Coef> cs1 = {{0, 1}, {0, -2}, {1, 1}, {2, -1}, {0, 3}};
  const std::vector<Coef> cs2 = {{0, 4}, {1, -2}, {3, 1}, {0, -1}};
  RefParams p;
  p.qscale = 8;
  p.matrix = kDefIntra;
  // zig-zag scan, default intra matrix, quantiser_scale_code 4 -> scale 8
  CHECK(run_intra_case(ctrl_word(0, 0, 0, 0, 0, 1), p, 10, cs1, 4) <= 1);
  CHECK(run_intra_case(ctrl_word(0, 0, 0, 0, 0, 1), p, -20, cs2, 4) <= 1);
  // alternate scan
  RefParams pa = p;
  pa.alt = true;
  CHECK(run_intra_case(ctrl_word(0, 1, 0, 0, 0, 1), pa, 10, cs1, 4) <= 1);
  // the scans really differ: decoding with the wrong scan must disagree with the reference by more than one somewhere
  CHECK(run_intra_case(ctrl_word(0, 1, 0, 0, 0, 1), p, 10, cs1, 4) > 1);
  // escape codes: (run 5, level 100) and (run 0, level -300), which saturates at -2048 after dequantisation
  const std::vector<Coef> esc = {{5, 100}, {0, -300}};
  CHECK(run_intra_case(ctrl_word(0, 0, 0, 0, 0, 1), p, 0, esc, 4) <= 1);
  // intra DC precision 2 (multiplier 2, predictor 512)
  RefParams pd = p;
  pd.idp = 2;
  CHECK(run_intra_case(ctrl_word(2, 0, 0, 0, 0, 1), pd, 17, cs1, 4) <= 1);
  // non-linear quantiser scale: code 10 -> 12
  RefParams pq = p;
  pq.qscale = 12;
  CHECK(run_intra_case(ctrl_word(0, 0, 0, 1, 0, 1), pq, 5, cs2, 10) <= 1);
  // intra_vlc_format 1 (Table B-15)
  const std::vector<Coef> cs15 = {{0, 1}, {1, -1}, {0, 2}};
  CHECK(run_intra_case(ctrl_word(0, 0, 1, 0, 0, 1), p, 3, cs15, 4) <= 1);
  // a loaded intra matrix: byte i of the zig-zag order is 8 + 3 * i
  std::vector<u8> mz(64);
  int mat[64];
  for (int i = 0; i < 64; ++i) {
    mz[static_cast<std::size_t>(i)] = static_cast<u8>(8 + 3 * i);
    mat[kZig[i]] = 8 + 3 * i;
  }
  RefParams pm = p;
  pm.matrix = mat;
  CHECK(run_intra_case(ctrl_word(0, 0, 0, 0, 0, 1), pm, 4, cs1, 4, &mz) <= 1);
  // MPEG-1: /8 and forced odd values, 8-bit escape levels, and quantizer_scale equal to the code (ISO 11172-2), not twice the code
  RefParams p1 = p;
  p1.mpeg1 = true;
  p1.qscale = 4;
  const std::vector<Coef> cs_m1 = {{0, 2}, {1, -3}, {5, 100}, {0, -127}};
  CHECK(run_intra_case(ctrl_word(0, 0, 0, 0, 1, 1), p1, 7, cs_m1, 4) <= 1);
}

// Random sparse blocks (escape-coded where the small table has no code) must stay within one unit of the exact transform.
void test_idct_accuracy() {
  u32 seed = 12345;
  auto rnd = [&seed](u32 n) {
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 8) % n;
  };
  int worst = 0;
  for (int t = 0; t < 40; ++t) {
    std::vector<Coef> cs;
    int idx = 1;
    const int n = 1 + static_cast<int>(rnd(14));
    for (int k = 0; k < n; ++k) {
      const int run = static_cast<int>(rnd(4));
      if (idx + run > 63) break;
      int level = static_cast<int>(rnd(60)) + 1;
      if (rnd(2)) level = -level;
      if (rnd(8) == 0) level *= 20;
      cs.push_back({run, level});
      idx += run + 1;
    }
    RefParams p;
    p.qscale = 2 * (1 + static_cast<int>(rnd(8)));
    p.matrix = kDefIntra;
    const int diff = static_cast<int>(rnd(200)) - 100;
    const int w = run_intra_case(ctrl_word(0, 0, 0, 0, 0, 1), p, diff, cs, static_cast<unsigned>(p.qscale / 2));
    worst = w > worst ? w : worst;
  }
  CHECK(worst <= 1);
}

// Non-intra block: the first coefficient has the short code "1s" for (run 0, level +-1), then the regular table.
void put_non_intra(Bits& w, const std::vector<Coef>& cs) {
  bool first = true;
  for (const Coef& c : cs) {
    const int mag = c.level < 0 ? -c.level : c.level;
    if (first && c.run == 0 && mag == 1) {
      w.bit(1);
      w.bit(c.level < 0);
    } else if (const char* code = vlc14(c.run, mag)) {
      w.str(code);
      w.bit(c.level < 0);
    } else {
      w.str("000001");
      w.put(static_cast<u32>(c.run), 6);
      w.put(static_cast<u32>(c.level) & 0xFFF, 12);
    }
    first = false;
  }
  w.str("10");
}

// The first macroblock of a real MPEG-1 movie (an all-black frame): with the DC predictors reset to 128 the luma differential -128
// makes the first block 0, the later luma blocks (differential 0) stay 0 and the chroma blocks stay at the neutral 128. A decoder
// that adds a level shift of its own shows grey instead of black.
void test_bdec_intra_black_macroblock() {
  Rig r;
  r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
  r.cmd(cmd_bclr(0));
  r.cmd(cmd_bdec(1, 1, 0, 2));
  Bits w;
  put_dc(w, true, -128);
  w.str("10");
  for (unsigned b = 1; b < 6; ++b) {
    put_dc(w, b < 4, 0);
    w.str("10");
  }
  CHECK(r.send(w.bytes()));
  const std::vector<u8> o = r.drain();
  CHECK_EQ(o.size(), 768);
  for (std::size_t k = 0; k < 256; ++k) CHECK_EQ(le16s(o, k * 2), 0);
  for (std::size_t k = 256; k < 384; ++k) CHECK_EQ(le16s(o, k * 2), 128);
}

// BDEC without MBI: coded_block_pattern selects the blocks, residuals are not offset, uncoded blocks are zero.
void test_bdec_non_intra() {
  Rig r;
  r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 2));
  std::vector<u8> mz(64, 20);
  int mat[64];
  for (int i = 0; i < 64; ++i) mat[i] = 20;
  for (int i = 0; i < 10; ++i) {
    mz[static_cast<std::size_t>(i)] = static_cast<u8>(10 + i);
    mat[kZig[i]] = 10 + i;
  }
  r.cmd(cmd_bclr(0));
  r.cmd(cmd_setiq(1));
  CHECK(r.send(mz));
  RefParams p;
  p.intra = false;
  p.qscale = 12;
  p.matrix = mat;
  const std::vector<Coef> a = {{0, 1}, {1, -2}, {0, 4}};
  const std::vector<Coef> b = {{2, -3}, {0, 1}, {1, 25}};
  Bits w;
  w.str("10010");  // coded_block_pattern 48 (Table B-9): the first two luma blocks
  put_non_intra(w, a);
  put_non_intra(w, b);
  r.cmd(cmd_bdec(0, 0, 0, 6));
  CHECK(r.send(w.bytes()));
  CHECK_EQ(r.busy_flag(), 0);
  CHECK_EQ((r.ctrl() >> 8) & 0x3F, 48);
  const std::vector<u8> o = r.drain();
  CHECK_EQ(o.size(), 768);
  int ea[64], eb[64];
  ref_block(p, 0, a, ea);
  ref_block(p, 0, b, eb);
  int worst = 0;
  bool nonzero = false;
  for (int k = 0; k < 64; ++k) {
    worst = std::max(worst, std::abs(le16s(o, static_cast<std::size_t>((k / 8) * 16 + k % 8) * 2) - ea[k]));
    worst = std::max(worst, std::abs(le16s(o, static_cast<std::size_t>((k / 8) * 16 + 8 + k % 8) * 2) - eb[k]));
    nonzero = nonzero || ea[k] != 0;
  }
  CHECK(worst <= 1);
  CHECK(nonzero);
  for (std::size_t k = 128; k < 384; ++k) CHECK_EQ(le16s(o, k * 2), 0);  // luma rows 8 to 15 and the chroma blocks are not coded
}

// BDEC delivers the luma as a 16x16 raster: blocks 0/1 side by side on top, 2/3 below; with DT (field DCT) blocks 0/1 are the even
// lines and 2/3 the odd lines, interleaved. The four luma blocks are flat (28, 28, 78, 78) so the arrangement shows in the values.
void test_bdec_luma_arrangement() {
  for (unsigned dt = 0; dt < 2; ++dt) {
    Rig r;
    r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
    r.cmd(cmd_bclr(0));
    r.cmd(cmd_bdec(1, 1, dt, 2));
    Bits w;
    put_dc(w, true, -100);  // block 0
    w.str("10");
    put_dc(w, true, 0);     // block 1
    w.str("10");
    put_dc(w, true, 50);    // block 2
    w.str("10");
    put_dc(w, true, 0);     // block 3
    w.str("10");
    put_dc(w, false, 0);
    w.str("10");
    put_dc(w, false, 0);
    w.str("10");
    CHECK(r.send(w.bytes()));
    const std::vector<u8> o = r.drain();
    CHECK_EQ(o.size(), 768);
    for (std::size_t y = 0; y < 16; ++y) {
      const int expect = (dt ? (y & 1) : (y >> 3)) ? 78 : 28;
      for (std::size_t x = 0; x < 16; ++x) CHECK_EQ(le16s(o, (y * 16 + x) * 2), expect);
    }
    for (std::size_t k = 256; k < 384; ++k) CHECK_EQ(le16s(o, k * 2), 128);
  }
}

// ---------------------------------------------------------------------------------------------------------- colour conversion

std::vector<u8> csc_input(u8 y, u8 cb, u8 cr) {
  std::vector<u8> d(384);
  for (int i = 0; i < 256; ++i) d[static_cast<std::size_t>(i)] = y;
  for (int i = 0; i < 64; ++i) {
    d[256 + static_cast<std::size_t>(i)] = cb;
    d[320 + static_cast<std::size_t>(i)] = cr;
  }
  return d;
}

void test_csc() {
  // Y 100, Cr 160, Cb 100 except Cb[1] = 200 (pixels x 2..3, y 0..1) and Cb[8] = 128 (pixels x 0..1, y 2..3).
  std::vector<u8> mb = csc_input(100, 100, 160);
  mb[256 + 1] = 200;
  mb[256 + 8] = 128;
  Rig r;
  r.cmd(cmd_bclr(0));
  r.cmd(cmd_csc(0, 0, 2));
  CHECK(r.send(mb));
  CHECK_EQ(r.busy_flag(), 1);               // the second macroblock has not arrived
  CHECK_EQ(r.ipu.output_qwords(), 64);      // the first one is already out
  CHECK(r.send(csc_input(16, 128, 128)));   // black
  CHECK_EQ(r.busy_flag(), 0);
  CHECK_EQ(r.irqs, 2);
  const std::vector<u8> o = r.drain();
  CHECK_EQ(o.size(), 2048);
  auto px = [&](int x, int y) { return le32(o, static_cast<std::size_t>(y * 16 + x) * 4); };
  // (0,0): yy = 149 * 84 = 12516; R = (12516 + 204 * 32 + 64) >> 7 = 149; G = (12516 - 104 * 32 - 50 * -28 + 64) >> 7 = 83;
  //        B = (12516 + 258 * -28 + 64) >> 7 = 41
  CHECK_EQ(px(0, 0), 0x80000000u | (41u << 16) | (83u << 8) | 149u);
  CHECK_EQ(px(1, 1), px(0, 0));
  // (2,0): Cb 200 -> u = 72: G = (12516 - 3328 - 3600 + 64) >> 7 = 44, B = (12516 + 18576 + 64) >> 7 = 243
  CHECK_EQ(px(2, 0), 0x80000000u | (243u << 16) | (44u << 8) | 149u);
  CHECK_EQ(px(3, 1), px(2, 0));
  // (0,2): Cb 128 -> u = 0: G = (12516 - 3328 + 64) >> 7 = 72, B = (12516 + 64) >> 7 = 98
  CHECK_EQ(px(0, 2), 0x80000000u | (98u << 16) | (72u << 8) | 149u);
  // second macroblock: Y 16, neutral chroma
  CHECK_EQ(le32(o, 1024), 0x80000000u);
  CHECK_EQ(le32(o, 1024 + 255 * 4), 0x80000000u);

  // RGB16: pixel (0,0) 149/83/41 -> 18 | 10 << 5 | 5 << 10 | A; plain and dithered ((0,0) adds -4, (1,0) adds 0, (2,0) adds -3)
  {
    Rig q;
    q.cmd(cmd_bclr(0));
    q.cmd(cmd_csc(1, 0, 1));
    CHECK(q.send(mb));
    const std::vector<u8> p16 = q.drain();
    CHECK_EQ(p16.size(), 512);
    CHECK_EQ(static_cast<u16>(le16s(p16, 0)), 0x9552);
    CHECK_EQ(static_cast<u16>(le16s(p16, 4)), 0xF8B2);  // (149, 44, 243) -> 18, 5, 30
    Rig d;
    d.cmd(cmd_bclr(0));
    d.cmd(cmd_csc(1, 1, 1));
    CHECK(d.send(mb));
    const std::vector<u8> pd = d.drain();
    CHECK_EQ(static_cast<u16>(le16s(pd, 0)), 0x9132);  // (145, 79, 37) -> 18, 9, 4
    CHECK_EQ(static_cast<u16>(le16s(pd, 2)), 0x9552);  // offset 0
    CHECK_EQ(static_cast<u16>(le16s(pd, 4)), 0xF8B2);  // (146, 41, 240) -> 18, 5, 30
  }
  // Alpha thresholds (SETTH): all of R, G, B below TH0 -> 0, below TH1 -> 0x40, else 0x80.
  {
    Rig q;
    q.cmd(cmd_setth(150, 0));
    q.cmd(cmd_bclr(0));
    q.cmd(cmd_csc(0, 0, 1));
    CHECK(q.send(mb));
    const std::vector<u8> a = q.drain();
    CHECK_EQ(le32(a, 0) >> 24, 0);      // 149, 83, 41 all below 150
    CHECK_EQ(le32(a, 8) >> 24, 0x80);   // blue is 243
    Rig t;
    t.cmd(cmd_setth(0, 200));
    t.cmd(cmd_bclr(0));
    t.cmd(cmd_csc(0, 0, 1));
    CHECK(t.send(mb));
    const std::vector<u8> b = t.drain();
    CHECK_EQ(le32(b, 0) >> 24, 0x40);
    CHECK_EQ(le32(b, 8) >> 24, 0x80);
    Rig u;
    u.cmd(cmd_setth(0, 200));
    u.cmd(cmd_bclr(0));
    u.cmd(cmd_csc(1, 0, 1));
    CHECK(u.send(mb));
    CHECK_EQ(static_cast<u16>(le16s(u.drain(), 0)), 0x1552);  // 0x40 has no bit 7: the RGB16 alpha bit is 0
  }
}

void test_pack() {
  std::vector<u8> in(1024);
  for (int i = 0; i < 256; ++i) {
    in[static_cast<std::size_t>(i) * 4 + 0] = 0xF8;
    in[static_cast<std::size_t>(i) * 4 + 1] = 0x80;
    in[static_cast<std::size_t>(i) * 4 + 2] = 0x08;
    in[static_cast<std::size_t>(i) * 4 + 3] = 0x80;
  }
  in[7] = 0x7F;  // pixel 1: alpha bit clear
  {
    Rig r;
    r.cmd(cmd_bclr(0));
    r.cmd(cmd_pack(0, 0, 1));
    CHECK(r.send(in));
    const std::vector<u8> o = r.drain();
    CHECK_EQ(o.size(), 512);
    CHECK_EQ(static_cast<u16>(le16s(o, 0)), 0x861F);  // 31 | 16 << 5 | 1 << 10 | A
    CHECK_EQ(static_cast<u16>(le16s(o, 2)), 0x061F);
    CHECK_EQ(r.irqs, 2);
  }
  {
    Rig r;  // dithered: pixel (0,0) is offset by -4: (244, 124, 4) -> 30, 15, 0
    r.cmd(cmd_bclr(0));
    r.cmd(cmd_pack(0, 1, 1));
    CHECK(r.send(in));
    CHECK_EQ(static_cast<u16>(le16s(r.drain(), 0)), 0x81FE);
  }
  {
    // INDX4: the VQ table holds grey i*2 (5 bits) at entry i; a pixel of grey 16 * k is closest to entry k.
    Rig r;
    std::vector<u8> vq(32);
    for (int i = 0; i < 16; ++i) {
      const u16 c = static_cast<u16>((2 * i) | ((2 * i) << 5) | ((2 * i) << 10));
      vq[static_cast<std::size_t>(i) * 2] = static_cast<u8>(c & 0xFF);
      vq[static_cast<std::size_t>(i) * 2 + 1] = static_cast<u8>(c >> 8);
    }
    r.cmd(cmd_bclr(0));
    r.cmd(cmd_setvq());
    CHECK(r.send(vq));
    std::vector<u8> g(1024);
    for (int n = 0; n < 256; ++n) {
      const u8 v = static_cast<u8>(16 * (n % 16));
      g[static_cast<std::size_t>(n) * 4 + 0] = v;
      g[static_cast<std::size_t>(n) * 4 + 1] = v;
      g[static_cast<std::size_t>(n) * 4 + 2] = v;
      g[static_cast<std::size_t>(n) * 4 + 3] = 0x80;
    }
    r.cmd(cmd_pack(1, 0, 1));
    CHECK(r.send(g));
    const std::vector<u8> o = r.drain();
    CHECK_EQ(o.size(), 128);
    for (std::size_t j = 0; j < 128; ++j) CHECK_EQ(o[j], static_cast<u8>(((2 * j) % 16) | (((2 * j + 1) % 16) << 4)));
  }
}

// ----------------------------------------------------------------------------------------------- IDEC: colour, options, resumption

void test_idec_flat() {
  Rig r;
  r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
  r.cmd(cmd_bclr(0));
  r.cmd(cmd_idec(0, 0, 0, 0, 8));
  CHECK_EQ(r.busy_flag(), 1);
  CHECK(r.send(gray_macroblock()));
  CHECK_EQ(r.busy_flag(), 0);
  CHECK_EQ(r.irqs, 2);
  const std::vector<u8> o = r.drain();
  CHECK_EQ(o.size(), 1024);
  // Neutral chroma: R = G = B = (149 * (Y - 16) + 64) >> 7, alpha 0x80.
  auto px = [&](int x, int y) { return le32(o, static_cast<std::size_t>(y * 16 + x) * 4); };
  CHECK_EQ(px(0, 0), 0x80000000u);   // Y 16 -> 0
  CHECK_EQ(px(7, 7), 0x80000000u);
  CHECK_EQ(px(8, 0), 0x80FFFFFFu);   // Y 235: (32631 + 64) >> 7 = 255
  CHECK_EQ(px(15, 7), 0x80FFFFFFu);
  CHECK_EQ(px(0, 8), 0x80808080u);   // Y 126: (16390 + 64) >> 7 = 128
  CHECK_EQ(px(7, 15), 0x80808080u);
  CHECK_EQ(px(8, 8), 0x80828282u);   // Y 128: (16688 + 64) >> 7 = 130
  CHECK_EQ(px(15, 15), 0x80828282u);
  // SGN: R, G and B are offset by 0x80, alpha stays
  Rig s;
  s.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
  s.cmd(cmd_bclr(0));
  s.cmd(cmd_idec(0, 0, 1, 0, 8));
  CHECK(s.send(gray_macroblock()));
  const std::vector<u8> so = s.drain();
  CHECK_EQ(le32(so, 0), 0x80808080u);
  CHECK_EQ(le32(so, 8 * 4), 0x80000000u | 0x7F7F7Fu);
  // RGB16: 16 x 16 x 2 bytes; Y 235 -> 255 -> 31 per component, alpha 1
  Rig h;
  h.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
  h.cmd(cmd_bclr(0));
  h.cmd(cmd_idec(1, 0, 0, 0, 8));
  CHECK(h.send(gray_macroblock()));
  const std::vector<u8> ho = h.drain();
  CHECK_EQ(ho.size(), 512);
  CHECK_EQ(static_cast<u16>(le16s(ho, 0)), 0x8000);
  CHECK_EQ(static_cast<u16>(le16s(ho, 8 * 2)), 0xFFFF);
  CHECK_EQ(static_cast<u16>(le16s(ho, (8 * 16 + 8) * 2)), 0x8000 | (16 << 10) | (16 << 5) | 16);  // 130 >> 3 = 16
}

// The same macroblock delivered one quadword at a time, and after a stall, produces the same bytes and one interrupt per command.
void test_idec_resume() {
  Bits w;
  w.str("1");
  // block 0 with AC coefficients so the macroblock spans more than one quadword
  put_dc(w, true, 12);
  put_coefs(w, {{0, 1}, {0, -2}, {1, 1}, {0, 250}, {3, -200}, {0, 3}, {0, 4}, {2, 1}});
  for (int rep = 0; rep < 3; ++rep) {
    put_dc(w, true, rep - 1);
    put_coefs(w, {{0, 1}, {0, -3}, {5, 300}});
  }
  put_dc(w, false, -3);
  put_coefs(w, {{0, 1}, {0, -300}});
  put_dc(w, false, 4);
  put_coefs(w, {{0, 4}, {1, 1}});
  const std::vector<u8> stream = w.bytes();
  CHECK(stream.size() >= 32);
  Rig whole;
  whole.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
  whole.cmd(cmd_bclr(0));
  whole.cmd(cmd_idec(0, 0, 0, 0, 5));
  CHECK(whole.send(stream));
  CHECK_EQ(whole.busy_flag(), 0);
  const std::vector<u8> expect = whole.drain();
  CHECK_EQ(expect.size(), 1024);

  Rig dribble;
  dribble.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
  dribble.cmd(cmd_bclr(0));
  dribble.cmd(cmd_idec(0, 0, 0, 0, 5));
  const std::size_t qwords = stream.size() / 16;
  for (std::size_t q = 0; q < qwords; ++q) {
    CHECK_EQ(dribble.busy_flag(), 1u);  // still waiting: the macroblock ends in the last quadword
    CHECK(dribble.send(std::vector<u8>(stream.begin() + static_cast<std::ptrdiff_t>(q) * 16, stream.begin() + static_cast<std::ptrdiff_t>(q + 1) * 16)));
    if (q + 1 < qwords) CHECK_EQ(dribble.irqs, 1);
  }
  CHECK_EQ(dribble.busy_flag(), 0u);
  CHECK_EQ(dribble.irqs, 2);
  CHECK_EQ(dribble.ipu.stats().stalls, 1);
  const std::vector<u8> got = dribble.drain();
  CHECK(got == expect);
  // consumed exactly the bits of the macroblock: the rest is zero padding up to the quadword
  CHECK_EQ(dribble.ipu.stats().bytes_consumed, whole.ipu.stats().bytes_consumed);
}

// Field DCT interleaves the luma blocks by lines, a quant-flagged macroblock type carries a 5-bit quantiser code, and DC predictors
// carry over from one macroblock to the next until a slice_start_code is skipped with FDEC.
void test_idec_options_and_dc_prediction() {
  {
    Rig r;
    r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
    r.cmd(cmd_bclr(0));
    r.cmd(cmd_idec(0, 0, 0, 1, 8));  // DTD: dct_type is read from the stream (1 = field)
    CHECK(r.send(gray_macroblock(1)));
    const std::vector<u8> o = r.drain();
    auto px = [&](int x, int y) { return le32(o, static_cast<std::size_t>(y * 16 + x) * 4); };
    CHECK_EQ(px(0, 0), 0x80000000u);  // block 0 (Y 16) on even lines
    CHECK_EQ(px(0, 2), 0x80000000u);
    CHECK_EQ(px(0, 1), 0x80808080u);  // block 2 (Y 126) on odd lines
    CHECK_EQ(px(0, 15), 0x80808080u);
    CHECK_EQ(px(8, 0), 0x80FFFFFFu);  // block 1 (Y 235)
    CHECK_EQ(px(8, 1), 0x80828282u);  // block 3 (Y 128)
    Rig f;  // dct_type 0 in the stream: frame arrangement
    f.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
    f.cmd(cmd_bclr(0));
    f.cmd(cmd_idec(0, 0, 0, 1, 8));
    CHECK(f.send(gray_macroblock(0)));
    const std::vector<u8> fo = f.drain();
    CHECK_EQ(le32(fo, static_cast<std::size_t>(1 * 16) * 4), 0x80000000u);
    CHECK_EQ(le32(fo, static_cast<std::size_t>(8 * 16) * 4), 0x80808080u);
  }
  {
    Rig plain, quant;  // macroblock_type "01" followed by quantiser_scale_code consumes its 5 bits
    for (Rig* r : {&plain, &quant}) {
      r->ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
      r->cmd(cmd_bclr(0));
      r->cmd(cmd_idec(0, 0, 0, 0, 8));
    }
    CHECK(plain.send(gray_macroblock()));
    CHECK(quant.send(gray_macroblock(-1, true)));
    CHECK(plain.drain() == quant.drain());
    CHECK_EQ(plain.ipu.stats().bytes_consumed, 7);  // 62 bits: 1 + (6+7+2) + (7+8+2) + (6+7+2) + (2+2+2) + 2 * (2+2)
    CHECK_EQ(quant.ipu.stats().bytes_consumed, 8);  // 68 bits: the quantiser code adds 5, the type 1
    CHECK_EQ(quant.busy_flag(), 0u);
  }
  auto two = [&](bool slice_header) {
    Rig r;
    r.ipu.write32(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
    Bits w;
    w.str("1");
    put_dc(w, true, -100);  // luma predictor 28
    w.str("10");
    for (unsigned b = 1; b < 6; ++b) {
      put_dc(w, b < 4, 0);  // the other predictors keep their value: neutral colours
      w.str("10");
    }
    const unsigned pad = (8 - w.n % 8) % 8;
    w.align();
    if (slice_header) w.str("00000000 00000000 00000001 00000101");  // slice_start_code 5
    w.str("1");
    put_dc(w, true, 10);
    w.str("10");
    put_flat_blocks(w, 1);
    r.cmd(cmd_bclr(0));
    r.cmd(cmd_idec(0, 0, 0, 0, 8));
    CHECK(r.send(w.bytes()));
    CHECK_EQ(r.drain().size(), 1024);
    if (pad) r.cmd(cmd_fdec(pad));
    if (slice_header) {
      r.cmd(cmd_fdec(0));
      CHECK((r.ctrl() & (1u << 15)) != 0);  // SCD: a start code follows
      CHECK((r.ctrl() & (1u << 14)) == 0);  // ECD: it is a start code, not an error
      r.cmd(cmd_fdec(32));
      CHECK_EQ(r.data() >> 24, 0xEAu);       // macroblock 2 starts "1" (type), "110" (DC size 4), "1010" (+10)
    }
    r.cmd(cmd_idec(0, 0, 0, 0, 8));
    const std::vector<u8> o = r.drain();
    CHECK_EQ(o.size(), 1024);
    return le32(o, 0);
  };
  // Predictor 28 + 10 = 38 -> Y 38 -> grey (149 * 22 + 64) >> 7 = 26.
  CHECK_EQ(two(false), 0x801A1A1Au);
  // After the slice header the predictors restart at 128: Y 138 and neutral chroma, (149 * 122 + 64) >> 7 = 142.
  CHECK_EQ(two(true), 0x808E8E8Eu);
}

void test_start_code_flags() {
  auto flags = [](u8 byte1, u8 code, unsigned fb) {
    Rig r;
    std::vector<u8> s = {0x12, byte1, 0x00, 0x00, 0x01, code, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE};
    r.cmd(cmd_bclr(0));
    CHECK(r.send(s));
    r.cmd(cmd_fdec(fb));
    return (r.ctrl() >> 14) & 3;  // bit 0 ECD, bit 1 SCD
  };
  CHECK_EQ(flags(0x30, 0xB7, 12), 2);   // zero padding to the byte boundary, then 00 00 01 B7: SCD (the sequence end code is a start code)
  CHECK_EQ(flags(0x30, 0xB3, 12), 2);   // sequence_header_code: SCD
  CHECK_EQ(flags(0x34, 0xB7, 12), 0);   // the padding bits are not zero
  CHECK_EQ(flags(0x34, 0xB7, 16), 2);   // byte aligned at the start code
  CHECK_EQ(flags(0x34, 0xB7, 8), 0);
  // After the zero padding, a non-zero value that is not 00 00 01 is an error code (ECD); extra zero bytes are skipped first
  {
    Rig e;
    e.cmd(cmd_bclr(0));
    CHECK(e.send({0x12, 0x30, 0x00, 0x00, 0x02, 0x55, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}));
    e.cmd(cmd_fdec(12));
    CHECK_EQ((e.ctrl() >> 14) & 3, 1);
    Rig z;
    z.cmd(cmd_bclr(0));
    CHECK(z.send({0x12, 0x30, 0x00, 0x00, 0x00, 0x00, 0x01, 0xB7, 0, 0, 0, 0, 0, 0, 0, 0}));
    z.cmd(cmd_fdec(12));
    CHECK_EQ((z.ctrl() >> 14) & 3, 2);
  }
  // BCLR clears both
  Rig r;
  r.cmd(cmd_bclr(0));
  CHECK(r.send({0x00, 0x00, 0x01, 0xB7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}));
  r.cmd(cmd_fdec(0));
  CHECK_EQ((r.ctrl() >> 14) & 3, 2);
  r.cmd(cmd_bclr(0));
  CHECK_EQ((r.ctrl() >> 14) & 3, 0);
  // IPU_TOP shows the code the library polls for
  Rig t;
  t.cmd(cmd_bclr(0));
  CHECK(t.send({0x00, 0x00, 0x01, 0xB3, 0x16, 0x00, 0xF0, 0x13, 0, 0, 0, 0, 0, 0, 0, 0}));
  CHECK_EQ(t.top(), 0x000001B3u);
  t.cmd(cmd_fdec(32));
  CHECK_EQ(t.top(), 0x1600F013u);
}

// ------------------------------------------------------------------------------------------------------ through the EE hardware

constexpr u32 kChcr3 = 0x1000B000, kChcr4 = 0x1000B400, kDStat = 0x1000E010, kFifoOut = 0x10007000, kFifoIn = 0x10007010;
constexpr u32 kSrc = 0x100000, kDst = 0x200000, kChain = 0x180000;

Reg128 q128(const u8* p) {
  Reg128 r;
  std::memcpy(r.b, p, 16);
  return r;
}
u64 tag(u32 qwc, u32 id, u32 addr) { return qwc | (static_cast<u64>(id) << 28) | (static_cast<u64>(addr) << 32); }
u32 stream_bits(const std::vector<u8>& s, std::size_t pos, unsigned n) {
  u32 v = 0;
  for (unsigned i = 0; i < n; ++i) v = (v << 1) | ((s[(pos + i) >> 3] >> (7 - ((pos + i) & 7))) & 1u);
  return v;
}

void test_dma_and_fifo_windows() {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  Gs gs;
  Gif gif(gs);
  Vif1 vif1(mem, gif);
  EeHardware hw(mem, kernel, iop, gs, gif, vif1);
  mem.hardware = &hw;
  static s32 main_id;
  FuncEntry fns[] = {{0x100200, [](Cpu& c) { sys(c, -52, static_cast<u32>(main_id)); }}};
  register_functions(fns, 1);
  kernel.run([&](Cpu& c) {
    main_id = sys(c, 47);
    auto wr = [&](u32 a, u32 v) { hw.write(a, 4, v); };
    auto rd = [&](u32 a) { return static_cast<u32>(hw.read(a, 4)); };
    auto delay = [&] {
      sys(c, 24, 200, 0x100200, 0);
      sys(c, 50);
    };
    auto dma = [&](u32 chcr, u32 madr, u32 qwc) {
      wr(chcr + 0x10, madr);
      wr(chcr + 0x20, qwc);
      wr(chcr, 0x101);
    };
    auto dma_chain = [&](u32 chcr, u32 tadr) {
      wr(chcr + 0x30, tadr);
      wr(chcr, 0x105);
    };

    // 1. A transfer larger than the FIFO waits for commands to make room; the channel finishes when the IPU has taken it all.
    std::vector<u8> pat(16 * 16);
    for (std::size_t i = 0; i < pat.size(); ++i) pat[i] = static_cast<u8>(i * 7 + 3);
    std::memcpy(mem.ptr(kSrc, pat.size()), pat.data(), pat.size());
    wr(kCmd, cmd_bclr(0));
    dma(kChcr4, kSrc, 16);
    delay();
    CHECK((rd(kChcr4) & 0x100) != 0);          // 6 quadwords still waiting for room
    CHECK_EQ(rd(kDStat) & 0x10, 0);
    CHECK_EQ(rd(kCtrl) & 0xF, 8);              // the FIFO is full
    for (int i = 0; i < 13; ++i) wr(kCmd, cmd_fdec(63));  // 819 bits: more than six quadwords
    CHECK_EQ(rd(kCmd), stream_bits(pat, 819, 32));
    CHECK_EQ(rd(kBp) & 0x7F, 819 % 128);
    delay();
    CHECK_EQ(rd(kChcr4) & 0x100, 0);
    CHECK((rd(kDStat) & 0x10) != 0);
    CHECK((kernel.intc_stat() & 0x100) != 0);  // IPU interrupt
    CHECK_EQ(rd(kChcr4 + 0x20), 0);

    // 2. fromIPU armed before the command exists; toIPU then supplies the data and the command runs inside the DMA.
    wr(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
    wr(kCmd, cmd_bclr(0));
    dma(kChcr3, kDst, 64);
    wr(kCmd, cmd_idec(0, 0, 0, 0, 8));
    delay();
    CHECK((rd(kChcr3) & 0x100) != 0);          // nothing to receive yet
    const std::vector<u8> mb = gray_macroblock();
    std::memcpy(mem.ptr(kSrc, mb.size()), mb.data(), mb.size());
    dma(kChcr4, kSrc, static_cast<u32>(mb.size() / 16));
    CHECK_EQ(mem.rd<u32>(kDst + 8 * 4), 0x80FFFFFFu);  // the data is already in memory
    CHECK_EQ(mem.rd<u32>(kDst), 0x80000000u);
    CHECK_EQ(mem.rd<u32>(kDst + (8 * 16 + 8) * 4), 0x80828282u);
    delay();
    CHECK_EQ(rd(kChcr3) & 0x100, 0);
    CHECK_EQ(rd(kChcr4) & 0x100, 0);
    CHECK_EQ(rd(kDStat) & 0x18, 0x18);         // both channels reported
    CHECK_EQ(rd(kCtrl) & kBusy, 0);

    // 3. Chain mode on both channels: CSC input in two segments (cnt tag + ref tag), output in two destinations (ref, refe).
    wr(kDStat, 0x18);
    std::vector<u8> in = csc_input(235, 128, 128);
    for (std::size_t i = 0; i < 256; ++i) in[i] = static_cast<u8>(16 + i % 200);  // grey ramp: Y varies along the macroblock
    std::memcpy(mem.ptr(kSrc + 0x1000, 384), in.data(), 384);
    mem.wr<u64>(kChain + 0x00, tag(8, 1, 0));                  // cnt: 8 quadwords follow the tag
    std::memcpy(mem.ptr(kChain + 0x10, 128), in.data(), 128);
    mem.wr<u64>(kChain + 0x90, tag(16, 3, kSrc + 0x1000 + 128));  // ref: the remaining 16 quadwords elsewhere
    mem.wr<u64>(kChain + 0xA0, tag(0, 7, 0));                  // end
    mem.wr<u64>(kChain + 0x200, tag(32, 3, kDst + 0x4000));    // ref: first 32 output quadwords
    mem.wr<u64>(kChain + 0x210, tag(32, 0, kDst + 0x8000));    // refe: the other 32
    wr(kCmd, cmd_bclr(0));  // the previous macroblock left padding bits in the window
    wr(kCmd, cmd_csc(0, 0, 1));
    dma_chain(kChcr3, kChain + 0x200);
    dma_chain(kChcr4, kChain);
    for (int i = 0; i < 256; ++i) {
      const int y = 16 + i % 200;
      const u32 g = static_cast<u32>((149 * (y - 16) + 64) >> 7);
      const u32 want = 0x80000000u | (g << 16) | (g << 8) | g;
      const u32 at = i < 128 ? kDst + 0x4000 + static_cast<u32>(i) * 4 : kDst + 0x8000 + static_cast<u32>(i - 128) * 4;
      if (mem.rd<u32>(at) != want) {
        CHECK_EQ(mem.rd<u32>(at), want);
        break;
      }
    }
    delay();
    CHECK_EQ(rd(kChcr3) & 0x100, 0);
    CHECK_EQ(rd(kChcr4) & 0x100, 0);
    CHECK_EQ(rd(kDStat) & 0x18, 0x18);
    CHECK_EQ(rd(kChcr4 + 0x30), kChain + 0xB0);  // TADR after the end tag
    // IPU_CTRL is reachable through the CPU's memory interface as well
    CHECK_EQ(mem.rd<u32>(kCtrl) & 0xF, 0);

    // 4. The FIFO windows: quadword writes to 0x10007010 (more than the FIFO holds), reads from 0x10007000.
    wr(kCmd, cmd_bclr(0));
    wr(kCmd, cmd_csc(0, 0, 1));
    for (std::size_t q = 0; q < 24; ++q) hw.write128(kFifoIn, q128(in.data() + q * 16));
    CHECK_EQ(rd(kCtrl) & kBusy, 0);
    CHECK_EQ((rd(kCtrl) >> 4) & 0xF, 8);
    int bad = 0;
    for (int q = 0; q < 64; ++q) {
      const Reg128 r = hw.read128(kFifoOut);
      for (int k = 0; k < 4; ++k) {
        const int i = q * 4 + k;
        const int y = 16 + i % 200;
        const u32 g = static_cast<u32>((149 * (y - 16) + 64) >> 7);
        if (r.w[k] != (0x80000000u | (g << 16) | (g << 8) | g)) ++bad;
      }
    }
    CHECK_EQ(bad, 0);
    CHECK_EQ((rd(kCtrl) >> 4) & 0xF, 0);
    CHECK(hw.stats().find("IPU:") != std::string::npos);
  });
}

// A running channel 4 transfer shows how far it got in MADR, QWC and TADR, stops when STR is cleared and resumes from those registers:
// programs size their stream buffers from them and restart the channel in pieces.
void test_dma_progress_stop_resume() {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  Gs gs;
  Gif gif(gs);
  Vif1 vif1(mem, gif);
  EeHardware hw(mem, kernel, iop, gs, gif, vif1);
  mem.hardware = &hw;
  static s32 main_id;
  FuncEntry fns[] = {{0x100200, [](Cpu& c) { sys(c, -52, static_cast<u32>(main_id)); }}};
  register_functions(fns, 1);
  kernel.run([&](Cpu& c) {
    main_id = sys(c, 47);
    auto wr = [&](u32 a, u32 v) { hw.write(a, 4, v); };
    auto rd = [&](u32 a) { return static_cast<u32>(hw.read(a, 4)); };
    auto delay = [&] {
      sys(c, 24, 200, 0x100200, 0);
      sys(c, 50);
    };
    constexpr u32 kA = kSrc, kB = kSrc + 0x1000;
    std::vector<u8> stream(256);  // two segments of eight quadwords
    for (std::size_t i = 0; i < stream.size(); ++i) stream[i] = static_cast<u8>(i * 13 + 5);
    std::memcpy(mem.ptr(kA, 128), stream.data(), 128);
    std::memcpy(mem.ptr(kB, 128), stream.data() + 128, 128);
    mem.wr<u64>(kChain + 0x00, tag(8, 3, kA));  // ref
    mem.wr<u64>(kChain + 0x10, tag(8, 3, kB));  // ref
    mem.wr<u64>(kChain + 0x20, tag(0, 7, 0));   // end

    // The FIFO takes eight quadwords and the window two: ten have moved, so segment B is two quadwords in.
    wr(kCmd, cmd_bclr(0));
    wr(kChcr4 + 0x30, kChain);
    wr(kChcr4, 0x105);
    delay();
    CHECK((rd(kChcr4) & 0x100) != 0);
    CHECK_EQ(rd(kChcr4 + 0x10), kB + 2 * 16);
    CHECK_EQ(rd(kChcr4 + 0x20), 6);
    CHECK_EQ(rd(kChcr4 + 0x30), kChain + 0x20);  // the end tag is the next one to fetch
    CHECK_EQ((rd(kChcr4) >> 28) & 7, 3);         // the tag being moved is a ref

    // Stop: the registers keep the position and the six quadwords are not delivered.
    const u32 madr = rd(kChcr4 + 0x10), qwc = rd(kChcr4 + 0x20), tadr = rd(kChcr4 + 0x30), chcr = rd(kChcr4);
    wr(kChcr4, chcr & ~0x100u);
    delay();
    CHECK_EQ(rd(kChcr4 + 0x10), madr);
    CHECK_EQ(rd(kChcr4 + 0x20), qwc);
    CHECK_EQ(rd(kChcr4) & 0x100, 0);
    CHECK_EQ(rd(kDStat) & 0x10, 0);
    for (int i = 0; i < 19; ++i) wr(kCmd, cmd_fdec(63));  // 1197 bits: inside what was delivered (1280)
    CHECK_EQ(rd(kCmd), stream_bits(stream, 1197, 32));

    // Resume with the saved registers: the rest of segment B follows, then the end tag finishes the transfer.
    wr(kChcr4 + 0x10, madr);
    wr(kChcr4 + 0x20, qwc);
    wr(kChcr4 + 0x30, tadr);
    wr(kChcr4, chcr);
    delay();
    for (int i = 0; i < 6; ++i) wr(kCmd, cmd_fdec(63));  // 1575 bits: past the point where the transfer stopped
    CHECK_EQ(rd(kCmd), stream_bits(stream, 1575, 32));
    for (int i = 0; i < 7; ++i) wr(kCmd, cmd_fdec(63));
    delay();
    CHECK_EQ(rd(kChcr4) & 0x100, 0);
    CHECK((rd(kDStat) & 0x10) != 0);
    CHECK_EQ(rd(kChcr4 + 0x20), 0);
    CHECK_EQ(rd(kChcr4 + 0x30), kChain + 0x30);

    // The end position is shown once: what the program writes for its next transfer stays when the IPU is used again (a second
    // movie sets up MADR and TADR before it starts the channel).
    wr(kChcr4 + 0x10, 0x00123450);
    wr(kChcr4 + 0x20, 0);
    wr(kChcr4 + 0x30, 0x00234560);
    wr(kCmd, cmd_bclr(0));
    wr(kCmd, cmd_fdec(8));
    delay();
    CHECK_EQ(rd(kChcr4 + 0x10), 0x00123450);
    CHECK_EQ(rd(kChcr4 + 0x30), 0x00234560);
  });
}

// A chain that ends on a refe tag leaves TADR at the tag after it (the data of a ref tag lies elsewhere, so the tag is 16 bytes): a movie
// player that fills a ring of blocks and ends the chain on the last valid one starts its next chain from the TADR it reads there. And
// writing STR again while a transfer is still queued replaces it: the quadwords the old one had not moved never reach the stream.
void test_dma_refe_tadr_and_restart() {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  Gs gs;
  Gif gif(gs);
  Vif1 vif1(mem, gif);
  EeHardware hw(mem, kernel, iop, gs, gif, vif1);
  mem.hardware = &hw;
  static s32 main_id;
  FuncEntry fns[] = {{0x100200, [](Cpu& c) { sys(c, -52, static_cast<u32>(main_id)); }}};
  register_functions(fns, 1);
  kernel.run([&](Cpu& c) {
    main_id = sys(c, 47);
    auto wr = [&](u32 a, u32 v) { hw.write(a, 4, v); };
    auto rd = [&](u32 a) { return static_cast<u32>(hw.read(a, 4)); };
    auto delay = [&] {
      sys(c, 24, 200, 0x100200, 0);
      sys(c, 50);
    };
    constexpr u32 kA = kSrc, kB = kSrc + 0x1000;
    std::vector<u8> stream(128);
    for (std::size_t i = 0; i < stream.size(); ++i) stream[i] = static_cast<u8>(i * 11 + 1);
    std::memcpy(mem.ptr(kA, 64), stream.data(), 64);
    std::memcpy(mem.ptr(kB, 64), stream.data() + 64, 64);
    mem.wr<u64>(kChain + 0x00, tag(4, 3, kA));  // ref
    mem.wr<u64>(kChain + 0x10, tag(4, 0, kB));  // refe: four quadwords at kB, then the end
    wr(kCmd, cmd_bclr(0));
    wr(kChcr4 + 0x30, kChain);
    wr(kChcr4, 0x105);
    delay();
    CHECK_EQ(rd(kChcr4) & 0x100, 0);
    CHECK_EQ(rd(kChcr4 + 0x30), kChain + 0x20);  // the tag after the refe, not past its four quadwords
    for (int i = 0; i < 16; ++i) wr(kCmd, cmd_fdec(32));
    CHECK_EQ(rd(kCmd), stream_bits(stream, 512, 32));  // the refe tag's four quadwords were delivered too

    // A second start while the first still waits for room: only the new data follows what the IPU already holds.
    std::vector<u8> big(16 * 16), next(32);
    for (std::size_t i = 0; i < big.size(); ++i) big[i] = static_cast<u8>(i * 5 + 9);
    for (std::size_t i = 0; i < next.size(); ++i) next[i] = static_cast<u8>(0xA0 + i);
    std::memcpy(mem.ptr(kA, big.size()), big.data(), big.size());
    std::memcpy(mem.ptr(kB, next.size()), next.data(), next.size());
    wr(kCmd, cmd_bclr(0));
    wr(kChcr4 + 0x10, kA);
    wr(kChcr4 + 0x20, 16);
    wr(kChcr4, 0x101);  // sixteen quadwords: the FIFO and the window take ten, six wait
    delay();
    CHECK((rd(kChcr4) & 0x100) != 0);
    wr(kChcr4 + 0x10, kB);  // the player rewinds: the six quadwords still queued are dropped, the new transfer starts at kB
    wr(kChcr4 + 0x20, 2);
    wr(kChcr4, 0x101);
    wr(kCmd, cmd_bclr(0));  // and what the IPU already holds goes
    delay();
    CHECK_EQ(rd(kChcr4) & 0x100, 0);
    wr(kCmd, cmd_fdec(0));
    CHECK_EQ(rd(kCmd), (static_cast<u32>(next[0]) << 24) | (static_cast<u32>(next[1]) << 16) | (static_cast<u32>(next[2]) << 8) | next[3]);
  });
}

// Channel 3 asked for far more than the IPU delivers, into the scratchpad by its own address: the data that comes lands there (not in
// low RAM), the registers show the progress, a stop leaves the rest unmoved, and a request that runs past the end of RAM takes what fits.
void test_dma3_large_requests() {
  Memory mem;
  VirtualClock clock;
  KernelConfig cfg;
  cfg.clock = &clock;
  Kernel kernel(mem, cfg);
  Iop iop(mem, nullptr);
  Gs gs;
  Gif gif(gs);
  Vif1 vif1(mem, gif);
  EeHardware hw(mem, kernel, iop, gs, gif, vif1);
  mem.hardware = &hw;
  static s32 main_id;
  FuncEntry fns[] = {{0x100200, [](Cpu& c) { sys(c, -52, static_cast<u32>(main_id)); }}};
  register_functions(fns, 1);
  kernel.run([&](Cpu& c) {
    main_id = sys(c, 47);
    auto wr = [&](u32 a, u32 v) { hw.write(a, 4, v); };
    auto rd = [&](u32 a) { return static_cast<u32>(hw.read(a, 4)); };
    auto delay = [&] {
      sys(c, 24, 200, 0x100200, 0);
      sys(c, 50);
    };
    const std::vector<u8> mb = gray_macroblock();
    std::memcpy(mem.ptr(kSrc, mb.size()), mb.data(), mb.size());
    const u32 mb_qw = static_cast<u32>(mb.size() / 16);

    // 0. Channel 4 asked for 1 MB from 256 bytes below the end of the scratchpad: those 16 quadwords reach the IPU, then it goes on at the
    //    start of the scratchpad (a ring), and the channel waits for more.
    std::vector<u8> pat(256);
    for (std::size_t i = 0; i < pat.size(); ++i) pat[i] = static_cast<u8>(i * 11 + 1);
    std::memcpy(mem.ptr(0x70003F00u, 256), pat.data(), 256);
    std::vector<u8> pat2(64);  // what follows once the transfer has run off the end of the scratchpad: its start
    for (std::size_t i = 0; i < pat2.size(); ++i) pat2[i] = static_cast<u8>(i * 5 + 9);
    std::memcpy(mem.ptr(0x70000000u, 64), pat2.data(), 64);
    wr(kCmd, cmd_bclr(0));
    wr(kChcr4 + 0x10, 0x70003F00u);
    wr(kChcr4 + 0x20, 0xFFFF);
    wr(kChcr4, 0x101);
    delay();
    for (int i = 0; i < 30; ++i) wr(kCmd, cmd_fdec(63));  // 1890 bits
    CHECK_EQ(rd(kCmd), stream_bits(pat, 1890, 32));
    for (int i = 0; i < 2; ++i) wr(kCmd, cmd_fdec(63));  // 2016 bits
    wr(kCmd, cmd_fdec(32));                              // 2048: the end of the 16 quadwords
    pat.insert(pat.end(), pat2.begin(), pat2.end());
    CHECK_EQ(rd(kCmd), stream_bits(pat, 2048, 32));      // continues at 0x70000000
    CHECK((rd(kChcr4) & 0x100) != 0);
    wr(kChcr4, rd(kChcr4) & ~0x100u);

    // 1. A 1 MB request into the scratchpad (address 0x70000000): one decoded macroblock (64 quadwords) arrives.
    wr(kCtrl, ctrl_word(0, 0, 0, 0, 0, 1));
    wr(kCmd, cmd_bclr(0));
    wr(kChcr3 + 0x10, 0x70000000u);
    wr(kChcr3 + 0x20, 0xFFFF);
    wr(kChcr3, 0x101);
    wr(kCmd, cmd_idec(0, 0, 0, 0, 8));
    wr(kChcr4 + 0x10, kSrc);
    wr(kChcr4 + 0x20, mb_qw);
    wr(kChcr4, 0x101);
    delay();
    CHECK_EQ(mem.rd<u32>(0x70000000u), 0x80000000u);
    CHECK_EQ(mem.rd<u32>(0x70000000u + 8 * 4), 0x80FFFFFFu);
    CHECK_EQ(mem.rd<u32>(0), 0);                                  // not aliased onto low RAM
    CHECK((rd(kChcr3) & 0x100) != 0);                             // still waiting for the rest
    CHECK_EQ(rd(kChcr3 + 0x10), 0x70000000u + 64 * 16);           // MADR and QWC follow the data that arrived
    CHECK_EQ(rd(kChcr3 + 0x20), 0xFFFFu - 64);

    // 2. STR cleared: the channel stops where it is, later output is not delivered, the registers keep the position.
    const u32 madr = rd(kChcr3 + 0x10), qwc = rd(kChcr3 + 0x20);
    wr(kChcr3, rd(kChcr3) & ~0x100u);
    wr(kCmd, cmd_idec(0, 0, 0, 0, 8));
    wr(kChcr4 + 0x10, kSrc);
    wr(kChcr4 + 0x20, mb_qw);
    wr(kChcr4, 0x101);
    delay();
    CHECK_EQ(rd(kChcr3) & 0x100, 0);
    CHECK_EQ(rd(kChcr3 + 0x10), madr);
    CHECK_EQ(rd(kChcr3 + 0x20), qwc);
    CHECK_EQ(mem.rd<u32>(0x70000000u + 64 * 16), 0);              // the second macroblock went nowhere
    CHECK_EQ(rd(kDStat) & 0x8, 0);                                // a stopped transfer reports no completion

    // 3. Resumed with the saved registers it takes the output the IPU still holds.
    wr(kChcr3 + 0x10, madr);
    wr(kChcr3 + 0x20, qwc);
    wr(kChcr3, 0x101);
    delay();
    CHECK(mem.rd<u32>(0x70000000u + 64 * 16) != 0);
    CHECK_EQ(rd(kChcr3 + 0x10), madr + 64 * 16);

    // 4. A request that starts two quadwords below the end of RAM: those two arrive, the rest has nowhere to go.
    wr(kChcr3, rd(kChcr3) & ~0x100u);
    wr(kCmd, cmd_bclr(0));
    wr(kCmd, cmd_idec(0, 0, 0, 0, 8));
    wr(kChcr4 + 0x10, kSrc);
    wr(kChcr4 + 0x20, mb_qw);
    wr(kChcr4, 0x101);
    delay();
    const u32 end = Memory::kRamSize - 32;
    wr(kChcr3 + 0x10, end);
    wr(kChcr3 + 0x20, 0xFFFF);
    wr(kChcr3, 0x101);
    delay();
    CHECK(mem.rd<u32>(end) != 0);
    CHECK_EQ(mem.rd<u32>(end + 7 * 4), mem.rd<u32>(0x70000000u + 7 * 4));  // the first two quadwords of the macroblock decoded again
  });
}

}  // namespace

int main() {
  test_fifo_and_registers();
  test_bclr_fdec_bp_top();
  test_stall_and_resume();
  test_vdec();
  test_idec_flat();
  test_idec_options_and_dc_prediction();
  test_idec_resume();
  test_blocks_against_reference();
  test_idct_accuracy();
  test_bdec_non_intra();
  test_bdec_luma_arrangement();
  test_bdec_intra_black_macroblock();
  test_csc();
  test_pack();
  test_start_code_flags();
  test_dma_and_fifo_windows();
  test_dma_progress_stop_resume();
  test_dma_refe_tadr_and_restart();
  test_dma3_large_requests();
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("ok");
  return 0;
}
