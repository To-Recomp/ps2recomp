// SPDX-License-Identifier: GPL-3.0-or-later
// H.264 slice data: macroblock parsing (CAVLC and CABAC), motion vector prediction, direct modes, inter prediction and reconstruction.
#include <algorithm>
#include <cstdio>
#include <cstdlib>

#include "h264_internal.hpp"

namespace psprt::h264 {

namespace {

const u8 kZx[16] = {0, 1, 0, 1, 2, 3, 2, 3, 0, 1, 0, 1, 2, 3, 2, 3};
const u8 kZy[16] = {0, 0, 1, 1, 0, 0, 1, 1, 2, 2, 3, 3, 2, 2, 3, 3};
// top-right 4x4 block usable inside the macroblock, by z-order index (rows below the first; the first row is handled apart)
const bool kTopRightOk[16] = {true, true, true, false, true, false, true, false, true, true, true, false, true, false, true, false};

inline int median3(int a, int b, int c) { return std::max(std::min(a, b), std::min(std::max(a, b), c)); }
inline int min_positive(int a, int b) { return (a >= 0 && b >= 0) ? std::min(a, b) : std::max(a, b); }
inline u8 clip8(int v) { return static_cast<u8>(v < 0 ? 0 : v > 255 ? 255 : v); }

struct SubShape {
  int n;
  int x[4], y[4], w[4], h[4];
};
const SubShape kSub[4] = {{1, {0}, {0}, {2}, {2}},
                          {2, {0, 0}, {0, 1}, {2, 2}, {1, 1}},
                          {2, {0, 1}, {0, 0}, {1, 1}, {2, 2}},
                          {4, {0, 1, 0, 1}, {0, 0, 1, 1}, {1, 1, 1, 1}, {1, 1, 1, 1}}};
// B sub_mb_type 1..12: shape, prediction mask (1 L0, 2 L1, 3 Bi)
const int kBSub[13][2] = {{0, 0}, {0, 1}, {0, 2}, {0, 3}, {1, 1}, {2, 1}, {1, 2}, {2, 2}, {1, 3}, {2, 3}, {3, 1}, {3, 2}, {3, 3}};
// B mb_type 4..21 pairs of prediction masks
const int kBPair[9][2] = {{1, 1}, {2, 2}, {1, 2}, {2, 1}, {1, 3}, {2, 3}, {3, 1}, {3, 2}, {3, 3}};

}  // namespace

struct Decoder::Impl::MbType {
  int cat = 0;  // 0 I_NxN, 1 Intra16x16, 2 I_PCM, 3 inter, 4 B_Direct_16x16
  int i16_pred = 0, i16_chroma = 0, i16_luma = 0;
  int shape = 0;  // 0 16x16, 1 16x8, 2 8x16, 3 8x8
  int pm[2] = {0, 0};
  bool ref0 = false;
};

// ---------------------------------------------------------------------------------------------------------------------------------
// Slice level setup
// ---------------------------------------------------------------------------------------------------------------------------------
void Decoder::Impl::setup_implicit_weights() {
  int n0 = rl_n[0], n1 = rl_n[1];
  for (int i = 0; i < n0; ++i)
    for (int j = 0; j < n1; ++j) {
      int w1 = 32;
      const Pic* p0 = rl[0][i];
      const Pic* p1 = rl[1][j];
      if (p0->ref_state != 2 && p1->ref_state != 2) {
        int tb = std::clamp(cur->poc - p0->poc, -128, 127);
        int td = std::clamp(p1->poc - p0->poc, -128, 127);
        if (td != 0) {
          int tx = (16384 + std::abs(td / 2)) / td;
          int dsf = std::clamp((tb * tx + 32) >> 6, -1024, 1023);
          int w = dsf >> 2;
          if (w >= -64 && w <= 128) w1 = w;
        }
      }
      implicit_w1[i][j] = static_cast<s8>(w1);
    }
}

bool Decoder::Impl::decode_slice_data() {
  const SliceHeader& s = sh;
  slice_num = slice_count++;
  SliceDeblock sd;
  sd.disable = static_cast<u8>(s.disable_deblock);
  sd.alpha = static_cast<s8>(s.alpha_off);
  sd.beta = static_cast<s8>(s.beta_off);
  sd.cb_off = static_cast<s8>(pps->chroma_qp_offset[0]);
  sd.cr_off = static_cast<s8>(pps->chroma_qp_offset[1]);
  slice_dbk.push_back(sd);
  setup_dequant();
  bslice = s.type == 1;
  wp_explicit = s.explicit_weights;
  wp_implicit = bslice && pps->weighted_bipred_idc == 2;
  if (wp_implicit) setup_implicit_weights();
  use_cabac = pps->cabac;
  qp = s.qp;
  last_dqp = 0;
  const int nmb = mbw * mbh;
  int addr = s.first_mb;
  bool ok = true;

  if (use_cabac) {
    size_t bytepos = (s.data_bit_pos + 7) >> 3;
    if (bytepos >= slice_data_size) return false;
    cabac_base = bytepos;
    cabac.init(slice_data_bytes + bytepos, slice_data_size - bytepos);
    cabac_init_contexts(cctx, s.qp, s.type == 2 ? -1 : s.cabac_init_idc);
    for (;;) {
      if (addr >= nmb) {
        ok = false;
        break;
      }
      begin_mb(addr);
      bool skip = false;
      if (s.type != 2) {
        int inc = (avail_a && mbi[addr - 1].kind != kMbSkip) + (avail_b && mbi[addr - mbw].kind != kMbSkip);
        skip = cabac.decode(cctx[(bslice ? 24 : 11) + inc]);
      }
      if (!macroblock(skip)) {
        mbi[addr].slice = -1;
        ok = false;
        break;
      }
      ++mbs_decoded;
      ++addr;
      if (cabac.terminate()) break;
      if (cabac.overrun()) {
        ok = false;
        break;
      }
    }
  } else {
    bool more = true;
    while (more) {
      if (s.type != 2) {
        u32 run = br.ue();
        if (br.overrun() || addr + run > static_cast<u32>(nmb)) {
          ok = false;
          break;
        }
        for (u32 i = 0; i < run; ++i) {
          begin_mb(addr);
          macroblock(true);
          ++mbs_decoded;
          ++addr;
        }
        if (run > 0) {
          more = br.more_rbsp_data();
          if (!more) break;
        }
      }
      if (addr >= nmb) {
        ok = false;
        break;
      }
      begin_mb(addr);
      if (!macroblock(false)) {
        mbi[addr].slice = -1;
        ok = false;
        break;
      }
      ++mbs_decoded;
      ++addr;
      more = br.more_rbsp_data();
      if (br.overrun()) {
        ok = false;
        break;
      }
    }
  }
  return ok;
}

void Decoder::Impl::begin_mb(int addr) {
  mb_addr = addr;
  mb_x = addr % mbw;
  mb_y = addr / mbw;
  cmb = &mbi[addr];
  *cmb = MbInfo();
  cmb->slice = slice_num;
  avail_a = mb_x > 0 && mbi[addr - 1].slice == slice_num;
  avail_b = mb_y > 0 && mbi[addr - mbw].slice == slice_num;
  avail_c = mb_y > 0 && mb_x + 1 < mbw && mbi[addr - mbw + 1].slice == slice_num;
  avail_d = mb_x > 0 && mb_y > 0 && mbi[addr - mbw - 1].slice == slice_num;
  bool ci = pps->constrained_intra;
  ia_a = avail_a && (!ci || mbi[addr - 1].intra());
  ia_b = avail_b && (!ci || mbi[addr - mbw].intra());
  ia_c = avail_c && (!ci || mbi[addr - mbw + 1].intra());
  ia_d = avail_d && (!ci || mbi[addr - mbw - 1].intra());
  for (int r = 0; r < 4; ++r) {
    size_t g = size_t(mb_y * 4 + r) * w4 + mb_x * 4;
    std::memset(&nnz[g], 0, 4);
    std::memset(&ipred[g], 2, 4);
    if (use_cabac) {
      std::memset(&mvd[0][g * 2], 0, 8);
      std::memset(&mvd[1][g * 2], 0, 8);
    }
  }
  for (int c = 0; c < 2; ++c)
    for (int r = 0; r < 2; ++r) std::memset(&nnz_c[c][size_t(mb_y * 2 + r) * (w4 / 2) + mb_x * 2], 0, 2);
  mb_direct = 0;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Motion data helpers
// ---------------------------------------------------------------------------------------------------------------------------------
int Decoder::Impl::neighbour_ref(int list, int ax, int ay, Pic::Mv& mv) {
  mv = Pic::Mv{0, 0};
  if (ax < 0 || ay < 0 || ax >= w4 || ay >= h4) return -2;
  int a = (ay >> 2) * mbw + (ax >> 2);
  if (a != mb_addr && mbi[a].slice != slice_num) return -2;
  size_t g = size_t(ay) * w4 + ax;
  int r = cur->ref[list][g];
  if (r == -2) return -2;
  mv = cur->mv[list][g];
  return r;
}

void Decoder::Impl::set_motion(int list, int bx, int by, int bw, int bh, int ref, int mx, int my) {
  s32 id = -1;
  if (ref >= 0) id = rl[list][ref < rl_n[list] ? ref : 0]->id;
  Pic::Mv mv{static_cast<s16>(ref >= 0 ? mx : 0), static_cast<s16>(ref >= 0 ? my : 0)};
  for (int y = 0; y < bh; ++y) {
    size_t g = size_t(mb_y * 4 + by + y) * w4 + mb_x * 4 + bx;
    for (int x = 0; x < bw; ++x) {
      cur->ref[list][g + x] = static_cast<s8>(ref);
      cur->mv[list][g + x] = mv;
      cur->refid[list][g + x] = id;
    }
  }
}

void Decoder::Impl::pred_mv(int list, int bx, int by, int bw, int ref, int dir, int part, int& mx, int& my) {
  int ax = mb_x * 4 + bx, ay = mb_y * 4 + by;
  Pic::Mv a, b, c;
  int ra = neighbour_ref(list, ax - 1, ay, a);
  int rb = neighbour_ref(list, ax, ay - 1, b);
  int rc = neighbour_ref(list, ax + bw, ay - 1, c);
  if (rc == -2) rc = neighbour_ref(list, ax - 1, ay - 1, c);
  if (dir == 1) {
    if (part == 0 ? rb == ref : ra == ref) {
      const Pic::Mv& m = part == 0 ? b : a;
      mx = m.x;
      my = m.y;
      return;
    }
  } else if (dir == 2) {
    if (part == 0 ? ra == ref : rc == ref) {
      const Pic::Mv& m = part == 0 ? a : c;
      mx = m.x;
      my = m.y;
      return;
    }
  }
  if (rb == -2 && rc == -2 && ra != -2) {
    b = c = a;
    rb = rc = ra;
  }
  int match = (ra == ref) + (rb == ref) + (rc == ref);
  if (match == 1) {
    const Pic::Mv& m = ra == ref ? a : rb == ref ? b : c;
    mx = m.x;
    my = m.y;
    return;
  }
  mx = median3(a.x, b.x, c.x);
  my = median3(a.y, b.y, c.y);
}

void Decoder::Impl::pred_mv_skip(int& mx, int& my) {
  int ax = mb_x * 4, ay = mb_y * 4;
  Pic::Mv a, b;
  int ra = neighbour_ref(0, ax - 1, ay, a);
  int rb = neighbour_ref(0, ax, ay - 1, b);
  if (ra == -2 || rb == -2 || (ra == 0 && a.x == 0 && a.y == 0) || (rb == 0 && b.x == 0 && b.y == 0)) {
    mx = my = 0;
    return;
  }
  pred_mv(0, 0, 0, 4, 0, 0, 0, mx, my);
}

// Direct prediction (8.4.1.2) for the 8x8 blocks in `mask`; the result goes to dref/dmv (per 4x4 cell of the macroblock).
void Decoder::Impl::direct_motion(int mask) {
  const Pic* col = rl[1][0];
  auto col_info = [&](int cx, int cy, int& cref, Pic::Mv& cmv, s32& crefid) {
    size_t g = size_t(mb_y * 4 + cy) * w4 + mb_x * 4 + cx;
    if (col->ref[0][g] >= 0) {
      cref = col->ref[0][g];
      cmv = col->mv[0][g];
      crefid = col->refid[0][g];
    } else if (col->ref[1][g] >= 0) {
      cref = col->ref[1][g];
      cmv = col->mv[1][g];
      crefid = col->refid[1][g];
    } else {
      cref = -1;
      cmv = Pic::Mv{0, 0};
      crefid = -1;
    }
  };
  bool inference = asps.direct_8x8_inference;
  if (sh.direct_spatial) {
    int ref[2];
    int mv[2][2] = {};
    for (int l = 0; l < 2; ++l) {
      int ax = mb_x * 4, ay = mb_y * 4;
      Pic::Mv m;
      int ra = neighbour_ref(l, ax - 1, ay, m);
      int rb = neighbour_ref(l, ax, ay - 1, m);
      int rc = neighbour_ref(l, ax + 4, ay - 1, m);
      if (rc == -2) rc = neighbour_ref(l, ax - 1, ay - 1, m);
      ref[l] = min_positive(ra, min_positive(rb, rc));
    }
    bool zero_pred = ref[0] < 0 && ref[1] < 0;
    if (zero_pred) {
      ref[0] = ref[1] = 0;
    } else {
      for (int l = 0; l < 2; ++l) {
        if (ref[l] >= 0) pred_mv(l, 0, 0, 4, ref[l], 0, 0, mv[l][0], mv[l][1]);
        else ref[l] = -1;
      }
    }
    bool col_short = col->ref_state != 2;
    for (int b8 = 0; b8 < 4; ++b8) {
      if (!(mask >> b8 & 1)) continue;
      for (int k = 0; k < 4; ++k) {
        int cx = (b8 & 1) * 2 + (k & 1), cy = (b8 >> 1) * 2 + (k >> 1);
        int cell = cy * 4 + cx;
        bool colzero = false;
        if (col_short && !zero_pred) {
          int ccx = inference ? (b8 & 1) * 3 : cx, ccy = inference ? (b8 >> 1) * 3 : cy;
          int cr;
          Pic::Mv cm;
          s32 cid;
          col_info(ccx, ccy, cr, cm, cid);
          colzero = cr == 0 && cm.x >= -1 && cm.x <= 1 && cm.y >= -1 && cm.y <= 1;
        }
        for (int l = 0; l < 2; ++l) {
          dref[l][cell] = static_cast<s8>(ref[l]);
          bool zero = ref[l] < 0 || zero_pred || (ref[l] == 0 && colzero);
          dmv[l][cell] = Pic::Mv{static_cast<s16>(zero ? 0 : mv[l][0]), static_cast<s16>(zero ? 0 : mv[l][1])};
        }
      }
    }
    return;
  }
  // temporal
  const Pic* p1 = rl[1][0];
  for (int b8 = 0; b8 < 4; ++b8) {
    if (!(mask >> b8 & 1)) continue;
    for (int k = 0; k < 4; ++k) {
      int cx = (b8 & 1) * 2 + (k & 1), cy = (b8 >> 1) * 2 + (k >> 1);
      int cell = cy * 4 + cx;
      int ccx = inference ? (b8 & 1) * 3 : cx, ccy = inference ? (b8 >> 1) * 3 : cy;
      int cr;
      Pic::Mv cm;
      s32 cid;
      col_info(ccx, ccy, cr, cm, cid);
      int r0 = 0;
      if (cr >= 0) {
        for (int i = 0; i < rl_n[0]; ++i)
          if (rl[0][i]->id == cid) {
            r0 = i;
            break;
          }
      } else {
        cm = Pic::Mv{0, 0};
      }
      const Pic* p0 = rl[0][r0];
      int mx0, my0, mx1, my1;
      int td = std::clamp(p1->poc - p0->poc, -128, 127);
      if (p0->ref_state == 2 || td == 0) {
        mx0 = cm.x;
        my0 = cm.y;
        mx1 = my1 = 0;
      } else {
        int tb = std::clamp(cur->poc - p0->poc, -128, 127);
        int tx = (16384 + std::abs(td / 2)) / td;
        int dsf = std::clamp((tb * tx + 32) >> 6, -1024, 1023);
        mx0 = (dsf * cm.x + 128) >> 8;
        my0 = (dsf * cm.y + 128) >> 8;
        mx1 = mx0 - cm.x;
        my1 = my0 - cm.y;
      }
      dref[0][cell] = static_cast<s8>(r0);
      dref[1][cell] = 0;
      dmv[0][cell] = Pic::Mv{static_cast<s16>(mx0), static_cast<s16>(my0)};
      dmv[1][cell] = Pic::Mv{static_cast<s16>(mx1), static_cast<s16>(my1)};
    }
  }
}

void Decoder::Impl::write_direct(int b8, int list) {
  for (int k = 0; k < 4; ++k) {
    int cx = (b8 & 1) * 2 + (k & 1), cy = (b8 >> 1) * 2 + (k >> 1);
    int cell = cy * 4 + cx;
    set_motion(list, cx, cy, 1, 1, dref[list][cell], dmv[list][cell].x, dmv[list][cell].y);
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Syntax elements
// ---------------------------------------------------------------------------------------------------------------------------------
namespace {

// intra mb_type of CABAC, `base` is the context of the prefix bin (3 for I slices, 17 for the suffix in P, 32 in B)
int cabac_intra_mb_type(Cabac& c, u8* ctx, int base, bool intra_slice, int inc) {
  u8* st = ctx + base;
  if (intra_slice) {
    if (!c.decode(st[inc])) return 0;
    st += 2;
  } else {
    if (!c.decode(st[0])) return 0;
  }
  if (c.terminate()) return 25;
  int t = 1;
  t += 12 * c.decode(st[1]);
  if (c.decode(st[2])) t += 4 + 4 * c.decode(st[2 + intra_slice]);
  t += 2 * c.decode(st[3 + intra_slice]);
  t += c.decode(st[3 + 2 * intra_slice]);
  return t;
}

}  // namespace

bool Decoder::Impl::read_mb_type(MbType& t) {
  int raw;
  const int st = sh.type;
  if (!use_cabac) {
    raw = static_cast<int>(br.ue());
  } else if (st == 2) {
    int inc = (avail_a && mbi[mb_addr - 1].kind != kMbI4x4) + (avail_b && mbi[mb_addr - mbw].kind != kMbI4x4);
    raw = cabac_intra_mb_type(cabac, cctx, 3, true, inc);
  } else if (st == 0) {
    if (!cabac.decode(cctx[14])) {
      if (!cabac.decode(cctx[15])) raw = 3 * cabac.decode(cctx[16]);
      else raw = 2 - cabac.decode(cctx[17]);
    } else {
      raw = 5 + cabac_intra_mb_type(cabac, cctx, 17, false, 0);
    }
  } else {
    int inc = (avail_a && !(mbi[mb_addr - 1].direct & 16)) + (avail_b && !(mbi[mb_addr - mbw].direct & 16));
    if (!cabac.decode(cctx[27 + inc])) {
      raw = 0;
    } else if (!cabac.decode(cctx[27 + 3])) {
      raw = 1 + cabac.decode(cctx[27 + 5]);
    } else {
      int bits = cabac.decode(cctx[27 + 4]) << 3;
      bits |= cabac.decode(cctx[27 + 5]) << 2;
      bits |= cabac.decode(cctx[27 + 5]) << 1;
      bits |= cabac.decode(cctx[27 + 5]);
      if (bits < 8) raw = bits + 3;
      else if (bits == 13) raw = 23 + cabac_intra_mb_type(cabac, cctx, 32, false, 0);
      else if (bits == 14) raw = 11;
      else if (bits == 15) raw = 22;
      else {
        bits = (bits << 1) | cabac.decode(cctx[27 + 5]);
        raw = bits - 4;
      }
    }
  }
  if (raw < 0) return false;
  int it = -1;
  if (st == 2) it = raw;
  else if (st == 0) {
    if (raw >= 5) it = raw - 5;
  } else if (raw >= 23) {
    it = raw - 23;
  }
  if (it >= 0) {
    if (it > 25) return false;
    if (it == 0) t.cat = 0;
    else if (it == 25) t.cat = 2;
    else {
      t.cat = 1;
      int v = it - 1;
      t.i16_pred = v & 3;
      t.i16_chroma = (v >> 2) % 3;
      t.i16_luma = v >= 12 ? 15 : 0;
    }
    return true;
  }
  t.cat = 3;
  if (st == 0) {
    if (raw > 4) return false;
    t.shape = raw == 4 ? 3 : raw;
    t.ref0 = raw == 4;
    t.pm[0] = t.pm[1] = 1;
    return true;
  }
  if (raw == 0) {
    t.cat = 4;
  } else if (raw <= 3) {
    t.shape = 0;
    t.pm[0] = raw;
  } else if (raw == 22) {
    t.shape = 3;
  } else if (raw <= 21) {
    t.shape = (raw & 1) ? 2 : 1;
    t.pm[0] = kBPair[(raw - 4) >> 1][0];
    t.pm[1] = kBPair[(raw - 4) >> 1][1];
  } else {
    return false;
  }
  return true;
}

int Decoder::Impl::read_sub_mb_type() {
  if (!use_cabac) {
    u32 v = br.ue();
    return v > (bslice ? 12u : 3u) ? -1 : static_cast<int>(v);
  }
  if (!bslice) {
    if (cabac.decode(cctx[21])) return 0;
    if (!cabac.decode(cctx[22])) return 1;
    if (cabac.decode(cctx[23])) return 2;
    return 3;
  }
  if (!cabac.decode(cctx[36])) return 0;
  if (!cabac.decode(cctx[37])) return 1 + cabac.decode(cctx[39]);
  int type = 3;
  if (cabac.decode(cctx[38])) {
    if (cabac.decode(cctx[39])) return 11 + cabac.decode(cctx[39]);
    type += 4;
  }
  type += 2 * cabac.decode(cctx[39]);
  type += cabac.decode(cctx[39]);
  return type;
}

int Decoder::Impl::read_ref_idx(int list, int bx, int by) {
  int nmax = sh.num_ref_idx[list];
  if (nmax <= 1) return 0;
  if (!use_cabac) {
    u32 v = br.te(nmax - 1);
    return v >= static_cast<u32>(nmax) ? -1 : static_cast<int>(v);
  }
  auto gt0 = [&](int nbx, int nby) -> int {
    // nbx, nby: cell relative to this macroblock (may be -1)
    if (nbx >= 0 && nby >= 0) {
      int b8 = (nby >> 1) * 2 + (nbx >> 1);
      return mb_ref[list][b8] > 0 && !(mb_direct >> b8 & 1);
    }
    int a;
    int cx = nbx, cy = nby;
    if (nbx < 0) {
      if (!avail_a) return 0;
      a = mb_addr - 1;
      cx = 3;
    } else {
      if (!avail_b) return 0;
      a = mb_addr - mbw;
      cy = 3;
    }
    int b8 = (cy >> 1) * 2 + (cx >> 1);
    size_t g = size_t(((a / mbw) * 4) + cy) * w4 + (a % mbw) * 4 + cx;
    return cur->ref[list][g] > 0 && !(mbi[a].direct >> b8 & 1);
  };
  int ctx = gt0(bx - 1, by) + 2 * gt0(bx, by - 1);
  int ref = 0;
  while (cabac.decode(cctx[54 + ctx])) {
    ++ref;
    ctx = (ctx >> 2) + 4;
    if (ref >= nmax) return -1;
  }
  return ref < nmax ? ref : -1;
}

void Decoder::Impl::read_mvd(int list, int bx, int by, int bw, int bh, int& dx, int& dy) {
  if (!use_cabac) {
    dx = br.se();
    dy = br.se();
    return;
  }
  auto nb_abs = [&](int comp, int nbx, int nby) -> int {
    int a;
    int cx = nbx, cy = nby;
    if (nbx < 0) {
      if (!avail_a) return 0;
      a = mb_addr - 1;
      cx = 3;
    } else if (nby < 0) {
      if (!avail_b) return 0;
      a = mb_addr - mbw;
      cy = 3;
    } else {
      a = mb_addr;
    }
    size_t g = size_t(((a / mbw) * 4) + cy) * w4 + (a % mbw) * 4 + cx;
    return mvd[list][g * 2 + comp];
  };
  int out[2];
  for (int comp = 0; comp < 2; ++comp) {
    int sum = nb_abs(comp, bx - 1, by) + nb_abs(comp, bx, by - 1);
    int base = comp ? 47 : 40;
    int inc = sum < 3 ? 0 : sum > 32 ? 2 : 1;
    int v = 0;
    if (cabac.decode(cctx[base + inc])) {
      int ctx = base + 3;
      v = 1;
      while (v < 9 && cabac.decode(cctx[ctx])) {
        if (v < 4) ++ctx;
        ++v;
      }
      if (v >= 9) {
        int k = 3;
        while (cabac.bypass()) {
          v += 1 << k;
          if (++k > 24) break;
        }
        while (k--) v += cabac.bypass() << k;
      }
      if (cabac.bypass()) v = -v;
    }
    out[comp] = v;
    int av = std::min(std::abs(v), 255);
    for (int y = 0; y < bh; ++y)
      for (int x = 0; x < bw; ++x) mvd[list][(size_t(mb_y * 4 + by + y) * w4 + mb_x * 4 + bx + x) * 2 + comp] = static_cast<u8>(av);
  }
  dx = out[0];
  dy = out[1];
}

int Decoder::Impl::read_cbp(bool intra) {
  if (!use_cabac) {
    u32 v = br.ue();
    if (v >= 48) return -1;
    return intra ? kCbpIntra[v] : kCbpInter[v];
  }
  int cbp = 0;
  for (int b8 = 0; b8 < 4; ++b8) {
    int bxl = (b8 & 1), byl = (b8 >> 1);
    int a_bit, b_bit;
    if (bxl) a_bit = cbp >> (b8 - 1) & 1;
    else a_bit = avail_a ? (mbi[mb_addr - 1].cbp >> (b8 + 1) & 1) : 1;
    if (byl) b_bit = cbp >> (b8 - 2) & 1;
    else b_bit = avail_b ? (mbi[mb_addr - mbw].cbp >> (b8 + 2) & 1) : 1;
    int ctx = 73 + (a_bit == 0) + 2 * (b_bit == 0);
    cbp |= cabac.decode(cctx[ctx]) << b8;
  }
  int ca = avail_a ? (mbi[mb_addr - 1].cbp >> 4) : 0;
  int cb = avail_b ? (mbi[mb_addr - mbw].cbp >> 4) : 0;
  int chroma = 0;
  if (cabac.decode(cctx[77 + (ca != 0) + 2 * (cb != 0)])) {
    chroma = 1 + cabac.decode(cctx[77 + 4 + (ca == 2) + 2 * (cb == 2)]);
  }
  return cbp | (chroma << 4);
}

bool Decoder::Impl::read_qp_delta(int& d) {
  if (!use_cabac) {
    d = br.se();
  } else {
    int ctx = last_dqp != 0 ? 1 : 0;
    int k = 0;
    while (cabac.decode(cctx[60 + ctx])) {
      ctx = 2 + (ctx >> 1);
      if (++k > 104) return false;
    }
    d = (k & 1) ? (k + 1) >> 1 : -(k >> 1);
  }
  last_dqp = d;
  if (d < -26 || d > 25) return false;
  qp = (qp + d + 52) % 52;
  return true;
}

int Decoder::Impl::read_chroma_mode() {
  if (!use_cabac) {
    u32 v = br.ue();
    return v > 3 ? -1 : static_cast<int>(v);
  }
  int inc = (avail_a && mbi[mb_addr - 1].chroma_mode != 0) + (avail_b && mbi[mb_addr - mbw].chroma_mode != 0);
  if (!cabac.decode(cctx[64 + inc])) return 0;
  if (!cabac.decode(cctx[64 + 3])) return 1;
  return 2 + cabac.decode(cctx[64 + 3]);
}

bool Decoder::Impl::read_intra4x4_modes() {
  for (int z = 0; z < 16; ++z) {
    int bx = kZx[z], by = kZy[z];
    int flag, rem = 0;
    if (!use_cabac) {
      flag = br.read1();
      if (!flag) rem = br.read(3);
    } else {
      flag = cabac.decode(cctx[68]);
      if (!flag) {
        rem = cabac.decode(cctx[69]);
        rem |= cabac.decode(cctx[69]) << 1;
        rem |= cabac.decode(cctx[69]) << 2;
      }
    }
    auto nb_mode = [&](int nbx, int nby) -> int {  // -1: dcPredModePredictedFlag
      int a;
      int cx = nbx, cy = nby;
      if (nbx < 0) {
        if (!avail_a) return -1;
        a = mb_addr - 1;
        cx = 3;
      } else if (nby < 0) {
        if (!avail_b) return -1;
        a = mb_addr - mbw;
        cy = 3;
      } else {
        a = mb_addr;
      }
      if (a != mb_addr && !mbi[a].intra() && pps->constrained_intra) return -1;
      return ipred[size_t(((a / mbw) * 4) + cy) * w4 + (a % mbw) * 4 + cx];
    };
    int ma = nb_mode(bx - 1, by), mb = nb_mode(bx, by - 1);
    int pred = (ma < 0 || mb < 0) ? 2 : std::min(ma, mb);
    int mode = flag ? pred : (rem < pred ? rem : rem + 1);
    ipred[size_t(mb_y * 4 + by) * w4 + mb_x * 4 + bx] = static_cast<s8>(mode);
  }
  return true;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Residual
// ---------------------------------------------------------------------------------------------------------------------------------
namespace {

int cabac_residual(Cabac& c, u8* ctx, int cat, s16* lv, int n) {
  static const int kSig[5] = {0, 15, 29, 44, 47};
  static const int kAbs[5] = {0, 10, 20, 30, 39};
  const int sig_base = 105 + kSig[cat], last_base = 166 + kSig[cat], abs_base = 227 + kAbs[cat];
  int idx[16];
  int cnt = 0;
  bool last = false;
  for (int i = 0; i < n - 1; ++i) {
    int inc = cat == 3 ? std::min(i, 2) : i;
    if (c.decode(ctx[sig_base + inc])) {
      idx[cnt++] = i;
      if (c.decode(ctx[last_base + inc])) {
        last = true;
        break;
      }
    }
  }
  if (!last) idx[cnt++] = n - 1;
  for (int i = 0; i < n; ++i) lv[i] = 0;
  int eq1 = 0, gt1 = 0;
  for (int k = cnt - 1; k >= 0; --k) {
    int inc0 = gt1 != 0 ? 0 : std::min(4, 1 + eq1);
    int absv;
    if (!c.decode(ctx[abs_base + inc0])) {
      absv = 1;
      ++eq1;
    } else {
      int incn = 5 + std::min(4 - (cat == 3 ? 1 : 0), gt1);
      int m1 = 1;
      while (m1 < 14 && c.decode(ctx[abs_base + incn])) ++m1;
      if (m1 >= 14) {
        int k0 = 0;
        while (c.bypass()) {
          m1 += 1 << k0;
          if (++k0 > 24) return -1;
        }
        while (k0--) m1 += c.bypass() << k0;
      }
      absv = m1 + 1;
      ++gt1;
    }
    int sign = c.bypass();
    lv[idx[k]] = static_cast<s16>(sign ? -absv : absv);
  }
  return cnt;
}

}  // namespace

int Decoder::Impl::read_residual_block(int cat, int comp, int bx, int by, int max_coeff, s16* lv) {
  const bool chroma_ac = cat == 4;
  if (!use_cabac) {
    int nC = -1;
    if (cat != 3) {
      const u8* grid;
      int stride, gx, gy;
      if (chroma_ac) {
        grid = nnz_c[comp].data();
        stride = w4 / 2;
        gx = mb_x * 2 + bx;
        gy = mb_y * 2 + by;
      } else {
        grid = nnz.data();
        stride = w4;
        gx = mb_x * 4 + bx;
        gy = mb_y * 4 + by;
      }
      bool ha = bx > 0 || avail_a, hb = by > 0 || avail_b;
      int na = ha ? grid[size_t(gy) * stride + gx - 1] : 0;
      int nb = hb ? grid[size_t(gy - 1) * stride + gx] : 0;
      nC = (ha && hb) ? (na + nb + 1) >> 1 : ha ? na : hb ? nb : 0;
    }
    return cavlc_residual_block(br, nC, max_coeff, lv);
  }
  // coded_block_flag
  const bool intra = cmb->intra();
  int a, b;
  if (cat == 0 || cat == 3) {
    int bit = cat == 0 ? 1 : 1 << (1 + comp);
    a = avail_a ? (mbi[mb_addr - 1].cbf_dc & bit) != 0 : intra;
    b = avail_b ? (mbi[mb_addr - mbw].cbf_dc & bit) != 0 : intra;
  } else {
    const u8* grid;
    int stride, gx, gy;
    if (chroma_ac) {
      grid = nnz_c[comp].data();
      stride = w4 / 2;
      gx = mb_x * 2 + bx;
      gy = mb_y * 2 + by;
    } else {
      grid = nnz.data();
      stride = w4;
      gx = mb_x * 4 + bx;
      gy = mb_y * 4 + by;
    }
    a = (bx > 0 || avail_a) ? grid[size_t(gy) * stride + gx - 1] != 0 : intra;
    b = (by > 0 || avail_b) ? grid[size_t(gy - 1) * stride + gx] != 0 : intra;
  }
  static const int kCbf[5] = {0, 4, 8, 12, 16};
  if (!cabac.decode(cctx[85 + kCbf[cat] + a + 2 * b])) {
    for (int i = 0; i < max_coeff; ++i) lv[i] = 0;
    return 0;
  }
  return cabac_residual(cabac, cctx, cat, lv, max_coeff);
}

bool Decoder::Impl::read_residual(int cbp, bool i16) {
  std::memset(coef, 0, sizeof(coef));
  std::memset(coef_c, 0, sizeof(coef_c));
  std::memset(blk_has, 0, sizeof(blk_has));
  std::memset(blk_has_c, 0, sizeof(blk_has_c));
  std::memset(dc_luma, 0, sizeof(dc_luma));
  std::memset(dc_chroma, 0, sizeof(dc_chroma));
  const bool intra = cmb->intra();
  const int list_y = intra ? 0 : 3;
  s16 lv[16];
  const s32* dqy = dq[list_y][qp];
  // luma
  if (i16) {
    int n = read_residual_block(0, 0, 0, 0, 16, lv);
    if (n < 0) return false;
    if (n > 0) {
      cmb->cbf_dc |= 1;
      s32 m[16] = {};
      for (int i = 0; i < 16; ++i) m[kZigzag4x4[i]] = lv[i];
      inv_luma_dc(m, qp, dqy[0] >> (qp / 6), dc_luma);
    }
  }
  if (i16 ? (cbp & 15) != 0 : true) {
    for (int z = 0; z < 16; ++z) {
      int bx = kZx[z], by = kZy[z], r = by * 4 + bx;
      if (!i16 && !(cbp >> (z >> 2) & 1)) continue;
      int start = i16 ? 1 : 0;
      int n = read_residual_block(i16 ? 1 : 2, 0, bx, by, 16 - start, lv);
      if (n < 0) return false;
      nnz[size_t(mb_y * 4 + by) * w4 + mb_x * 4 + bx] = static_cast<u8>(n);
      if (n > 0) {
        s16* blk = coef[r];
        for (int i = 0; i < 16 - start; ++i)
          if (lv[i]) {
            int pos = kZigzag4x4[i + start];
            blk[pos] = static_cast<s16>((static_cast<s64>(lv[i]) * dqy[pos] + 8) >> 4);
          }
        blk_has[r] = (n == 1 && lv[0] != 0 && !i16) ? 1 : 2;
      }
    }
  }
  // chroma
  if (cbp >> 4) {
    s32 dcl[2][4] = {};
    for (int c = 0; c < 2; ++c) {
      int n = read_residual_block(3, c, 0, 0, 4, lv);
      if (n < 0) return false;
      if (n > 0) {
        cmb->cbf_dc |= 1 << (1 + c);
        for (int i = 0; i < 4; ++i) dcl[c][i] = lv[i];
        int qpc = kQpChroma[std::clamp(qp + pps->chroma_qp_offset[c], 0, 51)];
        const s32* dqc = dq[(intra ? 1 : 4) + c][qpc];
        inv_chroma_dc(dcl[c], qpc, dqc[0] >> (qpc / 6), dc_chroma[c]);
      }
    }
    if ((cbp >> 4) == 2) {
      for (int c = 0; c < 2; ++c) {
        int qpc = kQpChroma[std::clamp(qp + pps->chroma_qp_offset[c], 0, 51)];
        const s32* dqc = dq[(intra ? 1 : 4) + c][qpc];
        for (int b = 0; b < 4; ++b) {
          int bx = b & 1, by = b >> 1;
          int n = read_residual_block(4, c, bx, by, 15, lv);
          if (n < 0) return false;
          nnz_c[c][size_t(mb_y * 2 + by) * (w4 / 2) + mb_x * 2 + bx] = static_cast<u8>(n);
          if (n > 0) {
            s16* blk = coef_c[c][b];
            for (int i = 0; i < 15; ++i)
              if (lv[i]) {
                int pos = kZigzag4x4[i + 1];
                blk[pos] = static_cast<s16>((static_cast<s64>(lv[i]) * dqc[pos] + 8) >> 4);
              }
            blk_has_c[c][b] = 2;
          }
        }
      }
    }
  }
  return true;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Reconstruction
// ---------------------------------------------------------------------------------------------------------------------------------
namespace {

inline void add_block(u8* dst, int stride, s16* c, int has) {
  if (has == 1) idct4x4_dc_add(dst, stride, c);
  else idct4x4_add(dst, stride, c);
}

}  // namespace

void Decoder::Impl::recon_intra() {
  const int ys = cur->stride[0], cs = cur->stride[1];
  u8* y = cur->plane[0].data() + size_t(mb_y) * 16 * ys + mb_x * 16;
  if (cmb->kind == kMbI4x4) {
    for (int z = 0; z < 16; ++z) {
      int bx = kZx[z], by = kZy[z], r = by * 4 + bx;
      u8* d = y + by * 4 * ys + bx * 4;
      bool left = bx > 0 || ia_a, top = by > 0 || ia_b;
      bool tl = (bx > 0 && by > 0) || (bx == 0 && by > 0 && ia_a) || (by == 0 && bx > 0 && ia_b) || (bx == 0 && by == 0 && ia_d);
      bool tr = by == 0 ? (bx < 3 ? ia_b : ia_c) : kTopRightOk[z] && bx < 3;
      int mode = ipred[size_t(mb_y * 4 + by) * w4 + mb_x * 4 + bx];
      intra4x4_pred(d, ys, mode, left, top, tr, tl);
      if (blk_has[r]) add_block(d, ys, coef[r], blk_has[r]);
    }
  } else {
    intra16x16_pred(y, ys, cur_i16_pred, ia_a, ia_b, ia_d);
    for (int r = 0; r < 16; ++r) {
      int bx = r & 3, by = r >> 2;
      int has = blk_has[r];
      if (dc_luma[r]) {
        coef[r][0] = dc_luma[r];
        if (!has) has = 1;
      }
      if (has) add_block(y + by * 4 * ys + bx * 4, ys, coef[r], has);
    }
  }
  for (int c = 0; c < 2; ++c) {
    u8* d = cur->plane[1 + c].data() + size_t(mb_y) * 8 * cs + mb_x * 8;
    intra_chroma_pred(d, cs, cmb->chroma_mode, ia_a, ia_b, ia_d);
  }
}

void Decoder::Impl::recon_chroma_residual() {
  const int cs = cur->stride[1];
  for (int c = 0; c < 2; ++c) {
    u8* d = cur->plane[1 + c].data() + size_t(mb_y) * 8 * cs + mb_x * 8;
    for (int b = 0; b < 4; ++b) {
      int has = blk_has_c[c][b];
      if (dc_chroma[c][b]) {
        coef_c[c][b][0] = dc_chroma[c][b];
        if (!has) has = 1;
      }
      if (has) add_block(d + (b >> 1) * 4 * cs + (b & 1) * 4, cs, coef_c[c][b], has);
    }
  }
}

void Decoder::Impl::recon_luma_residual_inter() {
  const int ys = cur->stride[0];
  u8* y = cur->plane[0].data() + size_t(mb_y) * 16 * ys + mb_x * 16;
  for (int r = 0; r < 16; ++r)
    if (blk_has[r]) add_block(y + (r >> 2) * 4 * ys + (r & 3) * 4, ys, coef[r], blk_has[r]);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Inter prediction
// ---------------------------------------------------------------------------------------------------------------------------------
void Decoder::Impl::mc_block(int bx, int by, int bw, int bh) {
  size_t g = size_t(mb_y * 4 + by) * w4 + mb_x * 4 + bx;
  int r[2] = {cur->ref[0][g], cur->ref[1][g]};
  const bool use[2] = {r[0] >= 0, r[1] >= 0};
  if (!use[0] && !use[1]) return;
  const int px = (mb_x * 4 + bx) * 4, py = (mb_y * 4 + by) * 4;
  const int w = bw * 4, h = bh * 4;
  u8 tmp[2][3][16 * 16];
  for (int l = 0; l < 2; ++l) {
    if (!use[l]) continue;
    if (r[l] >= rl_n[l]) r[l] = 0;
    const Pic* rp = rl[l][r[l]];
    Pic::Mv mv = cur->mv[l][g];
    mc_luma(tmp[l][0], 16, rp->plane[0].data(), rp->stride[0], rp->w, rp->h, px + (mv.x >> 2), py + (mv.y >> 2), mv.x & 3, mv.y & 3, w, h);
    for (int c = 1; c < 3; ++c)
      mc_chroma(tmp[l][c], 16, rp->plane[c].data(), rp->stride[c], rp->w / 2, rp->h / 2, px / 2 + (mv.x >> 3), py / 2 + (mv.y >> 3), mv.x & 7,
                mv.y & 7, w / 2, h / 2);
  }
  for (int c = 0; c < 3; ++c) {
    const int cw = c ? w / 2 : w, ch = c ? h / 2 : h;
    const int ds = cur->stride[c];
    u8* dst = cur->plane[c].data() + size_t(c ? py / 2 : py) * ds + (c ? px / 2 : px);
    if (use[0] != use[1]) {
      const int l = use[0] ? 0 : 1;
      const u8* s = tmp[l][c];
      if (wp_explicit) {
        const WeightEntry& we = sh.weights[l][r[l]];
        int logwd = c ? sh.chroma_log2_wd : sh.luma_log2_wd;
        int wt = we.w[c], off = we.o[c];
        for (int y = 0; y < ch; ++y)
          for (int x = 0; x < cw; ++x) {
            int p = s[y * 16 + x];
            int v = logwd >= 1 ? ((p * wt + (1 << (logwd - 1))) >> logwd) + off : p * wt + off;
            dst[y * ds + x] = clip8(v);
          }
      } else {
        for (int y = 0; y < ch; ++y) std::memcpy(dst + y * ds, s + y * 16, cw);
      }
    } else {
      const u8* s0 = tmp[0][c];
      const u8* s1 = tmp[1][c];
      if (wp_explicit) {
        const WeightEntry& w0 = sh.weights[0][r[0]];
        const WeightEntry& w1 = sh.weights[1][r[1]];
        int logwd = c ? sh.chroma_log2_wd : sh.luma_log2_wd;
        int a = w0.w[c], b = w1.w[c], off = (w0.o[c] + w1.o[c] + 1) >> 1;
        for (int y = 0; y < ch; ++y)
          for (int x = 0; x < cw; ++x)
            dst[y * ds + x] = clip8(((s0[y * 16 + x] * a + s1[y * 16 + x] * b + (1 << logwd)) >> (logwd + 1)) + off);
      } else if (wp_implicit) {
        int b = implicit_w1[r[0]][r[1]], a = 64 - b;
        for (int y = 0; y < ch; ++y)
          for (int x = 0; x < cw; ++x) dst[y * ds + x] = clip8((s0[y * 16 + x] * a + s1[y * 16 + x] * b + 32) >> 6);
      } else {
        for (int y = 0; y < ch; ++y)
          for (int x = 0; x < cw; ++x) dst[y * ds + x] = static_cast<u8>((s0[y * 16 + x] + s1[y * 16 + x] + 1) >> 1);
      }
    }
  }
}

void Decoder::Impl::predict_inter() {
  auto same = [&](size_t a, size_t b) {
    return cur->ref[0][a] == cur->ref[0][b] && cur->ref[1][a] == cur->ref[1][b] &&
           (cur->ref[0][a] < 0 || (cur->mv[0][a].x == cur->mv[0][b].x && cur->mv[0][a].y == cur->mv[0][b].y)) &&
           (cur->ref[1][a] < 0 || (cur->mv[1][a].x == cur->mv[1][b].x && cur->mv[1][a].y == cur->mv[1][b].y));
  };
  size_t g0 = size_t(mb_y * 4) * w4 + mb_x * 4;
  bool all = true;
  for (int y = 0; y < 4 && all; ++y)
    for (int x = 0; x < 4; ++x)
      if (!same(g0, g0 + size_t(y) * w4 + x)) {
        all = false;
        break;
      }
  if (all) {
    mc_block(0, 0, 4, 4);
    return;
  }
  for (int b8 = 0; b8 < 4; ++b8) {
    int bx = (b8 & 1) * 2, by = (b8 >> 1) * 2;
    size_t g = g0 + size_t(by) * w4 + bx;
    if (same(g, g + 1) && same(g, g + w4) && same(g, g + w4 + 1)) {
      mc_block(bx, by, 2, 2);
    } else {
      for (int k = 0; k < 4; ++k) mc_block(bx + (k & 1), by + (k >> 1), 1, 1);
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Macroblock
// ---------------------------------------------------------------------------------------------------------------------------------
void Decoder::Impl::set_intra_motion() {
  for (int l = 0; l < 2; ++l) set_motion(l, 0, 0, 4, 4, -1, 0, 0);
}

void Decoder::Impl::skip_mb() {
  cmb->kind = kMbSkip;
  cmb->qp = static_cast<s8>(qp);
  last_dqp = 0;
  if (!bslice) {
    int mx, my;
    pred_mv_skip(mx, my);
    set_motion(0, 0, 0, 4, 4, 0, mx, my);
    set_motion(1, 0, 0, 4, 4, -1, 0, 0);
  } else {
    direct_motion(15);
    for (int b8 = 0; b8 < 4; ++b8)
      for (int l = 0; l < 2; ++l) write_direct(b8, l);
    cmb->direct = 0x1f;
  }
  predict_inter();
}

bool Decoder::Impl::mb_inter(const MbType& t) {
  for (int l = 0; l < 2; ++l)
    for (int y = 0; y < 4; ++y) {
      size_t g = size_t(mb_y * 4 + y) * w4 + mb_x * 4;
      for (int x = 0; x < 4; ++x) cur->ref[l][g + x] = -2;
    }
  for (int l = 0; l < 2; ++l)
    for (int k = 0; k < 4; ++k) mb_ref[l][k] = -1;
  if (t.cat == 4) {
    direct_motion(15);
    for (int b8 = 0; b8 < 4; ++b8)
      for (int l = 0; l < 2; ++l) write_direct(b8, l);
    cmb->direct = 0x1f;
    return true;
  }
  if (t.shape != 3) {
    const int np = t.shape == 0 ? 1 : 2;
    int px[2], py[2], pw[2], ph[2];
    for (int p = 0; p < np; ++p) {
      px[p] = t.shape == 2 ? p * 2 : 0;
      py[p] = t.shape == 1 ? p * 2 : 0;
      pw[p] = t.shape == 2 ? 2 : 4;
      ph[p] = t.shape == 1 ? 2 : 4;
    }
    for (int l = 0; l < 2; ++l)
      for (int p = 0; p < np; ++p) {
        if (!(t.pm[p] >> l & 1)) continue;
        int ref = read_ref_idx(l, px[p], py[p]);
        if (ref < 0) return false;
        for (int y = py[p] >> 1; y < (py[p] + ph[p]) >> 1; ++y)
          for (int x = px[p] >> 1; x < (px[p] + pw[p]) >> 1; ++x) mb_ref[l][y * 2 + x] = ref;
      }
    for (int l = 0; l < 2; ++l)
      for (int p = 0; p < np; ++p) {
        if (!(t.pm[p] >> l & 1)) {
          set_motion(l, px[p], py[p], pw[p], ph[p], -1, 0, 0);
          continue;
        }
        int ref = mb_ref[l][(py[p] >> 1) * 2 + (px[p] >> 1)];
        int dx, dy, mx, my;
        read_mvd(l, px[p], py[p], pw[p], ph[p], dx, dy);
        pred_mv(l, px[p], py[p], pw[p], ref, t.shape, p, mx, my);
        set_motion(l, px[p], py[p], pw[p], ph[p], ref, mx + dx, my + dy);
      }
    return true;
  }
  // 8x8 sub-macroblocks
  int shape[4], pm[4];
  int dmask = 0;
  for (int k = 0; k < 4; ++k) {
    int st = read_sub_mb_type();
    if (st < 0) return false;
    if (!bslice) {
      shape[k] = st;
      pm[k] = 1;
    } else if (st == 0) {
      shape[k] = 0;
      pm[k] = 0;
      dmask |= 1 << k;
    } else {
      shape[k] = kBSub[st][0];
      pm[k] = kBSub[st][1];
    }
  }
  mb_direct = static_cast<u8>(dmask);
  if (dmask) {
    direct_motion(dmask);
    cmb->direct = static_cast<u8>(dmask);
  }
  for (int l = 0; l < 2; ++l)
    for (int k = 0; k < 4; ++k) {
      if (!(pm[k] >> l & 1)) continue;
      int ref = 0;
      if (!t.ref0) {
        ref = read_ref_idx(l, (k & 1) * 2, (k >> 1) * 2);
        if (ref < 0) return false;
      }
      mb_ref[l][k] = ref;
    }
  for (int l = 0; l < 2; ++l)
    for (int k = 0; k < 4; ++k) {
      int ox = (k & 1) * 2, oy = (k >> 1) * 2;
      if (dmask >> k & 1) {
        write_direct(k, l);
        continue;
      }
      if (!(pm[k] >> l & 1)) {
        set_motion(l, ox, oy, 2, 2, -1, 0, 0);
        continue;
      }
      const SubShape& ss = kSub[shape[k]];
      for (int j = 0; j < ss.n; ++j) {
        int bx = ox + ss.x[j], by = oy + ss.y[j];
        int dx, dy, mx, my;
        read_mvd(l, bx, by, ss.w[j], ss.h[j], dx, dy);
        pred_mv(l, bx, by, ss.w[j], mb_ref[l][k], 0, 0, mx, my);
        set_motion(l, bx, by, ss.w[j], ss.h[j], mb_ref[l][k], mx + dx, my + dy);
      }
    }
  return true;
}

static int dbg_x = getenv("DBGX") ? atoi(getenv("DBGX")) : -1, dbg_y = getenv("DBGY") ? atoi(getenv("DBGY")) : -1;
bool Decoder::Impl::macroblock(bool skip) {
  struct Dbg { Decoder::Impl* d; bool skip; ~Dbg() {
    if (dbg_x == -3 && d->cmb->kind == kMbIPCM) fprintf(stderr, "PCM\n");
    if (dbg_x == -2 && d->pictures == 2) fprintf(stderr, "MB %d %d %d %d\n", d->mb_x, d->mb_y, d->cmb->kind, d->cmb->direct);
    if (d->mb_x == dbg_x && d->mb_y == dbg_y) {
      fprintf(stderr, "pic#%zu poc=%d type=%d mb(%d,%d) skip=%d kind=%d cbp=%x qp=%d direct=%x\n", d->pictures, d->cur->poc, d->sh.type, d->mb_x, d->mb_y, skip, d->cmb->kind, d->cmb->cbp, d->cmb->qp, d->cmb->direct);
      for (int l=0;l<2;++l) { for (int y=0;y<4;++y){ for(int x=0;x<4;++x){ size_t g=size_t(d->mb_y*4+y)*d->w4+d->mb_x*4+x; fprintf(stderr,"[%d %d,%d] ", d->cur->ref[l][g], d->cur->mv[l][g].x, d->cur->mv[l][g].y);} fprintf(stderr,"\n");} fprintf(stderr,"--\n"); }
    } } } dbg{this, skip};
  if (skip) {
    skip_mb();
    return true;
  }
  MbType t;
  if (!read_mb_type(t)) return false;
  const int dummy = 0;
  (void)dummy;
  if (t.cat == 2) {
    // I_PCM
    cmb->kind = kMbIPCM;
    set_intra_motion();
    const int ys = cur->stride[0], cs = cur->stride[1];
    const u8* src;
    if (!use_cabac) {
      br.align();
      size_t p = br.pos() >> 3;
      if (p + 384 > slice_data_size) return false;
      src = slice_data_bytes + p;
      br.skip(384 * 8);
    } else {
      size_t p = cabac_base + cabac.byte_pos_after_terminate();
      if (p + 384 > slice_data_size) return false;
      src = slice_data_bytes + p;
      cabac.restart(p + 384 - cabac_base);
    }
    u8* y = cur->plane[0].data() + size_t(mb_y) * 16 * ys + mb_x * 16;
    for (int r = 0; r < 16; ++r) std::memcpy(y + r * ys, src + r * 16, 16);
    src += 256;
    for (int c = 0; c < 2; ++c) {
      u8* d = cur->plane[1 + c].data() + size_t(mb_y) * 8 * cs + mb_x * 8;
      for (int r = 0; r < 8; ++r) std::memcpy(d + r * cs, src + r * 8, 8);
      src += 64;
    }
    for (int r = 0; r < 4; ++r) std::memset(&nnz[size_t(mb_y * 4 + r) * w4 + mb_x * 4], 16, 4);
    for (int c = 0; c < 2; ++c)
      for (int r = 0; r < 2; ++r) std::memset(&nnz_c[c][size_t(mb_y * 2 + r) * (w4 / 2) + mb_x * 2], 16, 2);
    cmb->cbp = 0x2f;
    cmb->cbf_dc = 7;
    cmb->qp = 0;
    last_dqp = 0;
    return true;
  }
  if (t.cat <= 1) {
    cmb->kind = t.cat == 0 ? kMbI4x4 : kMbI16x16;
    set_intra_motion();
    int cbp;
    if (t.cat == 0) {
      if (!read_intra4x4_modes()) return false;
    }
    int cm = read_chroma_mode();
    if (cm < 0) return false;
    cmb->chroma_mode = static_cast<u8>(cm);
    if (t.cat == 0) {
      cbp = read_cbp(true);
      if (cbp < 0) return false;
    } else {
      cbp = t.i16_luma | (t.i16_chroma << 4);
      cur_i16_pred = t.i16_pred;
    }
    cmb->cbp = static_cast<u8>(cbp);
    if (cbp > 0 || t.cat == 1) {
      int d;
      if (!read_qp_delta(d)) return false;
      cmb->qp = static_cast<s8>(qp);
      if (!read_residual(cbp, t.cat == 1)) return false;
    } else {
      cmb->qp = static_cast<s8>(qp);
      last_dqp = 0;
      std::memset(blk_has, 0, sizeof(blk_has));
      std::memset(blk_has_c, 0, sizeof(blk_has_c));
      std::memset(dc_luma, 0, sizeof(dc_luma));
      std::memset(dc_chroma, 0, sizeof(dc_chroma));
    }
    if (cmb->qp != qp) cmb->qp = static_cast<s8>(qp);
    recon_intra();
    recon_chroma_residual();
    return true;
  }
  // inter
  cmb->kind = kMbInter;
  if (!mb_inter(t)) return false;
  int cbp;
  if (t.cat == 4 || true) {
    cbp = read_cbp(false);
    if (cbp < 0) return false;
  }
  cmb->cbp = static_cast<u8>(cbp);
  predict_inter();
  if (cbp > 0) {
    int d;
    if (!read_qp_delta(d)) return false;
    if (!read_residual(cbp, false)) return false;
    recon_luma_residual_inter();
    recon_chroma_residual();
  } else {
    last_dqp = 0;
  }
  cmb->qp = static_cast<s8>(qp);
  return true;
}

}  // namespace psprt::h264
