// SPDX-License-Identifier: GPL-3.0-or-later
// H.264 in-loop deblocking filter (8.7) applied to a completely decoded frame.
#include <cstdlib>
#include <algorithm>

#include "h264_internal.hpp"

namespace psprt::h264 {

namespace {

inline bool mv_far(const Pic::Mv& a, const Pic::Mv& b) { return std::abs(a.x - b.x) >= 4 || std::abs(a.y - b.y) >= 4; }

// bS of an edge between two inter coded 4x4 blocks without coefficients (0 or 1)
int motion_strength(const Pic& c, size_t p, size_t q) {
  s32 p0 = c.refid[0][p], p1 = c.refid[1][p], q0 = c.refid[0][q], q1 = c.refid[1][q];
  int np = (p0 >= 0) + (p1 >= 0), nq = (q0 >= 0) + (q1 >= 0);
  if (np != nq) return 1;
  if (np == 1) {
    s32 pr = p0 >= 0 ? p0 : p1, qr = q0 >= 0 ? q0 : q1;
    if (pr != qr) return 1;
    const Pic::Mv& pm = p0 >= 0 ? c.mv[0][p] : c.mv[1][p];
    const Pic::Mv& qm = q0 >= 0 ? c.mv[0][q] : c.mv[1][q];
    return mv_far(pm, qm);
  }
  if (np == 0) return 0;
  if (!((p0 == q0 && p1 == q1) || (p0 == q1 && p1 == q0))) return 1;
  const Pic::Mv &pm0 = c.mv[0][p], &pm1 = c.mv[1][p], &qm0 = c.mv[0][q], &qm1 = c.mv[1][q];
  if (p0 != p1) {
    if (p0 == q0) return mv_far(pm0, qm0) || mv_far(pm1, qm1);
    return mv_far(pm0, qm1) || mv_far(pm1, qm0);
  }
  return (mv_far(pm0, qm0) || mv_far(pm1, qm1)) && (mv_far(pm0, qm1) || mv_far(pm1, qm0));
}

}  // namespace

void Decoder::Impl::deblock_picture() {
  const Pic& c = *cur;
  const int ys = c.stride[0], cs = c.stride[1];
  for (int a = 0; a < mbw * mbh; ++a) {
    const MbInfo& m = mbi[a];
    if (m.slice < 0) continue;
    const SliceDeblock& sd = slice_dbk[m.slice];
    if (sd.disable == 1) continue;
    const int mx = a % mbw, my = a / mbw;
    const bool left = mx > 0 && (sd.disable != 2 || mbi[a - 1].slice == m.slice);
    const bool top = my > 0 && (sd.disable != 2 || mbi[a - mbw].slice == m.slice);
    const MbInfo* ml = left ? &mbi[a - 1] : nullptr;
    const MbInfo* mt = top ? &mbi[a - mbw] : nullptr;

    // boundary strengths: bsv[edge][segment], bsh[edge][segment]
    u8 bsv[4][4], bsh[4][4];
    const size_t g0 = size_t(my * 4) * w4 + mx * 4;
    const bool intra = m.intra();
    for (int e = 0; e < 4; ++e) {
      for (int s = 0; s < 4; ++s) {
        // vertical edge e, rows of segment s: q block (e, s), p block (e - 1, s)
        {
          int v = 0;
          if (e == 0 && !left) {
            v = 0;
          } else {
            size_t q = g0 + size_t(s) * w4 + e;
            size_t p = e == 0 ? q - 1 : q - 1;
            bool pintra = e == 0 ? ml->intra() : intra;
            if (intra || pintra) v = e == 0 ? 4 : 3;
            else if (nnz[q] || nnz[p]) v = 2;
            else v = motion_strength(c, p, q);
          }
          bsv[e][s] = static_cast<u8>(v);
        }
        {
          int v = 0;
          if (e == 0 && !top) {
            v = 0;
          } else {
            size_t q = g0 + size_t(e) * w4 + s;
            size_t p = q - w4;
            bool pintra = e == 0 ? mt->intra() : intra;
            if (intra || pintra) v = e == 0 ? 4 : 3;
            else if (nnz[q] || nnz[p]) v = 2;
            else v = motion_strength(c, p, q);
          }
          bsh[e][s] = static_cast<u8>(v);
        }
      }
    }

    auto filter_luma = [&](bool vertical, int e, const MbInfo* pm) {
      if (e == 0 && !pm) return;
      const u8(*bs)[4] = vertical ? bsv : bsh;
      int qpp = e == 0 ? pm->qp : m.qp;
      int qpav = (qpp + m.qp + 1) >> 1;
      int ia = std::clamp(qpav + sd.alpha, 0, 51), ib = std::clamp(qpav + sd.beta, 0, 51);
      int alpha = kAlpha[ia], beta = kBeta[ib];
      if (alpha == 0 || beta == 0) return;
      for (int s = 0; s < 4; ++s) {
        int b = bs[e][s];
        if (!b) continue;
        int tc0 = b < 4 ? kTc0[ia][b - 1] : 0;
        for (int i = 0; i < 4; ++i) {
          int line = s * 4 + i;
          u8* q = const_cast<u8*>(c.plane[0].data()) + size_t(my * 16) * ys + mx * 16;
          if (vertical) deblock_luma_line(q + line * ys + e * 4, 1, alpha, beta, b, tc0);
          else deblock_luma_line(q + e * 4 * ys + line, ys, alpha, beta, b, tc0);
        }
      }
    };
    auto filter_chroma = [&](bool vertical, int e, const MbInfo* pm) {
      // chroma edge e (0 or 1) uses the strengths of luma edge 2e
      if (e == 0 && !pm) return;
      const u8(*bs)[4] = vertical ? bsv : bsh;
      for (int comp = 0; comp < 2; ++comp) {
        int off = comp ? sd.cr_off : sd.cb_off;
        int qcq = kQpChroma[std::clamp(int(m.qp) + off, 0, 51)];
        int qcp = e == 0 ? kQpChroma[std::clamp(int(pm->qp) + off, 0, 51)] : qcq;
        int qpav = (qcp + qcq + 1) >> 1;
        int ia = std::clamp(qpav + sd.alpha, 0, 51), ib = std::clamp(qpav + sd.beta, 0, 51);
        int alpha = kAlpha[ia], beta = kBeta[ib];
        if (alpha == 0 || beta == 0) continue;
        u8* base = const_cast<u8*>(c.plane[1 + comp].data()) + size_t(my * 8) * cs + mx * 8;
        for (int line = 0; line < 8; ++line) {
          int b = bs[e * 2][line >> 1];
          if (!b) continue;
          int tc0 = b < 4 ? kTc0[ia][b - 1] : 0;
          if (vertical) deblock_chroma_line(base + line * cs + e * 4, 1, alpha, beta, b, tc0);
          else deblock_chroma_line(base + e * 4 * cs + line, cs, alpha, beta, b, tc0);
        }
      }
    };
    for (int e = 0; e < 4; ++e) filter_luma(true, e, ml);
    for (int e = 0; e < 4; ++e) filter_luma(false, e, mt);
    for (int e = 0; e < 2; ++e) filter_chroma(true, e, ml);
    for (int e = 0; e < 2; ++e) filter_chroma(false, e, mt);
  }
}

}  // namespace psprt::h264
