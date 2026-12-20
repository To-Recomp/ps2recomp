// SPDX-License-Identifier: GPL-3.0-or-later
// The R5900 multimedia instructions: 128-bit registers handled as 4 words, 8 halfwords or 16 bytes.
// Semantics follow the EE Core instruction set manual; the multiply/accumulate forms keep HI/LO as two 64-bit pipelines
// (words 0 and 2 of the operands use pipeline 0 and 1 respectively).
#pragma once

#include <algorithm>
#include <climits>
#include <limits>

#include "ps2rt/ops.hpp"

namespace ps2rt {

namespace mmi_detail {

template <class T>
inline void load(const Reg128& r, T (&a)[16 / sizeof(T)]) { std::memcpy(a, &r, 16); }
template <class T>
inline Reg128 store(const T (&a)[16 / sizeof(T)]) { Reg128 r; std::memcpy(&r, a, 16); return r; }

// out[i] = f(rs[i], rt[i]) over lanes of type T.
template <class T, class F>
inline void map2(Cpu& c, unsigned rd, unsigned rs, unsigned rt, F f) {
  constexpr int N = 16 / sizeof(T);
  T a[N], b[N], o[N];
  load(c.r[rs], a);
  load(c.r[rt], b);
  for (int i = 0; i < N; ++i) o[i] = f(a[i], b[i]);
  w128(c, rd, store(o));
}
template <class T, class F>
inline void map1(Cpu& c, unsigned rd, unsigned rt, F f) {
  constexpr int N = 16 / sizeof(T);
  T a[N], o[N];
  load(c.r[rt], a);
  for (int i = 0; i < N; ++i) o[i] = f(a[i]);
  w128(c, rd, store(o));
}
template <class T>
inline T sat_s(s64 v) { return static_cast<T>(std::min<s64>(std::max<s64>(v, std::numeric_limits<T>::min()), std::numeric_limits<T>::max())); }
template <class T>
inline T sat_u(s64 v) { return static_cast<T>(std::min<s64>(std::max<s64>(v, 0), std::numeric_limits<T>::max())); }
}  // namespace mmi_detail

using namespace mmi_detail;

// ---- add, subtract, compare ----------------------------------------------------------------------------------------
inline void op_paddw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u32>(c, rd, rs, rt, [](u32 a, u32 b) { return a + b; }); }
inline void op_paddh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u16>(c, rd, rs, rt, [](u16 a, u16 b) { return static_cast<u16>(a + b); }); }
inline void op_paddb(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u8>(c, rd, rs, rt, [](u8 a, u8 b) { return static_cast<u8>(a + b); }); }
inline void op_psubw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u32>(c, rd, rs, rt, [](u32 a, u32 b) { return a - b; }); }
inline void op_psubh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u16>(c, rd, rs, rt, [](u16 a, u16 b) { return static_cast<u16>(a - b); }); }
inline void op_psubb(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u8>(c, rd, rs, rt, [](u8 a, u8 b) { return static_cast<u8>(a - b); }); }
inline void op_paddsw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s32>(c, rd, rs, rt, [](s32 a, s32 b) { return sat_s<s32>(static_cast<s64>(a) + b); }); }
inline void op_paddsh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s16>(c, rd, rs, rt, [](s16 a, s16 b) { return sat_s<s16>(static_cast<s64>(a) + b); }); }
inline void op_paddsb(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s8>(c, rd, rs, rt, [](s8 a, s8 b) { return sat_s<s8>(static_cast<s64>(a) + b); }); }
inline void op_psubsw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s32>(c, rd, rs, rt, [](s32 a, s32 b) { return sat_s<s32>(static_cast<s64>(a) - b); }); }
inline void op_psubsh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s16>(c, rd, rs, rt, [](s16 a, s16 b) { return sat_s<s16>(static_cast<s64>(a) - b); }); }
inline void op_psubsb(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s8>(c, rd, rs, rt, [](s8 a, s8 b) { return sat_s<s8>(static_cast<s64>(a) - b); }); }
inline void op_padduw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u32>(c, rd, rs, rt, [](u32 a, u32 b) { return static_cast<u32>(std::min<u64>(static_cast<u64>(a) + b, 0xFFFFFFFFull)); }); }
inline void op_padduh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u16>(c, rd, rs, rt, [](u16 a, u16 b) { return static_cast<u16>(std::min<u32>(static_cast<u32>(a) + b, 0xFFFFu)); }); }
inline void op_paddub(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u8>(c, rd, rs, rt, [](u8 a, u8 b) { return static_cast<u8>(std::min<u32>(static_cast<u32>(a) + b, 0xFFu)); }); }
inline void op_psubuw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u32>(c, rd, rs, rt, [](u32 a, u32 b) { return a > b ? a - b : 0u; }); }
inline void op_psubuh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u16>(c, rd, rs, rt, [](u16 a, u16 b) { return static_cast<u16>(a > b ? a - b : 0); }); }
inline void op_psubub(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u8>(c, rd, rs, rt, [](u8 a, u8 b) { return static_cast<u8>(a > b ? a - b : 0); }); }
// padsbh: halfwords 0-3 are rs - rt, halfwords 4-7 are rs + rt.
inline void op_padsbh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  u16 a[8], b[8], o[8];
  load(c.r[rs], a); load(c.r[rt], b);
  for (int i = 0; i < 8; ++i) o[i] = static_cast<u16>(i < 4 ? a[i] - b[i] : a[i] + b[i]);
  w128(c, rd, store(o));
}
inline void op_pcgtw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s32>(c, rd, rs, rt, [](s32 a, s32 b) { return a > b ? -1 : 0; }); }
inline void op_pcgth(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s16>(c, rd, rs, rt, [](s16 a, s16 b) { return static_cast<s16>(a > b ? -1 : 0); }); }
inline void op_pcgtb(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s8>(c, rd, rs, rt, [](s8 a, s8 b) { return static_cast<s8>(a > b ? -1 : 0); }); }
inline void op_pceqw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s32>(c, rd, rs, rt, [](s32 a, s32 b) { return a == b ? -1 : 0; }); }
inline void op_pceqh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s16>(c, rd, rs, rt, [](s16 a, s16 b) { return static_cast<s16>(a == b ? -1 : 0); }); }
inline void op_pceqb(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s8>(c, rd, rs, rt, [](s8 a, s8 b) { return static_cast<s8>(a == b ? -1 : 0); }); }
inline void op_pmaxw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s32>(c, rd, rs, rt, [](s32 a, s32 b) { return std::max(a, b); }); }
inline void op_pmaxh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s16>(c, rd, rs, rt, [](s16 a, s16 b) { return std::max(a, b); }); }
inline void op_pminw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s32>(c, rd, rs, rt, [](s32 a, s32 b) { return std::min(a, b); }); }
inline void op_pminh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<s16>(c, rd, rs, rt, [](s16 a, s16 b) { return std::min(a, b); }); }
inline void op_pabsw(Cpu& c, unsigned rd, unsigned rt) { map1<s32>(c, rd, rt, [](s32 a) { return a == INT32_MIN ? INT32_MAX : (a < 0 ? -a : a); }); }
inline void op_pabsh(Cpu& c, unsigned rd, unsigned rt) { map1<s16>(c, rd, rt, [](s16 a) { return static_cast<s16>(a == INT16_MIN ? INT16_MAX : (a < 0 ? -a : a)); }); }

// ---- logic -----------------------------------------------------------------------------------------------------------
inline void op_pand(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u64>(c, rd, rs, rt, [](u64 a, u64 b) { return a & b; }); }
inline void op_por(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u64>(c, rd, rs, rt, [](u64 a, u64 b) { return a | b; }); }
inline void op_pxor(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u64>(c, rd, rs, rt, [](u64 a, u64 b) { return a ^ b; }); }
inline void op_pnor(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { map2<u64>(c, rd, rs, rt, [](u64 a, u64 b) { return ~(a | b); }); }

// ---- shifts ----------------------------------------------------------------------------------------------------------
inline void op_psllh(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { map1<u16>(c, rd, rt, [sa](u16 a) { return static_cast<u16>(a << (sa & 15)); }); }
inline void op_psrlh(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { map1<u16>(c, rd, rt, [sa](u16 a) { return static_cast<u16>(a >> (sa & 15)); }); }
inline void op_psrah(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { map1<s16>(c, rd, rt, [sa](s16 a) { return static_cast<s16>(a >> (sa & 15)); }); }
inline void op_psllw(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { map1<u32>(c, rd, rt, [sa](u32 a) { return a << sa; }); }
inline void op_psrlw(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { map1<u32>(c, rd, rt, [sa](u32 a) { return a >> sa; }); }
inline void op_psraw(Cpu& c, unsigned rd, unsigned rt, unsigned sa) { map1<s32>(c, rd, rt, [sa](s32 a) { return a >> sa; }); }
// The variable word shifts work on words 0 and 2 and sign extend the 32-bit result into each doubleword.
inline void op_psllvw(Cpu& c, unsigned rd, unsigned rt, unsigned rs) {
  Reg128 o = c.r[rd];
  for (int i = 0; i < 2; ++i) o.sd[i] = static_cast<s32>(c.r[rt].w[2 * i] << (c.r[rs].w[2 * i] & 31));
  w128(c, rd, o);
}
inline void op_psrlvw(Cpu& c, unsigned rd, unsigned rt, unsigned rs) {
  Reg128 o = c.r[rd];
  for (int i = 0; i < 2; ++i) o.sd[i] = static_cast<s32>(c.r[rt].w[2 * i] >> (c.r[rs].w[2 * i] & 31));
  w128(c, rd, o);
}
inline void op_psravw(Cpu& c, unsigned rd, unsigned rt, unsigned rs) {
  Reg128 o = c.r[rd];
  for (int i = 0; i < 2; ++i) o.sd[i] = c.r[rt].sw[2 * i] >> (c.r[rs].w[2 * i] & 31);
  w128(c, rd, o);
}

// ---- pack, unpack, interleave, exchange ------------------------------------------------------------------------------
inline void op_pextlw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  o.w[0] = t.w[0]; o.w[1] = s.w[0]; o.w[2] = t.w[1]; o.w[3] = s.w[1];
  w128(c, rd, o);
}
inline void op_pextuw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  o.w[0] = t.w[2]; o.w[1] = s.w[2]; o.w[2] = t.w[3]; o.w[3] = s.w[3];
  w128(c, rd, o);
}
inline void op_pextlh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  for (int i = 0; i < 4; ++i) { o.h[2 * i] = t.h[i]; o.h[2 * i + 1] = s.h[i]; }
  w128(c, rd, o);
}
inline void op_pextuh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  for (int i = 0; i < 4; ++i) { o.h[2 * i] = t.h[4 + i]; o.h[2 * i + 1] = s.h[4 + i]; }
  w128(c, rd, o);
}
inline void op_pextlb(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  for (int i = 0; i < 8; ++i) { o.b[2 * i] = t.b[i]; o.b[2 * i + 1] = s.b[i]; }
  w128(c, rd, o);
}
inline void op_pextub(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  for (int i = 0; i < 8; ++i) { o.b[2 * i] = t.b[8 + i]; o.b[2 * i + 1] = s.b[8 + i]; }
  w128(c, rd, o);
}
inline void op_ppacw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  o.w[0] = t.w[0]; o.w[1] = t.w[2]; o.w[2] = s.w[0]; o.w[3] = s.w[2];
  w128(c, rd, o);
}
inline void op_ppach(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  for (int i = 0; i < 4; ++i) { o.h[i] = t.h[2 * i]; o.h[4 + i] = s.h[2 * i]; }
  w128(c, rd, o);
}
inline void op_ppacb(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  for (int i = 0; i < 8; ++i) { o.b[i] = t.b[2 * i]; o.b[8 + i] = s.b[2 * i]; }
  w128(c, rd, o);
}
inline void op_pext5(Cpu& c, unsigned rd, unsigned rt) {
  map1<u32>(c, rd, rt, [](u32 w) { return ((w & 0x1F) << 3) | (((w >> 5) & 0x1F) << 11) | (((w >> 10) & 0x1F) << 19) | (((w >> 15) & 1) << 31); });
}
inline void op_ppac5(Cpu& c, unsigned rd, unsigned rt) {
  map1<u32>(c, rd, rt, [](u32 w) { return ((w >> 3) & 0x1F) | (((w >> 11) & 0x1F) << 5) | (((w >> 19) & 0x1F) << 10) | (((w >> 31) & 1) << 15); });
}
inline void op_pinth(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  for (int i = 0; i < 4; ++i) { o.h[2 * i] = t.h[i]; o.h[2 * i + 1] = s.h[4 + i]; }
  w128(c, rd, o);
}
inline void op_pinteh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  for (int i = 0; i < 4; ++i) { o.h[2 * i] = t.h[2 * i]; o.h[2 * i + 1] = s.h[2 * i]; }
  w128(c, rd, o);
}
inline void op_pcpyld(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { Reg128 o; o.d[0] = c.r[rt].d[0]; o.d[1] = c.r[rs].d[0]; w128(c, rd, o); }
inline void op_pcpyud(Cpu& c, unsigned rd, unsigned rs, unsigned rt) { Reg128 o; o.d[0] = c.r[rs].d[1]; o.d[1] = c.r[rt].d[1]; w128(c, rd, o); }
inline void op_pcpyh(Cpu& c, unsigned rd, unsigned rt) {
  const Reg128 t = c.r[rt]; Reg128 o;
  for (int i = 0; i < 4; ++i) { o.h[i] = t.h[0]; o.h[4 + i] = t.h[4]; }
  w128(c, rd, o);
}
inline void op_pexch(Cpu& c, unsigned rd, unsigned rt) {
  const Reg128 t = c.r[rt]; Reg128 o;
  for (int q = 0; q < 8; q += 4) { o.h[q] = t.h[q]; o.h[q + 1] = t.h[q + 2]; o.h[q + 2] = t.h[q + 1]; o.h[q + 3] = t.h[q + 3]; }
  w128(c, rd, o);
}
inline void op_pexcw(Cpu& c, unsigned rd, unsigned rt) {
  const Reg128 t = c.r[rt]; Reg128 o;
  o.w[0] = t.w[0]; o.w[1] = t.w[2]; o.w[2] = t.w[1]; o.w[3] = t.w[3];
  w128(c, rd, o);
}
inline void op_pexeh(Cpu& c, unsigned rd, unsigned rt) {
  const Reg128 t = c.r[rt]; Reg128 o;
  for (int q = 0; q < 8; q += 4) { o.h[q] = t.h[q + 2]; o.h[q + 1] = t.h[q + 1]; o.h[q + 2] = t.h[q]; o.h[q + 3] = t.h[q + 3]; }
  w128(c, rd, o);
}
inline void op_pexew(Cpu& c, unsigned rd, unsigned rt) {
  const Reg128 t = c.r[rt]; Reg128 o;
  o.w[0] = t.w[2]; o.w[1] = t.w[1]; o.w[2] = t.w[0]; o.w[3] = t.w[3];
  w128(c, rd, o);
}
inline void op_prevh(Cpu& c, unsigned rd, unsigned rt) {
  const Reg128 t = c.r[rt]; Reg128 o;
  for (int q = 0; q < 8; q += 4) for (int i = 0; i < 4; ++i) o.h[q + i] = t.h[q + 3 - i];
  w128(c, rd, o);
}
inline void op_prot3w(Cpu& c, unsigned rd, unsigned rt) {
  const Reg128 t = c.r[rt]; Reg128 o;
  o.w[0] = t.w[1]; o.w[1] = t.w[2]; o.w[2] = t.w[0]; o.w[3] = t.w[3];
  w128(c, rd, o);
}
// qfsrv: the 256-bit value rs:rt shifted right by 8 * SA bits, low 128 bits kept.
inline void op_qfsrv(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  const unsigned sh = c.sa * 8;
  const Reg128 s = c.r[rs], t = c.r[rt]; Reg128 o;
  if (sh == 0) {
    o = t;
  } else if (sh < 64) {
    o.d[0] = (t.d[0] >> sh) | (t.d[1] << (64 - sh));
    o.d[1] = (t.d[1] >> sh) | (s.d[0] << (64 - sh));
  } else if (sh == 64) {
    o.d[0] = t.d[1]; o.d[1] = s.d[0];
  } else {
    const unsigned k = sh - 64;
    o.d[0] = (t.d[1] >> k) | (s.d[0] << (64 - k));
    o.d[1] = (s.d[0] >> k) | (s.d[1] << (64 - k));
  }
  w128(c, rd, o);
}
inline u32 clz32(u32 v) {  // portable: no compiler intrinsics, so it builds with MSVC as well
  u32 n = 0;
  for (u32 bit = 0x80000000u; bit && !(v & bit); bit >>= 1) ++n;
  return n;
}
inline void op_plzcw(Cpu& c, unsigned rd, unsigned rs) {
  u32 r[2];
  for (int i = 0; i < 2; ++i) {
    u32 v = c.r[rs].w[i];
    if (static_cast<s32>(v) < 0) v = ~v;
    r[i] = v == 0 ? 31 : clz32(v) - 1;
  }
  if (rd) { c.r[rd].w[0] = r[0]; c.r[rd].w[1] = r[1]; }
}

// ---- HI/LO as 128-bit registers --------------------------------------------------------------------------------------
inline void op_pmfhi(Cpu& c, unsigned rd) { w128(c, rd, c.hi); }
inline void op_pmflo(Cpu& c, unsigned rd) { w128(c, rd, c.lo); }
inline void op_pmthi(Cpu& c, unsigned rs) { c.hi = c.r[rs]; }
inline void op_pmtlo(Cpu& c, unsigned rs) { c.lo = c.r[rs]; }
// pmfhl: the variant is the sa field (0 lw, 1 uw, 2 slw, 3 lh, 4 sh).
inline void op_pmfhl(Cpu& c, unsigned rd, unsigned var) {
  if (!rd) return;
  Reg128 o{};
  const Reg128 &L = c.lo, &H = c.hi;
  switch (var) {
    case 0: o.w[0] = L.w[0]; o.w[1] = H.w[0]; o.w[2] = L.w[2]; o.w[3] = H.w[2]; break;
    case 1: o.w[0] = L.w[1]; o.w[1] = H.w[1]; o.w[2] = L.w[3]; o.w[3] = H.w[3]; break;
    case 2:
      for (int i = 0; i < 2; ++i) {
        const s64 v = static_cast<s64>((static_cast<u64>(H.w[2 * i]) << 32) | L.w[2 * i]);
        o.sd[i] = v >= 0x7FFFFFFFll ? 0x7FFFFFFFll : (v <= -0x80000000ll ? -0x80000000ll : static_cast<s64>(static_cast<s32>(L.w[2 * i])));
      }
      break;
    case 3:
      o.h[0] = L.h[0]; o.h[1] = L.h[2]; o.h[2] = H.h[0]; o.h[3] = H.h[2];
      o.h[4] = L.h[4]; o.h[5] = L.h[6]; o.h[6] = H.h[4]; o.h[7] = H.h[6];
      break;
    case 4:
      o.sh[0] = sat_s<s16>(L.sw[0]); o.sh[1] = sat_s<s16>(L.sw[1]); o.sh[2] = sat_s<s16>(H.sw[0]); o.sh[3] = sat_s<s16>(H.sw[1]);
      o.sh[4] = sat_s<s16>(L.sw[2]); o.sh[5] = sat_s<s16>(L.sw[3]); o.sh[6] = sat_s<s16>(H.sw[2]); o.sh[7] = sat_s<s16>(H.sw[3]);
      break;
    default: throw Fault("pmfhl: unknown variant " + std::to_string(var));
  }
  c.r[rd] = o;
}
inline void op_pmthl(Cpu& c, unsigned rs, unsigned var) {
  if (var != 0) throw Fault("pmthl: unknown variant " + std::to_string(var));
  const Reg128 s = c.r[rs];
  c.lo.w[0] = s.w[0]; c.hi.w[0] = s.w[1]; c.lo.w[2] = s.w[2]; c.hi.w[2] = s.w[3];
}

// ---- multiply, divide ----------------------------------------------------------------------------------------------
namespace mmi_detail {
inline void set_lane(Cpu& c, int p, s64 prod, unsigned rd) {  // lo/hi of pipeline p from a 64-bit product, rd gets the product
  c.lo.sd[p] = static_cast<s32>(prod);
  c.hi.sd[p] = static_cast<s32>(prod >> 32);
  if (rd) c.r[rd].sd[p] = prod;
}
inline s64 acc_lane(const Cpu& c, int p) { return static_cast<s64>((static_cast<u64>(c.hi.w[2 * p]) << 32) | c.lo.w[2 * p]); }
}  // namespace mmi_detail

inline void op_pmultw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  for (int p = 0; p < 2; ++p) set_lane(c, p, static_cast<s64>(c.r[rs].sw[2 * p]) * c.r[rt].sw[2 * p], rd);
}
inline void op_pmultuw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  for (int p = 0; p < 2; ++p) set_lane(c, p, static_cast<s64>(static_cast<u64>(c.r[rs].w[2 * p]) * c.r[rt].w[2 * p]), rd);
}
inline void op_pmaddw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  for (int p = 0; p < 2; ++p) set_lane(c, p, acc_lane(c, p) + static_cast<s64>(c.r[rs].sw[2 * p]) * c.r[rt].sw[2 * p], rd);
}
inline void op_pmsubw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  for (int p = 0; p < 2; ++p) set_lane(c, p, acc_lane(c, p) - static_cast<s64>(c.r[rs].sw[2 * p]) * c.r[rt].sw[2 * p], rd);
}
inline void op_pmadduw(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  for (int p = 0; p < 2; ++p) set_lane(c, p, static_cast<s64>(static_cast<u64>(acc_lane(c, p)) + static_cast<u64>(c.r[rs].w[2 * p]) * c.r[rt].w[2 * p]), rd);
}
inline void op_pdivw(Cpu& c, unsigned rs, unsigned rt) {
  for (int p = 0; p < 2; ++p) {
    const s32 a = c.r[rs].sw[2 * p], b = c.r[rt].sw[2 * p];
    if (b == 0) { c.lo.sd[p] = a < 0 ? 1 : -1; c.hi.sd[p] = a; }
    else if (a == INT32_MIN && b == -1) { c.lo.sd[p] = INT32_MIN; c.hi.sd[p] = 0; }
    else { c.lo.sd[p] = a / b; c.hi.sd[p] = a % b; }
  }
}
inline void op_pdivuw(Cpu& c, unsigned rs, unsigned rt) {
  for (int p = 0; p < 2; ++p) {
    const u32 a = c.r[rs].w[2 * p], b = c.r[rt].w[2 * p];
    if (b == 0) { c.lo.sd[p] = -1; c.hi.sd[p] = static_cast<s32>(a); }
    else { c.lo.sd[p] = static_cast<s32>(a / b); c.hi.sd[p] = static_cast<s32>(a % b); }
  }
}
// pdivbw: the four words of rs divided by the signed halfword rt.h[0]; quotients go to LO, remainders to HI.
inline void op_pdivbw(Cpu& c, unsigned rs, unsigned rt) {
  const s32 b = c.r[rt].sh[0];
  for (int i = 0; i < 4; ++i) {
    const s32 a = c.r[rs].sw[i];
    if (b == 0) { c.lo.sw[i] = a < 0 ? 1 : -1; c.hi.sw[i] = a; }
    else if (a == INT32_MIN && b == -1) { c.lo.sw[i] = INT32_MIN; c.hi.sw[i] = 0; }
    else { c.lo.sw[i] = a / b; c.hi.sw[i] = a % b; }
  }
}
// Halfword multiplies write the products to HI/LO words in the order lo0 lo1 hi0 hi1 lo2 lo3 hi2 hi3.
namespace mmi_detail {
inline u32& hl_word(Cpu& c, int k) { return (k & 2) ? c.hi.w[(k & 1) + (k >> 2) * 2] : c.lo.w[(k & 1) + (k >> 2) * 2]; }
inline void hl_out(Cpu& c, unsigned rd) {
  if (!rd) return;
  c.r[rd].w[0] = c.lo.w[0]; c.r[rd].w[1] = c.hi.w[0]; c.r[rd].w[2] = c.lo.w[2]; c.r[rd].w[3] = c.hi.w[2];
}
}  // namespace mmi_detail
inline void op_pmulth(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  for (int k = 0; k < 8; ++k) hl_word(c, k) = static_cast<u32>(static_cast<s32>(c.r[rs].sh[k]) * c.r[rt].sh[k]);
  hl_out(c, rd);
}
inline void op_pmaddh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  for (int k = 0; k < 8; ++k) hl_word(c, k) += static_cast<u32>(static_cast<s32>(c.r[rs].sh[k]) * c.r[rt].sh[k]);
  hl_out(c, rd);
}
inline void op_pmsubh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  for (int k = 0; k < 8; ++k) hl_word(c, k) -= static_cast<u32>(static_cast<s32>(c.r[rs].sh[k]) * c.r[rt].sh[k]);
  hl_out(c, rd);
}
// phmadh / phmsbh: adjacent halfword products are summed (differenced) into the even words; the odd words keep the odd product.
inline void op_phmadh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  s32 p[8];
  for (int k = 0; k < 8; ++k) p[k] = static_cast<s32>(c.r[rs].sh[k]) * c.r[rt].sh[k];
  c.lo.w[1] = static_cast<u32>(p[1]); c.lo.w[0] = static_cast<u32>(p[0] + p[1]);
  c.hi.w[1] = static_cast<u32>(p[3]); c.hi.w[0] = static_cast<u32>(p[2] + p[3]);
  c.lo.w[3] = static_cast<u32>(p[5]); c.lo.w[2] = static_cast<u32>(p[4] + p[5]);
  c.hi.w[3] = static_cast<u32>(p[7]); c.hi.w[2] = static_cast<u32>(p[6] + p[7]);
  hl_out(c, rd);
}
inline void op_phmsbh(Cpu& c, unsigned rd, unsigned rs, unsigned rt) {
  s32 p[8];
  for (int k = 0; k < 8; ++k) p[k] = static_cast<s32>(c.r[rs].sh[k]) * c.r[rt].sh[k];
  c.lo.w[1] = ~static_cast<u32>(p[1]); c.lo.w[0] = static_cast<u32>(p[0] - p[1]);
  c.hi.w[1] = ~static_cast<u32>(p[3]); c.hi.w[0] = static_cast<u32>(p[2] - p[3]);
  c.lo.w[3] = ~static_cast<u32>(p[5]); c.lo.w[2] = static_cast<u32>(p[4] - p[5]);
  c.hi.w[3] = ~static_cast<u32>(p[7]); c.hi.w[2] = static_cast<u32>(p[6] - p[7]);
  hl_out(c, rd);
}

}  // namespace ps2rt
