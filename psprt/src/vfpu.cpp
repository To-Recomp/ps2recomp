// SPDX-License-Identifier: GPL-3.0-or-later
// The VFPU: 128 single precision registers viewed as 8 matrices of 4x4. A register field names a scalar, a column or row vector of 2 to 4 elements,
// or a (transposed) matrix; operands go through the prefixes (swizzle, absolute value, negation, constants for the sources; saturation and write
// mask for the destination) of the vpfxs / vpfxt / vpfxd instruction that precedes them. Implemented from the instruction set documentation and the
// toolchain's operand tables; the instructions the game contains were measured with ps2-analyze (see docs/psp.md). An encoding that is not
// implemented stops the program with its mnemonic rather than computing something wrong.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "ps2recomp/allegrex.hpp"
#include "psprt/machine.hpp"
#include "psprt/ops.hpp"
#include "detmath.hpp"

namespace psprt::ops {

namespace {

constexpr float kPi = 3.14159265358979323846f;

// Index into Cpu::v of element `i` of the vector named by `reg` with `n` elements.
unsigned vindex(u32 reg, unsigned n, unsigned i) {
  const unsigned m = (reg >> 2) & 7, fixed = reg & 3;
  if (n == 1) return m * 16 + fixed * 4 + ((reg >> 5) & 3);
  const bool row_vec = (reg >> 5) & 1;
  const unsigned off = n == 2 ? ((reg >> 5) & 2) : n == 3 ? ((reg >> 6) & 1) : 0;
  const unsigned k = (off + i) & 3;
  return row_vec ? m * 16 + k * 4 + fixed : m * 16 + fixed * 4 + k;
}

// Element (row i, column j) of the n x n matrix named by `reg`; for the transposed (E) form the roles of i and j swap.
unsigned mindex(u32 reg, unsigned n, unsigned i, unsigned j) {
  const unsigned m = (reg >> 2) & 7;
  const unsigned col0 = reg & 3;
  const unsigned row0 = n == 2 ? ((reg >> 5) & 2) : n == 3 ? ((reg >> 6) & 1) : 0;
  const bool tr = (reg >> 5) & 1;
  if (tr) std::swap(i, j);
  return m * 16 + ((col0 + j) & 3) * 4 + ((row0 + i) & 3);
}

struct Ctx {
  Cpu& c;
  u32 pc, raw;
  unsigned n;                  // operand size in elements
  u32 vd() const { return raw & 127; }
  u32 vs() const { return (raw >> 8) & 127; }
  u32 vt() const { return (raw >> 16) & 127; }
  float constant(unsigned sel_abs_swz) const {
    static const float t[8] = {0.0f, 1.0f, 2.0f, 0.5f, 3.0f, 1.0f / 3.0f, 0.25f, 1.0f / 6.0f};
    return t[sel_abs_swz & 7];
  }
  // Source operand with its prefix; `p` 0 for vs, 1 for vt.
  void src(u32 reg, unsigned p, unsigned count, float out[4]) {
    float raw_v[4];
    for (unsigned i = 0; i < 4; ++i) raw_v[i] = c.v[vindex(reg, count == 1 ? 1 : (count < 4 ? count : 4), i)];
    if (count == 1) raw_v[0] = c.v[vindex(reg, 1, 0)];
    if (!c.vpfx_on[p]) {
      for (unsigned i = 0; i < count; ++i) out[i] = raw_v[i];
      return;
    }
    const u32 pf = c.vpfx[p];
    for (unsigned i = 0; i < count; ++i) {
      const unsigned swz = (pf >> (2 * i)) & 3;
      const bool abs_ = (pf >> (8 + i)) & 1, cst = (pf >> (12 + i)) & 1, neg = (pf >> (16 + i)) & 1;
      float v;
      if (cst) {
        v = constant(swz + (abs_ ? 4 : 0));
      } else {
        v = raw_v[swz];
        if (abs_) v = std::fabs(v);
      }
      out[i] = neg ? -v : v;
    }
  }
  void dst(u32 reg, unsigned count, const float in[4]) {
    for (unsigned i = 0; i < count; ++i) {
      float v = in[i];
      if (c.vpfx_on[2]) {
        const u32 pf = c.vpfx[2];
        if ((pf >> (8 + i)) & 1) continue;  // masked: the element keeps its value
        switch ((pf >> (2 * i)) & 3) {
          case 1: v = std::min(std::max(v, 0.0f), 1.0f); break;
          case 3: v = std::min(std::max(v, -1.0f), 1.0f); break;
          default: break;
        }
      }
      c.v[vindex(reg, count == 1 ? 1 : count, i)] = v;
    }
  }
  void end() { c.vpfx_on[0] = c.vpfx_on[1] = c.vpfx_on[2] = false; }
};

float cstval(unsigned idx) {
  static const float t[20] = {0.0f, 3.4028235e38f, 1.41421356237f, 0.70710678118f, 1.1283791671f, 0.63661977236f, 0.31830988618f, 0.78539816339f, 1.57079632679f,
                              3.14159265359f, 2.71828182846f, 1.44269504089f, 0.43429448190f, 0.69314718056f, 2.30258509299f, 6.28318530718f, 0.52359877559f,
                              0.30102999566f, 3.32192809489f, 0.86602540378f};
  return idx < 20 ? t[idx] : 0.0f;
}

bool eval_cond(unsigned cond, float a, float b) {
  switch (cond & 15) {
    case 0: return false;
    case 1: return a == b;
    case 2: return a < b;
    case 3: return a <= b;
    case 4: return true;
    case 5: return a != b;
    case 6: return a >= b;
    case 7: return a > b;
    case 8: return a == 0.0f;
    case 9: return a != 0.0f;
    case 10: return std::isinf(a);
    case 11: return std::isinf(a) || std::isnan(a);
    case 12: return a != 0.0f;  // NZ (as NE with zero)
    case 13: return !(a < 0.0f);
    case 14: return !std::isinf(a);
    default: return !(std::isinf(a) || std::isnan(a));
  }
}

u32 f2i(float x, int mode, int scale) {
  const double s = std::ldexp(static_cast<double>(x), scale);
  return cvt_w(static_cast<float>(s), mode);
}

}  // namespace

// ---- Loads and stores --------------------------------------------------------------------------------------------------------------
static u32 vt_s(u32 raw) { return ((raw >> 16) & 31) | ((raw & 3) << 5); }
static u32 vt_q(u32 raw) { return ((raw >> 16) & 31) | ((raw & 1) << 5); }

void lv_s(Cpu& c, u32 raw, u32 addr) {
  float f;
  const u32 w = rd32(c, addr);
  std::memcpy(&f, &w, 4);
  c.v[vindex(vt_s(raw), 1, 0)] = f;
}
void sv_s(Cpu& c, u32 raw, u32 addr) {
  u32 w;
  std::memcpy(&w, &c.v[vindex(vt_s(raw), 1, 0)], 4);
  wr32(c, addr, w);
}
void lv_q(Cpu& c, u32 raw, u32 addr) {
  for (unsigned i = 0; i < 4; ++i) {
    const u32 w = rd32(c, addr + 4 * i);
    std::memcpy(&c.v[vindex(vt_q(raw), 4, i)], &w, 4);
  }
}
void sv_q(Cpu& c, u32 raw, u32 addr) {
  for (unsigned i = 0; i < 4; ++i) {
    u32 w;
    std::memcpy(&w, &c.v[vindex(vt_q(raw), 4, i)], 4);
    wr32(c, addr + 4 * i, w);
  }
}
// lvl.q / lvr.q / svl.q / svr.q: the unaligned halves of a quad access (little endian): the left part covers the bytes up to the end of the
// aligned quad, the right part from the address to the aligned boundary.
void lvl_q(Cpu& c, u32 raw, u32 addr) {
  const unsigned k = (addr >> 2) & 3;  // first element of the quad that is touched
  for (unsigned i = 0; i <= k; ++i) {
    const u32 w = rd32(c, (addr & ~3u) - 4 * (k - i));
    std::memcpy(&c.v[vindex(vt_q(raw), 4, 3 - (k - i))], &w, 4);
  }
}
void lvr_q(Cpu& c, u32 raw, u32 addr) {
  const unsigned k = (addr >> 2) & 3;
  for (unsigned i = k; i < 4; ++i) {
    const u32 w = rd32(c, (addr & ~3u) + 4 * (i - k));
    std::memcpy(&c.v[vindex(vt_q(raw), 4, i - k)], &w, 4);
  }
}
void svl_q(Cpu& c, u32 raw, u32 addr) {
  const unsigned k = (addr >> 2) & 3;
  for (unsigned i = 0; i <= k; ++i) {
    u32 w;
    std::memcpy(&w, &c.v[vindex(vt_q(raw), 4, 3 - (k - i))], 4);
    wr32(c, (addr & ~3u) - 4 * (k - i), w);
  }
}
void svr_q(Cpu& c, u32 raw, u32 addr) {
  const unsigned k = (addr >> 2) & 3;
  for (unsigned i = k; i < 4; ++i) {
    u32 w;
    std::memcpy(&w, &c.v[vindex(vt_q(raw), 4, i - k)], 4);
    wr32(c, (addr & ~3u) + 4 * (i - k), w);
  }
}

u32 mfv(Cpu& c, u32 raw) {
  u32 w;
  std::memcpy(&w, &c.v[vindex(raw & 127, 1, 0)], 4);
  return w;
}
void mtv(Cpu& c, u32 raw, u32 v) { std::memcpy(&c.v[vindex(raw & 127, 1, 0)], &v, 4); }

u32 mfvc(Cpu& c, u32 raw) {
  switch (raw & 127) {
    case 0: return c.vpfx[0];
    case 1: return c.vpfx[1];
    case 2: return c.vpfx[2];
    case 3: return c.vcc;
    case 7: return 0x00007501u;  // VFPU revision
    default: return 0;
  }
}
void mtvc(Cpu& c, u32 raw, u32 v) {
  switch (raw & 127) {
    case 0: c.vpfx[0] = v & 0xfffff; break;
    case 1: c.vpfx[1] = v & 0xfffff; break;
    case 2: c.vpfx[2] = v & 0xfff; break;
    case 3: c.vcc = v & 0x3f; break;
    default: break;
  }
}

bool vfpu_branch_condition(const Cpu& c, u32 raw) {
  const unsigned bit = (raw >> 18) & 7;  // the condition bit tested: 0-5 per element, 4 any, 5 all
  const bool set = (c.vcc >> bit) & 1;
  return (raw & 0x10000) ? set : !set;   // bit 16: bvt / bvtl, clear: bvf / bvfl
}

// ---- The arithmetic instructions ---------------------------------------------------------------------------------------------------
void vfpu(Cpu& c, u32 pc, u32 raw) {
  const ps2recomp::r5900::Insn insn = ps2recomp::allegrex::decode(raw, pc);
  if (!insn.valid() || !ps2recomp::allegrex::is_vfpu(insn)) bad_code(c, pc, "not a VFPU instruction");
  std::string full = insn.name;
  const std::size_t dot = full.rfind('.');
  const std::string base = dot == std::string::npos ? full : full.substr(0, dot);
  Ctx x{c, pc, raw, ps2recomp::allegrex::vfpu_size(raw)};
  const unsigned n = x.n;
  auto fail = [&]() { bad_code(c, pc, ("VFPU instruction not implemented: " + full).c_str()); };
  float a[4] = {}, b[4] = {}, r[4] = {};

  if (base == "vpfxs" || base == "vpfxt" || base == "vpfxd") {
    const unsigned p = base == "vpfxs" ? 0 : base == "vpfxt" ? 1 : 2;
    c.vpfx[p] = raw & (p == 2 ? 0xfffu : 0xfffffu);
    c.vpfx_on[p] = true;
    return;  // the prefix stays armed for the next instruction
  }
  if (base == "vnop" || base == "vsync" || base == "vflush") return;
  if (base == "viim") {
    const float v = static_cast<float>(static_cast<s16>(raw & 0xffff));
    c.v[vindex(x.vt(), 1, 0)] = v;
    x.end();
    return;
  }
  if (base == "vfim") {  // half float immediate
    const u32 h = raw & 0xffff;
    const u32 sign = (h >> 15) & 1, e = (h >> 10) & 31, m = h & 0x3ff;
    float v;
    if (e == 0) v = std::ldexp(static_cast<float>(m), -24);
    else if (e == 31) v = m ? NAN : INFINITY;
    else v = std::ldexp(static_cast<float>(m | 0x400), static_cast<int>(e) - 25);
    c.v[vindex(x.vt(), 1, 0)] = sign ? -v : v;
    x.end();
    return;
  }

  // ---- matrix instructions (sizes: pair, triple, quad = 2x2, 3x3, 4x4) ----
  auto mat_get = [&](u32 reg, unsigned i, unsigned j) { return c.v[mindex(reg, n, i, j)]; };
  if (base == "vmmov" || base == "vmzero" || base == "vmone" || base == "vmidt") {
    float res[4][4];
    float src_m[4][4];
    for (unsigned i = 0; i < n; ++i)
      for (unsigned j = 0; j < n; ++j) src_m[i][j] = base == "vmmov" ? mat_get(x.vs(), i, j) : 0.0f;
    for (unsigned i = 0; i < n; ++i)
      for (unsigned j = 0; j < n; ++j)
        res[i][j] = base == "vmmov" ? src_m[i][j] : base == "vmzero" ? 0.0f : base == "vmone" ? 1.0f : (i == j ? 1.0f : 0.0f);
    for (unsigned i = 0; i < n; ++i)
      for (unsigned j = 0; j < n; ++j) c.v[mindex(x.vd(), n, i, j)] = res[i][j];
    x.end();
    return;
  }
  if (base == "vmmul") {
    // vd(:, j) = transform(vs, vt(:, j)); the left operand is the matrix as the instruction names it, column i of it dotted with each
    // column of vt: vd(i, j) = sum_k vs_col(i)[k] * vt(k, j), where vs_col(i)[k] is the element (k, i) of the named matrix.
    float res[4][4];
    for (unsigned i = 0; i < n; ++i)
      for (unsigned j = 0; j < n; ++j) {
        float s = 0;
        for (unsigned k = 0; k < n; ++k) s += mat_get(x.vs(), k, i) * mat_get(x.vt(), k, j);
        res[i][j] = s;
      }
    for (unsigned i = 0; i < n; ++i)
      for (unsigned j = 0; j < n; ++j) c.v[mindex(x.vd(), n, i, j)] = res[i][j];
    x.end();
    return;
  }
  if (base == "vmscl") {
    const float s = c.v[vindex(x.vt(), 1, 0)];
    float res[4][4];
    for (unsigned i = 0; i < n; ++i)
      for (unsigned j = 0; j < n; ++j) res[i][j] = mat_get(x.vs(), i, j) * s;
    for (unsigned i = 0; i < n; ++i)
      for (unsigned j = 0; j < n; ++j) c.v[mindex(x.vd(), n, i, j)] = res[i][j];
    x.end();
    return;
  }
  if (base == "vtfm2" || base == "vtfm3" || base == "vtfm4" || base == "vhtfm2" || base == "vhtfm3" || base == "vhtfm4") {
    // The suffix names the size of the vector (tfmN: N elements in, N out). vs is the matrix, vt the vector: vd[i] = column_i(vs) . vt, where the
    // matrix column i is the vector (element (0, i) .. (N-1, i)) of the named matrix. vhtfm adds column N's last element as the w = 1 term.
    const unsigned dim = static_cast<unsigned>(base.back() - '0');
    const bool homog = base[1] == 'h';
    const unsigned in_n = homog ? dim - 1 : dim;
    float v[4];
    x.src(x.vt(), 1, in_n, v);
    float res[4] = {};
    for (unsigned i = 0; i < dim; ++i) {
      float s = 0;
      for (unsigned k = 0; k < in_n; ++k) s += c.v[mindex(x.vs(), dim, k, i)] * v[k];
      if (homog) s += c.v[mindex(x.vs(), dim, dim - 1, i)];
      res[i] = s;
    }
    x.dst(x.vd(), dim, res);
    x.end();
    return;
  }

  // ---- single result instructions ----
  if (base == "vdot" || base == "vhdp" || base == "vfad" || base == "vavg") {
    x.src(x.vs(), 0, n, a);
    float s = 0;
    if (base == "vdot" || base == "vhdp") {
      x.src(x.vt(), 1, n, b);
      for (unsigned i = 0; i < n; ++i) s += (base == "vhdp" && i == n - 1) ? b[i] : a[i] * b[i];
    } else {
      for (unsigned i = 0; i < n; ++i) s += a[i];
      if (base == "vavg") s /= static_cast<float>(n);
    }
    r[0] = s;
    x.dst(x.vd(), 1, r);
    x.end();
    return;
  }
  if (base == "vcmp") {
    x.src(x.vs(), 0, n, a);
    x.src(x.vt(), 1, n, b);
    const unsigned cond = raw & 15;
    u32 cc = 0;
    bool any = false, all = true;
    for (unsigned i = 0; i < n; ++i) {
      const bool t = eval_cond(cond, a[i], b[i]);
      cc |= static_cast<u32>(t) << i;
      any |= t;
      all &= t;
    }
    c.vcc = (c.vcc & ~0x3fu) | cc | (any ? 0x10u : 0) | (all ? 0x20u : 0);
    x.end();
    return;
  }
  if (base == "vcmovt" || base == "vcmovf") {
    x.src(x.vs(), 0, n, a);
    const unsigned sel = (raw >> 16) & 7;
    const bool want = base == "vcmovt";
    for (unsigned i = 0; i < n; ++i) {
      const bool cc = (c.vcc >> (sel == 6 ? i : sel)) & 1;
      r[i] = cc == want ? a[i] : c.v[vindex(x.vd(), n, i)];
    }
    // the unselected elements are written back unchanged (the destination prefix does not apply to them)
    for (unsigned i = 0; i < n; ++i) c.v[vindex(x.vd(), n, i)] = r[i];
    x.end();
    return;
  }
  if (base == "vcrs") {
    x.src(x.vs(), 0, 3, a);
    x.src(x.vt(), 1, 3, b);
    r[0] = a[1] * b[2];
    r[1] = a[2] * b[0];
    r[2] = a[0] * b[1];
    x.dst(x.vd(), 3, r);
    x.end();
    return;
  }
  if (base == "vscl") {
    x.src(x.vs(), 0, n, a);
    x.src(x.vt(), 1, 1, b);
    for (unsigned i = 0; i < n; ++i) r[i] = a[i] * b[0];
    x.dst(x.vd(), n, r);
    x.end();
    return;
  }
  if (base == "vcst") {
    for (unsigned i = 0; i < n; ++i) r[i] = cstval((raw >> 16) & 31);
    x.dst(x.vd(), n, r);
    x.end();
    return;
  }
  if (base == "vidt") {
    const unsigned at = x.vd() & 3;
    for (unsigned i = 0; i < n; ++i) r[i] = ((i + (n == 2 ? ((x.vd() >> 5) & 2) : 0)) & 3) == at ? 1.0f : 0.0f;
    x.dst(x.vd(), n, r);
    x.end();
    return;
  }
  if (base == "vzero" || base == "vone") {
    for (unsigned i = 0; i < n; ++i) r[i] = base == "vone" ? 1.0f : 0.0f;
    x.dst(x.vd(), n, r);
    x.end();
    return;
  }
  if (base == "vrot") {
    const unsigned imm = (raw >> 16) & 31, cs = imm & 3, sn = (imm >> 2) & 3;
    float ang;
    x.src(x.vs(), 0, 1, &ang);
    const float s = detmath::sinf(ang * kPi / 2), co = detmath::cosf(ang * kPi / 2);
    const bool neg = imm & 16;
    for (unsigned i = 0; i < n; ++i) r[i] = i == sn ? (neg ? -s : s) : i == cs ? co : 0.0f;
    if (cs == sn)
      for (unsigned i = 0; i < n; ++i) r[i] = neg ? -s : s;
    if (cs == sn && n > cs) r[cs] = neg ? -s : s;
    x.dst(x.vd(), n, r);
    x.end();
    return;
  }
  if (base == "vf2in" || base == "vf2iz" || base == "vf2iu" || base == "vf2id") {
    const int mode = base == "vf2in" ? 0 : base == "vf2iz" ? 1 : base == "vf2iu" ? 2 : 3;
    x.src(x.vs(), 0, n, a);
    const int scale = static_cast<int>((raw >> 16) & 31);
    for (unsigned i = 0; i < n; ++i) {
      const u32 w = f2i(a[i], mode, scale);
      std::memcpy(&r[i], &w, 4);
    }
    // an integer result is stored as bits: the destination prefix does not apply
    for (unsigned i = 0; i < n; ++i) c.v[vindex(x.vd(), n, i)] = r[i];
    x.end();
    return;
  }
  if (base == "vi2f") {
    x.src(x.vs(), 0, n, a);
    const int scale = static_cast<int>((raw >> 16) & 31);
    for (unsigned i = 0; i < n; ++i) {
      u32 w;
      std::memcpy(&w, &a[i], 4);
      r[i] = std::ldexp(static_cast<float>(static_cast<s32>(w)), -scale);
    }
    x.dst(x.vd(), n, r);
    x.end();
    return;
  }

  // ---- element-wise ----
  const bool binary = base == "vadd" || base == "vsub" || base == "vmul" || base == "vdiv" || base == "vmin" || base == "vmax" || base == "vsge" || base == "vslt" ||
                      base == "vsgn" || base == "vscmp";
  const bool unary = base == "vmov" || base == "vabs" || base == "vneg" || base == "vsat0" || base == "vsat1" || base == "vrcp" || base == "vrsq" || base == "vsqrt" ||
                     base == "vsin" || base == "vcos" || base == "vexp2" || base == "vlog2" || base == "vasin" || base == "vnrcp" || base == "vnsin" ||
                     base == "vrexp2" || base == "vocp";
  if (!binary && !unary) fail();
  x.src(x.vs(), 0, n, a);
  if (binary && base != "vsgn") x.src(x.vt(), 1, n, b);
  for (unsigned i = 0; i < n; ++i) {
    const float p = a[i], q = b[i];
    float v;
    if (base == "vadd") v = p + q;
    else if (base == "vsub") v = p - q;
    else if (base == "vmul") v = p * q;
    else if (base == "vdiv") v = p / q;
    else if (base == "vmin") v = std::fmin(p, q);
    else if (base == "vmax") v = std::fmax(p, q);
    else if (base == "vsge") v = p >= q ? 1.0f : 0.0f;
    else if (base == "vslt") v = p < q ? 1.0f : 0.0f;
    else if (base == "vscmp") v = p < q ? -1.0f : p > q ? 1.0f : 0.0f;
    else if (base == "vsgn") v = p < 0 ? -1.0f : p > 0 ? 1.0f : 0.0f;
    else if (base == "vmov") v = p;
    else if (base == "vabs") v = std::fabs(p);
    else if (base == "vneg") v = -p;
    else if (base == "vsat0") v = std::min(std::max(p, 0.0f), 1.0f);
    else if (base == "vsat1") v = std::min(std::max(p, -1.0f), 1.0f);
    else if (base == "vrcp") v = 1.0f / p;
    else if (base == "vrsq") v = 1.0f / std::sqrt(p);
    else if (base == "vsqrt") v = std::sqrt(p);
    else if (base == "vsin") v = detmath::sinf(p * kPi / 2);
    else if (base == "vcos") v = detmath::cosf(p * kPi / 2);
    else if (base == "vexp2") v = detmath::exp2f(p);
    else if (base == "vlog2") v = detmath::log2f(p);
    else if (base == "vasin") v = detmath::asinf(p) * 2 / kPi;
    else if (base == "vnrcp") v = -1.0f / p;
    else if (base == "vnsin") v = -detmath::sinf(p * kPi / 2);
    else if (base == "vrexp2") v = 1.0f / detmath::exp2f(p);
    else if (base == "vocp") v = 1.0f - p;
    else v = 1.0f - p;  // vocp
    r[i] = v;
  }
  x.dst(x.vd(), n, r);
  x.end();
}

}  // namespace psprt::ops
