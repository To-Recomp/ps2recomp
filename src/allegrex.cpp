// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/allegrex.hpp"

#include <cstdio>
#include <cstring>
#include <set>
#include <string>

#include "ps2recomp/allegrex_vfpu.hpp"

namespace ps2recomp::allegrex {

using r5900::Flow;
using r5900::Fmt;
using r5900::Insn;

namespace {

#include "allegrex_table.inc"

constexpr unsigned kFlagJump = 1, kFlagCond = 2, kFlagLikely = 4, kFlagLink = 8, kFlagVfpu = 16;

bool is(const char* a, const char* b) { return std::strcmp(a, b) == 0; }

bool one_of(const char* n, std::initializer_list<const char*> l) {
  for (const char* s : l)
    if (is(n, s)) return true;
  return false;
}

Fmt format_of(const char* n, unsigned flags) {
  if (flags & kFlagVfpu) return Fmt::Ext;
  if (one_of(n, {"add", "addu", "sub", "subu", "and", "or", "xor", "nor", "slt", "sltu", "movz", "movn", "max", "min"})) return Fmt::RdRsRt;
  if (one_of(n, {"sll", "srl", "sra", "rotr"})) return Fmt::RdRtSa;
  if (one_of(n, {"sllv", "srlv", "srav", "rotrv"})) return Fmt::RdRtRs;
  if (one_of(n, {"seb", "seh", "wsbh", "wsbw", "bitrev"})) return Fmt::RdRt;
  if (one_of(n, {"clz", "clo", "jalr"})) return Fmt::RdRs;
  if (one_of(n, {"jr", "mthi", "mtlo"})) return Fmt::Rs;
  if (one_of(n, {"mfhi", "mflo"})) return Fmt::Rd;
  if (one_of(n, {"mult", "multu", "div", "divu", "madd", "maddu", "msub", "msubu", "tge", "tgeu", "tlt", "tltu", "teq", "tne"})) return Fmt::RsRt;
  if (one_of(n, {"addi", "addiu", "slti", "sltiu"})) return Fmt::RtRsImm;
  if (one_of(n, {"andi", "ori", "xori"})) return Fmt::RtRsUimm;
  if (is(n, "lui")) return Fmt::RtUimm;
  if (one_of(n, {"lb", "lh", "lw", "lbu", "lhu", "lwl", "lwr", "sb", "sh", "sw", "swl", "swr", "ll", "sc"})) return Fmt::RtMem;
  if (one_of(n, {"lwc1", "swc1"})) return Fmt::FtMem;
  if (one_of(n, {"beq", "bne", "beql", "bnel"})) return Fmt::RsRtTarget;
  if (one_of(n, {"blez", "bgtz", "blezl", "bgtzl", "bltz", "bgez", "bltzl", "bgezl", "bltzal", "bgezal", "bltzall", "bgezall"})) return Fmt::RsTarget;
  if (one_of(n, {"j", "jal", "bc1f", "bc1t", "bc1fl", "bc1tl"})) return Fmt::Target;
  if (one_of(n, {"mfc0", "mtc0", "cfc0", "ctc0"})) return Fmt::RtC0;
  if (one_of(n, {"mfc1", "mtc1", "cfc1", "ctc1"})) return Fmt::RtFs;
  if (one_of(n, {"add.s", "sub.s", "mul.s", "div.s"})) return Fmt::FdFsFt;
  if (one_of(n, {"sqrt.s", "abs.s", "mov.s", "neg.s", "round.w.s", "trunc.w.s", "ceil.w.s", "floor.w.s", "cvt.w.s", "cvt.s.w"})) return Fmt::FdFs;
  if (std::strncmp(n, "c.", 2) == 0) return Fmt::FsFt;
  if (one_of(n, {"syscall", "break"})) return Fmt::Code;
  if (is(n, "cache")) return Fmt::Hint;
  if (one_of(n, {"ext", "ins"})) return Fmt::Ext;
  if (one_of(n, {"mfic", "mtic"})) return Fmt::RtC0;
  return Fmt::None;
}

}  // namespace

Insn decode(std::uint32_t raw, std::uint32_t pc) {
  Insn i;
  i.raw = raw;
  i.pc = pc;
  unsigned level = 0;
  for (int guard = 0; guard < 8; ++guard) {
    const auto& L = kLevels[level];
    const auto& e = kEntries[L.first + ((raw >> L.shift) & ((1u << L.bits) - 1))];
    if (e.kind == 0) return i;
    if (e.kind == 2) {
      level = e.index;
      continue;
    }
    const char* name = kNames[e.index];
    if (is(name, "??") || is(name, "BranchPair") || is(name, "CallRepl")) return i;
    const unsigned flags = e.flags;
    if (is(name, "srl") && (raw & (1u << 21))) name = "rotr";
    else if (is(name, "srlv") && (raw & (1u << 6))) name = "rotrv";
    i.name = name;
    i.fmt = format_of(name, flags);
    const std::int32_t simm = static_cast<std::int16_t>(raw & 0xffff);
    if (flags & kFlagJump) {
      if (is(name, "j")) {
        i.flow = Flow::Jump;
        i.target = ((pc + 4) & 0xf0000000u) | ((raw & 0x03ffffffu) << 2);
      } else if (is(name, "jal")) {
        i.flow = Flow::Call;
        i.target = ((pc + 4) & 0xf0000000u) | ((raw & 0x03ffffffu) << 2);
      } else if (is(name, "jr")) {
        i.flow = i.rs() == 31 ? Flow::Return : Flow::JumpReg;
      } else if (is(name, "jalr")) {
        i.flow = Flow::CallReg;
      }
    } else if (flags & kFlagCond) {
      i.target = pc + 4 + static_cast<std::uint32_t>(simm * 4);
      if (flags & kFlagLink) i.flow = Flow::Call;
      else i.flow = (flags & kFlagLikely) ? Flow::BranchLikely : Flow::Branch;
    } else if (one_of(name, {"syscall", "break"})) {
      i.flow = Flow::Trap;
    } else if (is(name, "eret")) {
      i.flow = Flow::Eret;
    }
    // Names that PPSSPP marks only through flags the table lacks.
    if (one_of(name, {"jr", "jalr"}) && i.flow == Flow::Next) i.flow = is(name, "jr") ? (i.rs() == 31 ? Flow::Return : Flow::JumpReg) : Flow::CallReg;
    if (one_of(name, {"bltzal", "bgezal", "bltzall", "bgezall"})) i.flow = Flow::Call;
    if (one_of(name, {"beql", "bnel", "blezl", "bgtzl", "bltzl", "bgezl", "bc1fl", "bc1tl", "bvfl", "bvtl"})) i.flow = Flow::BranchLikely;
    return i;
  }
  return i;
}

namespace {

const char* vsuffix(unsigned n) {
  static const char* s[] = {"", ".s", ".p", ".t", ".q"};
  return s[n];
}

std::string vec_name(unsigned n, unsigned f) {
  const unsigned mtx = (f >> 2) & 7, col = f & 3;
  unsigned row = 0;
  bool tr = (f >> 5) & 1;
  switch (n) {
    case 1: tr = false; row = (f >> 5) & 3; break;
    case 2: row = (f >> 5) & 2; break;
    case 3: row = (f >> 6) & 1; break;
    default: row = (f >> 5) & 2; break;
  }
  char b[16];
  std::snprintf(b, sizeof b, "%c%u%u%u", n == 1 ? 'S' : tr ? 'R' : 'C', mtx, col, row);
  return b;
}

std::string mat_name(unsigned n, unsigned f) {
  const unsigned mtx = (f >> 2) & 7, col = f & 3;
  unsigned row = 0;
  switch (n) {
    case 2: row = (f >> 5) & 2; break;
    case 3: row = (f >> 6) & 1; break;
    default: row = (f >> 5) & 2; break;
  }
  char b[16];
  std::snprintf(b, sizeof b, "%c%u%u%u", (f >> 5) & 1 ? 'E' : 'M', mtx, col, row);
  return b;
}

}  // namespace

std::string operands(const Insn& i) {
  char b[160];
  const char* nm = i.name;
  const std::uint32_t raw = i.raw;
  if (is(nm, "ext")) {
    std::snprintf(b, sizeof b, " r%u,r%u,%u,%u", i.rt(), i.rs(), i.sa(), i.rd() + 1);
    return b;
  }
  if (is(nm, "ins")) {
    std::snprintf(b, sizeof b, " r%u,r%u,%u,%u", i.rt(), i.rs(), i.sa(), i.rd() - i.sa() + 1);
    return b;
  }
  // VFPU. The size lives in bits 7 and 15; the register fields are vd (0..6), vs (8..14), vt (16..22).
  const unsigned vd = raw & 0x7f, vs = (raw >> 8) & 0x7f, vt = (raw >> 16) & 0x7f;
  const unsigned n = vfpu_size(raw);
  std::string out = vsuffix(n);
  auto V = [&](unsigned k, unsigned f) { return vec_name(k, f); };
  auto M = [&](unsigned f) { return mat_name(n, f); };
  const std::int32_t off = static_cast<std::int16_t>(raw & 0xfffc);
  if (one_of(nm, {"lv.s", "sv.s"})) {
    std::snprintf(b, sizeof b, " %s,%d(r%u)", vec_name(1, ((raw >> 16) & 31) | ((raw & 3) << 5)).c_str(), off, i.rs());
  } else if (one_of(nm, {"lv.q", "sv.q", "lv", "sv"})) {
    out = "";
    std::snprintf(b, sizeof b, " %s,%d(r%u)%s", vec_name(4, ((raw >> 16) & 31) | ((raw & 1) << 5)).c_str(), off, i.rs(), (raw & 2) ? " wb" : "");
  } else if (one_of(nm, {"vmmul", "v(h)tfm2", "v(h)tfm3", "v(h)tfm4"})) {
    std::snprintf(b, sizeof b, " %s,%s,%s", M(vd).c_str(), M(vs).c_str(), V(n, vt).c_str());
  } else if (one_of(nm, {"vmmov", "vmscl"})) {
    std::snprintf(b, sizeof b, " %s,%s", M(vd).c_str(), M(vs).c_str());
  } else if (one_of(nm, {"vmidt", "vmzero", "vmone"})) {
    std::snprintf(b, sizeof b, " %s", M(vd).c_str());
  } else if (one_of(nm, {"vzero", "vone", "vidt", "vrndi", "vrndf1", "vrndf2", "vcst", "viim.s", "vfim.s", "vflush", "vrnds"})) {
    std::snprintf(b, sizeof b, " %s (raw 0x%08x)", V(n, vd).c_str(), raw);
  } else if (one_of(nm, {"vdot", "vhdp", "vdet"})) {
    std::snprintf(b, sizeof b, " %s,%s,%s", V(1, vd).c_str(), V(n, vs).c_str(), V(n, vt).c_str());
  } else if (is(nm, "vscl")) {
    std::snprintf(b, sizeof b, " %s,%s,%s", V(n, vd).c_str(), V(n, vs).c_str(), V(1, vt).c_str());
  } else if (one_of(nm, {"vadd", "vsub", "vmul", "vdiv", "vmin", "vmax", "vscmp", "vsge", "vslt", "vsbn", "vcrs", "vcmp", "vcmov", "vcrsp.t/vqmul.q"})) {
    std::snprintf(b, sizeof b, " %s,%s,%s", V(n, vd).c_str(), V(n, vs).c_str(), V(n, vt).c_str());
  } else if (one_of(nm, {"vfad", "vavg"})) {
    std::snprintf(b, sizeof b, " %s,%s", V(1, vd).c_str(), V(n, vs).c_str());
  } else if (one_of(nm, {"vpfxs", "vpfxt", "vpfxd"})) {
    out = "";
    std::snprintf(b, sizeof b, " 0x%06x", raw & 0xffffff);
  } else if (one_of(nm, {"mfv", "mtv", "vmfvc", "vmtvc", "mfvc", "mtvc"})) {
    std::snprintf(b, sizeof b, " r%u,%u", i.rt(), raw & 0xff);
  } else {  // the one-source family: vmov, vabs, vneg, vf2in, vi2f, vsin, ...
    std::snprintf(b, sizeof b, " %s,%s", V(n, vd).c_str(), V(n, vs).c_str());
  }
  return out + b;
}

}  // namespace ps2recomp::allegrex
