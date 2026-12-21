// SPDX-License-Identifier: GPL-3.0-or-later
// Decoder for the Emotion Engine's R5900 (MIPS III + its own integer, MMI, FPU and COP2/VU0 macro
// instructions). Control flow is classified here; operand text is only for the disassembler.
#include "ps2recomp/r5900.hpp"

#include <cstdio>

namespace ps2recomp::r5900 {

namespace {

struct Entry {
  const char* name;
  Fmt fmt;
  Flow flow;
};

constexpr Entry kNone{nullptr, Fmt::None, Flow::Next};
constexpr Flow N = Flow::Next;

const char* const kGpr[32] = {"zero", "at", "v0", "v1", "a0", "a1", "a2", "a3", "t0", "t1", "t2",
                              "t3",   "t4", "t5", "t6", "t7", "s0", "s1", "s2", "s3", "s4", "s5",
                              "s6",   "s7", "t8", "t9", "k0", "k1", "gp", "sp", "fp", "ra"};

Entry special(std::uint32_t f, std::uint32_t rs, std::uint32_t rd) {
  switch (f) {
    case 0x00: return {"sll", Fmt::RdRtSa, N};
    case 0x02: return {"srl", Fmt::RdRtSa, N};
    case 0x03: return {"sra", Fmt::RdRtSa, N};
    case 0x04: return {"sllv", Fmt::RdRtRs, N};
    case 0x06: return {"srlv", Fmt::RdRtRs, N};
    case 0x07: return {"srav", Fmt::RdRtRs, N};
    case 0x08: return {"jr", Fmt::Rs, rs == 31 ? Flow::Return : Flow::JumpReg};
    case 0x09: return {"jalr", Fmt::RdRs, Flow::CallReg};
    case 0x0A: return {"movz", Fmt::RdRsRt, N};
    case 0x0B: return {"movn", Fmt::RdRsRt, N};
    case 0x0C: return {"syscall", Fmt::Code, Flow::Trap};
    case 0x0D: return {"break", Fmt::Code, Flow::Trap};
    case 0x0F: return {"sync", Fmt::None, N};
    case 0x10: return {"mfhi", Fmt::Rd, N};
    case 0x11: return {"mthi", Fmt::Rs, N};
    case 0x12: return {"mflo", Fmt::Rd, N};
    case 0x13: return {"mtlo", Fmt::Rs, N};
    case 0x14: return {"dsllv", Fmt::RdRtRs, N};
    case 0x16: return {"dsrlv", Fmt::RdRtRs, N};
    case 0x17: return {"dsrav", Fmt::RdRtRs, N};
    case 0x18: return {"mult", rd ? Fmt::RdRsRt : Fmt::RsRt, N};
    case 0x19: return {"multu", rd ? Fmt::RdRsRt : Fmt::RsRt, N};
    case 0x1A: return {"div", Fmt::RsRt, N};
    case 0x1B: return {"divu", Fmt::RsRt, N};
    case 0x20: return {"add", Fmt::RdRsRt, N};
    case 0x21: return {"addu", Fmt::RdRsRt, N};
    case 0x22: return {"sub", Fmt::RdRsRt, N};
    case 0x23: return {"subu", Fmt::RdRsRt, N};
    case 0x24: return {"and", Fmt::RdRsRt, N};
    case 0x25: return {"or", Fmt::RdRsRt, N};
    case 0x26: return {"xor", Fmt::RdRsRt, N};
    case 0x27: return {"nor", Fmt::RdRsRt, N};
    case 0x28: return {"mfsa", Fmt::Rd, N};
    case 0x29: return {"mtsa", Fmt::Rs, N};
    case 0x2A: return {"slt", Fmt::RdRsRt, N};
    case 0x2B: return {"sltu", Fmt::RdRsRt, N};
    case 0x2C: return {"dadd", Fmt::RdRsRt, N};
    case 0x2D: return {"daddu", Fmt::RdRsRt, N};
    case 0x2E: return {"dsub", Fmt::RdRsRt, N};
    case 0x2F: return {"dsubu", Fmt::RdRsRt, N};
    case 0x30: return {"tge", Fmt::RsRt, Flow::Next};
    case 0x31: return {"tgeu", Fmt::RsRt, N};
    case 0x32: return {"tlt", Fmt::RsRt, N};
    case 0x33: return {"tltu", Fmt::RsRt, N};
    case 0x34: return {"teq", Fmt::RsRt, N};
    case 0x36: return {"tne", Fmt::RsRt, N};
    case 0x38: return {"dsll", Fmt::RdRtSa, N};
    case 0x3A: return {"dsrl", Fmt::RdRtSa, N};
    case 0x3B: return {"dsra", Fmt::RdRtSa, N};
    case 0x3C: return {"dsll32", Fmt::RdRtSa, N};
    case 0x3E: return {"dsrl32", Fmt::RdRtSa, N};
    case 0x3F: return {"dsra32", Fmt::RdRtSa, N};
    default: return kNone;
  }
}

Entry regimm(std::uint32_t rt) {
  switch (rt) {
    case 0x00: return {"bltz", Fmt::RsTarget, Flow::Branch};
    case 0x01: return {"bgez", Fmt::RsTarget, Flow::Branch};
    case 0x02: return {"bltzl", Fmt::RsTarget, Flow::BranchLikely};
    case 0x03: return {"bgezl", Fmt::RsTarget, Flow::BranchLikely};
    case 0x08: return {"tgei", Fmt::RsImm, N};
    case 0x09: return {"tgeiu", Fmt::RsImm, N};
    case 0x0A: return {"tlti", Fmt::RsImm, N};
    case 0x0B: return {"tltiu", Fmt::RsImm, N};
    case 0x0C: return {"teqi", Fmt::RsImm, N};
    case 0x0E: return {"tnei", Fmt::RsImm, N};
    case 0x10: return {"bltzal", Fmt::RsTarget, Flow::Call};
    case 0x11: return {"bgezal", Fmt::RsTarget, Flow::Call};
    case 0x12: return {"bltzall", Fmt::RsTarget, Flow::Call};
    case 0x13: return {"bgezall", Fmt::RsTarget, Flow::Call};
    case 0x18: return {"mtsab", Fmt::RsImm, N};
    case 0x19: return {"mtsah", Fmt::RsImm, N};
    default: return kNone;
  }
}

Entry cop0(std::uint32_t raw) {
  const std::uint32_t rs = (raw >> 21) & 31, rt = (raw >> 16) & 31;
  switch (rs) {
    case 0x00: return {"mfc0", Fmt::RtC0, N};
    case 0x04: return {"mtc0", Fmt::RtC0, N};
    case 0x08:
      switch (rt) {
        case 0: return {"bc0f", Fmt::Target, Flow::Branch};
        case 1: return {"bc0t", Fmt::Target, Flow::Branch};
        case 2: return {"bc0fl", Fmt::Target, Flow::BranchLikely};
        case 3: return {"bc0tl", Fmt::Target, Flow::BranchLikely};
        default: return kNone;
      }
    case 0x10:
      switch (raw & 63) {
        case 0x01: return {"tlbr", Fmt::None, N};
        case 0x02: return {"tlbwi", Fmt::None, N};
        case 0x06: return {"tlbwr", Fmt::None, N};
        case 0x08: return {"tlbp", Fmt::None, N};
        case 0x18: return {"eret", Fmt::None, Flow::Eret};
        case 0x38: return {"ei", Fmt::None, N};
        case 0x39: return {"di", Fmt::None, N};
        default: return kNone;
      }
    default: return kNone;
  }
}

Entry cop1(std::uint32_t raw) {
  const std::uint32_t rs = (raw >> 21) & 31, rt = (raw >> 16) & 31, f = raw & 63;
  switch (rs) {
    case 0x00: return {"mfc1", Fmt::RtFs, N};
    case 0x02: return {"cfc1", Fmt::RtFs, N};
    case 0x04: return {"mtc1", Fmt::RtFs, N};
    case 0x06: return {"ctc1", Fmt::RtFs, N};
    case 0x08:
      switch (rt) {
        case 0: return {"bc1f", Fmt::Target, Flow::Branch};
        case 1: return {"bc1t", Fmt::Target, Flow::Branch};
        case 2: return {"bc1fl", Fmt::Target, Flow::BranchLikely};
        case 3: return {"bc1tl", Fmt::Target, Flow::BranchLikely};
        default: return kNone;
      }
    case 0x10:  // S
      switch (f) {
        case 0x00: return {"add.s", Fmt::FdFsFt, N};
        case 0x01: return {"sub.s", Fmt::FdFsFt, N};
        case 0x02: return {"mul.s", Fmt::FdFsFt, N};
        case 0x03: return {"div.s", Fmt::FdFsFt, N};
        case 0x04: return {"sqrt.s", Fmt::FdFs, N};
        case 0x05: return {"abs.s", Fmt::FdFs, N};
        case 0x06: return {"mov.s", Fmt::FdFs, N};
        case 0x07: return {"neg.s", Fmt::FdFs, N};
        case 0x16: return {"rsqrt.s", Fmt::FdFsFt, N};
        case 0x18: return {"adda.s", Fmt::FsFt, N};
        case 0x19: return {"suba.s", Fmt::FsFt, N};
        case 0x1A: return {"mula.s", Fmt::FsFt, N};
        case 0x1C: return {"madd.s", Fmt::FdFsFt, N};
        case 0x1D: return {"msub.s", Fmt::FdFsFt, N};
        case 0x1E: return {"madda.s", Fmt::FsFt, N};
        case 0x1F: return {"msuba.s", Fmt::FsFt, N};
        case 0x24: return {"cvt.w.s", Fmt::FdFs, N};
        case 0x28: return {"max.s", Fmt::FdFsFt, N};
        case 0x29: return {"min.s", Fmt::FdFsFt, N};
        case 0x30: return {"c.f.s", Fmt::FsFt, N};
        case 0x32: return {"c.eq.s", Fmt::FsFt, N};
        case 0x34: return {"c.lt.s", Fmt::FsFt, N};
        case 0x36: return {"c.le.s", Fmt::FsFt, N};
        default: return kNone;
      }
    case 0x14:  // W
      if (f == 0x20) return {"cvt.s.w", Fmt::FdFs, N};
      return kNone;
    default: return kNone;
  }
}

const char* const kSpecial1[0x40] = {
    "vaddx", "vaddy", "vaddz", "vaddw", "vsubx", "vsuby", "vsubz", "vsubw", "vmaddx", "vmaddy", "vmaddz", "vmaddw",
    "vmsubx", "vmsuby", "vmsubz", "vmsubw", "vmaxx", "vmaxy", "vmaxz", "vmaxw", "vminix", "vminiy", "vminiz", "vminiw",
    "vmulx", "vmuly", "vmulz", "vmulw", "vmulq", "vmaxi", "vmuli", "vminii", "vaddq", "vmaddq", "vaddi", "vmaddi",
    "vsubq", "vmsubq", "vsubi", "vmsubi", "vadd", "vmadd", "vmul", "vmax", "vsub", "vmsub", "vopmsub", "vmini",
    "viadd", "visub", "viaddi", nullptr, "viand", "vior", nullptr, nullptr, "vcallms", "vcallmsr", nullptr, nullptr,
    nullptr, nullptr, nullptr, nullptr};

// COP2 special2: index = (bits 10..6) << 2 | (bits 1..0).
const char* const kSpecial2[0x44] = {
    "vaddax", "vadday", "vaddaz", "vaddaw", "vsubax", "vsubay", "vsubaz", "vsubaw", "vmaddax", "vmadday", "vmaddaz",
    "vmaddaw", "vmsubax", "vmsubay", "vmsubaz", "vmsubaw", "vitof0", "vitof4", "vitof12", "vitof15", "vftoi0",
    "vftoi4", "vftoi12", "vftoi15", "vmulax", "vmulay", "vmulaz", "vmulaw", "vmulaq", "vabs", "vmulai", "vclipw",
    "vaddaq", "vmaddaq", "vaddai", "vmaddai", "vsubaq", "vmsubaq", "vsubai", "vmsubai", "vadda", "vmadda", "vmula",
    nullptr, "vsuba", "vmsuba", "vopmula", "vnop", "vmove", "vmr32", nullptr, nullptr, "vlqi", "vsqi", "vlqd", "vsqd",
    "vdiv", "vsqrt", "vrsqrt", "vwaitq", "vmtir", "vmfir", "vilwr", "viswr", "vrnext", "vrget", "vrinit", "vrxor"};

Entry cop2(std::uint32_t raw) {
  const std::uint32_t rs = (raw >> 21) & 31, rt = (raw >> 16) & 31;
  switch (rs) {
    case 0x01: return {"qmfc2", Fmt::RtVf, N};
    case 0x02: return {"cfc2", Fmt::RtVi, N};
    case 0x05: return {"qmtc2", Fmt::RtVf, N};
    case 0x06: return {"ctc2", Fmt::RtVi, N};
    case 0x08:
      switch (rt) {
        case 0: return {"bc2f", Fmt::Target, Flow::Branch};
        case 1: return {"bc2t", Fmt::Target, Flow::Branch};
        case 2: return {"bc2fl", Fmt::Target, Flow::BranchLikely};
        case 3: return {"bc2tl", Fmt::Target, Flow::BranchLikely};
        default: return kNone;
      }
    default:
      if (rs < 0x10) return kNone;
      {
        const std::uint32_t f = raw & 63;
        if (f >= 0x3C) {
          const std::uint32_t idx = (((raw >> 6) & 31) << 2) | (f & 3);
          if (idx < 0x44 && kSpecial2[idx]) return {kSpecial2[idx], Fmt::Vu0, N};
          return kNone;
        }
        if (kSpecial1[f]) return {kSpecial1[f], Fmt::Vu0, N};
        return kNone;
      }
  }
}

Entry mmi0(std::uint32_t sa) {
  switch (sa) {
    case 0: return {"paddw", Fmt::RdRsRt, N};   case 1: return {"psubw", Fmt::RdRsRt, N};
    case 2: return {"pcgtw", Fmt::RdRsRt, N};   case 3: return {"pmaxw", Fmt::RdRsRt, N};
    case 4: return {"paddh", Fmt::RdRsRt, N};   case 5: return {"psubh", Fmt::RdRsRt, N};
    case 6: return {"pcgth", Fmt::RdRsRt, N};   case 7: return {"pmaxh", Fmt::RdRsRt, N};
    case 8: return {"paddb", Fmt::RdRsRt, N};   case 9: return {"psubb", Fmt::RdRsRt, N};
    case 10: return {"pcgtb", Fmt::RdRsRt, N};  case 16: return {"paddsw", Fmt::RdRsRt, N};
    case 17: return {"psubsw", Fmt::RdRsRt, N}; case 18: return {"pextlw", Fmt::RdRsRt, N};
    case 19: return {"ppacw", Fmt::RdRsRt, N};  case 20: return {"paddsh", Fmt::RdRsRt, N};
    case 21: return {"psubsh", Fmt::RdRsRt, N}; case 22: return {"pextlh", Fmt::RdRsRt, N};
    case 23: return {"ppach", Fmt::RdRsRt, N};  case 24: return {"paddsb", Fmt::RdRsRt, N};
    case 25: return {"psubsb", Fmt::RdRsRt, N}; case 26: return {"pextlb", Fmt::RdRsRt, N};
    case 27: return {"ppacb", Fmt::RdRsRt, N};  case 30: return {"pext5", Fmt::RdRt, N};
    case 31: return {"ppac5", Fmt::RdRt, N};
    default: return kNone;
  }
}

Entry mmi1(std::uint32_t sa) {
  switch (sa) {
    case 1: return {"pabsw", Fmt::RdRt, N};     case 2: return {"pceqw", Fmt::RdRsRt, N};
    case 3: return {"pminw", Fmt::RdRsRt, N};   case 4: return {"padsbh", Fmt::RdRsRt, N};
    case 5: return {"pabsh", Fmt::RdRt, N};     case 6: return {"pceqh", Fmt::RdRsRt, N};
    case 7: return {"pminh", Fmt::RdRsRt, N};   case 10: return {"pceqb", Fmt::RdRsRt, N};
    case 16: return {"padduw", Fmt::RdRsRt, N}; case 17: return {"psubuw", Fmt::RdRsRt, N};
    case 18: return {"pextuw", Fmt::RdRsRt, N}; case 20: return {"padduh", Fmt::RdRsRt, N};
    case 21: return {"psubuh", Fmt::RdRsRt, N}; case 22: return {"pextuh", Fmt::RdRsRt, N};
    case 24: return {"paddub", Fmt::RdRsRt, N}; case 25: return {"psubub", Fmt::RdRsRt, N};
    case 26: return {"pextub", Fmt::RdRsRt, N}; case 27: return {"qfsrv", Fmt::RdRsRt, N};
    default: return kNone;
  }
}

Entry mmi2(std::uint32_t sa) {
  switch (sa) {
    case 0: return {"pmaddw", Fmt::RdRsRt, N};  case 2: return {"psllvw", Fmt::RdRtRs, N};
    case 3: return {"psrlvw", Fmt::RdRtRs, N};  case 4: return {"pmsubw", Fmt::RdRsRt, N};
    case 8: return {"pmfhi", Fmt::Rd, N};       case 9: return {"pmflo", Fmt::Rd, N};
    case 10: return {"pinth", Fmt::RdRsRt, N};  case 12: return {"pmultw", Fmt::RdRsRt, N};
    case 13: return {"pdivw", Fmt::RsRt, N};    case 14: return {"pcpyld", Fmt::RdRsRt, N};
    case 16: return {"pmaddh", Fmt::RdRsRt, N}; case 17: return {"phmadh", Fmt::RdRsRt, N};
    case 18: return {"pand", Fmt::RdRsRt, N};   case 19: return {"pxor", Fmt::RdRsRt, N};
    case 20: return {"pmsubh", Fmt::RdRsRt, N}; case 21: return {"phmsbh", Fmt::RdRsRt, N};
    case 26: return {"pexeh", Fmt::RdRt, N};    case 27: return {"prevh", Fmt::RdRt, N};
    case 28: return {"pmulth", Fmt::RdRsRt, N}; case 29: return {"pdivbw", Fmt::RsRt, N};
    case 30: return {"pexew", Fmt::RdRt, N};    case 31: return {"prot3w", Fmt::RdRt, N};
    default: return kNone;
  }
}

Entry mmi3(std::uint32_t sa) {
  switch (sa) {
    case 0: return {"pmadduw", Fmt::RdRsRt, N}; case 3: return {"psravw", Fmt::RdRtRs, N};
    case 8: return {"pmthi", Fmt::Rs, N};       case 9: return {"pmtlo", Fmt::Rs, N};
    case 10: return {"pinteh", Fmt::RdRsRt, N}; case 12: return {"pmultuw", Fmt::RdRsRt, N};
    case 13: return {"pdivuw", Fmt::RsRt, N};   case 14: return {"pcpyud", Fmt::RdRsRt, N};
    case 18: return {"por", Fmt::RdRsRt, N};    case 19: return {"pnor", Fmt::RdRsRt, N};
    case 26: return {"pexch", Fmt::RdRt, N};    case 27: return {"pcpyh", Fmt::RdRt, N};
    case 30: return {"pexcw", Fmt::RdRt, N};
    default: return kNone;
  }
}

Entry mmi(std::uint32_t raw) {
  const std::uint32_t f = raw & 63, sa = (raw >> 6) & 31;
  switch (f) {
    case 0x00: return {"madd", Fmt::RdRsRt, N};   case 0x01: return {"maddu", Fmt::RdRsRt, N};
    case 0x04: return {"plzcw", Fmt::RdRs, N};    case 0x08: return mmi0(sa);
    case 0x09: return mmi2(sa);                    case 0x10: return {"mfhi1", Fmt::Rd, N};
    case 0x11: return {"mthi1", Fmt::Rs, N};      case 0x12: return {"mflo1", Fmt::Rd, N};
    case 0x13: return {"mtlo1", Fmt::Rs, N};      case 0x18: return {"mult1", Fmt::RdRsRt, N};
    case 0x19: return {"multu1", Fmt::RdRsRt, N}; case 0x1A: return {"div1", Fmt::RsRt, N};
    case 0x1B: return {"divu1", Fmt::RsRt, N};    case 0x20: return {"madd1", Fmt::RdRsRt, N};
    case 0x21: return {"maddu1", Fmt::RdRsRt, N}; case 0x28: return mmi1(sa);
    case 0x29: return mmi3(sa);                    case 0x30: return {"pmfhl", Fmt::Rd, N};
    case 0x31: return {"pmthl", Fmt::Rs, N};      case 0x34: return {"psllh", Fmt::RdRtSa, N};
    case 0x36: return {"psrlh", Fmt::RdRtSa, N};  case 0x37: return {"psrah", Fmt::RdRtSa, N};
    case 0x3C: return {"psllw", Fmt::RdRtSa, N};  case 0x3E: return {"psrlw", Fmt::RdRtSa, N};
    case 0x3F: return {"psraw", Fmt::RdRtSa, N};
    default: return kNone;
  }
}

Entry primary(std::uint32_t raw) {
  const std::uint32_t op = raw >> 26;
  switch (op) {
    case 0x00: return special(raw & 63, (raw >> 21) & 31, (raw >> 11) & 31);
    case 0x01: return regimm((raw >> 16) & 31);
    case 0x02: return {"j", Fmt::Target, Flow::Jump};
    case 0x03: return {"jal", Fmt::Target, Flow::Call};
    case 0x04: return {"beq", Fmt::RsRtTarget, Flow::Branch};
    case 0x05: return {"bne", Fmt::RsRtTarget, Flow::Branch};
    case 0x06: return {"blez", Fmt::RsTarget, Flow::Branch};
    case 0x07: return {"bgtz", Fmt::RsTarget, Flow::Branch};
    case 0x08: return {"addi", Fmt::RtRsImm, N};
    case 0x09: return {"addiu", Fmt::RtRsImm, N};
    case 0x0A: return {"slti", Fmt::RtRsImm, N};
    case 0x0B: return {"sltiu", Fmt::RtRsImm, N};
    case 0x0C: return {"andi", Fmt::RtRsUimm, N};
    case 0x0D: return {"ori", Fmt::RtRsUimm, N};
    case 0x0E: return {"xori", Fmt::RtRsUimm, N};
    case 0x0F: return {"lui", Fmt::RtUimm, N};
    case 0x10: return cop0(raw);
    case 0x11: return cop1(raw);
    case 0x12: return cop2(raw);
    case 0x14: return {"beql", Fmt::RsRtTarget, Flow::BranchLikely};
    case 0x15: return {"bnel", Fmt::RsRtTarget, Flow::BranchLikely};
    case 0x16: return {"blezl", Fmt::RsTarget, Flow::BranchLikely};
    case 0x17: return {"bgtzl", Fmt::RsTarget, Flow::BranchLikely};
    case 0x18: return {"daddi", Fmt::RtRsImm, N};
    case 0x19: return {"daddiu", Fmt::RtRsImm, N};
    case 0x1A: return {"ldl", Fmt::RtMem, N};
    case 0x1B: return {"ldr", Fmt::RtMem, N};
    case 0x1C: return mmi(raw);
    case 0x1E: return {"lq", Fmt::RtMem, N};
    case 0x1F: return {"sq", Fmt::RtMem, N};
    case 0x20: return {"lb", Fmt::RtMem, N};
    case 0x21: return {"lh", Fmt::RtMem, N};
    case 0x22: return {"lwl", Fmt::RtMem, N};
    case 0x23: return {"lw", Fmt::RtMem, N};
    case 0x24: return {"lbu", Fmt::RtMem, N};
    case 0x25: return {"lhu", Fmt::RtMem, N};
    case 0x26: return {"lwr", Fmt::RtMem, N};
    case 0x27: return {"lwu", Fmt::RtMem, N};
    case 0x28: return {"sb", Fmt::RtMem, N};
    case 0x29: return {"sh", Fmt::RtMem, N};
    case 0x2A: return {"swl", Fmt::RtMem, N};
    case 0x2B: return {"sw", Fmt::RtMem, N};
    case 0x2C: return {"sdl", Fmt::RtMem, N};
    case 0x2D: return {"sdr", Fmt::RtMem, N};
    case 0x2E: return {"swr", Fmt::RtMem, N};
    case 0x2F: return {"cache", Fmt::Hint, N};
    case 0x31: return {"lwc1", Fmt::FtMem, N};
    case 0x33: return {"pref", Fmt::Hint, N};
    case 0x36: return {"lqc2", Fmt::VtMem, N};
    case 0x37: return {"ld", Fmt::RtMem, N};
    case 0x39: return {"swc1", Fmt::FtMem, N};
    case 0x3E: return {"sqc2", Fmt::VtMem, N};
    case 0x3F: return {"sd", Fmt::RtMem, N};
    default: return kNone;
  }
}

}  // namespace

const char* gpr_name(unsigned r) { return kGpr[r & 31]; }

Insn decode(std::uint32_t raw, std::uint32_t pc) {
  Insn i;
  i.raw = raw;
  i.pc = pc;
  const Entry e = primary(raw);
  i.name = e.name;
  i.fmt = e.fmt;
  i.flow = e.flow;
  if (!i.name) return i;
  switch (i.flow) {
    case Flow::Branch:
    case Flow::BranchLikely:
    case Flow::Call:
      if ((raw >> 26) != 0x03) i.target = pc + 4 + (static_cast<std::uint32_t>(i.simm()) << 2);
      else i.target = ((pc + 4) & 0xF0000000u) | ((raw & 0x03FFFFFFu) << 2);
      break;
    case Flow::Jump:
      i.target = ((pc + 4) & 0xF0000000u) | ((raw & 0x03FFFFFFu) << 2);
      break;
    default: break;
  }
  return i;
}

std::string disassemble(const Insn& i) {
  char b[128];
  if (!i.valid()) {
    std::snprintf(b, sizeof b, ".word 0x%08x", i.raw);
    return b;
  }
  const char* n = i.name;
  const char *rs = kGpr[i.rs()], *rt = kGpr[i.rt()], *rd = kGpr[i.rd()];
  switch (i.fmt) {
    case Fmt::None: std::snprintf(b, sizeof b, "%s", n); break;
    case Fmt::Code: std::snprintf(b, sizeof b, "%s 0x%x", n, (i.raw >> 6) & 0xFFFFF); break;
    case Fmt::Cop2Cmd: std::snprintf(b, sizeof b, "%s 0x%07x", n, i.raw & 0x1FFFFFF); break;
    case Fmt::C2Mem: std::snprintf(b, sizeof b, "%s $c2r%u,%d(%s)", n, i.rt(), i.simm(), rs); break;
    case Fmt::RdRsRt: std::snprintf(b, sizeof b, "%s %s,%s,%s", n, rd, rs, rt); break;
    case Fmt::RdRtSa: std::snprintf(b, sizeof b, "%s %s,%s,%u", n, rd, rt, i.sa()); break;
    case Fmt::RdRtRs: std::snprintf(b, sizeof b, "%s %s,%s,%s", n, rd, rt, rs); break;
    case Fmt::RdRt: std::snprintf(b, sizeof b, "%s %s,%s", n, rd, rt); break;
    case Fmt::RdRs: std::snprintf(b, sizeof b, "%s %s,%s", n, rd, rs); break;
    case Fmt::Rs: std::snprintf(b, sizeof b, "%s %s", n, rs); break;
    case Fmt::Rd: std::snprintf(b, sizeof b, "%s %s", n, rd); break;
    case Fmt::RsRt: std::snprintf(b, sizeof b, "%s %s,%s", n, rs, rt); break;
    case Fmt::RsImm: std::snprintf(b, sizeof b, "%s %s,%d", n, rs, i.simm()); break;
    case Fmt::RtRsImm: std::snprintf(b, sizeof b, "%s %s,%s,%d", n, rt, rs, i.simm()); break;
    case Fmt::RtRsUimm: std::snprintf(b, sizeof b, "%s %s,%s,0x%x", n, rt, rs, i.uimm()); break;
    case Fmt::RtUimm: std::snprintf(b, sizeof b, "%s %s,0x%x", n, rt, i.uimm()); break;
    case Fmt::RtMem: std::snprintf(b, sizeof b, "%s %s,%d(%s)", n, rt, i.simm(), rs); break;
    case Fmt::FtMem: std::snprintf(b, sizeof b, "%s $f%u,%d(%s)", n, i.rt(), i.simm(), rs); break;
    case Fmt::VtMem: std::snprintf(b, sizeof b, "%s $vf%u,%d(%s)", n, i.rt(), i.simm(), rs); break;
    case Fmt::RsRtTarget: std::snprintf(b, sizeof b, "%s %s,%s,0x%x", n, rs, rt, i.target); break;
    case Fmt::RsTarget: std::snprintf(b, sizeof b, "%s %s,0x%x", n, rs, i.target); break;
    case Fmt::Target: std::snprintf(b, sizeof b, "%s 0x%x", n, i.target); break;
    case Fmt::RtC0: std::snprintf(b, sizeof b, "%s %s,$%u", n, rt, i.rd()); break;
    case Fmt::RtFs: std::snprintf(b, sizeof b, "%s %s,$f%u", n, rt, i.rd()); break;
    case Fmt::RtVf: std::snprintf(b, sizeof b, "%s %s,$vf%u", n, rt, i.rd()); break;
    case Fmt::RtVi: std::snprintf(b, sizeof b, "%s %s,$vi%u", n, rt, i.rd()); break;
    case Fmt::FdFsFt: std::snprintf(b, sizeof b, "%s $f%u,$f%u,$f%u", n, i.sa(), i.rd(), i.rt()); break;
    case Fmt::FdFs: std::snprintf(b, sizeof b, "%s $f%u,$f%u", n, i.sa(), i.rd()); break;
    case Fmt::FsFt: std::snprintf(b, sizeof b, "%s $f%u,$f%u", n, i.rd(), i.rt()); break;
    case Fmt::Vfpu:
    case Fmt::Bitfield: std::snprintf(b, sizeof b, "%s", n); break;  // printed by allegrex::disassemble
    case Fmt::Hint: std::snprintf(b, sizeof b, "%s %u,%d(%s)", n, i.rt(), i.simm(), rs); break;
    case Fmt::Vu0: {
      const char* dest[16] = {"", "w", "z", "zw", "y", "yw", "yz", "yzw", "x", "xw", "xz", "xzw", "xy", "xyw", "xyz", "xyzw"};
      std::snprintf(b, sizeof b, "%s.%s $vf%u,$vf%u,$vf%u", n, dest[(i.raw >> 21) & 15], i.sa(), i.rd(), i.rt());
      break;
    }
  }
  return b;
}

}  // namespace ps2recomp::r5900
