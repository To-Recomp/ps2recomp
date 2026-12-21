// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/r3000.hpp"

namespace ps2recomp::r3000 {

using r5900::Flow;
using r5900::Fmt;

namespace {

struct Entry {
  const char* name;
  Fmt fmt;
  Flow flow;
};

constexpr Entry kNone{nullptr, Fmt::None, Flow::Next};
constexpr Flow N = Flow::Next;

Entry special(std::uint32_t f, std::uint32_t rs) {
  switch (f) {
    case 0x00: return {"sll", Fmt::RdRtSa, N};
    case 0x02: return {"srl", Fmt::RdRtSa, N};
    case 0x03: return {"sra", Fmt::RdRtSa, N};
    case 0x04: return {"sllv", Fmt::RdRtRs, N};
    case 0x06: return {"srlv", Fmt::RdRtRs, N};
    case 0x07: return {"srav", Fmt::RdRtRs, N};
    case 0x08: return {"jr", Fmt::Rs, rs == 31 ? Flow::Return : Flow::JumpReg};
    case 0x09: return {"jalr", Fmt::RdRs, Flow::CallReg};
    case 0x0C: return {"syscall", Fmt::Code, Flow::Trap};
    case 0x0D: return {"break", Fmt::Code, Flow::Trap};
    case 0x10: return {"mfhi", Fmt::Rd, N};
    case 0x11: return {"mthi", Fmt::Rs, N};
    case 0x12: return {"mflo", Fmt::Rd, N};
    case 0x13: return {"mtlo", Fmt::Rs, N};
    case 0x18: return {"mult", Fmt::RsRt, N};
    case 0x19: return {"multu", Fmt::RsRt, N};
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
    case 0x2A: return {"slt", Fmt::RdRsRt, N};
    case 0x2B: return {"sltu", Fmt::RdRsRt, N};
    default: return kNone;
  }
}

Entry regimm(std::uint32_t rt) {
  switch (rt) {
    case 0x00: return {"bltz", Fmt::RsTarget, Flow::Branch};
    case 0x01: return {"bgez", Fmt::RsTarget, Flow::Branch};
    case 0x10: return {"bltzal", Fmt::RsTarget, Flow::Call};
    case 0x11: return {"bgezal", Fmt::RsTarget, Flow::Call};
    default: return kNone;
  }
}

Entry cop0(std::uint32_t raw) {
  switch ((raw >> 21) & 31) {
    case 0x00: return {"mfc0", Fmt::RtC0, N};
    case 0x04: return {"mtc0", Fmt::RtC0, N};
    case 0x10: return (raw & 63) == 0x10 ? Entry{"rfe", Fmt::None, N} : kNone;
    default: return kNone;
  }
}

// The GTE: register moves, and (bit 25 set) one geometry command whose 25 low bits are the command word.
Entry cop2(std::uint32_t raw) {
  const std::uint32_t rs = (raw >> 21) & 31;
  if (rs & 0x10) return {"cop2", Fmt::Cop2Cmd, N};
  switch (rs) {
    case 0x00: return {"mfc2", Fmt::RtC0, N};
    case 0x02: return {"cfc2", Fmt::RtC0, N};
    case 0x04: return {"mtc2", Fmt::RtC0, N};
    case 0x06: return {"ctc2", Fmt::RtC0, N};
    default: return kNone;
  }
}

Entry primary(std::uint32_t raw) {
  switch (raw >> 26) {
    case 0x00: return special(raw & 63, (raw >> 21) & 31);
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
    case 0x12: return cop2(raw);
    case 0x20: return {"lb", Fmt::RtMem, N};
    case 0x21: return {"lh", Fmt::RtMem, N};
    case 0x22: return {"lwl", Fmt::RtMem, N};
    case 0x23: return {"lw", Fmt::RtMem, N};
    case 0x24: return {"lbu", Fmt::RtMem, N};
    case 0x25: return {"lhu", Fmt::RtMem, N};
    case 0x26: return {"lwr", Fmt::RtMem, N};
    case 0x28: return {"sb", Fmt::RtMem, N};
    case 0x29: return {"sh", Fmt::RtMem, N};
    case 0x2A: return {"swl", Fmt::RtMem, N};
    case 0x2B: return {"sw", Fmt::RtMem, N};
    case 0x2E: return {"swr", Fmt::RtMem, N};
    case 0x32: return {"lwc2", Fmt::C2Mem, N};
    case 0x3A: return {"swc2", Fmt::C2Mem, N};
    default: return kNone;
  }
}

}  // namespace

r5900::Insn decode(std::uint32_t raw, std::uint32_t pc) {
  r5900::Insn i;
  i.raw = raw;
  i.pc = pc;
  const Entry e = primary(raw);
  i.name = e.name;
  i.fmt = e.fmt;
  i.flow = e.flow;
  if (!i.name) return i;
  switch (i.flow) {
    case Flow::Branch:
    case Flow::Call:
      if ((raw >> 26) != 0x03) {
        i.target = pc + 4 + (static_cast<std::uint32_t>(i.simm()) << 2);
        break;
      }
      [[fallthrough]];
    case Flow::Jump: i.target = ((pc + 4) & 0xF0000000u) | ((raw & 0x03FFFFFFu) << 2); break;
    default: break;
  }
  return i;
}

}  // namespace ps2recomp::r3000
