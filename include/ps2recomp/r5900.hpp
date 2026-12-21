// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <string>

namespace ps2recomp::r5900 {

// How an instruction leaves the sequential flow. Every branch and jump has one delay slot.
enum class Flow : std::uint8_t {
  Next,          // falls through
  Branch,        // conditional, delay slot always runs
  BranchLikely,  // conditional, delay slot runs only when taken
  Jump,          // j target
  JumpReg,       // jr rs (rs != ra)
  Return,        // jr ra
  Call,          // jal, bltzal, bgezal ...
  CallReg,       // jalr
  Trap,          // syscall, break
  Eret,
};

// Operand layout, used by the disassembler.
enum class Fmt : std::uint8_t {
  None,
  RdRsRt,    // addu rd,rs,rt
  RdRtSa,    // sll rd,rt,sa
  RdRtRs,    // sllv rd,rt,rs
  RdRt,      // pabsw rd,rt
  RdRs,      // jalr rd,rs / plzcw rd,rs
  Rs,        // jr rs / mthi rs
  Rd,        // mfhi rd
  RsRt,      // div rs,rt
  RsImm,     // tgei rs,imm
  RtRsImm,   // addiu rt,rs,imm
  RtRsUimm,  // andi rt,rs,uimm
  RtUimm,    // lui rt,uimm
  RtMem,     // lw rt,imm(rs)
  FtMem,     // lwc1 ft,imm(rs)
  VtMem,     // lqc2 vf_rt,imm(rs)
  RsRtTarget,
  RsTarget,
  Target,    // j / jal / bc1t
  RtC0,      // mfc0 rt,rd
  RtFs,      // mfc1 rt,fs
  RtVf,      // qmfc2 rt,vf
  RtVi,      // cfc2 rt,vi
  FdFsFt,
  FdFs,
  FsFt,
  Vu0,       // COP2 macro instruction (VU0): written as "name.dest vfd,vfs,vft"
  Hint,      // pref hint,imm(rs) / cache op,imm(rs)
  Code,      // syscall / break
  Cop2Cmd,   // R3000A GTE command: cop2 0x<25 bits>
  C2Mem,     // R3000A lwc2 / swc2 gte_reg,imm(rs)
  Vfpu,      // Allegrex VFPU instruction: operands decoded by allegrex::disassemble from the encoding table
  Bitfield,  // Allegrex ext / ins rt,rs,pos,size
};

struct Insn {
  std::uint32_t raw = 0;
  std::uint32_t pc = 0;
  const char* name = nullptr;  // nullptr: not an R5900 instruction
  Fmt fmt = Fmt::None;
  Flow flow = Flow::Next;
  // Target of Branch/BranchLikely/Jump/Call; valid when has_target().
  std::uint32_t target = 0;

  std::uint32_t rs() const { return (raw >> 21) & 31; }
  std::uint32_t rt() const { return (raw >> 16) & 31; }
  std::uint32_t rd() const { return (raw >> 11) & 31; }
  std::uint32_t sa() const { return (raw >> 6) & 31; }
  std::uint32_t funct() const { return raw & 63; }
  std::int32_t simm() const { return static_cast<std::int16_t>(raw & 0xFFFF); }
  std::uint32_t uimm() const { return raw & 0xFFFF; }

  bool valid() const { return name != nullptr; }
  bool has_delay_slot() const { return flow != Flow::Next && flow != Flow::Trap && flow != Flow::Eret; }
  bool has_target() const {
    return flow == Flow::Branch || flow == Flow::BranchLikely || flow == Flow::Jump || flow == Flow::Call;
  }
  // True when execution can continue after this instruction (and its delay slot).
  bool falls_through() const {
    return flow == Flow::Next || flow == Flow::Branch || flow == Flow::BranchLikely || flow == Flow::Call ||
           flow == Flow::CallReg || flow == Flow::Trap;
  }
};

Insn decode(std::uint32_t raw, std::uint32_t pc);
// Text without the address, objdump style: "addiu sp,sp,-48". An invalid word prints ".word 0x...".
std::string disassemble(const Insn& i);
const char* gpr_name(unsigned r);

}  // namespace ps2recomp::r5900
