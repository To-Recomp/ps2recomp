// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2recomp/a64.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace ps2recomp::a64 {

namespace {

std::string fmt(const char* f, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof buf, f, ap);
  va_end(ap);
  return buf;
}

std::string hex(std::int64_t v) { return v < 0 ? fmt("#-0x%llx", static_cast<unsigned long long>(-v)) : fmt("#0x%llx", static_cast<unsigned long long>(v)); }

// general register: sf selects x/w; 31 is the stack pointer when `sp`, else the zero register
std::string gr(unsigned n, bool sf, bool sp = false) {
  if (n == 31) return sp ? (sf ? "sp" : "wsp") : (sf ? "xzr" : "wzr");
  return fmt("%c%u", sf ? 'x' : 'w', n);
}
std::string vr(unsigned n, unsigned log2size) {
  static const char k[] = {'b', 'h', 's', 'd', 'q'};
  return fmt("%c%u", k[log2size > 4 ? 4 : log2size], n);
}
std::string fr(unsigned n, unsigned type) { return vr(n, type == 0 ? 2 : (type == 1 ? 3 : 1)); }

const char* cond_name(unsigned c) {
  static const char* k[] = {"eq", "ne", "hs", "lo", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le", "al", "nv"};
  return k[c & 15];
}
const char* shift_name(unsigned s) {
  static const char* k[] = {"lsl", "lsr", "asr", "ror"};
  return k[s & 3];
}
const char* ext_name(unsigned e) {
  static const char* k[] = {"uxtb", "uxth", "uxtw", "uxtx", "sxtb", "sxth", "sxtw", "sxtx"};
  return k[e & 7];
}

std::string shifted(const Insn& i, const std::string& base) {
  if (i.amount == 0 && i.shift == 0) return base;
  return fmt("%s, %s #%u", base.c_str(), shift_name(i.shift), i.amount);
}

std::string addr_str(const Insn& i) {
  const std::string base = gr(i.rn, true, true);
  if (i.mode == 3) {
    const bool x = (i.ext & 1) != 0;  // uxtx/sxtx (and lsl, option 3) use an X register offset
    std::string off = gr(i.rm, x);
    const char* e = ext_name(i.ext);
    if (i.ext == 3) {
      if (i.amount) return fmt("[%s, %s, lsl #%u]", base.c_str(), off.c_str(), i.amount);
      return fmt("[%s, %s]", base.c_str(), off.c_str());
    }
    if (i.amount) return fmt("[%s, %s, %s #%u]", base.c_str(), off.c_str(), e, i.amount);
    return fmt("[%s, %s, %s]", base.c_str(), off.c_str(), e);
  }
  if (i.mode == 1) return fmt("[%s], %s", base.c_str(), hex(i.imm).c_str());
  if (i.mode == 2) return fmt("[%s, %s]!", base.c_str(), hex(i.imm).c_str());
  if (i.imm == 0) return fmt("[%s]", base.c_str());
  return fmt("[%s, %s]", base.c_str(), hex(i.imm).c_str());
}

std::string ldst_name(const Insn& i) {
  const bool unscaled = i.mode == 0 && (i.raw & (1u << 24)) == 0;
  const char* sz = i.size == 0 ? "b" : (i.size == 1 ? "h" : "");
  if (!i.load) return fmt("%s%s", unscaled ? "stur" : "str", sz);
  if (i.sgn) return fmt("%s%s%s", unscaled ? "ldurs" : "ldrs", i.size == 0 ? "b" : (i.size == 1 ? "h" : "w"), "");
  return fmt("%s%s", unscaled ? "ldur" : "ldr", sz);
}

}  // namespace

std::string disassemble(const Insn& i, std::uint64_t pc) {
  const bool sf = i.sf;
  const unsigned rd = i.rd, rn = i.rn, rm = i.rm, ra = i.ra;
  switch (i.op) {
    case Op::Invalid: return fmt(".inst 0x%08x", i.raw);
    case Op::Nop: return i.raw == 0xd503201fu ? "nop" : fmt("hint 0x%08x", i.raw);
    case Op::Udf: return fmt("udf #0x%llx", static_cast<unsigned long long>(i.imm));
    case Op::Svc: return fmt("svc #0x%llx", static_cast<unsigned long long>(i.imm));
    case Op::Brk: return fmt("brk #0x%llx", static_cast<unsigned long long>(i.imm));
    case Op::B: return fmt("b #0x%llx", static_cast<unsigned long long>(pc + i.imm));
    case Op::Bl: return fmt("bl #0x%llx", static_cast<unsigned long long>(pc + i.imm));
    case Op::Br: return fmt("br %s", gr(rn, true).c_str());
    case Op::Blr: return fmt("blr %s", gr(rn, true).c_str());
    case Op::Ret: return rn == 30 ? "ret" : fmt("ret %s", gr(rn, true).c_str());
    case Op::BCond: return fmt("b.%s #0x%llx", cond_name(i.cond), static_cast<unsigned long long>(pc + i.imm));
    case Op::Cbz: return fmt("%s %s, #0x%llx", i.sub ? "cbnz" : "cbz", gr(rd, sf).c_str(), static_cast<unsigned long long>(pc + i.imm));
    case Op::Tbz: return fmt("%s %s, #%u, #0x%llx", i.sub ? "tbnz" : "tbz", gr(rd, i.aux >= 32).c_str(), i.aux, static_cast<unsigned long long>(pc + i.imm));
    case Op::Adr: return fmt("adr %s, #0x%llx", gr(rd, true).c_str(), static_cast<unsigned long long>(pc + i.imm));
    case Op::Adrp: return fmt("adrp %s, #0x%llx", gr(rd, true).c_str(), static_cast<unsigned long long>((pc & ~0xfffull) + i.imm));
    case Op::Movz: {
      const std::uint64_t v = static_cast<std::uint64_t>(i.imm) << i.amount;
      return fmt("mov %s, #0x%llx", gr(rd, sf).c_str(), static_cast<unsigned long long>(v));
    }
    case Op::Movn: {
      std::uint64_t v = ~(static_cast<std::uint64_t>(i.imm) << i.amount);
      if (!sf) v &= 0xffffffffu;
      return fmt("mov %s, %s", gr(rd, sf).c_str(), hex(sf ? static_cast<std::int64_t>(v) : static_cast<std::int32_t>(v)).c_str());
    }
    case Op::Movk:
      return i.amount ? fmt("movk %s, #0x%llx, lsl #%u", gr(rd, sf).c_str(), static_cast<unsigned long long>(i.imm), i.amount)
                      : fmt("movk %s, #0x%llx", gr(rd, sf).c_str(), static_cast<unsigned long long>(i.imm));
    case Op::AddSubImm: {
      const char* n = i.sub ? (i.s ? "subs" : "sub") : (i.s ? "adds" : "add");
      if (i.s && rd == 31) return fmt("%s %s, %s", i.sub ? "cmp" : "cmn", gr(rn, sf, true).c_str(), hex(i.imm).c_str());
      if (!i.sub && !i.s && i.imm == 0 && (rd == 31 || rn == 31)) return fmt("mov %s, %s", gr(rd, sf, true).c_str(), gr(rn, sf, true).c_str());
      const bool shifted12 = i.imm > 0xfff;
      if (shifted12) return fmt("%s %s, %s, #0x%llx, lsl #12", n, gr(rd, sf, !i.s).c_str(), gr(rn, sf, true).c_str(), static_cast<unsigned long long>(i.imm >> 12));
      return fmt("%s %s, %s, %s", n, gr(rd, sf, !i.s).c_str(), gr(rn, sf, true).c_str(), hex(i.imm).c_str());
    }
    case Op::AddSubShift: {
      const char* n = i.sub ? (i.s ? "subs" : "sub") : (i.s ? "adds" : "add");
      if (i.s && rd == 31) return fmt("%s %s, %s", i.sub ? "cmp" : "cmn", gr(rn, sf).c_str(), shifted(i, gr(rm, sf)).c_str());
      if (i.sub && rn == 31) return fmt("%s %s, %s", i.s ? "negs" : "neg", gr(rd, sf).c_str(), shifted(i, gr(rm, sf)).c_str());
      return fmt("%s %s, %s, %s", n, gr(rd, sf).c_str(), gr(rn, sf).c_str(), shifted(i, gr(rm, sf)).c_str());
    }
    case Op::AddSubExt: {
      const char* n = i.sub ? (i.s ? "subs" : "sub") : (i.s ? "adds" : "add");
      const bool x = (i.ext & 3) == 3;
      std::string m = gr(rm, x);
      std::string e = fmt("%s", ext_name(i.ext));
      const bool lsl = sf && i.ext == 3 && (rd == 31 || rn == 31);
      std::string tail = lsl ? (i.amount ? fmt("lsl #%u", i.amount) : "") : (i.amount ? fmt("%s #%u", e.c_str(), i.amount) : e);
      if (lsl && i.amount == 0) tail.clear();
      if (i.s && rd == 31) return fmt("%s %s, %s%s%s", i.sub ? "cmp" : "cmn", gr(rn, sf, true).c_str(), m.c_str(), tail.empty() ? "" : ", ", tail.c_str());
      return fmt("%s %s, %s, %s%s%s", n, gr(rd, sf, !i.s).c_str(), gr(rn, sf, true).c_str(), m.c_str(), tail.empty() ? "" : ", ", tail.c_str());
    }
    case Op::AddSubCarry: {
      if (i.sub && rn == 31) return fmt("%s %s, %s", i.s ? "ngcs" : "ngc", gr(rd, sf).c_str(), gr(rm, sf).c_str());
      const char* n = i.sub ? (i.s ? "sbcs" : "sbc") : (i.s ? "adcs" : "adc");
      return fmt("%s %s, %s, %s", n, gr(rd, sf).c_str(), gr(rn, sf).c_str(), gr(rm, sf).c_str());
    }
    case Op::LogicImm: {
      const std::uint64_t m = i.imm2;
      if (i.opc == 1 && rn == 31) return fmt("mov %s, %s", gr(rd, sf, true).c_str(), hex(sf ? static_cast<std::int64_t>(m) : static_cast<std::int32_t>(m)).c_str());
      if (i.opc == 3 && rd == 31) return fmt("tst %s, #0x%llx", gr(rn, sf).c_str(), static_cast<unsigned long long>(m));
      static const char* n[] = {"and", "orr", "eor", "ands"};
      return fmt("%s %s, %s, #0x%llx", n[i.opc], gr(rd, sf, i.opc != 3).c_str(), gr(rn, sf).c_str(), static_cast<unsigned long long>(m));
    }
    case Op::LogicShift: {
      static const char* n[] = {"and", "orr", "eor", "ands"};
      static const char* ni[] = {"bic", "orn", "eon", "bics"};
      if (i.opc == 1 && !i.aux && rn == 31 && i.amount == 0 && i.shift == 0) return fmt("mov %s, %s", gr(rd, sf).c_str(), gr(rm, sf).c_str());
      if (i.opc == 1 && i.aux && rn == 31) return fmt("mvn %s, %s", gr(rd, sf).c_str(), shifted(i, gr(rm, sf)).c_str());
      if (i.opc == 3 && !i.aux && rd == 31) return fmt("tst %s, %s", gr(rn, sf).c_str(), shifted(i, gr(rm, sf)).c_str());
      return fmt("%s %s, %s, %s", (i.aux ? ni : n)[i.opc], gr(rd, sf).c_str(), gr(rn, sf).c_str(), shifted(i, gr(rm, sf)).c_str());
    }
    case Op::Bitfield: {
      const unsigned r = static_cast<unsigned>(i.imm), s = static_cast<unsigned>(i.imm2), w = sf ? 64 : 32;
      if (i.opc == 0) {  // sbfm
        if (s == w - 1) return fmt("asr %s, %s, #%u", gr(rd, sf).c_str(), gr(rn, sf).c_str(), r);
        if (r == 0 && s == 7) return fmt("sxtb %s, %s", gr(rd, sf).c_str(), gr(rn, false).c_str());
        if (r == 0 && s == 15) return fmt("sxth %s, %s", gr(rd, sf).c_str(), gr(rn, false).c_str());
        if (r == 0 && s == 31 && sf) return fmt("sxtw %s, %s", gr(rd, true).c_str(), gr(rn, false).c_str());
        if (s >= r) return fmt("sbfx %s, %s, #%u, #%u", gr(rd, sf).c_str(), gr(rn, sf).c_str(), r, s - r + 1);
        return fmt("sbfiz %s, %s, #%u, #%u", gr(rd, sf).c_str(), gr(rn, sf).c_str(), w - r, s + 1);
      }
      if (i.opc == 2) {  // ubfm
        if (s != w - 1 && s + 1 == r) return fmt("lsl %s, %s, #%u", gr(rd, sf).c_str(), gr(rn, sf).c_str(), w - r);
        if (s == w - 1) return fmt("lsr %s, %s, #%u", gr(rd, sf).c_str(), gr(rn, sf).c_str(), r);
        if (r == 0 && s == 7) return fmt("uxtb %s, %s", gr(rd, false).c_str(), gr(rn, false).c_str());
        if (r == 0 && s == 15) return fmt("uxth %s, %s", gr(rd, false).c_str(), gr(rn, false).c_str());
        if (s >= r) return fmt("ubfx %s, %s, #%u, #%u", gr(rd, sf).c_str(), gr(rn, sf).c_str(), r, s - r + 1);
        return fmt("ubfiz %s, %s, #%u, #%u", gr(rd, sf).c_str(), gr(rn, sf).c_str(), w - r, s + 1);
      }
      if (rn == 31 && s < r) return fmt("bfc %s, #%u, #%u", gr(rd, sf).c_str(), w - r, s + 1);
      if (s >= r) return fmt("bfxil %s, %s, #%u, #%u", gr(rd, sf).c_str(), gr(rn, sf).c_str(), r, s - r + 1);
      return fmt("bfi %s, %s, #%u, #%u", gr(rd, sf).c_str(), gr(rn, sf).c_str(), w - r, s + 1);
    }
    case Op::Extr:
      if (rn == rm) return fmt("ror %s, %s, #%llu", gr(rd, sf).c_str(), gr(rn, sf).c_str(), static_cast<unsigned long long>(i.imm));
      return fmt("extr %s, %s, %s, #%llu", gr(rd, sf).c_str(), gr(rn, sf).c_str(), gr(rm, sf).c_str(), static_cast<unsigned long long>(i.imm));
    case Op::ShiftVar: return fmt("%s %s, %s, %s", shift_name(i.shift), gr(rd, sf).c_str(), gr(rn, sf).c_str(), gr(rm, sf).c_str());
    case Op::Madd:
      if (ra == 31) return fmt("%s %s, %s, %s", i.sub ? "mneg" : "mul", gr(rd, sf).c_str(), gr(rn, sf).c_str(), gr(rm, sf).c_str());
      return fmt("%s %s, %s, %s, %s", i.sub ? "msub" : "madd", gr(rd, sf).c_str(), gr(rn, sf).c_str(), gr(rm, sf).c_str(), gr(ra, sf).c_str());
    case Op::MaddL: {
      const char* n = i.aux ? (i.sub ? "umsubl" : "umaddl") : (i.sub ? "smsubl" : "smaddl");
      if (ra == 31) return fmt("%s %s, %s, %s", i.aux ? (i.sub ? "umnegl" : "umull") : (i.sub ? "smnegl" : "smull"), gr(rd, true).c_str(), gr(rn, false).c_str(), gr(rm, false).c_str());
      return fmt("%s %s, %s, %s, %s", n, gr(rd, true).c_str(), gr(rn, false).c_str(), gr(rm, false).c_str(), gr(ra, true).c_str());
    }
    case Op::MulH: return fmt("%s %s, %s, %s", i.aux ? "umulh" : "smulh", gr(rd, true).c_str(), gr(rn, true).c_str(), gr(rm, true).c_str());
    case Op::Div: return fmt("%s %s, %s, %s", i.aux ? "sdiv" : "udiv", gr(rd, sf).c_str(), gr(rn, sf).c_str(), gr(rm, sf).c_str());
    case Op::CondSel: {
      static const char* n[] = {"csel", "csinc", "csinv", "csneg"};
      if (rn == rm && rn != 31 && i.aux != 0 && (i.cond & 14) != 14) {
        static const char* a[] = {"", "cinc", "cinv", "cneg"};
        return fmt("%s %s, %s, %s", a[i.aux], gr(rd, sf).c_str(), gr(rn, sf).c_str(), cond_name(i.cond ^ 1));
      }
      if (rn == 31 && rm == 31 && (i.aux == 1 || i.aux == 2) && (i.cond & 14) != 14)
        return fmt("%s %s, %s", i.aux == 1 ? "cset" : "csetm", gr(rd, sf).c_str(), cond_name(i.cond ^ 1));
      return fmt("%s %s, %s, %s, %s", n[i.aux], gr(rd, sf).c_str(), gr(rn, sf).c_str(), gr(rm, sf).c_str(), cond_name(i.cond));
    }
    case Op::CondCmp:
      return fmt("%s %s, %s, #0x%llx, %s", i.sub ? "ccmp" : "ccmn", gr(rn, sf).c_str(), i.aux ? fmt("#0x%x", rm).c_str() : gr(rm, sf).c_str(),
                 static_cast<unsigned long long>(i.imm2), cond_name(i.cond));
    case Op::Clz: return fmt("clz %s, %s", gr(rd, sf).c_str(), gr(rn, sf).c_str());
    case Op::Cls: return fmt("cls %s, %s", gr(rd, sf).c_str(), gr(rn, sf).c_str());
    case Op::Rbit: return fmt("rbit %s, %s", gr(rd, sf).c_str(), gr(rn, sf).c_str());
    case Op::Rev: return fmt("%s %s, %s", i.aux == 0 ? "rev16" : (i.aux == 1 ? "rev32" : "rev"), gr(rd, sf).c_str(), gr(rn, sf).c_str());
    case Op::Crc32: {
      static const char sz[] = {'b', 'h', 'w', 'x'};
      return fmt("crc32%s%c %s, %s, %s", i.aux ? "c" : "", sz[i.size & 3], gr(rd, false).c_str(), gr(rn, false).c_str(), gr(rm, i.size == 3).c_str());
    }
    case Op::LoadStore: {
      const std::string name = ldst_name(i);
      std::string t;
      if (i.fp) t = vr(rd, i.size);
      else t = gr(rd, i.sgn == 1 || (!i.sgn && i.size == 3));
      return fmt("%s %s, %s", name.c_str(), t.c_str(), addr_str(i).c_str());
    }
    case Op::LoadLit:
      return fmt("%s %s, #0x%llx", i.aux ? "ldrsw" : "ldr", i.fp ? vr(rd, i.size).c_str() : gr(rd, i.size == 3).c_str(), static_cast<unsigned long long>(pc + i.imm));
    case Op::LoadStorePair: {
      const std::string t1 = i.fp ? vr(rd, i.size) : gr(rd, i.size == 3 || i.aux), t2 = i.fp ? vr(ra, i.size) : gr(ra, i.size == 3 || i.aux);
      Insn a = i;
      return fmt("%s %s, %s, %s", i.load ? (i.aux ? "ldpsw" : "ldp") : "stp", t1.c_str(), t2.c_str(), addr_str(a).c_str());
    }
    case Op::LoadStoreEx: {
      static const char* n[] = {"ldxr", "ldaxr", "stxr", "stlxr", "ldar", "stlr"};
      static const char* sfx[] = {"b", "h", "", ""};
      const bool x = i.size == 3;
      const std::string base = fmt("[%s]", gr(rn, true, true).c_str());
      if (i.aux == 2 || i.aux == 3) return fmt("%s%s %s, %s, %s", n[i.aux], sfx[i.size], gr(ra, false).c_str(), gr(rd, x).c_str(), base.c_str());
      return fmt("%s%s %s, %s", n[i.aux], sfx[i.size], gr(rd, x).c_str(), base.c_str());
    }
    case Op::FMovImm: {
      char buf[64];
      double d;
      if (i.fp_type == 0) { float f; std::uint32_t b = static_cast<std::uint32_t>(i.imm2); std::memcpy(&f, &b, 4); d = f; }
      else if (i.fp_type == 1) { std::uint64_t b = i.imm2; std::memcpy(&d, &b, 8); }
      else d = 0;
      std::snprintf(buf, sizeof buf, "%.8f", d);
      return fmt("fmov %s, #%s", fr(rd, i.fp_type).c_str(), buf);
    }
    case Op::FMovReg: return fmt("fmov %s, %s", fr(rd, i.fp_type).c_str(), fr(rn, i.fp_type).c_str());
    case Op::FMovToGen: return fmt("fmov %s, %s", gr(rd, sf).c_str(), fr(rn, i.fp_type).c_str());
    case Op::FMovFromGen: return fmt("fmov %s, %s", fr(rd, i.fp_type).c_str(), gr(rn, sf).c_str());
    case Op::FArith1: {
      static const char* n[] = {"fmov", "fabs", "fneg", "fsqrt", "frintn", "frintp", "frintm", "frintz", "frinta", "frintx", "frinti"};
      return fmt("%s %s, %s", n[i.aux], fr(rd, i.fp_type).c_str(), fr(rn, i.fp_type).c_str());
    }
    case Op::FArith2: {
      static const char* n[] = {"fmul", "fdiv", "fadd", "fsub", "fmax", "fmin", "fmaxnm", "fminnm", "fnmul", "fabd"};
      return fmt("%s %s, %s, %s", n[i.aux], fr(rd, i.fp_type).c_str(), fr(rn, i.fp_type).c_str(), fr(rm, i.fp_type).c_str());
    }
    case Op::FArith3: {
      const char* n = i.aux ? (i.sub ? "fnmsub" : "fnmadd") : (i.sub ? "fmsub" : "fmadd");
      return fmt("%s %s, %s, %s, %s", n, fr(rd, i.fp_type).c_str(), fr(rn, i.fp_type).c_str(), fr(rm, i.fp_type).c_str(), fr(ra, i.fp_type).c_str());
    }
    case Op::FCmp:
      return fmt("%s %s, %s", i.sub ? "fcmpe" : "fcmp", fr(rn, i.fp_type).c_str(), i.aux ? "#0.0" : fr(rm, i.fp_type).c_str());
    case Op::FCCmp:
      return fmt("%s %s, %s, #0x%llx, %s", i.sub ? "fccmpe" : "fccmp", fr(rn, i.fp_type).c_str(), fr(rm, i.fp_type).c_str(), static_cast<unsigned long long>(i.imm2), cond_name(i.cond));
    case Op::FCondSel:
      return fmt("fcsel %s, %s, %s, %s", fr(rd, i.fp_type).c_str(), fr(rn, i.fp_type).c_str(), fr(rm, i.fp_type).c_str(), cond_name(i.cond));
    case Op::FCvtPrec: return fmt("fcvt %s, %s", fr(rd, i.aux).c_str(), fr(rn, i.fp_type).c_str());
    case Op::VIntToFp: return fmt("%s %s, %s", i.aux ? "ucvtf" : "scvtf", fr(rd, i.fp_type).c_str(), fr(rn, i.fp_type).c_str());
    case Op::VFpToInt: return fmt("%s %s, %s", i.sub ? "fcvtzu" : "fcvtzs", fr(rd, i.fp_type).c_str(), fr(rn, i.fp_type).c_str());
    case Op::IntToFp: {
      const std::string src = gr(rn, sf);
      if (i.imm != 64 - 64 && (i.raw & (1u << 21)) == 0)
        return fmt("%s %s, %s, #%lld", i.aux ? "ucvtf" : "scvtf", fr(rd, i.fp_type).c_str(), src.c_str(), static_cast<long long>(i.imm));
      return fmt("%s %s, %s", i.aux ? "ucvtf" : "scvtf", fr(rd, i.fp_type).c_str(), src.c_str());
    }
    case Op::FpToInt: {
      static const char* r[] = {"n", "p", "m", "z", "a"};
      const char* n = fmt("fcvt%s%s", r[i.aux], i.sub ? "u" : "s").c_str();
      std::string name = fmt("fcvt%s%s", r[i.aux], i.sub ? "u" : "s");
      (void)n;
      if ((i.raw & (1u << 21)) == 0) return fmt("%s %s, %s, #%lld", name.c_str(), gr(rd, sf).c_str(), fr(rn, i.fp_type).c_str(), static_cast<long long>(i.imm));
      return fmt("%s %s, %s", name.c_str(), gr(rd, sf).c_str(), fr(rn, i.fp_type).c_str());
    }
    case Op::Movi:
      return fmt("movi %s, #0x%016llx", i.aux ? fmt("v%u.2d", rd).c_str() : fmt("d%u", rd).c_str(), static_cast<unsigned long long>(i.imm2));
  }
  return ".inst";
}

}  // namespace ps2recomp::a64
