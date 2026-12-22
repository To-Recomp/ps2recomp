// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <string>

namespace ps2recomp::a64 {

// Decoder for the A64 instruction set (ARMv8-A, little endian) as the Nintendo Switch's AArch64 userland uses it: integer, load/store, branches,
// scalar floating point and the few Advanced SIMD instructions compilers emit for constants and register saves. What is not decoded is `Op::Invalid`.
// The decoder is constexpr: the run-time library (a64rt) decodes the word of every recompiled instruction at compile time.
//
// Register numbers are the encoding's: 31 is the stack pointer or the zero register depending on the instruction (see Insn::sp_*); the
// semantics header (a64rt/exec.hpp) applies that.

enum class Op : std::uint8_t {
  Invalid,
  Nop,         // hints (nop, yield, wfe ...), barriers (dmb, dsb, isb), prefetch, clrex: nothing observable
  Udf,         // permanently undefined (imm = the 16-bit immediate)
  Svc, Brk,    // imm
  // Branches. imm is the byte offset from the instruction's own address.
  B, Bl, Br, Blr, Ret,           // B/Bl: imm; Br/Blr/Ret: rn
  BCond,                         // cond, imm
  Cbz,                           // rd = Rt, sf, sub = 1 for cbnz, imm
  Tbz,                           // rd = Rt, aux = bit number, sub = 1 for tbnz, imm
  // Address and constants
  Adr, Adrp,                     // rd, imm = byte offset from pc (adrp: from the page of pc, already multiplied by 4096)
  Movz, Movn, Movk,              // sf, rd, imm = 16-bit value, amount = bit position (0, 16, 32, 48)
  // Integer arithmetic and logic
  AddSubImm,                     // sf, sub, s, rd, rn, imm (shift applied); rd and rn are sp when 31 (rd is zr when s)
  AddSubShift,                   // sf, sub, s, rd, rn, rm, shift, amount
  AddSubExt,                     // sf, sub, s, rd, rn, rm, ext (option), amount; rd, rn are sp when 31 (rd is zr when s)
  AddSubCarry,                   // sf, sub, s, rd, rn, rm
  LogicImm,                      // sf, opc (0 and, 1 orr, 2 eor, 3 ands), rd (sp when 31 unless ands), rn, imm2 = the bit mask
  LogicShift,                    // sf, opc, aux = 1 inverts rm (bic, orn, eon, bics), rd, rn, rm, shift, amount
  Bitfield,                      // sf, opc (0 sbfm, 1 bfm, 2 ubfm), rd, rn, imm = immr, imm2 = imms
  Extr,                          // sf, rd, rn, rm, imm = lsb
  ShiftVar,                      // sf, shift (0 lsl, 1 lsr, 2 asr, 3 ror), rd, rn, rm
  Madd,                          // sf, sub (msub), rd, rn, rm, ra
  MaddL,                         // sub, aux = 1 for the unsigned forms (umaddl), rd, rn, rm, ra: 64-bit result of 32-bit operands
  MulH,                          // aux = 1 unsigned (umulh), rd, rn, rm
  Div,                           // sf, aux = 1 signed (sdiv), rd, rn, rm
  CondSel,                       // sf, cond, aux (0 csel, 1 csinc, 2 csinv, 3 csneg), rd, rn, rm
  CondCmp,                       // sf, sub (ccmp, else ccmn), cond, rn, aux = 1: rm is a 5-bit immediate, rm, imm2 = nzcv when the condition fails
  Clz, Cls, Rbit,                // sf, rd, rn
  Rev,                           // sf, aux (0 rev16, 1 rev32, 2 rev), rd, rn
  Crc32,                         // size (log2 bytes), aux = 1 for the Castagnoli polynomial (crc32c*), rd, rn, rm
  // Loads and stores
  LoadStore,                     // see below
  LoadLit,                       // rd, imm (offset from pc), size (2, 3, 4 log2 bytes), fp (vector register), aux = 1 for ldrsw
  LoadStorePair,                 // rd = Rt, ra = Rt2, rn, imm (byte offset), size (2, 3, 4), fp, load, mode, aux = 1 for ldpsw
  LoadStoreEx,                   // rd = Rt, ra = Rs (status register of a store-exclusive), rn, size, aux (see Ex below)
  // Scalar floating point: type 0 single, 1 double, 3 half (size field `fp_type`)
  FMovImm,                       // rd, fp_type, imm2 = the expanded bit pattern
  FMovReg,                       // rd, rn, fp_type
  FMovToGen,                     // sf, rd (general), rn (vector), fp_type: fmov w0,s0 / x0,d0
  FMovFromGen,                   // sf, rd (vector), rn (general), fp_type
  FArith1,                       // rd, rn, fp_type, aux = opcode (see FOp1)
  FArith2,                       // rd, rn, rm, fp_type, aux = opcode (see FOp2)
  FArith3,                       // rd, rn, rm, ra, fp_type, sub = o0, aux = o1 (fmadd 0/0, fmsub o0, fnmadd o1, fnmsub both): the addend is negated when o1, the product when o0 != o1
  FCmp,                          // rn, rm, fp_type, aux = 1 compares with zero, sub = 1 signalling (fcmpe)
  FCCmp,                         // rn, rm, fp_type, cond, imm2 = nzcv, sub = 1 signalling
  FCondSel,                      // rd, rn, rm, fp_type, cond
  FCvtPrec,                      // rd, rn, fp_type (source), aux = destination type
  VIntToFp,                      // rd, rn (both vector registers: scalar scvtf/ucvtf Sd, Sn on the integer in Sn), fp_type, aux = 1 unsigned
  VFpToInt,                      // rd, rn (both vector: fcvtzs/fcvtzu Sd, Sn leaving the integer in Sd), fp_type, sub = 1 unsigned
  IntToFp,                       // sf, rd (vector), rn (general), fp_type, aux = 1 unsigned (ucvtf), imm = fractional bits
  FpToInt,                       // sf, rd (general), rn (vector), fp_type, aux = rounding (FRound), sub = 1 unsigned, imm = fractional bits
  // Advanced SIMD
  Movi,                          // rd, aux = 1 for the 128-bit form (else the upper half is zero), imm2 = the 64-bit pattern (replicated)
};

// Load/store details. LoadStore: rd = Rt, rn, rm (register offset), imm (byte offset), size (log2 bytes 0..4), fp (a vector register is
// transferred), load, sgn (0 zero-extend, 1 sign-extend to 64 bits, 2 sign-extend to 32 bits), mode (0 offset, 1 post-index, 2 pre-index,
// 3 register offset with ext/amount).
// LoadStoreEx aux: 0 ldxr, 1 ldaxr, 2 stxr, 3 stlxr, 4 ldar, 5 stlr.
enum FOp1 : std::uint8_t { F1Mov, F1Abs, F1Neg, F1Sqrt, F1RIntN, F1RIntP, F1RIntM, F1RIntZ, F1RIntA, F1RIntX, F1RIntI };
enum FOp2 : std::uint8_t { F2Mul, F2Div, F2Add, F2Sub, F2Max, F2Min, F2MaxNm, F2MinNm, F2NMul, F2Abd };
// Rounding of fcvt*: N to nearest even, P toward +inf, M toward -inf, Z toward zero, A to nearest away from zero.
enum FRound : std::uint8_t { RoundN, RoundP, RoundM, RoundZ, RoundA };

struct Insn {
  std::uint32_t raw = 0;
  Op op = Op::Invalid;
  std::uint8_t rd = 0, rn = 0, rm = 0, ra = 0;
  bool sf = false;       // 64-bit operation
  bool sub = false, s = false;
  bool fp = false, load = false;
  std::uint8_t size = 0, fp_type = 0, cond = 0, shift = 0, amount = 0, ext = 0, opc = 0, aux = 0, mode = 0, sgn = 0;
  std::int64_t imm = 0;
  std::uint64_t imm2 = 0;
};

// Decodes one instruction word. `pc` is not needed: branch and pc-relative immediates are offsets.
constexpr Insn decode(std::uint32_t raw);

// Text without the address, in the assembler's spelling with the usual aliases (mov, cmp, cset, ubfx ...), close to objdump's.
std::string disassemble(const Insn& insn, std::uint64_t pc);

// ---- decoder ------------------------------------------------------------------------------------------------------------------------

namespace detail {

constexpr std::uint32_t bits(std::uint32_t x, unsigned hi, unsigned lo) { return (x >> lo) & ((hi - lo == 31) ? 0xffffffffu : ((1u << (hi - lo + 1)) - 1)); }
constexpr bool bit(std::uint32_t x, unsigned n) { return (x >> n) & 1u; }
constexpr std::int64_t sext(std::uint64_t v, unsigned width) {
  const std::uint64_t m = 1ull << (width - 1);
  return static_cast<std::int64_t>((v ^ m) - m);
}
constexpr std::uint64_t ones(unsigned n) { return n >= 64 ? ~0ull : ((1ull << n) - 1); }
constexpr std::uint64_t ror64(std::uint64_t x, unsigned r, unsigned width) {
  r %= width;
  if (r == 0) return x;
  return ((x >> r) | (x << (width - r))) & ones(width);
}
constexpr unsigned highest_bit(std::uint32_t v) {  // v != 0
  unsigned n = 0;
  while (v >>= 1) ++n;
  return n;
}

// DecodeBitMasks of the ARM ARM; returns false for a reserved encoding. wmask is the one used by logical immediates and bitfield moves.
constexpr bool bit_masks(unsigned N, unsigned imms, unsigned immr, bool immediate, unsigned datasize, std::uint64_t& wmask, std::uint64_t& tmask) {
  const std::uint32_t v = (N << 6) | ((~imms) & 0x3f);
  if (v == 0) return false;
  const unsigned len = highest_bit(v);
  if (len < 1) return false;
  if (datasize == 32 && N) return false;
  const unsigned esize = 1u << len;
  if (esize > datasize) return false;
  const unsigned levels = (1u << len) - 1;
  if (immediate && (imms & levels) == levels) return false;
  const unsigned S = imms & levels, R = immr & levels;
  const unsigned d = (S - R) & levels;
  const std::uint64_t welem = ones(S + 1), telem = ones(d + 1);
  std::uint64_t w = ror64(welem, R, esize), t = telem;
  std::uint64_t wm = 0, tm = 0;
  for (unsigned i = 0; i < datasize; i += esize) {
    wm |= w << i;
    tm |= t << i;
  }
  wmask = wm;
  tmask = tm;
  return true;
}

constexpr std::uint64_t fp_imm(unsigned imm8, unsigned type) {
  const std::uint64_t sign = (imm8 >> 7) & 1, b6 = (imm8 >> 6) & 1, frac = imm8 & 0x3f;
  if (type == 0) return (sign << 31) | ((b6 ^ 1) << 30) | ((b6 ? 0x1full : 0ull) << 25) | (frac << 19);
  if (type == 1) return (sign << 63) | ((b6 ^ 1) << 62) | ((b6 ? 0xffull : 0ull) << 54) | (frac << 48);
  return (sign << 15) | ((b6 ^ 1) << 14) | ((b6 ? 0x3ull : 0ull) << 12) | (frac << 6);  // half
}

// AdvSIMDExpandImm for the movi/mvni forms; false when the encoding is an orr/bic immediate or reserved.
constexpr bool simd_imm(unsigned op, unsigned cmode, unsigned imm8, bool q, std::uint64_t& out) {
  std::uint64_t v = 0;
  const std::uint64_t i = imm8;
  switch (cmode >> 1) {
    case 0: v = i | (i << 32); break;
    case 1: v = (i << 8) | (i << 40); break;
    case 2: v = (i << 16) | (i << 48); break;
    case 3: v = (i << 24) | (i << 56); break;
    case 4: v = i * 0x0001000100010001ull; break;
    case 5: v = (i << 8) * 0x0001000100010001ull; break;
    case 6: {
      const std::uint64_t e = (cmode & 1) ? ((i << 16) | 0xffffu) : ((i << 8) | 0xffu);
      v = e | (e << 32);
      break;
    }
    default:
      if (!(cmode & 1)) {
        if (!op) {
          v = i * 0x0101010101010101ull;
        } else {
          for (unsigned b = 0; b < 8; ++b)
            if ((imm8 >> b) & 1) v |= 0xffull << (8 * b);
        }
        out = v;
        return true;
      }
      if (!op) {
        const std::uint64_t f = (static_cast<std::uint64_t>((imm8 >> 7) & 1) << 31) | (static_cast<std::uint64_t>(((imm8 >> 6) & 1) ^ 1) << 30) |
                                (static_cast<std::uint64_t>((imm8 >> 6) & 1 ? 0x1f : 0) << 25) | (static_cast<std::uint64_t>(imm8 & 0x3f) << 19);
        out = f | (f << 32);
        return true;
      }
      if (!q) return false;
      out = fp_imm(imm8, 1);  // fmov Vd.2d: both halves hold the same double
      return true;
  }
  if ((cmode & 1) && (cmode >> 2) != 3) return false;  // orr/bic (vector, immediate)
  if (op) v = ~v;  // mvni
  out = v;
  return true;
}

constexpr Insn mk(std::uint32_t raw, Op op) {
  Insn i;
  i.raw = raw;
  i.op = op;
  return i;
}

constexpr Insn decode_ldst(std::uint32_t raw) {
  Insn i = mk(raw, Op::Invalid);
  const unsigned size = bits(raw, 31, 30);
  const bool v = bit(raw, 26);
  const unsigned op2 = bits(raw, 24, 23);
  i.rn = bits(raw, 9, 5);
  i.rd = bits(raw, 4, 0);
  if (bits(raw, 29, 24) == 0x08 && !v) {  // exclusive / acquire-release: size 001000 ...
    const bool o2 = bit(raw, 23), L = bit(raw, 22), o1 = bit(raw, 21), o0 = bit(raw, 15);
    if (o1) return i;  // pairs
    i.size = size;
    i.ra = bits(raw, 20, 16);
    i.load = L;
    if (o2 == 0) {  // ldxr/ldaxr/stxr/stlxr
      i.op = Op::LoadStoreEx;
      i.aux = L ? (o0 ? 1 : 0) : (o0 ? 3 : 2);
      if (L && bits(raw, 20, 16) != 31) i.op = Op::Invalid;
    } else {  // ldar/stlr (o2=1, o1=0); ldlar/stllr (o0=0) are LORegion: not decoded
      if (!o0 || bits(raw, 20, 16) != 31) return i;
      i.op = Op::LoadStoreEx;
      i.aux = L ? 4 : 5;
    }
    if (bits(raw, 14, 10) != 31) i.op = Op::Invalid;
    return i;
  }
  if (bits(raw, 29, 27) == 3 && !bit(raw, 24) && !bit(raw, 25)) {  // load literal: opc 011 V 00
    i.op = Op::LoadLit;
    i.imm = sext(bits(raw, 23, 5), 19) * 4;
    i.fp = v;
    const unsigned opc = size;
    if (!v) {
      if (opc == 0) i.size = 2;
      else if (opc == 1) i.size = 3;
      else if (opc == 2) { i.size = 2; i.aux = 1; }
      else { i.op = Op::Nop; }  // prfm literal
    } else {
      if (opc == 3) { i.op = Op::Invalid; return i; }
      i.size = 2 + opc;
    }
    return i;
  }
  if (bits(raw, 29, 27) == 5) {  // pairs
    const unsigned opc = size;
    const bool L = bit(raw, 22);
    i.op = Op::LoadStorePair;
    i.fp = v;
    i.load = L;
    i.ra = bits(raw, 14, 10);
    if (op2 == 0) { i.op = Op::Invalid; return i; }  // no-allocate pairs
    i.mode = op2 == 1 ? 1 : (op2 == 2 ? 0 : 2);
    if (!v) {
      if (opc == 0) i.size = 2;
      else if (opc == 2) i.size = 3;
      else if (opc == 1 && L) { i.size = 2; i.aux = 1; }
      else { i.op = Op::Invalid; return i; }
    } else {
      if (opc == 3) { i.op = Op::Invalid; return i; }
      i.size = 2 + opc;
    }
    i.imm = sext(bits(raw, 21, 15), 7) * (1 << i.size);
    return i;
  }
  if (bits(raw, 29, 27) == 7) {  // single register
    unsigned opc = bits(raw, 23, 22);
    i.op = Op::LoadStore;
    i.fp = v;
    if (!v) {
      i.size = size;
      if (opc == 0) { i.load = false; }
      else if (opc == 1) { i.load = true; }
      else if (opc == 2) {
        if (size == 3) { i.op = Op::Nop; }  // prfm
        else { i.load = true; i.sgn = 1; }
      } else {
        if (size >= 2) { i.op = Op::Invalid; return i; }
        i.load = true; i.sgn = 2;
      }
    } else {
      if (opc >= 2) {
        if (size != 0) { i.op = Op::Invalid; return i; }
        i.size = 4;
        i.load = opc == 3;
      } else {
        i.size = size;
        i.load = opc == 1;
      }
    }
    if (i.op == Op::Nop) return i;
    if (bit(raw, 24)) {  // unsigned scaled offset
      i.mode = 0;
      i.imm = static_cast<std::int64_t>(bits(raw, 21, 10)) << i.size;
      return i;
    }
    if (!bit(raw, 21)) {
      const unsigned op4 = bits(raw, 11, 10);
      i.imm = sext(bits(raw, 20, 12), 9);
      if (op4 == 0) i.mode = 0;
      else if (op4 == 1) i.mode = 1;
      else if (op4 == 3) i.mode = 2;
      else { i.op = Op::Invalid; return i; }  // ldtr/sttr
      return i;
    }
    if (bits(raw, 11, 10) == 2) {  // register offset
      i.mode = 3;
      i.rm = bits(raw, 20, 16);
      i.ext = bits(raw, 15, 13);
      i.amount = bit(raw, 12) ? i.size : 0;
      if ((i.ext & 2) == 0) { i.op = Op::Invalid; return i; }  // option must be uxtw, lsl, sxtw or sxtx
      return i;
    }
    i.op = Op::Invalid;  // atomic memory operations, pointer authentication
    return i;
  }
  return i;
}

constexpr Insn decode_fp(std::uint32_t raw) {
  Insn i = mk(raw, Op::Invalid);
  i.rd = bits(raw, 4, 0);
  i.rn = bits(raw, 9, 5);
  i.rm = bits(raw, 20, 16);
  i.ra = bits(raw, 14, 10);
  const bool M = bit(raw, 31), S = bit(raw, 29), Q = bit(raw, 30);
  // Advanced SIMD modified immediate: 0 Q op 0111100000 abc cmode o2 1 defgh Rd
  if (!M && bits(raw, 28, 19) == 0x1e0 && bit(raw, 10) && !bit(raw, 11)) {
    const unsigned op = bit(raw, 29), cmode = bits(raw, 15, 12);
    const unsigned imm8 = (bits(raw, 18, 16) << 5) | bits(raw, 9, 5);
    std::uint64_t v = 0;
    if (!simd_imm(op, cmode, imm8, Q, v)) return i;
    i.op = Op::Movi;
    i.aux = Q;
    i.imm2 = v;
    return i;
  }
  // Advanced SIMD scalar: 01 U 11110 size 1 ...
  if (bits(raw, 31, 30) == 1 && bits(raw, 28, 24) == 0x1e && bit(raw, 21)) {
    const bool U = S;
    const unsigned sz = bit(raw, 22);
    if (bits(raw, 11, 10) == 2 && bits(raw, 20, 17) == 0) {  // two-register miscellaneous
      const unsigned opcode = bits(raw, 16, 12);
      if (opcode == 0x1d && !bit(raw, 23)) { i.op = Op::VIntToFp; i.fp_type = sz; i.aux = U; return i; }
      if (opcode == 0x1b && bit(raw, 23)) { i.op = Op::VFpToInt; i.fp_type = sz; i.sub = U; return i; }
      return i;
    }
    if (bit(raw, 10) && bits(raw, 15, 11) == 0x1a && U && bit(raw, 23)) {  // fabd
      i.op = Op::FArith2;
      i.fp_type = sz;
      i.aux = F2Abd;
      return i;
    }
    return i;
  }
  if (S) return i;
  const unsigned type = bits(raw, 23, 22);
  // conversions to and from integers and fixed point use bit 31 as `sf`; every other scalar FP instruction has it clear
  const bool conversion = bits(raw, 28, 24) == 0x1e && (!bit(raw, 21) || bits(raw, 15, 10) == 0);
  if (M && !conversion) return i;
  if (bits(raw, 28, 24) == 0x1f) {  // data processing, 3 sources
    if (type == 2) return i;
    i.op = Op::FArith3;
    i.fp_type = type;
    i.sub = bit(raw, 15);
    i.aux = bit(raw, 21);
    return i;
  }
  if (bits(raw, 28, 24) != 0x1e) return i;
  if (type == 2) return i;
  i.fp_type = type;
  if (!bit(raw, 21)) {  // conversion to/from fixed point
    const unsigned opcode = bits(raw, 18, 16), rmode = bits(raw, 20, 19);
    const unsigned scale = bits(raw, 15, 10);
    i.sf = bit(raw, 31);
    if (!i.sf && scale < 32) return i;
    i.imm = 64 - scale;
    if (rmode == 0 && (opcode == 2 || opcode == 3)) { i.op = Op::IntToFp; i.aux = opcode == 3; return i; }
    if (rmode == 3 && (opcode == 0 || opcode == 1)) { i.op = Op::FpToInt; i.aux = RoundZ; i.sub = opcode == 1; return i; }
    return mk(raw, Op::Invalid);
  }
  if (bits(raw, 15, 10) == 0) {  // conversion between FP and integer
    i.sf = bit(raw, 31);
    const unsigned rmode = bits(raw, 20, 19), opcode = bits(raw, 18, 16);
    if (opcode == 2 || opcode == 3) {
      if (rmode != 0) return i;
      i.op = Op::IntToFp;
      i.aux = opcode == 3;
      return i;
    }
    if (opcode == 6 || opcode == 7) {  // fmov general <-> fp
      if (rmode != 0) return i;
      const bool to_gen = opcode == 6;
      if (type == 3 || (type == 2)) return i;
      if (type == 0 && i.sf) return i;
      if (type == 1 && !i.sf) return i;
      i.op = to_gen ? Op::FMovToGen : Op::FMovFromGen;
      return i;
    }
    if (opcode == 0 || opcode == 1) {
      i.op = Op::FpToInt;
      i.sub = opcode == 1;
      static_assert(RoundN == 0, "");
      switch (rmode) {
        case 0: i.aux = RoundN; break;
        case 1: i.aux = RoundP; break;
        case 2: i.aux = RoundM; break;
        default: i.aux = RoundZ; break;
      }
      return i;
    }
    if (opcode == 4 || opcode == 5) {  // fcvtas / fcvtau
      if (rmode != 0) return i;
      i.op = Op::FpToInt;
      i.sub = opcode == 5;
      i.aux = RoundA;
      return i;
    }
    return i;
  }
  if (bits(raw, 14, 10) == 0x10) {  // one source
    const unsigned opcode = bits(raw, 20, 15);
    i.op = Op::FArith1;
    switch (opcode) {
      case 0: i.op = Op::FMovReg; break;
      case 1: i.aux = F1Abs; break;
      case 2: i.aux = F1Neg; break;
      case 3: i.aux = F1Sqrt; break;
      case 4: case 5: case 7:  // fcvt between precisions: opcode 4 -> single, 5 -> double, 7 -> half
        i.op = Op::FCvtPrec;
        i.aux = opcode == 4 ? 0 : (opcode == 5 ? 1 : 3);
        if (i.aux == type) return mk(raw, Op::Invalid);
        return i;
      case 8: i.aux = F1RIntN; break;
      case 9: i.aux = F1RIntP; break;
      case 10: i.aux = F1RIntM; break;
      case 11: i.aux = F1RIntZ; break;
      case 12: i.aux = F1RIntA; break;
      case 14: i.aux = F1RIntX; break;
      case 15: i.aux = F1RIntI; break;
      default: return mk(raw, Op::Invalid);
    }
    return i;
  }
  if (bits(raw, 13, 10) == 8) {  // compare
    if (bits(raw, 15, 14) != 0 || (bits(raw, 2, 0) != 0)) return i;
    i.op = Op::FCmp;
    i.aux = bit(raw, 3);
    i.sub = bit(raw, 4);
    if (i.aux && bits(raw, 20, 16) != 0) return mk(raw, Op::Invalid);
    return i;
  }
  if (bits(raw, 12, 10) == 4) {  // immediate
    if (bits(raw, 9, 5) != 0) return i;
    i.op = Op::FMovImm;
    i.imm2 = fp_imm(bits(raw, 20, 13), type);
    return i;
  }
  switch (bits(raw, 11, 10)) {
    case 1:  // conditional compare
      i.op = Op::FCCmp;
      i.cond = bits(raw, 15, 12);
      i.sub = bit(raw, 4);
      i.imm2 = bits(raw, 3, 0);
      return i;
    case 2: {  // two sources
      const unsigned opcode = bits(raw, 15, 12);
      if (opcode > 8) return i;
      i.op = Op::FArith2;
      i.aux = opcode;  // FOp2 follows the encoding order
      return i;
    }
    case 3:
      i.op = Op::FCondSel;
      i.cond = bits(raw, 15, 12);
      return i;
    default: return i;
  }
}

constexpr Insn decode_dp_imm(std::uint32_t raw) {
  Insn i = mk(raw, Op::Invalid);
  i.rd = bits(raw, 4, 0);
  i.rn = bits(raw, 9, 5);
  i.sf = bit(raw, 31);
  switch (bits(raw, 25, 23)) {
    case 0: case 1: {  // pc-relative
      const std::int64_t off = sext((bits(raw, 23, 5) << 2) | bits(raw, 30, 29), 21);
      if (bit(raw, 31)) { i.op = Op::Adrp; i.imm = off * 4096; }
      else { i.op = Op::Adr; i.imm = off; }
      i.sf = true;
      return i;
    }
    case 2: {
      i.op = Op::AddSubImm;
      i.sub = bit(raw, 30);
      i.s = bit(raw, 29);
      const unsigned sh = bits(raw, 23, 22);
      if (sh > 1) return mk(raw, Op::Invalid);
      i.imm = static_cast<std::int64_t>(bits(raw, 21, 10)) << (sh ? 12 : 0);
      return i;
    }
    case 4: {
      i.op = Op::LogicImm;
      i.opc = bits(raw, 30, 29);
      std::uint64_t w = 0, t = 0;
      if (!bit(raw, 31) && bit(raw, 22)) return mk(raw, Op::Invalid);
      if (!bit_masks(bit(raw, 22), bits(raw, 15, 10), bits(raw, 21, 16), true, i.sf ? 64 : 32, w, t)) return mk(raw, Op::Invalid);
      i.imm2 = w;
      return i;
    }
    case 5: {
      const unsigned opc = bits(raw, 30, 29), hw = bits(raw, 22, 21);
      if (opc == 1) return mk(raw, Op::Invalid);
      if (!i.sf && hw > 1) return mk(raw, Op::Invalid);
      i.op = opc == 0 ? Op::Movn : (opc == 2 ? Op::Movz : Op::Movk);
      i.imm = bits(raw, 20, 5);
      i.amount = hw * 16;
      return i;
    }
    case 6: {
      const unsigned opc = bits(raw, 30, 29);
      if (opc == 3) return mk(raw, Op::Invalid);
      if (i.sf != bit(raw, 22)) return mk(raw, Op::Invalid);
      if (!i.sf && (bit(raw, 21) || bit(raw, 15))) return mk(raw, Op::Invalid);
      i.op = Op::Bitfield;
      i.opc = opc;
      i.imm = bits(raw, 21, 16);
      i.imm2 = bits(raw, 15, 10);
      return i;
    }
    case 7: {
      if (bits(raw, 30, 29) != 0 || bit(raw, 21) || i.sf != bit(raw, 22)) return mk(raw, Op::Invalid);
      if (!i.sf && bit(raw, 15)) return mk(raw, Op::Invalid);
      i.op = Op::Extr;
      i.rm = bits(raw, 20, 16);
      i.imm = bits(raw, 15, 10);
      return i;
    }
    default: return Insn{};
  }
}

constexpr Insn decode_branch(std::uint32_t raw) {
  Insn i = mk(raw, Op::Invalid);
  i.rd = bits(raw, 4, 0);
  i.rn = bits(raw, 9, 5);
  i.sf = bit(raw, 31);
  if (bits(raw, 30, 26) == 0x05) {  // b / bl
    i.op = bit(raw, 31) ? Op::Bl : Op::B;
    i.imm = sext(bits(raw, 25, 0), 26) * 4;
    return i;
  }
  if (bits(raw, 30, 25) == 0x1a) {  // cbz / cbnz
    i.op = Op::Cbz;
    i.sub = bit(raw, 24);
    i.imm = sext(bits(raw, 23, 5), 19) * 4;
    return i;
  }
  if (bits(raw, 30, 25) == 0x1b) {  // tbz / tbnz
    i.op = Op::Tbz;
    i.sub = bit(raw, 24);
    i.aux = (bit(raw, 31) << 5) | bits(raw, 23, 19);
    i.imm = sext(bits(raw, 18, 5), 14) * 4;
    return i;
  }
  if (bits(raw, 31, 25) == 0x2a && !bit(raw, 24) && !bit(raw, 4)) {  // b.cond
    i.op = Op::BCond;
    i.cond = bits(raw, 3, 0);
    i.imm = sext(bits(raw, 23, 5), 19) * 4;
    return i;
  }
  if (bits(raw, 31, 25) == 0x6b) {  // unconditional branch (register)
    if (bits(raw, 20, 10) != 0x7c0 || bits(raw, 4, 0) != 0) return i;
    switch (bits(raw, 24, 21)) {
      case 0: i.op = Op::Br; break;
      case 1: i.op = Op::Blr; break;
      case 2: i.op = Op::Ret; break;
      default: break;
    }
    return i;
  }
  if (bits(raw, 31, 24) == 0xd4) {  // exceptions
    const unsigned opc = bits(raw, 23, 21), ll = bits(raw, 1, 0);
    i.imm = bits(raw, 20, 5);
    if (opc == 0 && ll == 1) i.op = Op::Svc;
    else if (opc == 1 && ll == 0) i.op = Op::Brk;
    return i;
  }
  if (bits(raw, 31, 22) == 0x354) {  // system: hints and barriers are no-ops here
    const std::uint32_t top = bits(raw, 21, 12);  // L, op0, op1, CRn: hints (CRn 2) and barriers, clrex (CRn 3) with op0 = 0, op1 = 3
    if ((top == 0x32 || top == 0x33) && bits(raw, 4, 0) == 31) i.op = Op::Nop;
    return i;
  }
  return i;
}

constexpr Insn decode_dp_reg(std::uint32_t raw) {
  Insn i = mk(raw, Op::Invalid);
  i.rd = bits(raw, 4, 0);
  i.rn = bits(raw, 9, 5);
  i.rm = bits(raw, 20, 16);
  i.ra = bits(raw, 14, 10);
  i.sf = bit(raw, 31);
  const unsigned top = bits(raw, 28, 24);
  if (top == 0x0a) {  // logical, shifted register
    i.op = Op::LogicShift;
    i.opc = bits(raw, 30, 29);
    i.shift = bits(raw, 23, 22);
    i.aux = bit(raw, 21);
    i.amount = bits(raw, 15, 10);
    if (!i.sf && bit(raw, 15)) return mk(raw, Op::Invalid);
    return i;
  }
  if (top == 0x0b) {  // add/sub shifted / extended
    i.sub = bit(raw, 30);
    i.s = bit(raw, 29);
    if (bit(raw, 21)) {
      if (bits(raw, 23, 22) != 0 || bits(raw, 12, 10) > 4) return mk(raw, Op::Invalid);
      i.op = Op::AddSubExt;
      i.ext = bits(raw, 15, 13);
      i.amount = bits(raw, 12, 10);
      return i;
    }
    i.op = Op::AddSubShift;
    i.shift = bits(raw, 23, 22);
    i.amount = bits(raw, 15, 10);
    if (i.shift == 3 || (!i.sf && bit(raw, 15))) return mk(raw, Op::Invalid);
    return i;
  }
  if (top == 0x1b) {  // data processing, 3 sources
    const unsigned op31 = bits(raw, 23, 21);
    if (bits(raw, 30, 29) != 0) return i;
    const bool o0 = bit(raw, 15);
    switch (op31) {
      case 0: i.op = Op::Madd; i.sub = o0; return i;
      case 1: i.op = Op::MaddL; i.sub = o0; i.aux = 0; return i;
      case 5: i.op = Op::MaddL; i.sub = o0; i.aux = 1; return i;
      case 2: if (!o0 && i.ra == 31) { i.op = Op::MulH; i.aux = 0; } return i;
      case 6: if (!o0 && i.ra == 31) { i.op = Op::MulH; i.aux = 1; } return i;
      default: return i;
    }
  }
  if (top == 0x1a) {
    const unsigned op = bits(raw, 23, 21);
    if (op == 0) {  // add/sub with carry
      if (bits(raw, 15, 10) != 0) return i;
      i.op = Op::AddSubCarry;
      i.sub = bit(raw, 30);
      i.s = bit(raw, 29);
      return i;
    }
    if (op == 2) {  // conditional compare
      if (!bit(raw, 29) || bit(raw, 10) || bit(raw, 4)) return i;
      i.op = Op::CondCmp;
      i.sub = bit(raw, 30);
      i.cond = bits(raw, 15, 12);
      i.aux = bit(raw, 11);
      i.imm2 = bits(raw, 3, 0);
      return i;
    }
    if (op == 4) {  // conditional select
      if (bit(raw, 29) || bit(raw, 11)) return i;
      i.op = Op::CondSel;
      i.cond = bits(raw, 15, 12);
      i.aux = (bit(raw, 30) << 1) | bit(raw, 10);
      return i;
    }
    if (op == 6) {  // data processing, 1 / 2 sources
      if (bit(raw, 29)) return i;
      if (!bit(raw, 30)) {  // two sources
        const unsigned opcode = bits(raw, 15, 10);
        switch (opcode) {
          case 2: i.op = Op::Div; i.aux = 0; return i;
          case 3: i.op = Op::Div; i.aux = 1; return i;
          case 8: case 9: case 10: case 11: i.op = Op::ShiftVar; i.shift = opcode - 8; return i;
          case 16: case 17: case 18: case 19: case 20: case 21: case 22: case 23:  // crc32{b,h,w,x} and crc32c{b,h,w,x}
            if (i.sf != ((opcode & 3) == 3)) return i;
            i.op = Op::Crc32; i.size = opcode & 3; i.aux = (opcode >> 2) & 1; return i;
          default: return i;
        }
      }
      if (bits(raw, 20, 16) != 0) return i;  // one source
      switch (bits(raw, 15, 10)) {
        case 0: i.op = Op::Rbit; return i;
        case 1: i.op = Op::Rev; i.aux = 0; return i;
        case 2: i.op = Op::Rev; i.aux = i.sf ? 1 : 2; return i;
        case 3: if (i.sf) { i.op = Op::Rev; i.aux = 2; } return i;
        case 4: i.op = Op::Clz; return i;
        case 5: i.op = Op::Cls; return i;
        default: return i;
      }
    }
  }
  return i;
}

}  // namespace detail

constexpr Insn decode(std::uint32_t raw) {
  using namespace detail;
  if (raw == 0xd503201fu) return mk(raw, Op::Nop);
  const unsigned op0 = bits(raw, 28, 25);
  if (bits(raw, 31, 16) == 0 && op0 == 0) {
    Insn i = mk(raw, Op::Udf);
    i.imm = bits(raw, 15, 0);
    return i;
  }
  if (op0 == 8 || op0 == 9) return decode_dp_imm(raw);
  if (op0 == 10 || op0 == 11) return decode_branch(raw);
  if ((op0 & 5) == 4) return decode_ldst(raw);
  if ((op0 & 7) == 5) return decode_dp_reg(raw);
  if ((op0 & 7) == 7) return decode_fp(raw);
  return mk(raw, Op::Invalid);
}

}  // namespace ps2recomp::a64
