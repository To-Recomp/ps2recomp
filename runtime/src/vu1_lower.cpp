// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 lower instructions: load/store, integer, branches, flag moves, divider, random unit, XGKICK and the EFU (vu1_efu.cpp).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "ps2rt/fpu.hpp"
#include "vu1.hpp"

namespace ps2rt::vu1 {
namespace {

inline bool lane(u32 dest, int i) { return (dest >> (3 - i)) & 1; }

[[noreturn]] void bad(u32 raw) {
  char b[80];
  std::snprintf(b, sizeof b, "VU1: unsupported lower instruction 0x%08x", raw);
  throw Fault(b);
}

}  // namespace

void Core::xgkick(unsigned is) {
  if (!sink) return;
  const u32 start = vi[is] & 0x3FF;
  std::vector<u8> pkt;
  u32 qw = start;
  for (;;) {
    Reg128 tag;
    std::memcpy(&tag, data + (qw & 0x3FF) * 16, 16);
    const u32 nloop = tag.w[0] & 0x7FFF, flg = (tag.w[1] >> 26) & 3, nreg = (tag.w[1] >> 28) ? (tag.w[1] >> 28) : 16;
    const bool eop = (tag.w[0] >> 15) & 1;
    u32 n = 0;
    switch (flg) {
      case 0: n = nloop * nreg; break;
      case 1: n = (nloop * nreg + 1) / 2; break;
      default: n = nloop; break;
    }
    if (pkt.size() / 16 + 1 + n > 0x10000) {
      // The GIF would go on reading VU memory for ever; the packet is dropped (the hardware path would hang).
      std::fprintf(stderr, "[vu1] XGKICK at quadword 0x%x dropped: no end of packet within 65536 quadwords; its first tag is %08x %08x\n", start,
                   *reinterpret_cast<const u32*>(data + (start & 0x3FF) * 16), *reinterpret_cast<const u32*>(data + (start & 0x3FF) * 16 + 4));
      return;
    }
    for (u32 k = 0; k < 1 + n; ++k) {
      const u8* src = data + ((qw + k) & 0x3FF) * 16;
      pkt.insert(pkt.end(), src, src + 16);
    }
    qw += 1 + n;
    if (eop) break;
  }
  sink->submit(1, pkt.data(), pkt.size() / 16);
}

unsigned Core::lower_vf_dest(u32 raw) {
  const unsigned ft = (raw >> 16) & 31;
  if ((raw >> 25) == 0x00) return ft;  // LQ
  if ((raw >> 25) != 0x40 || (raw & 63) < 0x3C) return 0;
  switch (((raw >> 4) & 0x7C) | (raw & 3)) {
    case 48: case 49: case 52: case 54: case 61: case 64: case 65: case 100: return ft;  // MOVE MR32 LQI LQD MFIR RNEXT RGET MFP
    default: return 0;
  }
}

void Core::lower(u32 raw) {
  const u32 op = raw >> 25, dest = (raw >> 21) & 0xF;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31, it = ft & 15, is = fs & 15;
  const s32 imm11 = static_cast<s32>(raw << 21) >> 21;
  auto wi = [&](unsigned r, u32 v) { if (r & 15) vi[r & 15] = static_cast<u16>(v); };
  auto quad = [&](u32 reg, s32 off) { return data + ((static_cast<u32>(vi[reg]) + static_cast<u32>(off)) & 0x3FF) * 16; };
  const u32 target = (pc + 1 + static_cast<u32>(imm11)) & 0x7FF;
  const u32 imm24 = raw & 0xFFFFFF, imm12 = ((raw >> 10) & 0x800) | (raw & 0x7FF);
  switch (op) {
    case 0x00: {  // LQ
      Reg128 m; std::memcpy(&m, quad(is, imm11), 16);
      for (int k = 0; k < 4 && ft; ++k) if (lane(dest, k)) vf[ft].w[k] = m.w[k];
      vf_written(ft, dest);
      return;
    }
    case 0x01: {  // SQ: vf in the fs field, base in the ft field
      need_vf(fs, dest);
      u8* p = quad(it, imm11);
      for (int k = 0; k < 4; ++k) if (lane(dest, k)) std::memcpy(p + 4 * k, &vf[fs].w[k], 4);
      return;
    }
    case 0x04: {  // ILW
      Reg128 m; std::memcpy(&m, quad(is, imm11), 16);
      for (int k = 0; k < 4; ++k) if (lane(dest, k)) wi(it, m.w[k]);
      if (it) { if (lazy_blk) settle_exit(); ialu_ready[it] = cycle + 4; ialu_hi = cycle + 4; }
      return;
    }
    case 0x05: {  // ISW
      u8* p = quad(is, imm11);
      const u32 v = vi[it];
      for (int k = 0; k < 4; ++k) if (lane(dest, k)) std::memcpy(p + 4 * k, &v, 4);
      return;
    }
    case 0x08: vi_backup(it); wi(it, vi[is] + (((raw >> 10) & 0x7800) | (raw & 0x7FF))); return;  // IADDIU
    case 0x09: vi_backup(it); wi(it, vi[is] - (((raw >> 10) & 0x7800) | (raw & 0x7FF))); return;  // ISUBIU
    case 0x10: flush_flags(); wi(1, (clip & 0xFFFFFF) == imm24); return;                    // FCEQ
    case 0x11: flush_flags(); clip = imm24; return;                                         // FCSET
    case 0x12: flush_flags(); wi(1, (clip & imm24) != 0); return;                           // FCAND
    case 0x13: flush_flags(); wi(1, ((clip | imm24) & 0xFFFFFF) == 0xFFFFFF); return;       // FCOR
    case 0x14: flush_flags(); wi(it, (status & 0xFFF) == imm12); return;                    // FSEQ
    case 0x15: flush_flags(); status = (status & 0x3F) | (imm12 & 0xFC0); return;           // FSSET
    case 0x16: flush_flags(); wi(it, status & imm12); return;                               // FSAND
    case 0x17: flush_flags(); wi(it, (status & 0xFFF) | imm12); return;                     // FSOR
    case 0x18: flush_flags(); wi(it, (mac & 0xFFFF) == vi[is]); return;                     // FMEQ
    case 0x1A: flush_flags(); wi(it, (mac & 0xFFFF) & vi[is]); return;                      // FMAND
    case 0x1B: flush_flags(); wi(it, (mac & 0xFFFF) | vi[is]); return;                      // FMOR
    case 0x1C: flush_flags(); wi(it, clip & 0xFFF); return;                                 // FCGET
    case 0x20: taken = static_cast<int>(target); return;                                    // B
    case 0x21: wi(it, pc + 2); taken = static_cast<int>(target); return;                    // BAL
    case 0x24: need_branch_vi(is); taken = vi[is] & 0x7FF; return;                          // JR
    case 0x25: need_branch_vi(is); wi(it, pc + 2); taken = vi[is] & 0x7FF; return;          // JALR
    case 0x28: need_branch_vi(is); need_branch_vi(it); if (branch_vi(it) == branch_vi(is)) taken = static_cast<int>(target); return;  // IBEQ
    case 0x29: need_branch_vi(is); need_branch_vi(it); if (branch_vi(it) != branch_vi(is)) taken = static_cast<int>(target); return;  // IBNE
    case 0x2C: need_branch_vi(is); if (static_cast<s16>(branch_vi(is)) < 0) taken = static_cast<int>(target); return;   // IBLTZ
    case 0x2D: need_branch_vi(is); if (static_cast<s16>(branch_vi(is)) > 0) taken = static_cast<int>(target); return;   // IBGTZ
    case 0x2E: need_branch_vi(is); if (static_cast<s16>(branch_vi(is)) <= 0) taken = static_cast<int>(target); return;  // IBLEZ
    case 0x2F: need_branch_vi(is); if (static_cast<s16>(branch_vi(is)) >= 0) taken = static_cast<int>(target); return;  // IBGEZ
    case 0x40: break;
    default: bad(raw);
  }
  const unsigned fd = (raw >> 6) & 31, f = raw & 63;
  switch (f) {
    case 0x30: vi_backup(fd); wi(fd, vi[is] + vi[it]); return;  // IADD
    case 0x31: vi_backup(fd); wi(fd, vi[is] - vi[it]); return;  // ISUB
    case 0x32: vi_backup(it); wi(it, vi[is] + (static_cast<s32>(fd << 27) >> 27)); return;  // IADDI
    case 0x34: vi_backup(fd); wi(fd, vi[is] & vi[it]); return;  // IAND
    case 0x35: vi_backup(fd); wi(fd, vi[is] | vi[it]); return;  // IOR
    default: break;
  }
  if (f < 0x3C) bad(raw);
  const unsigned idx = (fd << 2) | (f & 3);
  const unsigned fsf = (raw >> 21) & 3, ftf = (raw >> 23) & 3;
  switch (idx) {
    case 48:  // MOVE
      need_vf(fs, dest);
      for (int k = 0; k < 4 && ft; ++k) if (lane(dest, k)) vf[ft].w[k] = vf[fs].w[k];
      vf_written(ft, dest);
      return;
    case 49: {  // MR32: lane k takes lane k+1
      need_vf(fs, ((dest << 1) | (dest >> 3)) & 0xF);
      const Reg128 s = vf[fs];
      for (int k = 0; k < 4 && ft; ++k) if (lane(dest, k)) vf[ft].w[k] = s.w[(k + 1) & 3];
      vf_written(ft, dest);
      return;
    }
    case 52: case 54: {  // LQI / LQD
      vi_backup(is);
      if (idx == 54 && is) vi[is] = static_cast<u16>(vi[is] - 1);
      Reg128 m; std::memcpy(&m, quad(is, 0), 16);
      for (int k = 0; k < 4 && ft; ++k) if (lane(dest, k)) vf[ft].w[k] = m.w[k];
      vf_written(ft, dest);
      if (idx == 52 && is) vi[is] = static_cast<u16>(vi[is] + 1);
      return;
    }
    case 53: case 55: {  // SQI / SQD: vf in fs, base in ft
      need_vf(fs, dest);
      vi_backup(it);
      if (idx == 55 && it) vi[it] = static_cast<u16>(vi[it] - 1);
      u8* p = quad(it, 0);
      for (int k = 0; k < 4; ++k) if (lane(dest, k)) std::memcpy(p + 4 * k, &vf[fs].w[k], 4);
      if (idx == 53 && it) vi[it] = static_cast<u16>(vi[it] + 1);
      return;
    }
    case 56: case 57: case 58: {  // DIV / SQRT / RSQRT
      need_vf(fs, 8u >> fsf);
      need_vf(ft, 8u >> ftf);
      if (q_pend) { if (q_ready > cycle) cycle = q_ready; read_q(); }
      flush_flags();
      const u32 a = vf[fs].w[fsf], b = vf[ft].w[ftf];
      u32 fl = 0, flag = 0, res;
      int lat = 7;
      if (idx == 56) {
        if ((b & 0x7F800000) == 0) {
          res = ((a ^ b) & 0x80000000u) | fpu::kFmax;
          flag = ((a & 0x7F800000) == 0) ? 0x10 : 0x20;
        } else {
          res = fpu::out(fpu::in(a) / fpu::in(b), fl);
        }
      } else if (idx == 57) {
        res = fpu::out(std::sqrt(std::fabs(fpu::in(b))), fl) & 0x7FFFFFFFu;
        if (b & 0x80000000u) flag = 0x10;
      } else {
        lat = 13;
        if ((b & 0x7F800000) == 0) {
          res = (a & 0x80000000u) | fpu::kFmax;
          flag = ((a & 0x7F800000) == 0) ? 0x10 : 0x20;
        } else {
          res = fpu::out(fpu::in(a) / std::sqrt(std::fabs(fpu::in(b))), fl);
          if (b & 0x80000000u) flag = 0x10;
        }
      }
      q_status = flag | (flag << 6);
      q_new = fpu::as_float(res);
      q_pend = true;
      q_ready = cycle + static_cast<u64>(lat);
      return;
    }
    case 59:  // WAITQ
      if (q_pend) { if (q_ready > cycle) cycle = q_ready; read_q(); }
      return;
    case 60: need_vf(fs, 8u >> fsf); vi_backup(it); wi(it, vf[fs].w[fsf]); return;  // MTIR
    case 61:                                                                        // MFIR
      for (int k = 0; k < 4 && ft; ++k) if (lane(dest, k)) vf[ft].sw[k] = static_cast<s16>(vi[is]);
      vf_written(ft, dest);
      return;
    case 62: {  // ILWR
      Reg128 m; std::memcpy(&m, quad(is, 0), 16);
      for (int k = 0; k < 4; ++k) if (lane(dest, k)) wi(it, m.w[k]);
      if (it) { if (lazy_blk) settle_exit(); ialu_ready[it] = cycle + 4; ialu_hi = cycle + 4; }
      return;
    }
    case 63: {  // ISWR
      u8* p = quad(is, 0);
      const u32 v = vi[it];
      for (int k = 0; k < 4; ++k) if (lane(dest, k)) std::memcpy(p + 4 * k, &v, 4);
      return;
    }
    case 64: case 65:  // RNEXT / RGET
      if (idx == 64) {
        const u32 x = (r >> 4) & 1, y = (r >> 22) & 1;
        r = (((r << 1) ^ x ^ y) & 0x7FFFFF) | 0x3F800000;
      }
      for (int k = 0; k < 4 && ft; ++k) if (lane(dest, k)) vf[ft].w[k] = r;
      vf_written(ft, dest);
      return;
    case 66: need_vf(fs, 8u >> fsf); r = (vf[fs].w[fsf] & 0x7FFFFF) | 0x3F800000; return;                 // RINIT
    case 67: need_vf(fs, 8u >> fsf); r = ((r ^ vf[fs].w[fsf]) & 0x7FFFFF) | 0x3F800000; return;           // RXOR
    case 100:  // MFP
      for (int k = 0; k < 4 && ft; ++k) if (lane(dest, k)) vf[ft].f[k] = read_p();
      vf_written(ft, dest);
      return;
    case 104: wi(it, top & 0x3FF); return;     // XTOP
    case 105: wi(it, itop & 0x3FF); return;    // XITOP
    case 108: xgkick(is); return;              // XGKICK
    case 123:                                  // WAITP
      wait_p();
      return;
    default: break;
  }
  if (idx >= 112 && idx <= 126) { efu(idx, raw); return; }
  bad(raw);
}

}  // namespace ps2rt::vu1
