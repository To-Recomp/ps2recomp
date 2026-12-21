// SPDX-License-Identifier: GPL-3.0-or-later
// The IRX file format: an ELF of type 0xFF80 (the IOP's relocatable executable) with one loadable segment starting at image offset
// 0, a .iopmod section holding the module header (module info offset, entry, gp, text/data/bss sizes, version, name), and
// REL sections whose entries (offset, type) are relative to the load address (all use symbol 0, there is no symbol table).
// Import tables live in the code: magic 0x41E00000, next (0), version, 8-character library name, then 8-byte stubs
// (`jr ra`, `addiu zero, zero, ordinal`) up to a zero word.
#include <cstring>

#include "ps2rt/iop_runtime.hpp"

namespace ps2rt {

namespace {

constexpr u32 kEtIopRel = 0xFF80;
constexpr u32 kShtRel = 9, kShtIopMod = 0x70000080;
constexpr u32 kPtLoad = 1;
constexpr u32 kImportMagic = 0x41E00000;
constexpr u32 kStubJrRa = 0x03E00008;

u32 rd32(const u8* p, std::size_t size, std::size_t off, bool& ok) {
  if (off + 4 > size) {
    ok = false;
    return 0;
  }
  u32 v;
  std::memcpy(&v, p + off, 4);
  return v;
}
u16 rd16(const u8* p, std::size_t size, std::size_t off, bool& ok) {
  if (off + 2 > size) {
    ok = false;
    return 0;
  }
  u16 v;
  std::memcpy(&v, p + off, 2);
  return v;
}

}  // namespace

bool irx_parse(const u8* elf, std::size_t size, IrxInfo& out, std::string& err) {
  bool ok = true;
  if (size < 0x34 || std::memcmp(elf, "\x7f" "ELF", 4) != 0) {
    err = "not an ELF file";
    return false;
  }
  if (rd16(elf, size, 16, ok) != kEtIopRel) {
    err = "not an IOP relocatable executable (ELF type is not 0xFF80)";
    return false;
  }
  const u32 phoff = rd32(elf, size, 0x1C, ok), shoff = rd32(elf, size, 0x20, ok);
  const u32 phentsize = rd16(elf, size, 0x2A, ok), phnum = rd16(elf, size, 0x2C, ok);
  const u32 shentsize = rd16(elf, size, 0x2E, ok), shnum = rd16(elf, size, 0x30, ok);
  if (!ok || phentsize < 32 || shentsize < 40) {
    err = "truncated ELF header";
    return false;
  }
  bool have_load = false, have_mod = false;
  for (u32 i = 0; i < phnum; ++i) {
    const u32 ph = phoff + i * phentsize;
    if (rd32(elf, size, ph, ok) != kPtLoad) continue;
    out.file_offset = rd32(elf, size, ph + 4, ok);
    out.file_size = rd32(elf, size, ph + 16, ok);
    out.mem_size = rd32(elf, size, ph + 20, ok);
    have_load = true;
    break;
  }
  if (!ok || !have_load || out.file_offset > size || out.file_size > size - out.file_offset) {
    err = "no loadable segment";
    return false;
  }
  if (out.mem_size < out.file_size) out.mem_size = out.file_size;
  if (out.mem_size == 0 || out.mem_size > (1u << 21)) {
    err = "implausible image size";
    return false;
  }
  for (u32 i = 0; i < shnum; ++i) {
    const u32 sh = shoff + i * shentsize;
    const u32 type = rd32(elf, size, sh + 4, ok), off = rd32(elf, size, sh + 16, ok), sz = rd32(elf, size, sh + 20, ok);
    if (!ok) break;
    if (type == kShtIopMod && sz >= 26) {
      out.entry = rd32(elf, size, off + 4, ok);
      out.gp = rd32(elf, size, off + 8, ok);
      out.text_size = rd32(elf, size, off + 12, ok);
      out.data_size = rd32(elf, size, off + 16, ok);
      out.bss_size = rd32(elf, size, off + 20, ok);
      out.version = rd16(elf, size, off + 24, ok);
      out.name.clear();
      for (u32 k = off + 26; k < off + sz && k < size && elf[k]; ++k) out.name.push_back(static_cast<char>(elf[k]));
      have_mod = true;
    } else if (type == kShtRel) {
      const u32 target = rd32(elf, size, sh + 28, ok);  // sh_info: the section the entries apply to
      u32 target_addr = 0;
      if (target < shnum) target_addr = rd32(elf, size, shoff + target * shentsize + 12, ok);
      for (u32 k = 0; k + 8 <= sz; k += 8) {
        IrxReloc r;
        r.offset = rd32(elf, size, off + k, ok);
        r.type = rd32(elf, size, off + k + 4, ok) & 0xFF;
        // Offsets are image offsets in the files seen; an offset below the target's own address would be section-relative.
        if (target_addr && r.offset < target_addr) r.offset += target_addr;
        out.relocs.push_back(r);
      }
    }
  }
  if (!ok || !have_mod) {
    err = "no .iopmod section";
    return false;
  }
  return true;
}

bool irx_relocate(const u8* elf, const IrxInfo& info, u32 base, u8* image, std::string& err) {
  std::memset(image, 0, info.mem_size);
  std::memcpy(image, elf + info.file_offset, info.file_size);
  auto get = [&](u32 off) {
    u32 v;
    std::memcpy(&v, image + off, 4);
    return v;
  };
  auto put = [&](u32 off, u32 v) { std::memcpy(image + off, &v, 4); };
  std::vector<u32> pending_hi;  // HI16 entries waiting for their LO16 (they share its addend)
  bool bad = false;
  for (const IrxReloc& r : info.relocs) {
    if (r.offset + 4 > info.mem_size || (r.offset & 3)) {
      bad = true;
      continue;
    }
    switch (r.type) {
      case 2:  // R_MIPS_32
        put(r.offset, get(r.offset) + base);
        break;
      case 4: {  // R_MIPS_26: the word address of the target is in the low 26 bits
        const u32 w = get(r.offset);
        put(r.offset, (w & 0xFC000000u) | ((w + (base >> 2)) & 0x03FFFFFFu));
        break;
      }
      case 5:  // R_MIPS_HI16
        pending_hi.push_back(r.offset);
        break;
      case 6: {  // R_MIPS_LO16: the sign-extended low half is the addend; the pending HI16s carry their half of it
        const u32 lw = get(r.offset);
        const s32 lo = static_cast<s16>(lw & 0xFFFF);
        for (u32 h : pending_hi) {
          const u32 hw = get(h);
          const u32 full = ((hw & 0xFFFF) << 16) + static_cast<u32>(lo) + base;
          put(h, (hw & 0xFFFF0000u) | (((full + 0x8000u) >> 16) & 0xFFFF));
        }
        const u32 sum = static_cast<u32>(lo) + base;
        put(r.offset, (lw & 0xFFFF0000u) | (sum & 0xFFFF));
        pending_hi.clear();
        break;
      }
      default:
        bad = true;
        err = "unsupported relocation type " + std::to_string(r.type);
        break;
    }
  }
  for (u32 h : pending_hi) {  // a HI16 without a LO16 relocates as if the low half were zero
    const u32 hw = get(h);
    const u32 full = ((hw & 0xFFFF) << 16) + base;
    put(h, (hw & 0xFFFF0000u) | (((full + 0x8000u) >> 16) & 0xFFFF));
  }
  if (bad && err.empty()) err = "relocation outside the image";
  return !bad;
}

std::vector<IrxImport> irx_find_imports(const u8* image, u32 size) {
  std::vector<IrxImport> out;
  for (u32 i = 0; i + 0x18 <= size; i += 4) {
    u32 magic, next;
    std::memcpy(&magic, image + i, 4);
    if (magic != kImportMagic) continue;
    std::memcpy(&next, image + i + 4, 4);
    if (next != 0) continue;
    IrxImport imp;
    bool printable = true;
    for (int k = 0; k < 8; ++k) {
      const u8 c = image[i + 12 + k];
      if (c == 0) break;
      if (c < 0x20 || c > 0x7E) printable = false;
      imp.lib.push_back(static_cast<char>(c));
    }
    if (!printable || imp.lib.empty()) continue;
    std::memcpy(&imp.version, image + i + 8, 2);
    imp.table = i;
    for (u32 j = i + 0x14; j + 8 <= size; j += 8) {
      u32 w0, w1;
      std::memcpy(&w0, image + j, 4);
      std::memcpy(&w1, image + j + 4, 4);
      if (w0 != kStubJrRa || (w1 >> 16) != 0x2400) break;
      imp.ordinals.push_back(w1 & 0xFFFF);
    }
    out.push_back(std::move(imp));
  }
  return out;
}

}  // namespace ps2rt
