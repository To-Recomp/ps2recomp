// SPDX-License-Identifier: GPL-3.0-or-later
// cdvdman and modload as the IOP modules of a program call them. A program that brings its own file system module (Namco's FILESYS.IRX
// reads its archives straight from the drive) imports the drive's functions instead of going through the EE's libcdvd; the disc image
// answers them. Reads complete at once: the data is in IOP memory when sceCdRead returns, and sceCdSync finds nothing running.
//
// The numbers are the stock library's (ps2sdk iop/cdvd/cdvdman/src/exports.tab and modload's table in iopcpu_names.inc).
#include <algorithm>
#include <cstring>
#include <string>

#include "ps2rt/disc.hpp"
#include "ps2rt/iop.hpp"
#include "ps2rt/iop_runtime.hpp"

namespace ps2rt {

namespace {

#define HLE [](HleCall & c)

constexpr u32 kSector = 2048;
constexpr s32 kCdComplete = 2;   // sceCdDiskReady: SCECdComplete
constexpr s32 kDiskPs2Dvd = 0x14;  // sceCdGetDiskType: SCECdPS2DVD

std::string c_string(HleCall& c, u32 p, u32 max = 256) {
  std::string s;
  for (u32 i = 0; i < max; ++i) {
    const char ch = static_cast<char>(c.cpu.load8(p + i));
    if (!ch) break;
    s.push_back(ch);
  }
  return s;
}

// The bytes an ELF image in IOP memory occupies (headers, segments, sections), 0 when the headers do not make sense.
u32 elf_extent(IopRuntime& rt, u32 ptr) {
  const u8* h = rt.mem(ptr, 0x34);
  if (!h || std::memcmp(h, "\x7f" "ELF", 4) != 0) return 0;
  auto r32 = [](const u8* p, u32 o) {
    u32 v;
    std::memcpy(&v, p + o, 4);
    return v;
  };
  auto r16 = [](const u8* p, u32 o) {
    u16 v;
    std::memcpy(&v, p + o, 2);
    return static_cast<u32>(v);
  };
  const u32 phoff = r32(h, 0x1C), shoff = r32(h, 0x20), phentsize = r16(h, 0x2A), phnum = r16(h, 0x2C), shentsize = r16(h, 0x2E),
            shnum = r16(h, 0x30);
  u32 end = shoff + shnum * shentsize;
  if (const u8* ph = rt.mem(ptr + phoff, phnum * phentsize)) {
    for (u32 i = 0; i < phnum; ++i) end = std::max(end, r32(ph, i * phentsize + 4) + r32(ph, i * phentsize + 16));
  }
  if (const u8* sh = rt.mem(ptr + shoff, shnum * shentsize)) {
    for (u32 i = 0; i < shnum; ++i) {
      if (r32(sh, i * shentsize + 4) != 8) end = std::max(end, r32(sh, i * shentsize + 16) + r32(sh, i * shentsize + 20));
    }
  }
  return end > 0x200000 ? 0 : end;
}

// modload: LoadModuleBuffer(buffer) and LoadModuleBufferAddress(buffer, addr, offset) place the image; the module's id comes back. The
// image is kept where the program put it, so the address arguments (a fixed load address) are not honoured.
void load_buffer(HleCall& c) {
  const u32 ptr = c.arg(0);
  const u32 extent = elf_extent(c.rt, ptr);
  std::string err;
  if (!extent) {
    c.set(-203);  // KE_LINKERR-ish: not an IRX
    return;
  }
  const s32 id = c.rt.load_module_image(c.rt.mem(ptr, extent), extent, err);
  if (id < 0) {
    std::fprintf(stderr, "[iopcpu] LoadModuleBuffer: %s\n", err.c_str());
    c.set(-203);
    return;
  }
  c.set(id);
}

const HleEntry kTable[] = {
    // ---- cdvdman ----
    {"cdvdman", 4, "sceCdInit", HLE { c.set(1); }},
    {"cdvdman", 5, "sceCdStandby", HLE { c.set(1); }},
    {"cdvdman", 6, "sceCdRead", HLE {  // (lsn, sectors, buffer, mode)
       Disc* d = c.rt.iop().disc();
       const u32 lsn = c.arg(0), n = c.arg(1), buf = c.arg(2);
       u8* dst = (d && n && n <= 0x200000 / kSector) ? c.rt.mem(buf, n * kSector) : nullptr;
       if (!dst) {
         c.set(0);
         return;
       }
       d->read(lsn, n, dst);
       c.rt.iop().log("cdvdman: sceCdRead lsn %u x %u -> 0x%08x", lsn, n, buf);
       c.set(1);
     }},
    {"cdvdman", 7, "sceCdSeek", HLE { c.set(1); }},
    {"cdvdman", 8, "sceCdGetError", HLE { c.set(0); }},
    {"cdvdman", 10, "sceCdSearchFile", HLE {  // (sceCdlFILE* out {lsn, size, name[16], date[8]}, path)
       Disc* d = c.rt.iop().disc();
       const std::string path = c_string(c, c.arg(1));
       Disc::Entry e;
       if (!d || !d->find(path, e) || e.directory) {
         c.rt.iop().log("cdvdman: sceCdSearchFile \"%s\": not found", path.c_str());
         c.set(0);
         return;
       }
       const u32 out = c.arg(0);
       c.cpu.store32(out, e.lsn);
       c.cpu.store32(out + 4, e.size);
       std::string name = path.substr(path.find_last_of("\\/:") == std::string::npos ? 0 : path.find_last_of("\\/:") + 1);
       name.resize(std::min<std::size_t>(name.size(), 15));
       for (u32 i = 0; i < 16; ++i) c.cpu.store8(out + 8 + i, i < name.size() ? static_cast<u8>(name[i]) : 0);
       for (u32 i = 0; i < 8; ++i) c.cpu.store8(out + 24 + i, 0);
       c.rt.iop().log("cdvdman: sceCdSearchFile \"%s\": lsn %u size %u", path.c_str(), e.lsn, e.size);
       c.set(1);
     }},
    {"cdvdman", 11, "sceCdSync", HLE { c.set(0); }},  // nothing is ever running
    {"cdvdman", 12, "sceCdGetDiskType", HLE { c.set(kDiskPs2Dvd); }},
    {"cdvdman", 13, "sceCdDiskReady", HLE { c.set(kCdComplete); }},
    {"cdvdman", 38, "sceCdPause", HLE { c.set(1); }},
    {"cdvdman", 39, "sceCdBreak", HLE { c.set(1); }},
    {"cdvdman", 44, "sceCdGetReadPos", HLE { c.set(0); }},
    {"cdvdman", 75, "sceCdMmode", HLE { c.set(1); }},

    // ---- modload ----
    {"modload", 8, "StartModule", HLE {  // (id, name, arg length, args, &result): runs the module's start function; the caller waits for it
       IopRuntime::Thread* t = c.rt.cur();
       if (!t) {
         c.set(-1);
         return;
       }
       const u32 id = c.arg(0), len = std::min<u32>(c.arg(2), 4096), argp = c.arg(3), result_ptr = c.arg(4);
       std::vector<u8> args;
       for (u32 i = 0; i < len; ++i) args.push_back(static_cast<u8>(c.cpu.load8(argp + i)));
       const s32 waiter = t->id;
       const std::string label = c_string(c, c.arg(1));
       const IopRuntime::ModuleInfo* module = nullptr;
       for (const IopRuntime::ModuleInfo& m : c.rt.modules()) {
         if (m.id == id) module = &m;
       }
       if (!module) {
         c.set(-1);
         return;
       }
       if (IopRuntime::is_stock_module(module->name)) {  // the native IOP layer provides it: not run, as for a module the EE loads
         c.rt.iop().log("module %s is provided natively; not run", module->name.c_str());
         if (result_ptr) c.cpu.store32(result_ptr, 0);
         c.set(static_cast<s32>(id));
         return;
       }
       IopRuntime* rt = &c.rt;
       // The caller leaves the processor first: starting the module may switch to its thread at once.
       c.rt.block_current(IopRuntime::kWaitModule, static_cast<s32>(id));
       const bool ok = rt->start_module(id, label, args, [rt, waiter, result_ptr](s32 module_id, s32 result) {
         if (result_ptr) rt->cpu().store32(result_ptr, static_cast<u32>(result));
         if (IopRuntime::Thread* w = rt->thread_by_id(waiter)) rt->wake(*w, module_id);
       });
       if (!ok) {
         if (IopRuntime::Thread* w = rt->thread_by_id(waiter)) rt->wake(*w, -1);
       }
     }},
    {"modload", 9, "LoadModuleBufferAddress", HLE { load_buffer(c); }},
    {"modload", 10, "LoadModuleBuffer", HLE { load_buffer(c); }},
};

}  // namespace

const HleEntry* hle_find_fs(const std::string& lib, u32 ordinal) {
  for (const HleEntry& e : kTable) {
    if (e.ordinal == ordinal && lib == e.lib) return &e;
  }
  return nullptr;
}

}  // namespace ps2rt
