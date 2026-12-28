// SPDX-License-Identifier: GPL-3.0-or-later
// The RPC servers of the standard IOP modules, as the Sony and ps2sdk EE libraries talk to them.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>

#include "ps2rt/iop.hpp"
#include "ps2rt/iop_runtime.hpp"
#include "ps2rt/memcard.hpp"
#include "ps2rt/runtime.hpp"

namespace ps2rt {

namespace {

u32 arg32(const RpcCall& c, u32 off) {
  u32 v = 0;
  if (off + 4 <= c.send.size()) std::memcpy(&v, c.send.data() + off, 4);
  return v;
}
void out32(RpcCall& c, u32 off, u32 v) {
  if (off + 4 <= c.recv.size()) std::memcpy(c.recv.data() + off, &v, 4);
}
std::string cstr(const RpcCall& c, u32 off, u32 max) {
  std::string s;
  for (u32 i = off; i < c.send.size() && i < off + max && c.send[i]; ++i) s.push_back(static_cast<char>(c.send[i]));
  return s;
}

// The name of an IRX module image sitting in IOP memory: the ELF's .iopmod section holds six words, a version and the name.
std::string irx_name(const u8* img, u32 avail) {
  auto rd32 = [&](u32 off) {
    u32 v = 0;
    if (off + 4 <= avail) std::memcpy(&v, img + off, 4);
    return v;
  };
  auto rd16 = [&](u32 off) {
    u16 v = 0;
    if (off + 2 <= avail) std::memcpy(&v, img + off, 2);
    return v;
  };
  if (avail < 0x40 || std::memcmp(img, "\x7f" "ELF", 4) != 0) return "";
  const u32 shoff = rd32(0x20);
  const u32 shentsize = rd16(0x2E), shnum = rd16(0x30), shstrndx = rd16(0x32);
  if (!shoff || !shentsize || shstrndx >= shnum) return "";
  const u32 strtab = rd32(shoff + shstrndx * shentsize + 0x10);
  for (u32 i = 0; i < shnum; ++i) {
    const u32 sh = shoff + i * shentsize, name = rd32(sh);
    if (strtab + name + 8 > avail || std::memcmp(img + strtab + name, ".iopmod", 8) != 0) continue;
    const u32 off = rd32(sh + 0x10);
    std::string out;
    for (u32 k = off + 26; k < avail && img[k] && out.size() < 64; ++k) out.push_back(static_cast<char>(img[k]));
    return out;
  }
  return "";
}

// ---- loadfile (0x80000006) ----------------------------------------------------------------------------------------------

// The bytes an ELF image in IOP memory occupies (headers, segments, sections), 0 when the headers do not make sense.
u32 elf_extent(Iop& iop, u32 ptr) {
  const u8* h = iop.ram(ptr, 0x34);
  if (!h || std::memcmp(h, "\x7f" "ELF", 4) != 0) return 0;
  auto r32 = [&](const u8* p, u32 o) {
    u32 v;
    std::memcpy(&v, p + o, 4);
    return v;
  };
  auto r16 = [&](const u8* p, u32 o) {
    u16 v;
    std::memcpy(&v, p + o, 2);
    return static_cast<u32>(v);
  };
  const u32 phoff = r32(h, 0x1C), shoff = r32(h, 0x20), phentsize = r16(h, 0x2A), phnum = r16(h, 0x2C), shentsize = r16(h, 0x2E), shnum = r16(h, 0x30);
  u32 end = shoff + shnum * shentsize;
  if (const u8* ph = iop.ram(ptr + phoff, phnum * phentsize)) {
    for (u32 i = 0; i < phnum; ++i) end = std::max(end, r32(ph, i * phentsize + 4) + r32(ph, i * phentsize + 16));
  }
  if (const u8* sh = iop.ram(ptr + shoff, shnum * shentsize)) {
    for (u32 i = 0; i < shnum; ++i) {
      if (r32(sh, i * shentsize + 4) != 8) end = std::max(end, r32(sh, i * shentsize + 16) + r32(sh, i * shentsize + 20));
    }
  }
  return end > 0x200000 ? 0 : end;
}

// Hands a module to the IOP processor when it is enabled; false: the caller records the module as before.
bool run_module(Iop& iop, RpcCall& c, const std::string& label, const u8* image, std::size_t size, u32 arg_len_off) {
  std::vector<u8> args;
  const u32 len = std::min<u32>(arg32(c, arg_len_off), 252);
  for (u32 i = 0; i < len && 260 + i < c.send.size(); ++i) args.push_back(c.send[260 + i]);
  if (!iop.start_cpu_module(label, image, size, args, c.token)) return false;
  c.deferred = true;
  return true;
}

void loadfile(Iop& iop, RpcCall& c) {
  if (iop.log_enabled()) {
    std::string dump;
    char b[8];
    for (std::size_t i = 0; i < c.send.size() && i < 32; ++i) {
      std::snprintf(b, sizeof b, "%02x", c.send[i]);
      dump += b;
    }
    iop.log("loadfile call %u (%zu bytes sent): %s", c.fno, c.send.size(), dump.c_str());
  }
  switch (c.fno) {
    case 0:  // load a module by path
    case 4: {
      const std::string path = cstr(c, 8, 252);
      if (iop.cpu_enabled() && iop.disc()) {
        Disc::Entry e;
        if (iop.disc()->find(path, e) && !e.directory && e.size && e.size < 0x200000) {
          std::vector<u8> file(static_cast<std::size_t>((e.size + 2047) / 2048) * 2048);
          iop.disc()->read(e.lsn, (e.size + 2047) / 2048, file.data());
          if (run_module(iop, c, path, file.data(), e.size, 0)) break;
        }
      }
      const u32 id = iop.add_module(path);
      iop.log("load module %u: %s", id, path.c_str());
      out32(c, 0, id);
      out32(c, 4, 0);
      break;
    }
    case 6: {  // load a module from a buffer already sent to the IOP
      const u32 ptr = arg32(c, 0);
      if (iop.cpu_enabled()) {
        const u32 extent = elf_extent(iop, ptr);
        if (extent) {
          if (const u8* image = iop.ram(ptr, extent)) {
            if (run_module(iop, c, "", image, extent, 4)) break;
          }
        }
      }
      u32 avail = 0x20000;  // the section table sits after the code: look as far as the memory allows
      const u8* img = nullptr;
      while (avail >= 0x1000 && !(img = iop.ram(ptr, avail))) avail >>= 1;
      const std::string name = img ? irx_name(img, avail) : "";
      iop.log("load module from buffer 0x%08x: %s (starts %08x)", ptr, name.c_str(), img ? *reinterpret_cast<const u32*>(img) : 0u);
      const u32 id = iop.add_module(name.empty() ? "<buffer>" : name);
      out32(c, 0, id);
      out32(c, 4, 0);
      break;
    }
    case 7:  // stop a module
      out32(c, 0, 0);
      out32(c, 4, 0);
      break;
    case 8:  // unload
      out32(c, 0, 0);
      break;
    case 9: {  // search a module by name (two words, then the name)
      const std::string name = cstr(c, 8, 252);
      const auto& m = iop.modules();
      u32 found = static_cast<u32>(-1);
      for (u32 i = 0; i < m.size(); ++i) {
        if (m[i] == name) found = i + 1;
      }
      iop.log("search module %s: %d", name.c_str(), static_cast<int>(found));
      out32(c, 0, found);
      break;
    }
    case 2:    // write a value in IOP memory
    case 3:    // read one
    case 10:   // search a module by address
    case 255:  // initialisation: the module's version, as four characters (the library compares it with the one it was built for)
      out32(c, 0, iop.library_version());
      break;
    default:
      out32(c, 0, 0);
      break;
  }
}

// ---- iopheap (0x80000003) -----------------------------------------------------------------------------------------------

void iopheap(Iop& iop, RpcCall& c) {
  switch (c.fno) {
    case 1:
      out32(c, 0, iop.alloc(arg32(c, 0)));
      break;
    case 4:  // allocate system memory: size, then the mode and a wanted address that the bump heap does not honour
      out32(c, 0, iop.alloc(arg32(c, 0)));
      break;
    case 2:  // free: the bump heap gives memory back only when the IOP is reset
      out32(c, 0, 0);
      break;
    case 5:  // largest free block
    case 6:  // total free memory
      out32(c, 0, iop.free_memory());
      break;
    case 255:
      out32(c, 0, iop.library_version());
      break;
    default:
      out32(c, 0, 0);
      break;
  }
}

// ---- fileio (0x80000001): the files of the disc -------------------------------------------------------------------------

struct OpenFile {
  Disc::Entry entry;
  u32 pos = 0;
};

class FileIo {
public:
  void operator()(Iop& iop, RpcCall& c) {
    if (iop.log_enabled()) {
      std::string dump;
      char b[8];
      for (std::size_t i = 0; i < c.send.size() && i < 48; ++i) {
        std::snprintf(b, sizeof b, "%02x", c.send[i]);
        dump += b;
      }
      iop.log("fileio call %u (%zu bytes sent): %s", c.fno, c.send.size(), dump.c_str());
    }
    if (c.fno == 255) {  // initialisation: the EE table that receives the completion records, then the version as four characters
      reply_base_ = arg32(c, 0);
      out32(c, 0, iop.library_version());
      return;
    }
    // Every request starts with the semaphore the caller waits on and the address of its result word, and ends with the
    // index of its completion slot. The result is stored straight into EE memory and a command announces the completion.
    const u32 sema = arg32(c, 0), result_ptr = arg32(c, 4);
    const u32 index = c.send.size() >= 4 ? arg32(c, static_cast<u32>(c.send.size()) - 4) : 0;
    s32 result = 0;
    u64 delay = 20000;
    switch (c.fno) {
      case 0: {  // open: flags at 12, path at 20
        const std::string name = cstr(c, 20, 1020);
        Disc::Entry e;
        if (iop.disc() && iop.disc()->find(name, e) && !e.directory) {
          const int fd = next_++;
          files_[fd] = {e, 0};
          result = fd;
        } else {
          iop.log("open failed: %s", name.c_str());
          result = -2;
        }
        break;
      }
      case 1:  // close: descriptor at 12
        result = files_.erase(static_cast<int>(arg32(c, 12))) ? 0 : -9;
        break;
      case 2: {  // read: descriptor at 12, buffer at 16, size at 20
        auto it = files_.find(static_cast<int>(arg32(c, 12)));
        if (it == files_.end()) {
          result = -9;
          break;
        }
        OpenFile& f = it->second;
        const u32 ptr = arg32(c, 16), size = arg32(c, 20);
        const u32 n = f.pos >= f.entry.size ? 0 : std::min(size, f.entry.size - f.pos);
        if (n) read_into(iop, f, ptr, n);
        f.pos += n;
        result = static_cast<s32>(n);
        delay = 100000 + static_cast<u64>(n) * 20;
        break;
      }
      case 4: {  // lseek: descriptor at 12, offset at 16, whence at 20
        auto it = files_.find(static_cast<int>(arg32(c, 12)));
        if (it == files_.end()) {
          result = -9;
          break;
        }
        const s64 off = static_cast<s32>(arg32(c, 16));
        const u32 whence = arg32(c, 20);
        s64 pos = whence == 0 ? off : whence == 1 ? static_cast<s64>(it->second.pos) + off : static_cast<s64>(it->second.entry.size) + off;
        pos = std::max<s64>(0, pos);
        it->second.pos = static_cast<u32>(pos);
        result = static_cast<s32>(it->second.pos);
        break;
      }
      default:
        iop.log("fileio: request %u is not supported", c.fno);
        result = -1;
        break;
    }
    out32(c, 0, static_cast<u32>(result));
    iop.schedule(delay, [&iop, result_ptr, result, sema, index, base = reply_base_] {
      if (result_ptr) iop.ee().wr<u32>(result_ptr, static_cast<u32>(result));
      if (base) {
        const u32 slot = base + 1088 * index;  // record: semaphore, kind 3 (a plain completion), no data to copy
        iop.ee().wr<u32>(slot, sema);
        iop.ee().wr<u32>(slot + 4, 3);
        iop.ee().wr<u32>(slot + 8, 0);
        iop.ee().wr<u32>(slot + 12, 0);
      }
      iop.post_command(0x80000011, {}, index);
    });
  }

private:
  u32 reply_base_ = 0;
  static void read_into(Iop& iop, const OpenFile& f, u32 ptr, u32 n) {
    const u32 first = f.entry.lsn + f.pos / 2048, skip = f.pos % 2048;
    const u32 sectors = (skip + n + 2047) / 2048;
    std::vector<u8> buf(static_cast<std::size_t>(sectors) * 2048);
    iop.disc()->read(first, sectors, buf.data());
    std::memcpy(iop.ee().wptr(ptr, n, "disc read"), buf.data() + skip, n);
    invalidate_overlays(ptr, ptr + static_cast<u32>(n));
  }
  std::map<int, OpenFile> files_;
  int next_ = 3;
};

// ---- cdvd: the disc drive (0x80000592 init, 0x80000593 system commands, 0x80000595 N commands, 0x80000597 file search,
// 0x8000059a and 0x8000059c disk ready) -----------------------------------------------------------------------------------

constexpr u32 kCdComplete = 2, kDiskDvd = 0x14, kStatReady = 0x0A;

void cd_init(Iop&, RpcCall& c) {
  out32(c, 0, 1);       // initialised
  out32(c, 4, 0x225);   // cdvdfsv version
  out32(c, 8, 0x225);   // cdvdman version
  out32(c, 12, 0);
}

void cd_scmd(Iop&, RpcCall& c) {
  switch (c.fno) {
    case 3:  // disk type
      out32(c, 0, kDiskDvd);
      break;
    case 4:  // last error
      out32(c, 0, 0);
      break;
    case 12:  // drive status
      out32(c, 0, kStatReady);
      break;
    default:  // success, nothing else to report
      out32(c, 0, 1);
      break;
  }
}

// The drive's N commands. A read takes what the mechanism takes: a seek that grows with the distance from where the last read ended
// (none for the next sectors of the same file), then the transfer. The data reaches the buffer when the read completes, not before:
// the program may still be sending the previous contents of that buffer somewhere (Tales of the Abyss reads the next field's file
// into the buffer of a sound bank whose upload to the SPU2 is still running, which only works because a seek across the disc takes
// longer than the upload).
class CdNcmd {
public:
  void operator()(Iop& iop, RpcCall& c) {
    switch (c.fno) {
      case 1:    // read
      case 3: {  // dvd read
        const u32 lbn = arg32(c, 0), n = arg32(c, 4), buf = arg32(c, 8), intr = arg32(c, 16), pos = arg32(c, 20);
        if (iop.disc() && n && buf) iop.ee().ptr(buf, static_cast<std::size_t>(n) * 2048);  // a buffer outside plain memory stops the program here
        c.delay_ns = access_ns(iop, lbn, n);
        // The words the program polls (read position, unaligned head and tail) are the request's from the start: a stream decoder follows
        // the position word, and answering it late moved scenes of recorded runs (the Tataroo flows stopped at the drawing room door).
        if (intr) {  // no unaligned head or tail to patch up: everything goes straight to the buffer
          iop.ee().wr<u32>(intr, 0);
          iop.ee().wr<u32>(intr + 4, 0);
        }
        if (pos) iop.ee().wr<u32>(pos, n);
        iop.schedule(c.delay_ns, [&iop, lbn, n, buf] {
          if (iop.disc() && n && buf) {
            std::vector<u8> data(static_cast<std::size_t>(n) * 2048);
            iop.disc()->read(lbn, n, data.data());
            std::memcpy(iop.ee().wptr(buf, static_cast<std::size_t>(data.size()), "IOP service"), data.data(), data.size());
            invalidate_overlays(buf, buf + static_cast<u32>(data.size()));
          }
        });
        iop.log("cd read lbn %u x %u -> 0x%08x", lbn, n, buf);
        break;
      }
      case 14:  // disk ready
        out32(c, 0, kCdComplete);
        break;
      default:
        out32(c, 0, 1);
        break;
    }
  }

private:
  static constexpr u32 kSequential = 64;                  // sectors from the end of the last read that need no seek
  static constexpr u64 kSettleNs = 10000000;              // any other seek, plus
  static constexpr u64 kFullStrokeNs = 150000000;         // the share of this that the distance is of the disc
  static constexpr u64 kCommandNs = 300000, kSectorNs = 150000;
  u64 access_ns(Iop& iop, u32 lbn, u32 n) {
    const u32 total = iop.disc() ? std::max<u32>(iop.disc()->sectors(), 1) : 1;
    const u32 dist = lbn >= head_ ? lbn - head_ : head_ - lbn;
    const u64 seek = !iop.disc() || dist <= kSequential ? 0 : kSettleNs + kFullStrokeNs * std::min(dist, total) / total;
    head_ = lbn + n;
    return seek + kCommandNs + static_cast<u64>(n) * kSectorNs;
  }
  u32 head_ = 0;
};

void cd_search(Iop& iop, RpcCall& c) {
  if (iop.log_enabled()) {
    std::string dump;
    char b[8];
    for (std::size_t i = 0; i < c.send.size() && i < 80; ++i) {
      std::snprintf(b, sizeof b, "%02x", c.send[i]);
      dump += b;
    }
    iop.log("cd search request: %zu bytes %s", c.send.size(), dump.c_str());
  }
  // Layout of this SDK's request: 36 bytes of file record, the name (256 bytes), the address the answer goes to.
  const std::string name = cstr(c, 36, 256);
  const u32 dest = arg32(c, 292);
  Disc::Entry e;
  if (iop.disc() && iop.disc()->find(name, e) && !e.directory) {
    u8 file[32] = {};
    std::memcpy(file, &e.lsn, 4);
    std::memcpy(file + 4, &e.size, 4);
    const auto slash = name.find_last_of("/\\");
    std::string base = slash == std::string::npos ? name : name.substr(slash + 1);
    std::memcpy(file + 8, base.c_str(), std::min<std::size_t>(base.size(), 15));
    if (dest) std::memcpy(iop.ee().ptr(dest, 32), file, 32);
    out32(c, 0, 1);
  } else {
    iop.log("search failed: %s", name.c_str());
    out32(c, 0, 0);
  }
}

void cd_diskready(Iop&, RpcCall& c) { out32(c, 0, kCdComplete); }

// ---- mtapman (0x80000900): multitap; none is connected ---------------------------------------------------------------------

void mtapman(Iop&, RpcCall& c) {
  switch (c.fno) {
    case 1:  // port open
    case 2:  // port close
      out32(c, 4, 1);
      break;
    case 3:  // connection of a port: no multitap
      out32(c, 4, 0);
      break;
    case 4:  // change slot
      out32(c, 8, 1);
      break;
    case 5:  // module version
      out32(c, 0, 0x312);
      break;
    default:
      out32(c, 0, 1);
      break;
  }
}

// ---- mcserv (0x80000400): the memory card server, in front of the virtual card (memcard.hpp) ------------------------------------
//
// Requests are libmc's: either a descriptor (fd, port, slot, size, offset, origin, buffer, param, 16 data bytes) or a name request
// (port, slot, flags, maxent, table address, 1024-byte name). Data between the card and the EE goes straight to or from EE memory
// (the real server DMAs it); the small "end parameter" block libmc passes in `param` is filled with what mcGetInfo reports and
// otherwise zeroed, which tells libmc there is nothing to patch up after a read. The EE polls mcSync for the one-word result.

enum class McOp { Init, GetInfo, Open, Close, Seek, Read, Write, Flush, ChDir, GetDir, SetInfo, Delete, Format, Unformat, GetEntSpace,
                  ChgPriority, CheckBlock, EraseBlock, ReadPage, WritePage, Unknown };

struct McCommand {
  McOp op = McOp::Unknown;
  bool old_layout = false;  // the MCSERV numbering: smaller end-parameter block, mcGetInfo without the "formatted" word
};

McCommand mc_command(u32 fno) {
  switch (fno) {
    // XMCSERV numbering
    case 0xFE: return {McOp::Init, false};
    case 0x01: return {McOp::GetInfo, false};
    case 0x02: return {McOp::Open, false};
    case 0x03: return {McOp::Close, false};
    case 0x04: return {McOp::Seek, false};
    case 0x05: return {McOp::Read, false};
    case 0x06: return {McOp::Write, false};
    case 0x0A: return {McOp::Flush, false};
    case 0x0C: return {McOp::ChDir, false};
    case 0x0D: return {McOp::GetDir, false};
    case 0x0E: return {McOp::SetInfo, false};
    case 0x0F: return {McOp::Delete, false};
    case 0x10: return {McOp::Format, false};
    case 0x11: return {McOp::Unformat, false};
    case 0x12: return {McOp::GetEntSpace, false};
    case 0x14: return {McOp::ChgPriority, false};
    case 0x33: return {McOp::CheckBlock, false};
    // MCSERV numbering
    case 0x70: return {McOp::Init, true};
    case 0x71: return {McOp::Open, true};
    case 0x72: return {McOp::Close, true};
    case 0x73: return {McOp::Read, true};
    case 0x74: return {McOp::Write, true};
    case 0x75: return {McOp::Seek, true};
    case 0x76: return {McOp::GetDir, true};
    case 0x77: return {McOp::Format, true};
    case 0x78: return {McOp::GetInfo, true};
    case 0x79: return {McOp::Delete, true};
    case 0x7A: return {McOp::Flush, true};
    case 0x7B: return {McOp::ChDir, true};
    case 0x7C: return {McOp::SetInfo, true};
    case 0x7D: return {McOp::EraseBlock, true};
    case 0x7E: return {McOp::ReadPage, true};
    case 0x7F: return {McOp::WritePage, true};
    case 0x80: return {McOp::Unformat, true};
    default: return {};
  }
}

// A host pointer to EE memory, or null when the guest gave an address outside plain memory.
u8* ee_span(Iop& iop, u32 addr, std::size_t n) {
  if (!addr || !n) return nullptr;
  try {
    return iop.ee().ptr(addr, n);
  } catch (const Fault&) {
    return nullptr;
  }
}

void mcserv(Iop& iop, RpcCall& c) {
  constexpr s32 kDenied = MemCard::kDeniedPermit, kNoCard = MemCard::kFailDetect;
  MemCard* mc = iop.memcard();
  const McCommand cmd = mc_command(c.fno);
  s32 result = kDenied;  // what libmc reads as "not handled"
  u64 moved = 0;

  // descriptor request
  const s32 fd = static_cast<s32>(arg32(c, 0));
  const s32 d_port = static_cast<s32>(arg32(c, 4)), d_slot = static_cast<s32>(arg32(c, 8));
  const s32 d_size = static_cast<s32>(arg32(c, 12)), d_offset = static_cast<s32>(arg32(c, 16)), d_origin = static_cast<s32>(arg32(c, 20));
  const u32 d_buffer = arg32(c, 24), d_param = arg32(c, 28);
  // name request
  const s32 n_port = static_cast<s32>(arg32(c, 0)), n_slot = static_cast<s32>(arg32(c, 4)), n_flags = static_cast<s32>(arg32(c, 8));
  const s32 n_maxent = static_cast<s32>(arg32(c, 12));
  const u32 n_table = arg32(c, 16);
  const std::string n_name = cstr(c, 20, 1024);

  switch (cmd.op) {
    case McOp::Init:
      result = 0;
      break;
    case McOp::GetInfo: {
      s32 r = kNoCard, type = 0, fre = 0, fmt = 0;
      if (mc) {
        r = mc->detect(d_port, d_slot);
        type = mc->card_type(d_port, d_slot);
        // XMCSERV reports the format in its own word (libmc reads `formatted` from the end parameter) and its detection answers "same
        // card" for a present, unformatted one; only MCSERV, which has no such word, folds "unformatted" into the result (libmc derives
        // `format` from -2 then). A program written for XMCSERV keeps asking until it sees a result that is not "no format".
        if (!cmd.old_layout && r == MemCard::kNoFormat) r = MemCard::kOk;
        if (r >= MemCard::kChangedCard) {
          fre = mc->free_clusters(d_port, d_slot);
          fmt = mc->formatted(d_port, d_slot) ? 1 : 0;
        }
      }
      if (u8* p = ee_span(iop, d_param, cmd.old_layout ? 64 : 192)) {
        std::memset(p, 0, cmd.old_layout ? 64 : 192);
        std::memcpy(p, &type, 4);
        std::memcpy(p + 4, &fre, 4);
        if (!cmd.old_layout) std::memcpy(p + 144, &fmt, 4);
      }
      result = r;
      break;
    }
    case McOp::Open:
      result = mc ? mc->open(n_port, n_slot, n_name, n_flags) : kNoCard;
      break;
    case McOp::Close:
      result = mc ? mc->close(fd) : kDenied;
      break;
    case McOp::Seek:
      result = mc ? mc->seek(fd, d_offset, d_origin) : kDenied;
      break;
    case McOp::Flush:
      result = mc ? mc->flush(fd) : kDenied;
      break;
    case McOp::Read: {
      result = kDenied;
      if (mc) {
        u8* dst = d_size > 0 ? ee_span(iop, d_buffer, static_cast<std::size_t>(d_size)) : nullptr;
        if (d_size > 0 && !dst) {
          result = kDenied;
        } else {
          result = mc->read(fd, dst, d_size);
          if (result > 0) {
            invalidate_overlays(d_buffer, d_buffer + static_cast<u32>(result));
            moved = static_cast<u64>(result);
          }
        }
      }
      if (u8* p = ee_span(iop, d_param, cmd.old_layout ? 64 : 192)) std::memset(p, 0, cmd.old_layout ? 64 : 192);  // nothing to patch up
      break;
    }
    case McOp::Write: {
      if (!mc) break;
      s32 total = 0;
      const s32 head = c.send.size() >= 48 ? std::min<s32>(std::max<s32>(d_origin, 0), 16) : 0;  // the bytes up to the buffer's 16-byte boundary travel in the request
      result = 0;
      if (head > 0) {
        result = mc->write(fd, c.send.data() + 32, head);
        if (result != head) break;
        total = result;
      }
      if (d_size > 0) {
        const u8* src = ee_span(iop, d_buffer, static_cast<std::size_t>(d_size));
        if (!src) {
          result = kDenied;
          break;
        }
        const s32 r = mc->write(fd, src, d_size);
        if (r != d_size) {
          result = r < 0 ? r : r + total;
          break;
        }
        total += d_size;
        moved = static_cast<u64>(d_size);
      }
      result = total;
      break;
    }
    case McOp::ChDir: {
      std::string cur;
      result = mc ? mc->chdir(n_port, n_slot, n_name, cur) : kNoCard;
      if (u8* p = ee_span(iop, n_table, 1024)) {  // the current directory goes to the address given in the table field
        std::memset(p, 0, 1024);
        std::memcpy(p, cur.c_str(), std::min<std::size_t>(cur.size(), 1023));
      }
      break;
    }
    case McOp::GetDir: {
      if (!mc) {
        result = kNoCard;
        break;
      }
      std::vector<MemCard::DirEntry> list;
      result = n_maxent > 0 ? mc->get_dir(n_port, n_slot, n_name, n_flags, n_maxent, list) : 0;
      if (result > 0) {
        if (u8* p = ee_span(iop, n_table, list.size() * MemCard::DirEntry::kBytes)) {
          for (std::size_t i = 0; i < list.size(); ++i) list[i].to_bytes(p + i * MemCard::DirEntry::kBytes);
        }
      }
      break;
    }
    case McOp::SetInfo: {
      if (!mc) {
        result = kNoCard;
        break;
      }
      const u8* p = ee_span(iop, n_table, MemCard::DirEntry::kBytes);
      result = p ? mc->set_file_info(n_port, n_slot, n_name, MemCard::DirEntry::from_bytes(p), n_flags) : kDenied;
      break;
    }
    case McOp::Delete:
      result = mc ? mc->remove(n_port, n_slot, n_name) : kNoCard;
      break;
    case McOp::Format:
      result = mc ? mc->format(d_port, d_slot) : kNoCard;
      break;
    case McOp::Unformat:
      result = mc ? mc->unformat(d_port, d_slot) : kNoCard;
      break;
    case McOp::GetEntSpace:
      result = mc ? mc->ent_space(n_port, n_slot, n_name) : kNoCard;
      break;
    case McOp::ChgPriority:
    case McOp::CheckBlock:
      result = 0;
      break;
    case McOp::EraseBlock:
    case McOp::ReadPage:
    case McOp::WritePage:  // raw page access is not offered by the virtual card
    case McOp::Unknown:
      iop.log("mcserv: request 0x%02x is not supported", c.fno);
      break;
  }
  iop.log("mcserv: request 0x%02x -> %d", c.fno, result);
  out32(c, 0, static_cast<u32>(result));
  out32(c, 4, 0x300);  // mcserv version
  out32(c, 8, 0x300);  // mcman version
  c.delay_ns = 300000 + moved * 20;
}

}  // namespace

void install_default_services(Iop& iop) {
  iop.add_service(0x80000006, loadfile);
  iop.add_service(0x80000003, iopheap);
  iop.add_service(0x80000001, FileIo());
  iop.add_service(0x80000592, cd_init);
  iop.add_service(0x80000593, cd_scmd);
  iop.add_service(0x80000595, CdNcmd());
  iop.add_service(0x80000597, cd_search);
  iop.add_service(0x8000059a, cd_diskready);
  iop.add_service(0x8000059c, cd_diskready);
  iop.add_service(0x80000400, mcserv);
  iop.add_service(0x80000900, mtapman);
  // mtapman of the SDK 2.4 registers one server per call, 0x80000901 (open), 0x80000902 (close), 0x80000903 (connection), 0x80000904 (change
  // slot), 0x80000905 (version): the id says what 0x80000900's function number would.
  iop.add_service(0x80000901, [](Iop& i, RpcCall& c) { c.fno = 1; mtapman(i, c); });
  iop.add_service(0x80000902, [](Iop& i, RpcCall& c) { c.fno = 2; mtapman(i, c); });
  iop.add_service(0x80000903, [](Iop& i, RpcCall& c) { c.fno = 3; mtapman(i, c); });
  iop.add_service(0x80000904, [](Iop& i, RpcCall& c) { c.fno = 4; mtapman(i, c); });
  iop.add_service(0x80000905, [](Iop& i, RpcCall& c) { c.fno = 5; mtapman(i, c); });
  install_pad_services(iop);
}

}  // namespace ps2rt
