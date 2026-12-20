// SPDX-License-Identifier: GPL-3.0-or-later
// The RPC servers of the standard IOP modules, as the Sony and ps2sdk EE libraries talk to them.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>

#include "ps2rt/iop.hpp"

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
      const u32 id = iop.add_module(path);
      iop.log("load module %u: %s", id, path.c_str());
      out32(c, 0, id);
      out32(c, 4, 0);
      break;
    }
    case 6: {  // load a module from a buffer already sent to the IOP
      const u32 ptr = arg32(c, 0);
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
      out32(c, 0, 0x30303033);  // "3000"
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
      out32(c, 0, 0x30303033);  // "3000"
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
      out32(c, 0, 0x30303033);  // "3000"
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
    std::memcpy(iop.ee().ptr(ptr, n), buf.data() + skip, n);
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

void cd_ncmd(Iop& iop, RpcCall& c) {
  switch (c.fno) {
    case 1:    // read
    case 3: {  // dvd read
      const u32 lbn = arg32(c, 0), n = arg32(c, 4), buf = arg32(c, 8), intr = arg32(c, 16), pos = arg32(c, 20);
      if (iop.disc() && n && buf) {
        std::vector<u8> data(static_cast<std::size_t>(n) * 2048);
        iop.disc()->read(lbn, n, data.data());
        std::memcpy(iop.ee().ptr(buf, static_cast<std::size_t>(data.size())), data.data(), data.size());
      }
      if (intr) {  // no unaligned head or tail to patch up: everything went straight to the buffer
        iop.ee().wr<u32>(intr, 0);
        iop.ee().wr<u32>(intr + 4, 0);
      }
      if (pos) iop.ee().wr<u32>(pos, n);
      c.delay_ns = 300000 + static_cast<u64>(n) * 150000;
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

// ---- mcserv (0x80000400): no memory card inserted ----------------------------------------------------------------------------

void mcserv(Iop&, RpcCall& c) {
  if (c.fno == 254) {  // initialisation: result, server version, mcman version
    out32(c, 0, 0);
    out32(c, 4, 0x300);  // mcserv version
    out32(c, 8, 0x300);  // mcman version
  } else {
    out32(c, 0, static_cast<u32>(-1));
  }
}

}  // namespace

void install_default_services(Iop& iop) {
  iop.add_service(0x80000006, loadfile);
  iop.add_service(0x80000003, iopheap);
  iop.add_service(0x80000001, FileIo());
  iop.add_service(0x80000592, cd_init);
  iop.add_service(0x80000593, cd_scmd);
  iop.add_service(0x80000595, cd_ncmd);
  iop.add_service(0x80000597, cd_search);
  iop.add_service(0x8000059a, cd_diskready);
  iop.add_service(0x8000059c, cd_diskready);
  iop.add_service(0x80000400, mcserv);
  iop.add_service(0x80000900, mtapman);
  install_pad_services(iop);
}

}  // namespace ps2rt
