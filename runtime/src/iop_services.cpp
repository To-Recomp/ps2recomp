// SPDX-License-Identifier: GPL-3.0-or-later
// The RPC servers of the standard IOP modules, as the Sony and ps2sdk EE libraries talk to them.
#include <algorithm>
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

// ---- loadfile (0x80000006) ----------------------------------------------------------------------------------------------

void loadfile(Iop& iop, RpcCall& c) {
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
      const u32 id = iop.add_module("<buffer>");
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
    case 9: {  // search a module by name
      const std::string name = cstr(c, 0, 252);
      const auto& m = iop.modules();
      u32 found = static_cast<u32>(-1);
      for (u32 i = 0; i < m.size(); ++i) {
        if (m[i].find(name) != std::string::npos) found = i + 1;
      }
      out32(c, 0, found);
      break;
    }
    case 2:    // write a value in IOP memory
    case 3:    // read one
    case 10:   // search a module by address
    case 255:  // initialisation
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
    switch (c.fno) {
      case 0: {  // open
        const std::string name = cstr(c, 4, 1020);
        Disc::Entry e;
        if (iop.disc() && iop.disc()->find(name, e) && !e.directory) {
          const int fd = next_++;
          files_[fd] = {e, 0};
          out32(c, 0, static_cast<u32>(fd));
        } else {
          iop.log("open failed: %s", name.c_str());
          out32(c, 0, static_cast<u32>(-2));
        }
        break;
      }
      case 1: {  // close
        out32(c, 0, files_.erase(static_cast<int>(arg32(c, 0))) ? 0 : static_cast<u32>(-9));
        break;
      }
      case 2: {  // read(fd, ptr, size, read_data)
        auto it = files_.find(static_cast<int>(arg32(c, 0)));
        if (it == files_.end()) {
          out32(c, 0, static_cast<u32>(-9));
          break;
        }
        OpenFile& f = it->second;
        const u32 ptr = arg32(c, 4), size = arg32(c, 8), rd = arg32(c, 12);
        const u32 n = f.pos >= f.entry.size ? 0 : std::min(size, f.entry.size - f.pos);
        if (n) read_into(iop, f, ptr, n);
        f.pos += n;
        if (rd) {  // no unaligned head or tail: the whole range went straight to memory
          iop.ee().wr<u32>(rd, 0);
          iop.ee().wr<u32>(rd + 4, 0);
        }
        out32(c, 0, n);
        c.delay_ns = 100000 + static_cast<u64>(n) * 20;
        break;
      }
      case 4: {  // lseek(fd, offset, whence)
        auto it = files_.find(static_cast<int>(arg32(c, 0)));
        if (it == files_.end()) {
          out32(c, 0, static_cast<u32>(-9));
          break;
        }
        const s64 off = static_cast<s32>(arg32(c, 4));
        const u32 whence = arg32(c, 8);
        s64 pos = whence == 0 ? off : whence == 1 ? static_cast<s64>(it->second.pos) + off : static_cast<s64>(it->second.entry.size) + off;
        pos = std::max<s64>(0, pos);
        it->second.pos = static_cast<u32>(pos);
        out32(c, 0, it->second.pos);
        break;
      }
      default:
        out32(c, 0, 0);
        break;
    }
  }

private:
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
  const std::string name = cstr(c, 32, 256);
  const u32 dest = arg32(c, 288);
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

// ---- mcserv (0x80000400): no memory card inserted ----------------------------------------------------------------------------

void mcserv(Iop&, RpcCall& c) {
  if (c.fno == 254) {  // initialisation: result, server version, mcman version
    out32(c, 0, 0);
    out32(c, 4, 0x203);
    out32(c, 8, 0x203);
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
  install_pad_services(iop);
}

}  // namespace ps2rt
