// SPDX-License-Identifier: GPL-3.0-or-later
// IoFileMgrForUser: files of the UMD (the player's disc image, as disc0: / umd0:) and of the memory stick (ms0:, a host directory). Asynchronous
// operations complete at once; their result waits in the file object until sceIoWaitAsync / sceIoPollAsync collects it.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>

#include "ps2rt/disc.hpp"
#include "psprt/machine.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

Machine& M(Cpu& c) { return c.m; }
namespace fs = std::filesystem;

enum : u32 { kRdOnly = 1, kWrOnly = 2, kAppend = 0x100, kCreat = 0x200, kTrunc = 0x400 };

// "disc0:/PSP_GAME/x" -> disc path; "ms0:/x" -> host path under ms_root. Returns false for an unknown device.
bool resolve(Machine& m, const std::string& path, bool& on_disc, std::string& out) {
  const auto colon = path.find(':');
  std::string dev = colon == std::string::npos ? "" : path.substr(0, colon);
  std::string rest = colon == std::string::npos ? path : path.substr(colon + 1);
  std::transform(dev.begin(), dev.end(), dev.begin(), [](unsigned char ch) { return std::tolower(ch); });
  if (dev == "disc0" || dev == "umd0" || dev == "umd1" || dev == "disc" || dev == "umd") {
    on_disc = true;
    out = rest;
    return true;
  }
  if (dev == "ms0" || dev == "fatms0" || dev == "ms") {
    on_disc = false;
    out = m.opt.ms_root + "/" + rest;
    return !m.opt.ms_root.empty();
  }
  return false;
}

// The lowest free descriptor from 3 up, as the games expect: ToP keeps a 32-entry table indexed by the descriptor and rejects 32 and above.
u32 new_fd(Machine& m) {
  u32 fd = 3;
  while (m.files.count(fd)) ++fd;
  return fd;
}

// A file of the disc by name, or by logical block as "sce_lbn0xLBA_size0xSIZE" (the games read big archives that way).
bool disc_entry(Machine& m, const std::string& p, ps2rt::Disc::Entry& e) {
  std::size_t at = p.find("sce_lbn");
  if (at != std::string::npos) {
    char* end = nullptr;
    e.lsn = static_cast<u32>(std::strtoul(p.c_str() + at + 7, &end, 16));
    const char* sz = std::strstr(end, "size");
    e.size = sz ? static_cast<u32>(std::strtoul(sz + 4, nullptr, 16)) : 0;
    e.directory = false;
    return true;
  }
  if (!m.disc) return false;
  for (const auto& [from, to] : m.opt.aliases)
    if (p.size() >= from.size() && std::equal(from.rbegin(), from.rend(), p.rbegin(), [](char a, char b) { return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b)); }))
      return m.disc->find(to, e) || m.disc->find("/" + to, e);
  return m.disc->find(p, e);
}

s32 do_open(Machine& m, const std::string& path, u32 flags) {
  bool on_disc = false;
  std::string p;
  if (!resolve(m, path, on_disc, p)) return kErrIoNoEnt;
  File f;
  f.path = path;
  if (on_disc) {
    ps2rt::Disc::Entry e;
    if (!disc_entry(m, p, e)) return kErrIoNoEnt;
    f.disc = true;
    f.lsn = e.lsn;
    f.size = e.size;
    f.dir = e.directory;
    if (flags & (kWrOnly | kCreat | kTrunc)) return kErrIoNoEnt;
  } else {
    const bool write = (flags & kWrOnly) != 0;
    if (write && (flags & kCreat)) {
      std::error_code ec;
      fs::create_directories(fs::path(p).parent_path(), ec);
    }
    const char* mode = (flags & kTrunc) ? "wb" : (flags & kAppend) ? "ab" : write ? ((flags & kCreat) && !fs::exists(p) ? "wb" : "r+b") : "rb";
    f.host = std::fopen(p.c_str(), mode);
    if (!f.host) return kErrIoNoEnt;
    std::fseek(f.host, 0, SEEK_END);
    f.size = static_cast<u32>(std::ftell(f.host));
    std::fseek(f.host, 0, SEEK_SET);
    f.write = write;
  }
  const u32 fd = new_fd(m);
  m.files[fd] = std::move(f);
  return static_cast<s32>(fd);
}

s64 do_read(Machine& m, File& f, u32 addr, u32 size) {
  if (f.pos >= f.size) return 0;
  size = static_cast<u32>(std::min<u64>(size, f.size - f.pos));
  u8* dst = m.host_ptr(addr, size);
  if (!dst) return kErrIllegalAddr;
  if (f.disc) {
    const u64 first = f.pos / 2048, last = (f.pos + size + 2047) / 2048;
    std::vector<u8> buf((last - first) * 2048);
    m.disc->read(static_cast<u32>(f.lsn + first), static_cast<u32>(last - first), buf.data());
    std::memcpy(dst, buf.data() + (f.pos - first * 2048), size);
  } else {
    std::fseek(f.host, static_cast<long>(f.pos), SEEK_SET);
    size = static_cast<u32>(std::fread(dst, 1, size, f.host));
  }
  f.pos += size;
  return size;
}

s64 do_seek(File& f, s64 off, u32 whence) {
  s64 base = whence == 0 ? 0 : whence == 1 ? static_cast<s64>(f.pos) : static_cast<s64>(f.size);
  const s64 np = base + off;
  if (np < 0) return kErrIoInval;
  f.pos = static_cast<u64>(np);
  return np;
}

File* file_of(Machine& m, u32 fd) {
  const auto it = m.files.find(fd);
  return it == m.files.end() ? nullptr : &it->second;
}

void sceIoOpen(Cpu& c) {
  Machine& m = M(c);
  const std::string path = m.cstr(ARG(0), 256);
  const s32 r = do_open(m, path, ARG(1));
  if (r < 0 && std::getenv("PSPRT_TRACE_IO")) std::fprintf(stderr, "[io] open %s failed\n", path.c_str());
  if (std::getenv("PSPRT_TRACE_IO") && r >= 0) std::fprintf(stderr, "[io] open %s -> %d\n", path.c_str(), r);
  RETV(r);
}
void sceIoOpenAsync(Cpu& c) {
  Machine& m = M(c);
  const std::string path = m.cstr(ARG(0), 256);
  const s32 r = do_open(m, path, ARG(1));
  if (std::getenv("PSPRT_TRACE_IO")) std::fprintf(stderr, "[io] open-async %s -> %d\n", path.c_str(), r);
  if (r < 0) {
    // the failure is delivered by sceIoWaitAsync on a descriptor that does not exist; give it a placeholder
    const u32 fd = new_fd(m);
    File f;
    f.async_pending = true;
    f.async_result = r;
    m.files[fd] = f;
    RETV(fd);
    return;
  }
  m.files[static_cast<u32>(r)].async_pending = true;
  m.files[static_cast<u32>(r)].async_result = r;  // the result of the asynchronous open is the descriptor, the same number
  RETV(r);
}
void sceIoClose(Cpu& c) {
  Machine& m = M(c);
  File* f = file_of(m, ARG(0));
  if (!f) { RETV(kErrIoBadFd); return; }
  if (f->host) std::fclose(f->host);
  m.files.erase(ARG(0));
  RETV(0);
}
void sceIoCloseAsync(Cpu& c) {
  Machine& m = M(c);
  File* f = file_of(m, ARG(0));
  if (!f) { RETV(kErrIoBadFd); return; }
  if (f->host) std::fclose(f->host);
  f->host = nullptr;
  f->async_pending = true;
  f->async_result = 0;
  f->path = "<closed>";
  RETV(0);
}
void sceIoRead(Cpu& c) {
  Machine& m = M(c);
  File* f = file_of(m, ARG(0));
  if (!f) { RETV(kErrIoBadFd); return; }
  const s64 r = do_read(m, *f, ARG(1), ARG(2));
  *c.clock += static_cast<u64>(std::max<s64>(r, 0)) / 8;
  RETV(r);
}
void sceIoReadAsync(Cpu& c) {
  Machine& m = M(c);
  File* f = file_of(m, ARG(0));
  if (!f) { RETV(kErrIoBadFd); return; }
  f->async_result = do_read(m, *f, ARG(1), ARG(2));
  f->async_pending = true;
  RETV(0);
}
void sceIoWrite(Cpu& c) {
  Machine& m = M(c);
  const u32 fd = ARG(0), size = ARG(2);
  const u8* src = m.host_ptr(ARG(1), size);
  if (!src) { RETV(kErrIllegalAddr); return; }
  if (fd == 1 || fd == 2) {
    std::fwrite(src, 1, size, stderr);
    RETV(size);
    return;
  }
  File* f = file_of(m, fd);
  if (!f || !f->host) { RETV(kErrIoBadFd); return; }
  std::fseek(f->host, static_cast<long>(f->pos), SEEK_SET);
  const size_t n = std::fwrite(src, 1, size, f->host);
  f->pos += n;
  f->size = std::max<u32>(f->size, static_cast<u32>(f->pos));
  RETV(static_cast<u32>(n));
}
void lseek_common(Cpu& c, bool async, bool wide) {
  Machine& m = M(c);
  File* f = file_of(m, ARG(0));
  if (!f) { RETV(kErrIoBadFd); return; }
  s64 off;
  u32 whence;
  if (wide) {
    off = static_cast<s64>((static_cast<u64>(ARG(3)) << 32) | ARG(2));
    whence = ARG(4);
  } else {
    off = static_cast<s32>(ARG(1));
    whence = ARG(2);
  }
  const s64 r = do_seek(*f, off, whence);
  if (async) {
    f->async_pending = true;
    f->async_result = r;
    RETV(0);
    return;
  }
  if (wide) {
    c.r[2] = static_cast<u32>(r);
    c.r[3] = static_cast<u32>(static_cast<u64>(r) >> 32);
  } else {
    RETV(r);
  }
}
void sceIoLseek(Cpu& c) { lseek_common(c, false, true); }
void sceIoLseek32(Cpu& c) { lseek_common(c, false, false); }
void sceIoLseekAsync(Cpu& c) { lseek_common(c, true, true); }
void sceIoLseek32Async(Cpu& c) { lseek_common(c, true, false); }
void collect(Cpu& c, bool poll) {
  Machine& m = M(c);
  File* f = file_of(m, ARG(0));
  if (!f) { RETV(kErrIoBadFd); return; }
  if (!f->async_pending) { RETV(0x80020327u); return; }  // SCE_KERNEL_ERROR_NOASYNC: nothing to collect (a poll answers 1 only while an operation runs)
  if (ARG(1)) {
    m.wr32g(ARG(1), static_cast<u32>(f->async_result));
    m.wr32g(ARG(1) + 4, static_cast<u32>(static_cast<u64>(f->async_result) >> 32));
  }
  f->async_pending = false;
  if (f->path == "<closed>") m.files.erase(ARG(0));
  RETV(0);
}
void sceIoWaitAsync(Cpu& c) { collect(c, false); }
void sceIoPollAsync(Cpu& c) { collect(c, true); }
void sceIoDevctl(Cpu& c) {
  Machine& m = M(c);
  const std::string dev = m.cstr(ARG(0), 32);
  const u32 cmd = ARG(1);
  std::fprintf(stderr, "psprt: sceIoDevctl(%s, 0x%08x) answered with 0\n", dev.c_str(), cmd);
  if (ARG(4) && ARG(5)) {
    if (u8* p = m.host_ptr(ARG(4), ARG(5))) std::memset(p, 0, ARG(5));
  }
  RETV(0);
}
void sceIoIoctlAsync(Cpu& c) {
  Machine& m = M(c);
  File* f = file_of(m, ARG(0));
  if (!f) { RETV(kErrIoBadFd); return; }
  std::fprintf(stderr, "psprt: sceIoIoctlAsync(fd %u, 0x%08x) answered with 0\n", ARG(0), ARG(1));
  f->async_pending = true;
  f->async_result = 0;
  RETV(0);
}
void sceIoRename(Cpu& c) {
  Machine& m = M(c);
  bool d1 = false, d2 = false;
  std::string a, b;
  if (!resolve(m, m.cstr(ARG(0), 256), d1, a) || !resolve(m, m.cstr(ARG(1), 256), d2, b) || d1 || d2) { RETV(kErrIoNoEnt); return; }
  std::error_code ec;
  fs::rename(a, b, ec);
  RETV(ec ? kErrIoNoEnt : 0);
}

// sceIoGetstat: an 88-byte SceIoStat {mode, attr, size(8), ctime, atime, mtime (16 each), st_private[6]}. On the UMD st_private[0] is the first sector of
// the file: the games read their archives by logical block. (The game packs these structs back to back: never write more than 88 bytes.)
void sceIoGetstat(Cpu& c) {
  Machine& m = M(c);
  const std::string path = m.cstr(ARG(0), 256);
  bool on_disc = false;
  std::string p;
  if (!resolve(m, path, on_disc, p)) { RETV(kErrIoNoEnt); return; }
  u64 size = 0;
  u32 lba = 0;
  bool dir = false;
  if (on_disc) {
    ps2rt::Disc::Entry e;
    if (!disc_entry(m, p, e)) { RETV(kErrIoNoEnt); return; }
    size = e.size;
    lba = e.lsn;
    dir = e.directory;
  } else {
    std::error_code ec;
    if (!fs::exists(p, ec)) { RETV(kErrIoNoEnt); return; }
    dir = fs::is_directory(p, ec);
    if (!dir) size = fs::file_size(p, ec);
  }
  if (std::getenv("PSPRT_TRACE_IO")) std::fprintf(stderr, "[io] getstat %s -> size %llu lba %u\n", path.c_str(), static_cast<unsigned long long>(size), lba);
  u8* out = m.host_ptr(ARG(1), 88);
  if (!out) { RETV(kErrIllegalAddr); return; }
  std::memset(out, 0, 88);
  const u32 mode = (dir ? 0x1000u : 0x2000u) | 0x1ff, attr = dir ? 0x10u : 0x20u;
  std::memcpy(out, &mode, 4);
  std::memcpy(out + 4, &attr, 4);
  std::memcpy(out + 8, &size, 8);
  std::memcpy(out + 64, &lba, 4);
  RETV(0);
}

const HleEntry kTable[] = {
    {"IoFileMgrForUser", "sceIoGetstat", sceIoGetstat},
    {"IoFileMgrForUser", "sceIoOpen", sceIoOpen},
    {"IoFileMgrForUser", "sceIoOpenAsync", sceIoOpenAsync},
    {"IoFileMgrForUser", "sceIoClose", sceIoClose},
    {"IoFileMgrForUser", "sceIoCloseAsync", sceIoCloseAsync},
    {"IoFileMgrForUser", "sceIoRead", sceIoRead},
    {"IoFileMgrForUser", "sceIoReadAsync", sceIoReadAsync},
    {"IoFileMgrForUser", "sceIoWrite", sceIoWrite},
    {"IoFileMgrForUser", "sceIoLseek", sceIoLseek},
    {"IoFileMgrForUser", "sceIoLseek32", sceIoLseek32},
    {"IoFileMgrForUser", "sceIoLseekAsync", sceIoLseekAsync},
    {"IoFileMgrForUser", "sceIoLseek32Async", sceIoLseek32Async},
    {"IoFileMgrForUser", "sceIoWaitAsync", sceIoWaitAsync},
    {"IoFileMgrForUser", "sceIoWaitAsyncCB", sceIoWaitAsync},
    {"IoFileMgrForUser", "sceIoPollAsync", sceIoPollAsync},
    {"IoFileMgrForUser", "sceIoDevctl", sceIoDevctl},
    {"IoFileMgrForUser", "sceIoIoctlAsync", sceIoIoctlAsync},
    {"IoFileMgrForUser", "sceIoRename", sceIoRename},
};

}  // namespace

void hle_init_io() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }

}  // namespace psprt
