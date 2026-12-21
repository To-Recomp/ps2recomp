// SPDX-License-Identifier: GPL-3.0-or-later
// HLE of IoFileMgrForUser and sceUmdUser: files of the game's disc (disc0:/ and umd0:/, also by logical block with
// "disc0:/sce_lbn0xLBA_size0xSIZE") and of the memory stick (ms0:/, a host directory).
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>

#include "kernel_internal.hpp"
#include "psprt/dispatch.hpp"
#include "psprt/ops.hpp"
#include "ps2rt/disc.hpp"

namespace psprt {

namespace {

struct File {
  bool disc = false;
  u32 lsn = 0, size = 0;  // disc files: first sector and size
  std::FILE* host = nullptr;
  u64 pos = 0;
  s64 async_result = 0;
  bool dir = false;
  std::vector<std::string> entries;
  size_t next_entry = 0;
};

std::map<int, File> g_files;
int g_next_fd = 3;

constexpr u32 kErrNoEnt = 0x80010002, kErrBadFd = 0x80010009, kErrIo = 0x80010005;

// Splits "disc0:/PATH" into the device and the rest.
bool split_path(const std::string& p, std::string& dev, std::string& rest) {
  const auto colon = p.find(':');
  if (colon == std::string::npos) return false;
  dev = p.substr(0, colon);
  rest = p.substr(colon + 1);
  while (!rest.empty() && (rest[0] == '/' || rest[0] == '\\')) rest.erase(0, 1);
  return true;
}

bool is_disc(const std::string& dev) { return dev == "disc0" || dev == "umd0" || dev == "disc" || dev == "umd"; }

bool find_disc_file(Machine& m, const std::string& rest, u32& lsn, u32& size) {
  if (rest.rfind("sce_lbn", 0) == 0) {
    char* end = nullptr;
    lsn = static_cast<u32>(std::strtoul(rest.c_str() + 7, &end, 16));
    const char* sz = std::strstr(end, "size");
    size = sz ? static_cast<u32>(std::strtoul(sz + 4, nullptr, 16)) : 0;
    return true;
  }
  ps2rt::Disc::Entry e;
  if (!m.disc || !m.disc->find(rest, e)) return false;
  lsn = e.lsn;
  size = e.size;
  return true;
}

std::string host_path(Machine& m, const std::string& rest) {
  std::string p = m.ms_dir;
  if (!p.empty() && p.back() != '/') p += '/';
  return p + rest;
}

int open_file(Cpu& c, const std::string& path, u32 flags) {
  std::string dev, rest;
  if (!split_path(path, dev, rest)) return -1;
  File f;
  Machine& m = *c.m;
  if (is_disc(dev)) {
    f.disc = true;
    if (!find_disc_file(m, rest, f.lsn, f.size)) return -1;
  } else if (dev == "ms0" || dev == "fatms") {
    if (m.ms_dir.empty()) return -1;
    const std::string hp = host_path(m, rest);
    // PSP_O_RDONLY 1, WRONLY 2, RDWR 3, APPEND 0x100, CREAT 0x200, TRUNC 0x400
    const bool write = flags & 2;
    if (write) std::filesystem::create_directories(std::filesystem::path(hp).parent_path());
    f.host = std::fopen(hp.c_str(), (flags & 0x400) ? "w+b" : write ? ((flags & 0x200) && !std::filesystem::exists(hp) ? "w+b" : "r+b") : "rb");
    if (!f.host) return -1;
  } else {
    return -1;
  }
  const int fd = g_next_fd++;
  g_files[fd] = std::move(f);
  return fd;
}

u32 read_file(Cpu& c, File& f, u32 buf, u32 len) {
  u8* dst = guest_ptr(c, buf, len);
  if (!dst && len) return kErrIo;
  if (f.disc) {
    if (f.pos >= f.size) return 0;
    if (f.size && len > f.size - f.pos) len = static_cast<u32>(f.size - f.pos);
    u32 done = 0;
    std::vector<u8> sector(2048);
    while (done < len) {
      const u64 at = f.pos + done;
      const u32 lsn = f.lsn + static_cast<u32>(at / 2048), off = static_cast<u32>(at % 2048);
      if (off == 0 && len - done >= 2048) {
        const u32 n = (len - done) / 2048;
        c.m->disc->read(lsn, n, dst + done);
        done += n * 2048;
      } else {
        c.m->disc->read(lsn, 1, sector.data());
        const u32 n = std::min<u32>(2048 - off, len - done);
        std::memcpy(dst + done, sector.data() + off, n);
        done += n;
      }
    }
    f.pos += len;
    return len;
  }
  std::fseek(f.host, static_cast<long>(f.pos), SEEK_SET);
  const size_t n = std::fread(dst, 1, len, f.host);
  f.pos += n;
  return static_cast<u32>(n);
}

u32 write_file(Cpu& c, File& f, u32 buf, u32 len) {
  if (f.disc || !f.host) return kErrIo;
  const u8* src = guest_ptr(c, buf, len);
  if (!src && len) return kErrIo;
  std::fseek(f.host, static_cast<long>(f.pos), SEEK_SET);
  const size_t n = std::fwrite(src, 1, len, f.host);
  std::fflush(f.host);
  f.pos += n;
  return static_cast<u32>(n);
}

u64 file_size(File& f) {
  if (f.disc) return f.size;
  std::fseek(f.host, 0, SEEK_END);
  return static_cast<u64>(std::ftell(f.host));
}

void IoOpen(Cpu& c) {
  const int fd = open_file(c, guest_string(c, arg(c, 0), 512), arg(c, 1));
  if (fd < 0 && std::getenv("PSPRT_TRACE_IO")) {
    std::fprintf(stderr, "[io] open '%s' failed; memory around the path:", guest_string(c, arg(c, 0), 512).c_str());
    for (u32 k = 0; k < 96; k += 4) std::fprintf(stderr, "%s%08x", k % 32 ? " " : "\n  ", rd32(c, arg(c, 0) - 20 + k));
    std::fputc('\n', stderr);
  }
  if (std::getenv("PSPRT_TRACE_IO") && fd >= 0) std::fprintf(stderr, "[io] open %s -> %d\n", guest_string(c, arg(c, 0), 512).c_str(), fd);
  ret(c, fd < 0 ? kErrNoEnt : static_cast<u32>(fd));
}
void IoOpenAsync(Cpu& c) {
  IoOpen(c);
  const s32 r = static_cast<s32>(c.r[2]);
  if (r >= 0) g_files[r].async_result = r;
}
void IoClose(Cpu& c) {
  const auto it = g_files.find(static_cast<int>(arg(c, 0)));
  if (it == g_files.end()) return ret(c, kErrBadFd);
  if (it->second.host) std::fclose(it->second.host);
  g_files.erase(it);
  ret(c, 0);
}
void IoCloseAsync(Cpu& c) {
  const int fd = static_cast<int>(arg(c, 0));
  IoClose(c);
  // The result of the close is polled on a descriptor that no longer exists: remember it.
  File f;
  f.async_result = 0;
  g_files[fd] = f;
}
void IoRead(Cpu& c) {
  const auto it = g_files.find(static_cast<int>(arg(c, 0)));
  if (it == g_files.end()) return ret(c, kErrBadFd);
  ret(c, read_file(c, it->second, arg(c, 1), arg(c, 2)));
}
void IoReadAsync(Cpu& c) {
  const auto it = g_files.find(static_cast<int>(arg(c, 0)));
  if (it == g_files.end()) return ret(c, kErrBadFd);
  it->second.async_result = read_file(c, it->second, arg(c, 1), arg(c, 2));
  ret(c, 0);
}
void IoWrite(Cpu& c) {
  const int fd = static_cast<int>(arg(c, 0));
  if (fd == 1 || fd == 2) {  // stdout/stderr
    const u32 len = arg(c, 2);
    if (const u8* p = guest_ptr(c, arg(c, 1), len)) std::fwrite(p, 1, len, stderr);
    return ret(c, len);
  }
  const auto it = g_files.find(fd);
  if (it == g_files.end()) return ret(c, kErrBadFd);
  ret(c, write_file(c, it->second, arg(c, 1), arg(c, 2)));
}
void IoLseek(Cpu& c) {
  const auto it = g_files.find(static_cast<int>(arg(c, 0)));
  if (it == g_files.end()) return ret(c, kErrBadFd);
  File& f = it->second;
  const s64 off = static_cast<s64>((static_cast<u64>(arg(c, 3)) << 32) | arg(c, 2));
  const u32 whence = arg(c, 4);
  s64 base = whence == 0 ? 0 : whence == 1 ? static_cast<s64>(f.pos) : static_cast<s64>(file_size(f));
  f.pos = static_cast<u64>(std::max<s64>(0, base + off));
  c.r[2] = static_cast<u32>(f.pos);
  c.r[3] = static_cast<u32>(f.pos >> 32);
}
void IoLseekAsync(Cpu& c) {
  const int fd = static_cast<int>(arg(c, 0));
  IoLseek(c);
  const auto it = g_files.find(fd);
  if (it != g_files.end()) it->second.async_result = static_cast<s64>(it->second.pos);
  c.r[2] = 0;
  c.r[3] = 0;
}
void IoPollAsync(Cpu& c) {
  const auto it = g_files.find(static_cast<int>(arg(c, 0)));
  if (it == g_files.end()) return ret(c, kErrBadFd);
  const u64 r = static_cast<u64>(it->second.async_result);
  if (arg(c, 1)) {
    wr32(c, arg(c, 1), static_cast<u32>(r));
    wr32(c, arg(c, 1) + 4, static_cast<u32>(r >> 32));
  }
  ret(c, 0);
}
void IoGetstat(Cpu& c) {
  const std::string path = guest_string(c, arg(c, 0), 512);
  if (std::getenv("PSPRT_TRACE_IO")) std::fprintf(stderr, "[io] getstat '%s'\n", path.c_str());
  std::string dev, rest;
  if (!split_path(path, dev, rest)) return ret(c, kErrNoEnt);
  u64 size = 0;
  u32 first_lba = 0;
  bool dir = false;
  if (is_disc(dev)) {
    u32 lsn, sz;
    ps2rt::Disc::Entry e;
    if (rest.rfind("sce_lbn", 0) == 0) {
      if (!find_disc_file(*c.m, rest, lsn, sz)) return ret(c, kErrNoEnt);
      size = sz;
      first_lba = lsn;
    } else if (c.m->disc && c.m->disc->find(rest, e)) {
      size = e.size;
      first_lba = e.lsn;
      dir = e.directory;
    } else {
      return ret(c, kErrNoEnt);
    }
  } else if (dev == "ms0" && !c.m->ms_dir.empty()) {
    const std::string hp = host_path(*c.m, rest);
    std::error_code ec;
    if (!std::filesystem::exists(hp, ec)) return ret(c, kErrNoEnt);
    dir = std::filesystem::is_directory(hp, ec);
    if (!dir) size = std::filesystem::file_size(hp, ec);
  } else {
    return ret(c, kErrNoEnt);
  }
  const u32 out = arg(c, 1);
  if (u8* p = guest_ptr(c, out, 88)) {  // sizeof(SceIoStat) is 88: the game packs these structs back to back
    std::memset(p, 0, 88);
    const u32 mode = dir ? 0x1000 | 0x1ff : 0x2000 | 0x1ff, attr = dir ? 0x10 : 0x20;
    std::memcpy(p, &mode, 4);
    std::memcpy(p + 4, &attr, 4);
    std::memcpy(p + 8, &size, 8);
    std::memcpy(p + 64, &first_lba, 4);  // st_private[0]: the first sector of a file on the UMD (the game reads by logical block)
  }
  ret(c, 0);
}
void IoDevctl(Cpu& c) {
  const u32 cmd = arg(c, 1), out = arg(c, 4);
  if (cmd == 0x01f20001 && out) wr32(c, out, 0x10);                 // UMD: disc type (game)
  else if (cmd == 0x01f20002 && out) wr32(c, out, 0);                // current LBA
  else if (cmd == 0x01f100a3 || cmd == 0x01f100a4) {}                // seek
  ret(c, 0);
}
void IoRename(Cpu& c) { ret(c, kErrNoEnt); }

// ---- sceUmdUser -----------------------------------------------------------------------------------------------------------------------
void UmdCheckMedium(Cpu& c) { ret(c, 1); }
void UmdGetDriveStat(Cpu& c) { ret(c, 0x32); }  // present, ready
void Zero(Cpu& c) { ret(c, 0); }

}  // namespace

void register_hle_io() {
  register_hle("sceIoOpen", IoOpen);
  register_hle("sceIoOpenAsync", IoOpenAsync);
  register_hle("sceIoClose", IoClose);
  register_hle("sceIoCloseAsync", IoCloseAsync);
  register_hle("sceIoRead", IoRead);
  register_hle("sceIoReadAsync", IoReadAsync);
  register_hle("sceIoWrite", IoWrite);
  register_hle("sceIoLseek", IoLseek);
  register_hle("sceIoLseekAsync", IoLseekAsync);
  register_hle("sceIoPollAsync", IoPollAsync);
  register_hle("sceIoGetstat", IoGetstat);
  register_hle("sceIoDevctl", IoDevctl);
  register_hle("sceIoRename", IoRename);
  register_hle("sceUmdCheckMedium", UmdCheckMedium);
  register_hle("sceUmdActivate", Zero);
  register_hle("sceUmdDeactivate", Zero);
  register_hle("sceUmdWaitDriveStatCB", Zero);
  register_hle("sceUmdGetDriveStat", UmdGetDriveStat);
}

}  // namespace psprt
