// SPDX-License-Identifier: GPL-3.0-or-later
// HLE of the kernel libraries called directly, the way a generated import stub does: semaphores, event flags, the allocator, files of the memory
// stick (a scratch host directory), asynchronous I/O results, NID binding.
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <filesystem>

#include "ps2recomp/psp_module.hpp"
#include "test_util.hpp"

using namespace psprt;
namespace fs = std::filesystem;

static void test_semaphores() {
  Env e;
  e.put_string(0x08900000, "sema");
  const u32 id = e.hle("ThreadManForUser", "sceKernelCreateSema", {0x08900000, 0, 2, 5, 0});
  CHECK(id != 0 && !(id & 0x80000000u));
  CHECK(e.hle("ThreadManForUser", "sceKernelWaitSema", {id, 2, 0}) == 0);   // count 2 satisfies a wait for 2
  CHECK(e.m.semas[id].count == 0);
  CHECK(e.hle("ThreadManForUser", "sceKernelSignalSema", {id, 3}) == 0 && e.m.semas[id].count == 3);
  CHECK(e.hle("ThreadManForUser", "sceKernelSignalSema", {id, 3}) == static_cast<u32>(kErrSemaOvf));  // 6 > max 5
  CHECK(e.hle("ThreadManForUser", "sceKernelWaitSema", {id, 9, 0}) == static_cast<u32>(kErrInvalidArg));  // more than the maximum
  CHECK(e.hle("ThreadManForUser", "sceKernelReferSemaStatus", {id, 0x08900100}) == 0);
  u32 st[14];
  std::memcpy(st, e.m.host_ptr(0x08900100, 56), 56);
  CHECK(st[0] == 56 && st[10] == 2 && st[11] == 3 && st[12] == 5 && st[13] == 0);  // initial 2, current 3, maximum 5, no waiters
  CHECK(e.hle("ThreadManForUser", "sceKernelDeleteSema", {id}) == 0);
  CHECK(e.hle("ThreadManForUser", "sceKernelSignalSema", {id, 1}) == static_cast<u32>(kErrUnknownSemid));
}

static void test_event_flags() {
  Env e;
  e.put_string(0x08900000, "flag");
  const u32 id = e.hle("ThreadManForUser", "sceKernelCreateEventFlag", {0x08900000, 0x200, 0x1});
  CHECK(e.hle("ThreadManForUser", "sceKernelPollEventFlag", {id, 0x3, 0x00, 0x08900100}) == static_cast<u32>(kErrEvfCond));  // AND of bits 0 and 1: only bit 0 set
  CHECK(e.hle("ThreadManForUser", "sceKernelSetEventFlag", {id, 0x2}) == 0);
  CHECK(e.hle("ThreadManForUser", "sceKernelPollEventFlag", {id, 0x3, 0x00, 0x08900100}) == 0);
  CHECK(e.m.rd32g(0x08900100) == 0x3);
  CHECK(e.hle("ThreadManForUser", "sceKernelPollEventFlag", {id, 0x4, 0x01, 0x08900100}) == static_cast<u32>(kErrEvfCond));  // OR with bit 2: not set
  // wait mode 0x10 clears the matched bits
  CHECK(e.hle("ThreadManForUser", "sceKernelPollEventFlag", {id, 0x1, 0x10, 0x08900100}) == 0);
  CHECK(e.m.evfs[id].pattern == 0x2);
  CHECK(e.hle("ThreadManForUser", "sceKernelClearEventFlag", {id, 0}) == 0 && e.m.evfs[id].pattern == 0);
}

static void test_allocator() {
  Env e;
  e.put_string(0x08900000, "block");
  const u32 low = e.hle("SysMemUserForUser", "sceKernelAllocPartitionMemory", {2, 0x08900000, 0, 0x1000});
  const u32 low_addr = e.hle("SysMemUserForUser", "sceKernelGetBlockHeadAddr", {low});
  CHECK(low_addr == 0x08a00000);
  const u32 high = e.hle("SysMemUserForUser", "sceKernelAllocPartitionMemory", {2, 0x08900000, 1, 0x2000});
  const u32 high_addr = e.hle("SysMemUserForUser", "sceKernelGetBlockHeadAddr", {high});
  CHECK(high_addr == 0x0a000000 - 0x2000);
  const u32 fixed = e.hle("SysMemUserForUser", "sceKernelAllocPartitionMemory", {2, 0x08900000, 2, 0x1000, 0x08b00000});
  CHECK(e.hle("SysMemUserForUser", "sceKernelGetBlockHeadAddr", {fixed}) == 0x08b00000);
  // a fixed block over an existing one fails
  CHECK(e.hle("SysMemUserForUser", "sceKernelAllocPartitionMemory", {2, 0x08900000, 2, 0x1000, 0x08b00000}) == static_cast<u32>(kErrNoMem));
  // freeing makes the space available again and neighbours merge
  e.hle("SysMemUserForUser", "sceKernelFreePartitionMemory", {low});
  const u32 again = e.hle("SysMemUserForUser", "sceKernelAllocPartitionMemory", {2, 0x08900000, 0, 0x1000});
  CHECK(e.hle("SysMemUserForUser", "sceKernelGetBlockHeadAddr", {again}) == low_addr);
  // too large
  CHECK(e.hle("SysMemUserForUser", "sceKernelAllocPartitionMemory", {2, 0x08900000, 0, 0x10000000}) == static_cast<u32>(kErrNoMem));
}

static void test_files() {
  const fs::path dir = fs::temp_directory_path() / "psprt-test-files";
  fs::remove_all(dir);
  fs::create_directories(dir);
  Options o;
  o.ms_root = dir.string();
  {
    Env e(o);
    e.put_string(0x08900000, "ms0:/PSP/SAVEDATA/TEST/data.bin");
    const u32 fd = e.hle("IoFileMgrForUser", "sceIoOpen", {0x08900000, 0x602 /* WRONLY | CREAT | TRUNC */, 0x1ff});
    CHECK(fd >= 3 && !(fd & 0x80000000u));
    const u8 payload[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    std::memcpy(e.m.host_ptr(0x08900100, 10), payload, 10);
    CHECK(e.hle("IoFileMgrForUser", "sceIoWrite", {fd, 0x08900100, 10}) == 10);
    CHECK(e.hle("IoFileMgrForUser", "sceIoClose", {fd}) == 0);
    const u32 rd = e.hle("IoFileMgrForUser", "sceIoOpen", {0x08900000, 1, 0x1ff});
    CHECK(rd == fd);  // the lowest free descriptor again
    CHECK(e.hle("IoFileMgrForUser", "sceIoLseek32", {rd, 0, 2}) == 10);  // SEEK_END
    CHECK(e.hle("IoFileMgrForUser", "sceIoLseek32", {rd, 4, 0}) == 4);
    CHECK(e.hle("IoFileMgrForUser", "sceIoRead", {rd, 0x08900200, 100}) == 6);  // short read at the end
    CHECK(*e.m.host_ptr(0x08900200, 1) == 5 && *e.m.host_ptr(0x08900205, 1) == 10);
    // 64 bit lseek: offset in a2/a3, whence in t0, result in v0/v1
    e.hle("IoFileMgrForUser", "sceIoLseek", {rd, 0, 0, 0, 2});  // 0 bytes from the end
    CHECK(e.c.r[2] == 10 && e.c.r[3] == 0);
    CHECK(e.hle("IoFileMgrForUser", "sceIoClose", {rd}) == 0);
    CHECK(e.hle("IoFileMgrForUser", "sceIoClose", {rd}) == static_cast<u32>(kErrIoBadFd));
    // asynchronous read: the result is collected once by poll or wait, then NOASYNC
    const u32 afd = e.hle("IoFileMgrForUser", "sceIoOpenAsync", {0x08900000, 1, 0x1ff});
    CHECK(e.hle("IoFileMgrForUser", "sceIoWaitAsync", {afd, 0x08900300}) == 0 && e.m.rd32g(0x08900300) == afd);
    CHECK(e.hle("IoFileMgrForUser", "sceIoReadAsync", {afd, 0x08900400, 4}) == 0);
    CHECK(e.hle("IoFileMgrForUser", "sceIoPollAsync", {afd, 0x08900300}) == 0 && e.m.rd32g(0x08900300) == 4);
    CHECK(e.hle("IoFileMgrForUser", "sceIoPollAsync", {afd, 0x08900300}) == 0x80020327u);
    e.hle("IoFileMgrForUser", "sceIoClose", {afd});
    // a file that does not exist, and a device that does not
    e.put_string(0x08900500, "ms0:/missing");
    CHECK(e.hle("IoFileMgrForUser", "sceIoOpen", {0x08900500, 1, 0}) == static_cast<u32>(kErrIoNoEnt));
    e.put_string(0x08900500, "disc0:/PSP_GAME/x");  // no disc in this machine
    CHECK(e.hle("IoFileMgrForUser", "sceIoOpen", {0x08900500, 1, 0}) == static_cast<u32>(kErrIoNoEnt));
  }
  CHECK(fs::file_size(dir / "PSP/SAVEDATA/TEST/data.bin") == 10);
  fs::remove_all(dir);
}

static void test_binding() {
  Env e;
  const std::vector<std::pair<const char*, const char*>> need = {
      {"ThreadManForUser", "sceKernelCreateThread"}, {"ThreadManForUser", "sceKernelWaitSema"}, {"sceGe_user", "sceGeListEnQueue"},
      {"sceDisplay", "sceDisplayWaitVblankStartCB"}, {"IoFileMgrForUser", "sceIoOpenAsync"}, {"sceCtrl", "sceCtrlReadBufferPositive"}};
  for (const auto& [lib, name] : need) {
    CHECK(hle_find(lib, name) != nullptr);
    // a function is found by the NID of its name too: what the generated import table carries when the NID database has no name for it
    const HleEntry* by_nid = hle_find_nid(lib, ps2recomp::psp_nid_of(name));
    CHECK(by_nid != nullptr && std::string(by_nid->name) == name);
  }
  CHECK(hle_find("ThreadManForUser", "sceKernelNoSuchThing") == nullptr);
}

static void test_mutexes() {
  Env e;
  Thread a, b;
  a.prio = b.prio = 32;
  e.m.cur = &a;
  e.put_string(0x08900000, "mutex");
  const u32 id = e.hle("ThreadManForUser", "sceKernelCreateMutex", {0x08900000, 0x200 /* recursive */, 0, 0});
  CHECK(id != 0 && !(id & 0x80000000u));
  CHECK(e.hle("ThreadManForUser", "sceKernelLockMutex", {id, 1, 0}) == 0);
  CHECK(e.hle("ThreadManForUser", "sceKernelLockMutex", {id, 1, 0}) == 0);  // recursive: the owner locks again
  e.m.cur = &b;
  CHECK(e.hle("ThreadManForUser", "sceKernelTryLockMutex", {id, 1}) != 0);   // owned by a
  CHECK(e.hle("ThreadManForUser", "sceKernelUnlockMutex", {id, 1}) != 0);    // b does not own it
  e.m.cur = &a;
  CHECK(e.hle("ThreadManForUser", "sceKernelUnlockMutex", {id, 1}) == 0);
  e.m.cur = &b;
  CHECK(e.hle("ThreadManForUser", "sceKernelTryLockMutex", {id, 1}) != 0);   // still held once by a
  e.m.cur = &a;
  CHECK(e.hle("ThreadManForUser", "sceKernelUnlockMutex", {id, 1}) == 0);
  e.m.cur = &b;
  CHECK(e.hle("ThreadManForUser", "sceKernelTryLockMutex", {id, 1}) == 0);   // free now
  CHECK(e.hle("ThreadManForUser", "sceKernelDeleteMutex", {id}) == 0);
  CHECK(e.hle("ThreadManForUser", "sceKernelLockMutex", {id, 1, 0}) != 0);   // deleted
  // light-weight mutex: keyed by its work area, locked at creation by a positive count
  e.m.cur = &a;
  CHECK(e.hle("ThreadManForUser", "sceKernelCreateLwMutex", {0x08900200, 0x08900000, 0, 1, 0}) == 0);
  e.m.cur = &b;
  CHECK(e.hle("ThreadManForUser", "sceKernelTryLockLwMutex", {0x08900200, 1}) != 0);
  e.m.cur = &a;
  CHECK(e.hle("ThreadManForUser", "sceKernelUnlockLwMutex", {0x08900200, 1}) == 0);
  e.m.cur = &b;
  CHECK(e.hle("ThreadManForUser", "sceKernelLockLwMutex", {0x08900200, 1, 0}) == 0);
}

static void test_vtimer_and_misc() {
  Env e;
  const u32 id = e.hle("ThreadManForUser", "sceKernelCreateVTimer", {0, 0});
  e.m.clock = e.m.us_to_clock(1000);
  e.hle("ThreadManForUser", "sceKernelGetVTimerTime", {id, 0x08900000});
  CHECK(e.m.rd32g(0x08900000) == 0);                          // not started: no time passes
  CHECK(e.hle("ThreadManForUser", "sceKernelStartVTimer", {id}) == 0);
  e.m.clock += e.m.us_to_clock(250);
  e.hle("ThreadManForUser", "sceKernelGetVTimerTime", {id, 0x08900000});
  CHECK(e.m.rd32g(0x08900000) == 250 && e.m.rd32g(0x08900004) == 0);
  CHECK(e.hle("ThreadManForUser", "sceKernelStopVTimer", {id}) == 1);
  e.m.clock += e.m.us_to_clock(500);
  e.hle("ThreadManForUser", "sceKernelGetVTimerTime", {id, 0x08900000});
  CHECK(e.m.rd32g(0x08900000) == 250);                        // stopped
  CHECK(e.hle("ThreadManForUser", "sceKernelGetSystemTimeWide", {}) == 1750);
  // kernel memcpy / memset return the destination
  e.m.wr32g(0x08900100, 0x04030201);
  CHECK(e.hle("Kernel_Library", "sceKernelMemcpy", {0x08900200, 0x08900100, 4}) == 0x08900200 && e.m.rd32g(0x08900200) == 0x04030201);
  CHECK(e.hle("Kernel_Library", "sceKernelMemset", {0x08900200, 0xab, 3}) == 0x08900200 && e.m.rd32g(0x08900200) == 0x04ababab);
  CHECK(e.hle("sceUmdUser", "sceUmdCheckMedium", {}) == 1);
}

static void test_getstat() {
  const fs::path dir = fs::temp_directory_path() / "psprt-test-stat";
  fs::remove_all(dir);
  fs::create_directories(dir / "PSP");
  { std::FILE* f = std::fopen((dir / "PSP/a.bin").string().c_str(), "wb"); std::fwrite("12345", 1, 5, f); std::fclose(f); }
  Options o;
  o.ms_root = dir.string();
  {
    Env e(o);
    e.put_string(0x08900000, "ms0:/PSP/a.bin");
    CHECK(e.hle("IoFileMgrForUser", "sceIoGetstat", {0x08900000, 0x08900100}) == 0);
    CHECK((e.m.rd32g(0x08900100) & 0x2000) && e.m.rd32g(0x08900108) == 5 && e.m.rd32g(0x0890010c) == 0);   // a file of 5 bytes
    e.put_string(0x08900000, "ms0:/PSP");
    CHECK(e.hle("IoFileMgrForUser", "sceIoGetstat", {0x08900000, 0x08900100}) == 0 && (e.m.rd32g(0x08900100) & 0x1000));
    e.put_string(0x08900000, "ms0:/PSP/none");
    CHECK(e.hle("IoFileMgrForUser", "sceIoGetstat", {0x08900000, 0x08900100}) == static_cast<u32>(kErrIoNoEnt));
  }
  fs::remove_all(dir);
}

int main() {
  test_mutexes();
  test_vtimer_and_misc();
  test_getstat();
  test_semaphores();
  test_event_flags();
  test_allocator();
  test_files();
  test_binding();
  return finish();
}
