// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 machine code back end (ADR 0010). A planned block (vu1_block.cpp) is written out as x86-64 code that does, pair by pair, what the
// block engine's threaded code does for it: the same FMAC arithmetic as the AVX2 routines of vu1_fast.cpp (double precision with
// truncation, ADR 0004, laid out in the same instructions), the same flag events, the same calls into Core for everything that depends on
// the cycle count or has no inline form. Memory is mapped writable, filled, and made executable (never both). The assembler is the small
// one in vu1_jit_asm.hpp: VEX encodings for the vector instructions, REX for the integer ones; no inline assembly, so MSVC builds it too.
#include "vu1_jit.hpp"

#ifdef PS2RT_VU1_SSE

#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__linux__) || defined(_WIN32))
#define PS2RT_VU1_JIT 1
#endif

#ifdef PS2RT_VU1_JIT

#include <cstddef>
#include <cstring>
#include <vector>

#include "ps2rt/fpu.hpp"
#include "vu1_jit_asm.hpp"
#include "vu1_jit_emit.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace ps2rt::vu1::jit {

struct Code {
  void* mem = nullptr;
  std::size_t size = 0;
};

namespace {

std::size_t page_size() {
#ifdef _WIN32
  SYSTEM_INFO si;
  GetSystemInfo(&si);
  return si.dwPageSize;
#else
  return static_cast<std::size_t>(sysconf(_SC_PAGESIZE));
#endif
}

// Writable first, executable once filled: the pages are never both.
void* map_code(const std::vector<u8>& bytes, std::size_t& size) {
  const std::size_t ps = page_size();
  size = (bytes.size() + ps - 1) / ps * ps;
#ifdef _WIN32
  void* m = VirtualAlloc(nullptr, size, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
  if (!m) return nullptr;
  std::memcpy(m, bytes.data(), bytes.size());
  DWORD old;
  if (!VirtualProtect(m, size, PAGE_EXECUTE_READ, &old)) {
    VirtualFree(m, 0, MEM_RELEASE);
    return nullptr;
  }
  FlushInstructionCache(GetCurrentProcess(), m, size);
  return m;
#else
  void* m = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
  if (m == MAP_FAILED) return nullptr;
  std::memcpy(m, bytes.data(), bytes.size());
  if (mprotect(m, size, PROT_READ | PROT_EXEC) != 0) {
    munmap(m, size);
    return nullptr;
  }
  return m;
#endif
}

void unmap_code(void* m, std::size_t size) {
#ifdef _WIN32
  (void)size;
  VirtualFree(m, 0, MEM_RELEASE);
#else
  munmap(m, size);
#endif
}

}  // namespace

void CodeDeleter::operator()(Code* c) const {
  if (!c) return;
  unmap_code(c->mem, c->size);
  delete c;
}

bool available() { return avx2_cpu(); }

bool compile(Core& c, blk::Block& b) {
  if (!b.len || !avx2_cpu()) return false;
  Emit e(c, b);
  e.build();
  std::size_t size = 0;
  void* m = map_code(e.bytes(), size);
  if (!m) return false;
  b.code.reset(new Code{m, size});
  b.fn = reinterpret_cast<u32 (*)(Core*, u64)>(m);
  return true;
}

}  // namespace ps2rt::vu1::jit

#else  // not x86-64 on Linux or Windows: the block engine's threaded code runs everything

namespace ps2rt::vu1::jit {
struct Code {};
void CodeDeleter::operator()(Code*) const {}
bool available() { return false; }
bool compile(Core&, blk::Block&) { return false; }
}  // namespace ps2rt::vu1::jit

#endif

#endif  // PS2RT_VU1_SSE
