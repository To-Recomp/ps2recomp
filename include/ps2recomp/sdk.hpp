// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/elf.hpp"

namespace ps2recomp {

// EE kernel syscall name from the ps2sdk numbering (a negative number is the variant for interrupt
// handlers). `index` selects among aliases of one number (AddIntcHandler, AddIntcHandler2). nullptr when
// the number has no name.
const char* syscall_name(int number, unsigned index = 0);

// A function of Sony's runtime libraries, with the evidence that identifies it.
struct SdkFunction {
  std::uint32_t address = 0;
  std::string name;      // empty when only the library is known
  std::string library;   // kernel, sif, stdio, dma, graph, pad, mtap, mc, cdvd, vu0, libc, fileio, iopheap, loadfile, rpc (a server outside the SDK)
  std::string reason;    // `syscall -52`, `string "sceMtapPortOpen: rpc error"` ...
};

// Identifies SDK functions in a stripped executable from two kinds of evidence (docs/adr/0001):
//  - syscall wrappers: `addiu v1,zero,N; syscall; jr ra; nop`, named by N;
//  - SIF RPC: the function called as `sceSifBindRpc(client, 0x8000xxxx, 0)` and the functions that call it with the
//    id of an SDK server (pad, mc, cdvd, mtap, fileio, iopheap, loadfile), which tells their library;
//  - library strings: a function that loads the address of `sceXxx: message` is `sceXxx` (when exactly one
//    function does); a function that loads a string carrying a library's name (`libpad: ...`,
//    `SceStdioReadSema`) belongs to that library.
// Results are sorted by address. Nothing from the executable is retained beyond the result.
std::vector<SdkFunction> identify_sdk(const Elf& elf, const Analysis& analysis);

}  // namespace ps2recomp
