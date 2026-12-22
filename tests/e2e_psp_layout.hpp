// SPDX-License-Identifier: GPL-3.0-or-later
// Where the synthetic PSP program of the end-to-end test keeps its results, and what they must be (worked out by hand).
#pragma once
#include <cstdint>
#include <vector>

namespace e2e_psp {

constexpr std::uint32_t kBase = 0x08804000;
constexpr std::uint32_t kData = 0x08805000;
constexpr std::uint32_t kRes = kData + 0x100;  // result words
constexpr std::uint32_t kResWords = 0x40;

struct Expect { std::uint32_t index; std::uint32_t value; const char* what; };

// index = (address - kRes) / 4
inline const std::vector<Expect>& expectations() {
  static const std::vector<Expect> e = {
      {1, 0x1001, "thread id (first object the kernel creates after the semaphore)"},  // replaced at run time: only the relation to index 0 is checked
      {2, 0, "WaitSema result"},
      {3, 42, "worker: 7 * 6"},
      {4, 4, "worker: argument length"},
      {8, 0x456, "ext"},
      {9, 0xfffff05fu, "ins"},
      {10, 0xffff8000u, "seh"},
      {11, 8, "clz"},
      {12, 0x80000000u, "bitrev"},
      {13, 12, "mult"},
      {14, 22, "madd"},
      {15, 0x22114433u, "wsbh"},
      {16, 0x44112233u, "rotr"},
      {17, 3, "max"},
      {18, 0xfffffffbu, "min"},
      {19, 7, "movz taken"},
      {20, 55, "movn not taken"},
      {21, 55, "loop sum"},
      {22, 11, "branch likely nullifies its slot"},
      {23, 0x40700000u, "add.s 1.5 + 2.25"},
      {24, 4, "cvt.w.s"},
      {25, 1, "c.lt.s + bc1t"},
      {26, 0x55443322u, "lwr/lwl"},
      {27, 0xaabbccddu, "swr/swl read back through lw at the same address"},
      {28, 0x1234, "double return: the caller's s0 is restored by the epilogue that ran twice"},
      {29, 0, "double return: sp balanced"},
      {30, 0x77, "callee returning into the middle of its caller: the skipped instruction did not run"},
      {31, 100000, "callee returning into the middle of its caller, 100000 times: the caller's epilogue ran once each time"},
      {32, 0x40000000u, "vadd.q x"},
      {33, 0x40800000u, "vadd.q y"},
      {34, 0x40c00000u, "vadd.q z"},
      {35, 0x41000000u, "vadd.q w"},
      {36, 0x41f00000u, "vdot.q"},
      {40, 0x41300000u, "vtfm4.q x = 11"},
      {41, 0x41b00000u, "vtfm4.q y = 22"},
      {42, 0x42040000u, "vtfm4.q z = 33"},
      {43, 0x3f800000u, "vtfm4.q w = 1"},
  };
  return e;
}

}  // namespace e2e_psp
