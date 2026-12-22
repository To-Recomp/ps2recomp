// SPDX-License-Identifier: GPL-3.0-or-later
// Shared library for tools/a64_difftest.py: runs one instruction through the recompiler's semantics on a Cpu the test fills in.
#include <cstddef>

#include "a64rt/exec.hpp"

#if defined(_WIN32)
#define A64T_EXPORT extern "C" __declspec(dllexport)
#else
#define A64T_EXPORT extern "C"
#endif

using a64rt::Cpu;

A64T_EXPORT void a64t_step(Cpu* c, std::uint32_t raw, std::uint64_t pc) {
  const ps2recomp::a64::Insn i = ps2recomp::a64::decode(raw);
  a64rt::exec(*c, i, pc);
}

// offsets the python side needs: x, sp, v, n, z, c, vf, ex_addr, ex_val, ex_size, size
A64T_EXPORT void a64t_layout(std::uint64_t* out) {
  out[0] = offsetof(Cpu, x);
  out[1] = offsetof(Cpu, sp);
  out[2] = offsetof(Cpu, v);
  out[3] = offsetof(Cpu, n);
  out[4] = offsetof(Cpu, z);
  out[5] = offsetof(Cpu, c);
  out[6] = offsetof(Cpu, vf);
  out[7] = offsetof(Cpu, ex_addr);
  out[8] = offsetof(Cpu, ex_val);
  out[9] = offsetof(Cpu, ex_size);
  out[10] = sizeof(Cpu);
}

// the instruction's class as the decoder sees it (0 = not a straight-line instruction the semantics handle)
A64T_EXPORT int a64t_op(std::uint32_t raw) { return static_cast<int>(ps2recomp::a64::decode(raw).op); }
