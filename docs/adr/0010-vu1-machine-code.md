# 0010: VU1: the blocks of the block engine as x86-64 machine code (`--vu-engine jit`)

Status: accepted; `jit` is the default where the CPU has AVX2 on x86-64 Linux and Windows, `fast` (ADR 0009) elsewhere with SSE2, `interp` is the reference.

## Context

ADR 0009 took the VU1 from 289 to 182 x86 instructions per VU cycle and the courtyard from 1.01 to 0.72 CPU seconds of `ps2-vu1` per guest second; the target for playing at 1.0x on a shared machine is below 0.4. ADR 0009 declined a machine code generator because it expected the arithmetic (half of the cost) to stay the same size. What the measurement then showed (`ps2-replay vu1`, capture of 8000 runs from 380 s): FMAC routines 82 instructions per cycle, block loop 55, flags 22, lower halves 24. Most of the "block loop" and the routine calls are not arithmetic: they are the dispatch of threaded code (an indirect call per half pair, `Dec`/`Op` operands loaded from memory, results through `ures`/`umac`), which a generator removes without touching the definition of the arithmetic.

## Decision

`vu1_jit.cpp`, `vu1_jit_emit.cpp`, `vu1_jit_asm.hpp`. The block planner (`vu1_block.cpp`) is unchanged and still decides everything: the issue cycles, the entry checks, the writes in flight at the end, which pairs it takes, the clean-operand knowledge. After a block is planned, `jit::compile` writes it out as one function `u32 fn(Core*, u64 E)` that does what `exec` does for the block when it runs to its end:

- the FMAC pairs are the AVX2 routines of `vu1_fast.cpp` (`fast_arith_avx2`: operand conversion as `fpu::in`, double precision, truncation, overflow clamp, underflow flush, MAC flags from one packed movemask) in the same instructions, with the operands, lanes, commit mode and clean-operand variants fixed at generation time;
- LQ, SQ, MOVE, ISW and ILW are written out; every other lower half, and the FMAC kinds with no vector routine (ITOF, FTOI, ABS, CLIP), call the same routine the threaded code calls, with the cycle stored first;
- flag events are queued inline (full queue: `push_flag_slow`), the plan's cycles are immediates relative to the entry cycle `E`, `Core::cycle` is stored only before something reads it (a call, a Q read that may settle);
- a pair that may wait (DIV, SQRT, RSQRT, WAITQ, WAITP, the EFU group) is followed by the same check as in `exec`: the real cycle against the planned one; on a mismatch the function returns the number of pairs run with bit 31 set and the C++ tail of `exec` does the rest (writes of the pairs that ran, the interpreter continues).

`exec` calls the function when the whole block can run (`limit == len`, the entry checks passed); an early entry limit keeps using the threaded code, so the planner, the entry checks, the exit writes and every fallback are shared and exercised by all engines.

**Fallbacks.** Not x86-64 or not Linux/Windows (macOS needs `MAP_JIT`, not done), no AVX2, `force_sse2`, memory that cannot be mapped (`compile` returns false for that block): the block runs as threaded code, i.e. `jit` is then `fast`. `--vu-engine jit` is accepted everywhere.

**Memory.** One mapping per block, rounded to pages: mapped read-write, filled, then made read-execute (`mprotect`; `VirtualProtect` and `FlushInstructionCache` on Windows). A page is never writable and executable, nothing is rewritten after it is made executable. A block that is dropped (micro memory changed) unmaps its code.

**Assembler.** `vu1_jit_asm.hpp` encodes the few dozen instructions used (VEX for the vector ones, REX for the integer ones, `[base + index*scale + disp]` operands, labels with 32 bit patches); no inline assembly and no third-party library, so MSVC compiles it. Constants are addressed through a register that holds a table in the binary. The calling convention is the host's (System V or Win64: shadow space, `xmm6`..`xmm9` saved on Windows, `vzeroupper` before every call and at return).

## Verification

- `ps2rt_vu1_engine_tests`: the 80 000 random programs, the loops and the sequences of ADR 0009, now on the frozen reference, the interpreter, the block engine and the machine code, with and without the AVX2 routines (the SSE2 variant makes `jit` fall back): every register, flag, the data memory, the packets, the faults and the **cycle count** equal. The test fails if no block ran as machine code on a CPU with AVX2.
- `ps2-replay vu1 FILE --engine jit|fast|interp|ref`: 8000 captured runs, results hash `5424f449bee3552a` on all four.
- `ps2rt_vu1_tests` (the hand-written cases) on all three engines.

## Consequences

- A change to the arithmetic of the FMAC routines must be made in `vu1_fast.cpp` and in `Emit::arith`; the engine tests compare them on random operands.
- Code that throws through a generated frame would terminate the process (no unwind information): the routines a block calls do not throw for instructions the planner accepts (`lower_info` refuses the ones that do).
