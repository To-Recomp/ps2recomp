# 0009: VU1: a block engine that plans the pipeline once, the interpreter kept as the reference

Status: accepted; `--vu-engine interp` keeps the pair interpreter, `fast` is the block engine (ADR 0010 writes its blocks out as machine code, `jit`, which is now the default where the CPU has AVX2; `fast` is the default with SSE2 only).

## Context

ADR 0004 chose a decoded-pair interpreter with vector FMAC routines over a translator and said to revisit the translator when the VU1 limits again. ADR 0008 put the VU1 on a thread of its own; in the courtyard of the US game (scripted run, `--gs gl`, headless) `ps2-vu1` is 1.07 to 1.09 CPU seconds per guest second, the thread that limits the speed (`ps2-gs` 0.73, `ps2-ee` 0.2).

Measured on the capture of 8000 runs from guest 380 s (`ps2-replay vu1`, 20.2 M VU cycles, 20.0 M instruction pairs; user instructions counted by `perf stat` minus the replay's own work, which does not move with the load of a shared machine): the interpreter costs **282 to 289 x86 instructions per VU cycle**, one pair per cycle. Of those about 40 % are the FMAC routine (convert both operands as `fpu::in` does, double precision arithmetic, cut to float bits, MAC flags), 30 % the pair loop (scoreboard waits `need_vf`, `vf_written`, the switch over the lower half, the commit of the upper result, delay slot and E bit bookkeeping), 10 % flag queue and flush, the rest the lower half. The code is not latency bound (IPC about 3.5 on a 5 GHz core), so instructions are the cost.

## Options

1. A host machine code generator (x86-64 AVX2, AArch64, Windows): not taken. The arithmetic is half of the cost and a generator would not make it cheaper without losing the double precision definition (ADR 0004); the per-platform back end and W^X handling are large for the remaining half.
2. **Plan once, run threaded code** (chosen). A microprogram is cut into basic blocks the first time the program counter reaches a block's first pair. Each block is planned once, and what the interpreter works out for every pair on every run is worked out then.

## Decision

`vu1_block.cpp`. `Core::run` calls the engine selected by `Core::engine` (`--vu-engine`, `ps2rt::set_vu1_engine`, the environment variable `PS2RT_VU_ENGINE` for programs without the option): `Engine::Interp` is the old loop (`step`), `Engine::Fast` the block engine, which uses `step` for everything it does not take.

**Block.** Straight-line pairs ending after a branch and its delay slot, or an E-bit pair and its delay slot, or after 128 pairs. A pair is taken when its upper half is an FMAC routine of the vector engine (or a NOP) and its lower half is one `Core::lower` knows; the planner knows what every such lower instruction reads and writes. A branch or E pair whose delay slot is not taken (or is itself a branch or E pair) ends the block before it and the interpreter runs both. A block is keyed by its first pair and depends on the micro memory words it covers: at the start of each run the micro memory is compared with a copy (16 KiB), and blocks that cover a changed word are dropped (an MPG upload of identical words costs nothing).

**Plan.** The vf register interlock is static inside a block: for every pair the plan has the cycle it issues at relative to the block's entry (`off`; the upper half has its own, `offu`, because a Q read in the upper half sees the cycle before the lower half's waits), with the waits caused by results of earlier pairs of the block already in it. The routines run without the wait (`Chk` false) and without the scoreboard writes. What the block still has in flight when it ends (results not ready, ILW/ILWR results) is written to the scoreboard when it ends: the list holds only results ready later than the block's end, because everything in flight when a block starts is ready at most three cycles after its entry. The registers a block reads before it writes them are *entries*: when the machine at the entry has such a register pending longer than the read allows (checked against a mask of registers possibly in flight, the commonest case being none), the block runs up to the first pair that would wait and the interpreter takes over from there with the scoreboard brought up to date.

**What stays dynamic.** The pipelines that depend on the cycle count (flag events, Q and P, the branch's view of a VI write, I) are the interpreter's, and see the right cycle because the engine sets `Core::cycle` for each half. Instructions that may wait for them (DIV/SQRT/RSQRT, WAITQ, WAITP, the EFU group) are checked after they run: when `cycle` is not where the plan put it, the block stops after that pair and the interpreter continues; the pair's own results have been written to the scoreboard at the real time. Lower instructions with no routine of their own (about a quarter of the kinds) call `Core::lower`.

**Cheaper arithmetic where the plan allows it.** An operand lane written by an FMAC routine earlier in the same block (or vf0) is known to hold what `fpu::in` leaves alone (normal numbers, zeros), so the conversion is skipped (template variants of the AVX2 routines); the accumulator has a run-time flag set by `load_regs` (it only holds unconverted values when a replay or test loaded them). A pair whose lower half does not read the register the result goes to commits from inside the routine (no staging in `ures`, the MAC event queued there); other pairs stage as the interpreter does. The MAC flags are made with one packed movemask instead of four, the overflow clamp with `min`.

## Verification

- `ps2rt_vu1_engine_tests`: random microprograms (the 70 000 of ADR 0004, now also 2 of every 4 as sequences: loops with a counter and a backward branch with results in flight at the loop head, and three programs one after the other on the same machine with micro memory rewritten between them) run on the frozen reference, the interpreter and the block engine, with and without AVX2 routines: every register, flag, the data memory, the XGKICK packets, the faults, **and the final cycle count** of the interpreter and the block engine must be equal. The test fails if the block engine did not run most pairs or never left a block early.
- `ps2-replay vu1 FILE --engine fast|interp|ref`: 8000 captured runs, results hash `5424f449bee3552a` on all three, equal to the recorded hashes. Cost on that capture (user instructions per VU cycle, `perf stat` minus the replay's own work): interpreter 289 (264 after the flag flush of PR 69), block engine 233 when first merged, 192 with the FMAC constants loaded from memory, 182 with the batched flag flush.
- Scripted US run, deterministic clock, `--gs gl`: RAM and GS hashes at 100, 200, 300 and 400 s guest time, before and after (the toa-recomp `docs/platforms.md`, section "M19-vu1 findings").

## Consequences

- The reference interpreter stays in the build (`--vu-engine interp`, the tests); a change to either must keep the other equal (the cycle count is part of the test for that reason).
- Blocks are made per start pair and are never shared, so the same tail can exist in several blocks; a program uploaded again with other words costs a new plan.
- Without SSE2 (no AVX2 either) `fast` is the interpreter.
