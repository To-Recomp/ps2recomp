# 0012: PlayStation save states resume from a block entry, in the interpreter

Status: accepted.

## Context

Generated code keeps its call stack on the host's stack (ADR 0002), so a file cannot hold "where the program is" the way it holds RAM. ADR 0011 concluded that a PS2 run cannot be snapshotted for the same reason (host threads, host closures in the IOP). The PlayStation runtime has none of those: one CPU, no guest threads (`Kernel` supports no OpenTh/ChangeTh), devices that are plain data.

## Decision

A state is the machine at a **block entry**: `Cpu` registers, `pc` of the block, a load still in flight into a register (`pend_reg`, `pend_val`), RAM, scratchpad, and every device (`sync(Ar&)` in each: DMA, timers, GPU, SPU, CD-ROM with its event schedule as plain records, MDEC, SIO without the memory cards' contents, the kernel's variables).

- Generated code reports the block address in `tick(c, n, pc[, pend_reg, pend_val])`; the address is only stored on the slow path (when `service()` runs), so the fast path is unchanged. Older generated code calls `tick(c, n)`, which sets `pc` 0: its states are refused.
- A state can be taken only when `Machine::state_safe()`: the program was reported at a block entry, no BIOS call / syscall / interrupt is being served (`hle_depth`), no interrupt delivery is in progress. The interrupted block's address survives interrupt delivery (`run_events` restores it).
- Loading replaces the machine, unwinds the host stack with `StateLoaded` (thrown from the frame hook, where the host stack holds only generated code and the interpreter) and resumes with `interpret_resume`: the interpreter continues at the saved block (its time is already charged) with `jr ra` as a plain jump; every call it makes into generated code runs as generated code again. The interpreter agrees with the generated code instruction for instruction and cycle for cycle (ADR 0006), so the run continues exactly.
- Files: `<data>/states/ps1-slot<N>.state`, header with the game's executable hash, a layout version and a checksum; written to a temporary file and renamed. A state of another game, layout or console is refused with a message.
- The memory cards are not in the state: loading never takes back what the player saved.

## Verified

`--save-state FRAME:SLOT` and `--load-state SLOT` (new process): picture, audio and cycle hashes of the 1500 frames after the save point equal the uninterrupted run's, at save points in a battle, a movie and a name entry, with generated code and with `--interpret`. `ps1rt_test_state` does the same on a synthetic program, including a load in flight across the block entry.

## The internal resolution does not change what the program sees

`Gpu::set_scale(n)` keeps a hi-res copy of VRAM that the same rasteriser draws into with the coordinates multiplied; the 1x VRAM, the timing and every hash of the program are independent of n (the copy is rebuilt from VRAM after a state is loaded).
