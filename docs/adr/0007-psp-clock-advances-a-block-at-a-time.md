# 0007: PSP clock: both engines charge a whole block when control lands at its start

Status: accepted. Same model as the PlayStation's (ADR 0006 of `ps1rt`).

## Context

The generated code charged the machine clock at function entries and at the target of every backward branch (`tick(c, n)`, with the instructions up to the next branch or jump), the interpreter one instruction at a time (a branch and its delay slot as one). Neither counted the same instructions:

- code after a call, after a branch not taken or at a forward branch target was never charged in generated code (a function of ten blocks paid for the first one and the loops), while the interpreter paid for every instruction;
- timers, vblank and the GE are served, and interrupts and thread switches happen, when the clock reaches the next event, so the two engines switched threads and delivered the vblank at different instructions.

A replay of 151 530 frames of Tales of Phantasia Full Voice Edition (new game, Toltus, world map, field battles, a second new game with the cheat-party opening battle) gave different picture hashes in 142 869 frames and different sound from the 13th second on, between the generated code and `--interpret`.

## Decision

Time is defined per block, by both engines:

1. A block is the instructions from the point control lands (the function or interpreter entry, the target of a branch or jump, the instruction after a branch, call or jump with its delay slot: a call that returned, a branch not taken) up to and including the next branch or jump and its delay slot. A label in the middle of straight-line code does not start a block.
2. When control lands in a block its whole length is added to the clock, then the devices are served and interrupts delivered if the clock reached the next event (`tick(c, n)`). Nothing else does either. An HLE call still costs 60.
3. The generator emits one `tick` per landing. A jump target in the middle of straight-line code has two entries: `L_x` (a jump: charges the rest of the block from there) and `LB_x` (straight-line code falls in, already charged). A jump into a delay slot charges the block from the slot and runs on into the code after it. The interpreter scans forward to the end of the block when control lands (`block_length`) and charges once.

## Consequences

- The generated code and the interpreter have the same clock at every instruction that reads it, the same device ticks and the same interrupt and thread switch points: `psp_e2e` compares the clock of the synthetic program at its end (threads, loops, calls, a call that returns to somewhere else, jump targets in blocks) in both engines, `psprt_test_interp` pins the charge of a hand-counted program (entry block, loop jumping into the middle of a block, call, return).
- Every instruction is charged now, so a game gets fewer of them per microsecond of guest time than before in generated code (the old count missed forward-branch and after-call blocks); the constant of 111 instructions per microsecond is unchanged.
- An interrupt is delivered up to one block after an exact per-instruction model would; both engines share that. Code size grows by one tick per block (about 40 %), see `docs/psp.md` of `top-recomp` for the measured speed.
