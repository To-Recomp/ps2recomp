# 0006: PlayStation clock: both engines charge a whole block when control enters it

Status: accepted. Replaces the timing model of ADR 0003 (the device grid stays).

## Context

ADR 0003 made generated code and interpreter agree on the cycle count at every block boundary, but inside a block the interpreter paid one instruction at a time and the generated code the whole block up front. Two things followed:

- a device access (a SPU key-on, a root counter read) saw a cycle count up to a block ahead in generated code, and could land on the other side of a 2048-cycle device tick;
- interrupts were delivered at the first block boundary after the tick in generated code, and after the exact instruction in the interpreter.

Over 12 100 frames of Tales of Phantasia (title, Toltus, world map, battle) this left 2 pictures and 3 285 audio blocks different: one key-on that lands a tick early or late shifts a voice by a sample for as long as it plays.

Making the generated code exact would mean splitting a block at the instruction where the tick falls (an interpreter hand-off in the middle of the block, with the pending load state carried over) or passing the position of every device access in the block to the bus. Both cost code size or speed on every block to fix a rare event.

## Decision

Time is defined per block, by both engines, so that they are identical by construction:

1. A block is the instructions from the point control enters (a jump or branch landing, the return of a call, the instruction after a branch whether taken or not, a function or interpreter entry) up to and including the next branch or jump and its delay slot. A label in the middle of straight-line code does not start a block.
2. When control enters a block its whole length is added to the cycle counter, and then the devices are ticked and interrupts delivered if the counter passed the next grid point (`tick(c, n)`). Nothing else does either.
3. The generator emits one `tick` per block. A label that lies inside a block has two entries, `L_x` (a jump: charges the rest of the block from there) and `LB_x` (straight-line code falling in, already charged); copies of instructions made for a pending load (`peel`) charge the block they start. The interpreter scans forward to the end of the block when it enters one.

## Consequences

- Generated code and interpreter produce the same cycle count at every instruction that reads it, the same device ticks, and the same interrupt delivery points. Retail Tales of Phantasia, 55 000 frames from boot to a save on the world map: see `docs/ps1.md` of `top-recomp` for the picture / audio / cycle comparison.
- An interrupt is delivered up to one block (a few instructions, rarely more than 60 cycles) after the real hardware would. A device register access sees the time of the end of its block. Games do not depend on either at that scale (a vertical blank is 560 000 cycles apart); the model is the same in both engines, which is what the comparison needs.
- The interpreter, no longer exact per instruction, still runs the same instruction semantics: only the time of a device access inside a block differs from hardware.
- `ps1rt_test_interp` pins the time a device read sees (end of its block); `ps1_e2e` reads a root counter in a block with a label in the middle and in a loop that jumps back into it, and compares generated code, the call() path and the interpreter, each on a machine of its own.
