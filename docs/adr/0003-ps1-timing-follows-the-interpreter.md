# 0003: PlayStation timing: generated code and interpreter advance the same clock

Status: accepted; the clock model of the Consequences (a block charged "up to the next control transfer", the interpreter instruction by instruction) was replaced by ADR 0006, the device grid (decision 2) stands.

## Context

`ps1rt` runs a game either as generated code or in its interpreter (`--interpret`, and for code the generator never saw). The two must be interchangeable: a game's emulated time (vertical blank, root counters, the SPU's 44 100 Hz clock, CD-ROM and pad latencies) is the CPU cycle counter, three cycles per instruction.

With the first scheme the generated code charged cycles on function entry and on backward branches only (the instructions up to the next control transfer), so a path through forward branches, the code after a call and every fall-through were free, and the devices were ticked "about every 2048 cycles after the CPU noticed". Over the first 3000 frames of Tales of Phantasia (title, name entry, opening battle) the two runs showed identical pictures at the stable screens but 222 to 536 audio hashes and up to 224 picture hashes differing, with cycle counts per frame off by up to 1300.

Two separate causes:

1. **Undercounting.** Forward paths were not charged, so the generated code ran ahead of the interpreter in emulated time.
2. **Quantum phase.** `next_event` was `cycles + 2048` at the moment the CPU noticed. Generated code notices after a whole block (up to hundreds of cycles late), the interpreter after one instruction, so the tick grid of the two drifted apart. The SPU renders 735 samples per frame from the frames it was ticked for (`cycles / 768`), a key-on landing before or after a tick is one tick (up to 2.7 samples) earlier or later, and the frame hash covers all samples: one differing sample changes the hash, the sound is the same.

## Decision

1. The generator emits `tick(c, n)` at the start of every basic block: function entry, every label, the fall-through after a branch or call, and the copies of instructions peeled for a load in a delay slot. `n` is the number of instructions up to the next control transfer or the next label, so each instruction is charged exactly once on every path and the cycle counter equals the interpreter's at every block boundary.
2. `Machine::run_events` ticks the devices on a fixed grid of 2048 cycles, at the grid point (`cycles - cycles % 2048`) and not at the cycle count the CPU had reached. The SPU clock, the vertical blank and the timers then do not depend on how late the CPU noticed. A register access that catches a counter up to the CPU's cycle count (root counters) leaves the later tick at the earlier grid point a no-op.

## Consequences

- Retail Tales of Phantasia, 3000 frames of scripted input generated vs `--interpret`: 0 picture hashes and 0 audio hashes differ; the cycle count differs by at most a few cycles at the end (a block's worth at a device access inside a block).
- What stays different: inside a block the generated code has already paid the whole block, the interpreter pays instruction by instruction. A device register access (a key-on, a timer read) sees a cycle count up to a block ahead. A write within one block of a grid boundary can therefore land on the other side of a tick; this changes an audio hash for at most one frame and never the picture.
- Generated code does one add and one compare per basic block instead of per function and loop; the first 3000 frames run in 36 s headless (the interpreter needs 3 min).
- `ps1_e2e` compares the cycle counter of generated code against the interpreter, `ps1rt_test_core` the grid.
