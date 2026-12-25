# 0011: no state snapshot of a PS2 run; resume by deterministic replay

Status: accepted (M20-ps2).

## Question

Can `game_run` save and restore a whole machine (RAM, CPU, IOP, GS, kernel state) at any moment, as a generic tool that gives a resume point inside a long hand-driven route?

## Findings

- RAM (32 MB), the GS memory (4 MB), the IOP's RAM and the SPU2 memory are flat arrays: saving them is trivial.
- The EE threads are not. Every EE thread is a **host thread** running generated C++ functions (ADR 0002, `kernel.hpp`): its call stack, the saved registers of the functions in progress, the `Cpu` objects of the interrupt handlers running on that stack and the baton hand-over live on host stacks. IOP threads have the same shape (`IopRuntime` continuations hold host closures: `Cont`, `schedule_event` lambdas, `call_guest` frames). The VU1 JIT, the GL backend (its textures, framebuffers and the sampled-memory bookkeeping) and the GIF/VIF/IPU state machines hold host pointers and in-flight work (ADR 0008, 0009).
- Restoring those would need every guest thread to run on a stack of its own that the runtime owns and can copy back to the same addresses (fibers), the host closures to be replaced by tables of plain data, and every device to expose a serialisable state. That is a rewrite of the kernel and of the IOP runtime, not an addition, and a partial snapshot that restores RAM but not the stacks resumes into a crash.

## Decision

No snapshot. What the project has instead is determinism: the clock is virtual (`VirtualClock`), so the same inputs at the same program times give the same run, hash for hash (`--hash-at`). A resume point is therefore an **input script plus the memory card**:

- the game's own save points (the memory card file is a resume point: `continue.txt` / `continue-slot2.txt` in `toa-recomp` load one in 150 s of program time, a few minutes of wall time);
- `--pause-at SECONDS` and the control commands `run TIME` / `gpress BUTTON TIME` hold the program still and step it exactly, so a hand-driven route is typed against a stopped game and its log (`control: BUTTON held from A s to B s`) is a replayable `--script` (`toa-recomp/tools/ps2_control_log.py`).

## Consequences

A route is replayed from the last save, not resumed in the middle of a scene. Revisit only if the kernel moves to owned stacks for another reason.
