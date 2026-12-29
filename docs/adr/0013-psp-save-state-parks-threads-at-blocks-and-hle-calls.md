# 0013: PSP save states keep where each thread stopped, not its host stack

Status: accepted.

## Context

Every PSP guest thread is a host thread whose stack holds the recompiled code's call stack (ADR 0007's scheduler), so a state cannot copy stacks. Unlike the PS2 (ADR 0011) the PSP kernel is HLE: no host closures hold guest continuations except the few places where a blocking HLE function waits inside `Machine::block()`.

## Decision

A thread that is not running is parked in one of two ways, recorded when it stops:

- **`Park::Block`**: it yielded from `service()` at a block entry (a more urgent thread became ready). The block address is `Cpu::pc` (the generator and the interpreter pass it in `tick(c, n, pc)`; it is only stored on the slow path). A resumed thread continues there in the interpreter, which agrees with the generated code cycle for cycle (ADR 0007).
- **`Park::Hle`**: it is inside an HLE call that blocked. `block()` takes a `Cont` that says what the function does with the result after the wait (`RetResult`, `RetZero`, `Keep` for functions that set `v0` before waiting, `Audio`, `Mutex`); the blocking functions were rearranged so that these are the only things they do after `block()`. A resumed thread runs the rest of `block()` (callbacks), `finish_cont`, the tail of `import_call` (preemption, service) and goes on at the return address in the interpreter.

The state is taken at the start of `service()` (the running thread at a block, before the vblank and the other events are processed, so the resumed run processes them itself) or at the start of a round of the idle loop (every thread parked, the running one waiting in an HLE call). It is refused when guest code runs on behalf of the kernel (a callback, an interrupt handler: `guest_nesting`), when a thread has stopped somewhere unrecorded, or while a movie decoder is set up (`mpeg_in_use`): the H.264 decoder's state is not saved.

What is saved: the kernel objects and their wait queues (by thread id), the threads with all their registers (VFPU included), memory (RAM sparse: pages of zeros cost a flag), the GE (registers, matrices, the lists a stall holds back; the hi-res copies are made again), the SAS, the ATRAC players (made again from the file in guest memory; the next `decode()` rebuilds the overlap as after a jump), mutexes, virtual timers, dialogs, open files (reopened at their position), the sound mixer of the runner. Loading unwinds every guest thread with `StateReset`, joins them, replaces the machine and starts the threads again; the first load of a process does the same instead of booting `user_main`.

Files: `<data>/states/psp-slot<N>.state` with the module's text hash and a layout version; the memory stick's files are not part of it.

## Verified

Pictures after a load in a new process equal the uninterrupted run's for 300 to 600 frames at saves in battle, menus and the field of the Full Voice Edition route (frames 1800, 2500, 3000, 4300, 4800, 6500, 8200); the sound written by `--wav` after the load equals the tail of the uninterrupted run's byte for byte (save at 4300, 600 frames).

## Loads are not refused for what the machine is doing

A save needs a safe point and no movie decoder; a load replaces everything (the decoder is reset by it), so it is taken at the first service point whatever runs, including during a movie (a restarted player can load at once). A paused game runs on for a waiting action only while it can still succeed and for at most a second (`StateJobs::run_on`); a save that can never succeed (movie) is refused at once, the pause stays, and the sound made while running on is dropped (PSP: not queued while paused; PS1: the queue is trimmed back to its length at the pause).
