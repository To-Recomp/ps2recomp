# 0002: one C++ function per recovered function, semantics in a header-only library

Status: accepted.

## Context

The recompiler turns an EE executable into code that must build with MSVC as well as GCC/Clang, stay readable enough to debug, and compile in reasonable time (a 3.5 MB executable holds about 460 000 instructions in 4 900 functions, the largest of 28 000 instructions).

## Decision

1. Each function found by the analysis becomes one C++ function over a `ps2rt::Cpu&`. Instruction semantics are `inline` functions of the runtime library called with constant register numbers (`op_addiu(c, 29, 29, -48)`), not code pasted by the generator: the generator stays small, the semantics are unit tested once, and the host compiler folds the constants.
2. Control flow keeps the program's structure: labels and `goto` inside a function, C++ calls for `jal`. The code reachable from an entry belongs to that function even when the analysis attributed it to another, so code shared by two functions is duplicated instead of jumped into.
3. A delay slot is copied next to its branch. When the slot is not a no-op the branch condition is evaluated first into a local, because the slot may overwrite a register the condition reads; a branch-likely runs the slot only when taken. A branch that lands on a slot gets the slot emitted a second time under its own label.
4. Anything that cannot be bound at generation time (`jalr`, a register jump with no table, a branch to code that is not part of the executable) calls `ps2rt::call`, which looks the address up in a table and faults when it is not a function entry.
5. Output is split into translation units of about 12 000 instructions; the generated CMake file adds `/bigobj /MP` for MSVC.
6. Preemption points are counted in the generated code (`poll`): a decrement on function entry and on backward branches, the kernel on overflow. A game that spins on a flag set by an interrupt handler therefore makes progress.

## Consequences

- A function returns to its C++ caller, never to the value in `$ra`: `setjmp`/`longjmp`, coroutines built on `$ra` and exception-like unwinding are not supported.
- Threads are host threads with one baton (see `CONTEXT.md`), so a blocking system call is a plain blocking call.
- The generated sources are a translation of the player's executable; they are produced locally and never committed or distributed.
