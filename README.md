# ps2recomp

Static recompilation of PlayStation 2 games (Emotion Engine, R5900): an ELF loader, an R5900 decoder and disassembler, function discovery for executables that carry no symbols, a generator that turns every function into C++, and the run-time library (`ps2rt`) that generated code links against: CPU state and memory map, the integer, MMI, FPU and VU0 (macro mode) instruction semantics, and the EE kernel (threads, semaphores, alarms, interrupts and the system calls that reach them). Everything builds and runs on Linux and Windows. It is used by `tos-recomp` for Tales of Symphonia (PS2) and is game-agnostic: per-game facts belong in the game repository.

`identify_sdk` names the Sony SDK functions of an executable from two kinds of evidence (see `docs/adr/0001`): kernel syscall wrappers (`addiu v1,zero,N; syscall; jr ra; nop`, named from the public ps2sdk numbering, `src/syscall_table.inc`) SIF RPC binds (the function called as `sceSifBindRpc(client, 0x8000xxxx, 0)` is found by its call sites; a function that binds the id of an SDK server (pad, mc, cdvd, mtap, fileio, iopheap, loadfile) belongs to that library) SIF RPC commands (a function that calls `sceSifCallRpc` on a bound client is named by the server and command number, from `src/rpc_table.inc`, which `tools/gen_rpc_table.py` generates from the public ps2sdk sources) and library strings (`sceMtapPortOpen: rpc error` names the function that prints it; `libpad: ...`, `SceStdioReadSema`, `Libcdvd ...` tag its library). Each result carries its reason. Library functions without such evidence stay unnamed.

Status: the generator and the EE kernel work (see the end-to-end test); the SIF/IOP services, DMA, VU1/GIF and the GS, the SPU2 and the movie decoder do not exist yet, so a game cannot run.

## What it does

- `Elf`: ELF32 little-endian MIPS executables; the linker's overlapping `.bss` views are merged; `code_range()` only covers file-backed executable bytes.
- `r5900::decode` / `disassemble`: MIPS III plus the R5900's own instructions (128-bit `lq`/`sq`, the second multiply pipeline, all of MMI, `mult rd`, `lqc2`/`sqc2`, `qmfc2`/`qmtc2`, the VU0 macro instructions as `vaddx.xyzw $vf1,$vf2,$vf3`). Every instruction is classified for control flow (branch, likely branch, call, return, jump through a register ...) with its target. Opcodes the R5900 does not have (`ll`, `sc`, `ddiv`, `ldc1`, ...) decode as invalid.
- `analyze`: function discovery by recursive descent from the entry point and `jal` targets, jump tables (`lui` + `addiu` + `addu` + `lw` + `jr` bounded by `sltiu`), constants built by `lui`+`addiu`/`ori`, data words that point at a prologue, and a final sweep for prologues nothing reaches (functions called through tables). A guess is rejected when what it reaches does not decode.

```
ps2-analyze info <elf>
ps2-analyze disasm <elf> <start> [count]
ps2-analyze functions <elf> [--list | --gaps]
ps2-analyze sdk <elf>
```

## Generating and running code

```
ps2-gen <elf> <out-dir> [--namespace game] [--per-file 12000] [--stats]
```

writes `game.hpp`, `game_table.cpp`, `game_NNN.cpp` and a `CMakeLists.txt` defining the static library `game_recomp`, which links `ps2rt`. Each function becomes `void f_XXXXXXXX(ps2rt::Cpu&)`; direct calls are C++ calls, branches are `goto`s, delay slots are copied beside the branch (the condition is evaluated before the slot when the slot could change it), jump tables become a `switch`, a branch or `j` to another function's entry becomes a tail call, and anything that needs a run-time lookup (`jalr`, `jr` through a register the analysis could not resolve) goes through `ps2rt::call`. Backward branches and function entries call `poll`, the point where the kernel may deliver interrupts or switch threads. The output is a translation of the player's executable: generate it on the player's machine and never commit or distribute it.

A program loads the segments into `ps2rt::Memory`, calls `game::register_game()`, and runs its entry point either directly or, for a game, as the first thread of a `ps2rt::Kernel`:

```cpp
ps2rt::Memory mem; ps2rt::Kernel kernel(mem);
kernel.run([&](ps2rt::Cpu& c) { ps2rt::call(c, entry); });
```

`ps2rt` semantics worth knowing: 32-bit results sign-extend and the upper 64 bits of a register are kept; `add`/`addi`/`dadd` do not trap on overflow; the FPU and VU0 follow the EE's non-IEEE rules (no NaN/Inf, denormals as zero, round toward zero, results saturate); `eret` clears the exception bit of COP0 Status and returns to the caller (libkernel uses it as a return after `mtc0 ra,ErrorEPC`); `bc0t`/`bc0f` read as "satisfied" and `bc2f` as "VU0 idle"; VU0 micro programs (`vcallms`) fault; there is no address translation (KSEG0/KSEG1 alias physical memory, `0x70000000` is the scratchpad, `0x11004000` VU0 data memory, anything else goes to a `Hardware` object).

## Build and test

```
cmake -S . -B /var/tmp/ps2recomp-build -G Ninja && cmake --build /var/tmp/ps2recomp-build && ctest --test-dir /var/tmp/ps2recomp-build
```

The tests use synthetic executables and instruction words; no game data. `ps2rt_tests` checks instruction semantics against hand-worked values, `ps2rt_kernel_tests` the scheduler (on virtual time), and `ps2_e2e` builds a synthetic executable, translates it with `ps2-gen`, compiles the result against `ps2rt` and runs it.

## Running a translated executable

The generated project builds a `game_run` target (when `ps2recomp` is part of the same CMake build): `game_run <executable.elf> [--vblank HZ] [--timeout SECONDS] [--trace]`. `--timeout` stops the program and prints the state of its threads; with `--trace` it also prints the last calls (entry, return address, first arguments). On the reference executable it currently runs up to the first SIF call (kernel call 120), which needs the IOP layer that does not exist yet.

## Limits

- Kernel patches that a program copies into kernel memory and installs with `SetSyscall` are not translated; the kernel's own implementation of that call number runs instead.

- Not verified against hardware or a reference emulator: the MMI multiply-accumulate family (`pmaddh`, `phmadh`, `phmsbh`, `pmulth`, `pdivbw` ...), the VU0 flag registers, the FPU's rounding on additions with very different exponents, and the kernel error codes. Instruction semantics follow the EE manuals and PCSX2's behaviour as I know it.
- `setjmp`/`longjmp` and any code that returns to an address other than its caller cannot work: a recompiled function returns to its C++ caller.
- Threads have separate VU0 register files, which a real EE does not.

- VU0 macro instructions and the `$vf` operand order are decoded structurally; they were not compared with a reference.
- Only the integer/branch part of the decoder was cross-checked with another disassembler (LLVM, MIPS III): on a real executable the two agree on every instruction both decode, apart from alias names.
- SDK identification is incomplete by design: only functions with a syscall or a self-naming/library string are found. `libpad`, `libmc`, `libcdvd`, `sif` and `libgraph` bodies without strings stay unnamed.
- A function that loads a message printed by a game's own code (not the SDK) could be tagged wrongly if the message starts like an SDK one; a string loaded by several functions names none of them.
- Function ends are the extent of the reached code, not a proven boundary; five `jr` through a register remain unresolved on the reference executable.

License: GPL v3 (`LICENSE`).
