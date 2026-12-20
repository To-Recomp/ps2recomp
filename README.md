# ps2recomp

Front end for statically recompiling PlayStation 2 games (Emotion Engine, R5900): an ELF loader, an R5900 instruction decoder and disassembler, and function discovery for executables that carry no symbols. It is used by `tos-recomp` for Tales of Symphonia (PS2) and is game-agnostic: per-game facts belong in the game repository.

`identify_sdk` names the Sony SDK functions of an executable from two kinds of evidence (see `docs/adr/0001`): kernel syscall wrappers (`addiu v1,zero,N; syscall; jr ra; nop`, named from the public ps2sdk numbering, `src/syscall_table.inc`) SIF RPC binds (the function called as `sceSifBindRpc(client, 0x8000xxxx, 0)` is found by its call sites; a function that binds the id of an SDK server (pad, mc, cdvd, mtap, fileio, iopheap, loadfile) belongs to that library) SIF RPC commands (a function that calls `sceSifCallRpc` on a bound client is named by the server and command number, from `src/rpc_table.inc`, which `tools/gen_rpc_table.py` generates from the public ps2sdk sources) and library strings (`sceMtapPortOpen: rpc error` names the function that prints it; `libpad: ...`, `SceStdioReadSema`, `Libcdvd ...` tag its library). Each result carries its reason. Library functions without such evidence stay unnamed.

Status: front end only. There is no code generator, no runtime (EE kernel, SIF/IOP services, VU1, GS) yet.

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

## Build and test

```
cmake -S . -B /var/tmp/ps2recomp-build -G Ninja && cmake --build /var/tmp/ps2recomp-build && ctest --test-dir /var/tmp/ps2recomp-build
```

The tests use synthetic executables and instruction words; no game data.

## Limits

- VU0 macro instructions and the `$vf` operand order are decoded structurally; they were not compared with a reference.
- Only the integer/branch part of the decoder was cross-checked with another disassembler (LLVM, MIPS III): on a real executable the two agree on every instruction both decode, apart from alias names.
- SDK identification is incomplete by design: only functions with a syscall or a self-naming/library string are found. `libpad`, `libmc`, `libcdvd`, `sif` and `libgraph` bodies without strings stay unnamed.
- A function that loads a message printed by a game's own code (not the SDK) could be tagged wrongly if the message starts like an SDK one; a string loaded by several functions names none of them.
- Function ends are the extent of the reached code, not a proven boundary; five `jr` through a register remain unresolved on the reference executable.

License: GPL v3 (`LICENSE`).
