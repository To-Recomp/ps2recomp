# 0006: AArch64 front end: guest pointers are host pointers

Status: accepted

## Context

The Nintendo Switch port of a game (Tales of Eternia Remastered) keeps its game logic in a relocatable AArch64 plugin (an NRO with symbols, imports limited to libc, libc++, pthreads and a few `nn::` services). Recompiling that plugin needs an A64 front end next to the R5900, R3000A and Allegrex ones.

## Decisions

- **Decoder and semantics are constexpr and shared.** `a64::decode` (header `ps2recomp/a64.hpp`) is `constexpr`; the semantics of each instruction are one function per operation in `a64rt/exec.hpp`. Recompiled code calls `a64rt::E<0xWORD>(c, pc)`: the word is decoded at compile time and only that operation's function is instantiated. The same functions serve tests and any interpreter (`a64rt::exec(c, decode(raw), pc)`), so the recompiled code and the reference cannot differ in meaning.
- **Guest memory is host memory.** The loader maps the module at a host address, applies its relocations there, and recompiled code dereferences the registers directly. There is no guest address space, no translation and no per-access check; libc imports take the guest's pointers unchanged. The price is that only a 64-bit host can run it. Imports get fake addresses in a private arena (`g_imp_lo`..): a call through a GOT word reaches `call_indirect`, which tells recompiled functions (image offset < text size) from imports (arena) from errors.
- **Calling convention is the AAPCS64 one, in the `Cpu`.** A function is `void f_XXXXXXXX(Cpu&)`; arguments and results are `c.x[]` / `c.v[]`; a call sets `x30` as the hardware does, `ret` is `return`. Flags are four bytes (`n z c vf`), not a lazy state.
- **Functions** come from the dynamic symbols (with their sizes), `bl` targets, pointers in relocated data, `adrp`+`add` / `adr` that lead into the text (callbacks), and the init array. A branch to another function's entry is a tail call; code shared between functions is duplicated. A PLT stub (`adrp x16; ldr x17,[x16,#o]; add x16,x16,#o; br x17`) is an import thunk; one that resolves to a symbol the module defines is a direct call.
- **Register jumps** (`br xN`) go to a per-function dispatcher that switches over the targets of the jump tables the analysis recognised (`cmp #N; b.hi` guarded tables of byte, half-word or word offsets and of pointers) and falls back to `call_indirect` (a tail call through a register). A switch whose table is not recognised works only when its targets are other functions.

## Verification

Nothing here is trusted on reading alone; two reference checks are part of the repository:

- `tools/a64_difftest.py` runs every distinct instruction word of a module on random states through the semantics and through Unicorn (registers, vector registers, flags, memory must be identical; NaN payloads are not compared). On the one module available: 541,987 runs, 0 differences.
- `tools/a64_functest.py` runs the recompiled functions of a module (with their real relocations) and the real code in Unicorn on the same memory and compares every register and the memory afterwards. On the same module: 9,240 runs of 6,936 functions, 0 differences; most calls end early in Unicorn on an unmapped pointer (no game state exists), which skips them.

## Consequences

- Static recompilation of an NRO costs ~1 s to generate and about 10 minutes of compile time (30 files, gcc) for 8,400 functions.
- A64 instructions the module does not use (SVE, atomics of ARMv8.1, pointer authentication, most Advanced SIMD) decode as invalid and become a run-time `bad_code` fault; they are added when a module needs them.
- The runtime knows nothing of Unity or the Switch's OS: what the module calls (libc, libc++, `nn::`) must be provided by the host program (`a64rt::Imports`).
