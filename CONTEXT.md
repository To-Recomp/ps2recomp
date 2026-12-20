# ps2recomp

Front end for statically recompiling PlayStation 2 games. Game-agnostic: per-game facts live in the game repository (`tos-recomp` for Tales of Symphonia).

## Language

- **Executable**: the game's ELF (`SLPS_254.00`), a statically linked R5900 program, usually without symbols.
- **Function**: a range of code found by analysis, not a name from the original program.
- **Origin**: how a function was found (entry point, direct call, code pointer, data pointer, jump table, sweep). A guessed origin must pass extra checks.
- **SDK function**: a function of Sony's runtime libraries (kernel syscall wrappers, `libgraph`, `libpad`, `libmc`, `sif`...). The recompiled game replaces these with host implementations instead of translating them.
- **Syscall wrapper**: a function whose body is `li v1,N; syscall; jr ra`. Its number identifies the EE kernel call.
- **RPC bind**: a call `sceSifBindRpc(client, 0x8000xxxx, 0)`. The server id is a public constant of an IOP module (padman `0x80000100`, mcserv `0x80000400`, cdvdman `0x80000592`..), so the function that makes the call belongs to that module's EE library.
- **Signature**: a masked instruction sequence that identifies an SDK function across games, without relocations or addresses.

## Rules

- Nothing derived from a game is stored in the repository: no executable, no dump, no signature extracted from game bytes. Signatures are written from the public SDK behaviour (ps2sdk headers) or generated at run time from the player's executable.
- Names found in the player's executable (strings) may be shown by the tools, never committed.
