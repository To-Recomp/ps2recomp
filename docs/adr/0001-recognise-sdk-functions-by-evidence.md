# 1. Recognise SDK functions by evidence in the executable

Status: accepted.

The PS2 executables carry no symbols, and the original SDK libraries are not available to build signatures from. Two kinds of evidence are available without distributing anything derived from a game:

1. **Syscall wrappers**: `li v1,N; syscall` with N from the public EE kernel table (ps2sdk). Exact, and covers threads, semaphores, DMA, interrupts and SIF.
2. **Library strings**: the SDK libraries embed their own names and error messages (`sceGs...`, `sceSif...`, `libpad`, ...). A function that references such a string, or is only reachable from one, belongs to that library.

3. **SIF RPC binds**: server ids are public ps2sdk constants. `sceSifBindRpc` is the function called with a `0x8000xxxx` id in `a1` and 0 in `a2`; its callers belong to the library of the id. A game's own IOP modules appear as library `rpc`.

4. **SIF RPC commands**: a function that calls `sceSifCallRpc` (the callee reached most often with the address of a bound client in `a0` and a small number in `a1`) on a bound client belongs to the client's library, and is named when its one (server, number) is sent by no other function and by exactly one ps2sdk function. Constants reach the call through branches and loops (forward dataflow per function; a loop head keeps only what every back edge agrees on, code after an unconditional jump gets no state until a branch lands there). libpad is named by the one command constant a function builds.

Library functions without either kind of evidence stay unnamed and are translated like game code. The result of the identification is produced at run time from the player's executable and never committed.

Consequence: a name is a claim with a stated reason (`syscall 0x20`, `string "sceSifInitRpc"`), and the tool prints that reason.
