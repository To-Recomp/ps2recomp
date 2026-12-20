# 1. Recognise SDK functions by evidence in the executable

Status: accepted.

The PS2 executables carry no symbols, and the original SDK libraries are not available to build signatures from. Two kinds of evidence are available without distributing anything derived from a game:

1. **Syscall wrappers**: `li v1,N; syscall` with N from the public EE kernel table (ps2sdk). Exact, and covers threads, semaphores, DMA, interrupts and SIF.
2. **Library strings**: the SDK libraries embed their own names and error messages (`sceGs...`, `sceSif...`, `libpad`, ...). A function that references such a string, or is only reachable from one, belongs to that library.

Library functions without either kind of evidence stay unnamed and are translated like game code. The result of the identification is produced at run time from the player's executable and never committed.

Consequence: a name is a claim with a stated reason (`syscall 0x20`, `string "sceSifInitRpc"`), and the tool prints that reason.
