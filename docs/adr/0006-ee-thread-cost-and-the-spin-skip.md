# 0006: Where the EE thread's time goes; the spin skip is exact and on by default

Status: accepted.

## Context

After the VU1 and GS work (ADR 0004, 0005) the US scripted run (new game to the courtyard, 400 s of guest time) still ran at about real time. The remaining suspects were the generated code (poll points, indirect calls, memory access), the kernel's time slices, and the opt-in spin skip, whose memory hash differed from a run without it from 387 s (cause unknown, so it was off).

## Measured (US retail, scripted run, `--headless`, `perf record -e cycles:u`, one run)

By thread: the GS thread plus the row pool 69 % of user cycles, the EE thread 25 %. In the EE thread, VU1 is 20 points, the generated game code 0.14 points, kernel, IOP and SPU2 together about 1.4 points. The generated code, with its function-entry and back-edge polls and its register-file memory model, is not what limits the EE thread; neither are the page-table-free RAM accesses (one bounds check on the masked address, no table).

## Decisions

1. **Spin skip: found, fixed, on by default** (`PS2RT_SPIN=0` turns it off). A skip charges the passes a wait loop would make, on the strength of two visits of the loop's back edge with equal registers. That proves a fixed point only if the second visit is the next pass of the same loop. When the loop was left and entered again with other code in between (the function entered again with the same arguments, stores since), the registers match by chance and the skip charged time for passes the loop would not have made. The pass cost tells the two apart: a pass is one poll plus `kDeviceReadCost` per device read, so a visit counts only if `d - 1` is a multiple of `kDeviceReadCost`. The compare also covers VU0 now (cheap, and a vector-only loop would otherwise look idle). Test: `tests/test_spin.cpp`. Result: memory and GS hashes at every second from 380 to 400 s equal those of the run without the skip, as at 100, 150, ..., 350 s; the skip removes 8.3 % of the user instructions of the run (20.46 to 18.76 T).
2. **Indirect calls through a direct-mapped cache** (`ps2rt::call`, 4096 slots on the word address, emptied when a function table is registered or an overlay becomes active or inactive): 6.2 to 2.1 ns per call in isolation (hot set of 64 targets in a 10 000 function table). Not visible in the whole run.
3. **128-bit loads and stores (`lq`, `sq`) are inline** (the RAM case; the rest stays out of line), and `$zero` is a constant in the operand helpers, so recompiled code no longer calls into the runtime for every `sq`/`lq` of a prologue.
4. **Optimisation level of the generated code stays `-O3` by default.** Same hashes at 100/150/200 s with `-O3`, `-O2`, `-O1`; the 200 s window costs 5.77, 5.74 and 5.81 T instructions and 1.39, 1.41 and 1.51 T cycles; building the translation (4 jobs): `-O3` 332 user s, `-O2` 368 user s, `-O1` 231 user s (load 3 to 7, one build each). So `-O1` is the choice for a faster `prepare` (about 30 % less compile CPU) at about 6 % more cycles in the whole run; `-O2` gives nothing. LTO was not tried.

## Result (scripted US run to 400 s guest, three runs each, headless, load average 3 to 6 at the start; hashes at 100, 150, ..., 400 s equal in every run)

| | wall | user CPU | user instructions |
|---|---|---|---|
| main | 351, 350, 350 s | 888, 880, 879 s | 20.46 T |
| this change | 330, 331, 330 s | 833, 833, 838 s | 18.75 T |

6 % less wall time, 5 % less CPU, 8.3 % fewer instructions: the gain is the skip (idle waits no longer run); the call cache and inline `lq`/`sq` are inside the noise at this level. The scene is still limited by the GS thread and VU1, so this is a modest gain, not a step to real time.

## Not done

The EE thread's own cost is VU1 (20 % of cycles, flat over many small routines) and the kernel's pump per system call; a faster VU1 needs the translator evaluated in ADR 0004. The GS rasteriser is the largest consumer (`pixel`, `raster_tri`, texture fetch). Neither was changed.
