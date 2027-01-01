# ps2recomp

Static recompilation of PlayStation 2 games (Emotion Engine, R5900): an ELF loader, an R5900 decoder and disassembler, function discovery for executables that carry no symbols, a generator that turns every function into C++, and the run-time library (`ps2rt`) that generated code links against: CPU state and memory map, the integer, MMI, FPU and VU0 (macro mode) instruction semantics, and the EE kernel (threads, semaphores, alarms, interrupts and the system calls that reach them). Everything builds and runs on Linux and Windows. It is used by `tos-recomp` for Tales of Symphonia (PS2) and is game-agnostic: per-game facts belong in the game repository.

`identify_sdk` names the Sony SDK functions of an executable from two kinds of evidence (see `docs/adr/0001`): kernel syscall wrappers (`addiu v1,zero,N; syscall; jr ra; nop`, named from the public ps2sdk numbering, `src/syscall_table.inc`) SIF RPC binds (the function called as `sceSifBindRpc(client, 0x8000xxxx, 0)` is found by its call sites; a function that binds the id of an SDK server (pad, mc, cdvd, mtap, fileio, iopheap, loadfile) belongs to that library) SIF RPC commands (a function that calls `sceSifCallRpc` on a bound client is named by the server and command number, from `src/rpc_table.inc`, which `tools/gen_rpc_table.py` generates from the public ps2sdk sources) and library strings (`sceMtapPortOpen: rpc error` names the function that prints it; `libpad: ...`, `SceStdioReadSema`, `Libcdvd ...` tag its library). Each result carries its reason. Library functions without such evidence stay unnamed.

Status: a game plays on it. Tales of Symphonia (PS2, Japan) mounts its nine archives, runs its start-up and its own IOP sound modules, plays its logos and its opening movies (MPEG-1 through the IPU, with sound), shows the title screen and the option menus, starts a new game and runs the first story scene (the Iselia classroom: 3D scenes, dialogue boxes, voices and music), takes controller input and keeps a virtual memory card. Not verified: battles, the world map, saving and loading, anything after the first scene. Known defects: the movies show a fine blocky pattern that the reference decoder does not (the cause is not found; the IPU itself matches a reference decoder), speed is 10 to 17 frames per second in heavy scenes. See Limits.

## What it does

- `Elf`: ELF32 little-endian MIPS executables; the linker's overlapping `.bss` views are merged; `code_range()` only covers file-backed executable bytes.
- `r5900::decode` / `disassemble`: MIPS III plus the R5900's own instructions (128-bit `lq`/`sq`, the second multiply pipeline, all of MMI, `mult rd`, `lqc2`/`sqc2`, `qmfc2`/`qmtc2`, the VU0 macro instructions as `vaddx.xyzw $vf1,$vf2,$vf3`). Every instruction is classified for control flow (branch, likely branch, call, return, jump through a register ...) with its target. Opcodes the R5900 does not have (`ll`, `sc`, `ddiv`, `ldc1`, ...) decode as invalid.
- `analyze`: function discovery by recursive descent from the entry point and `jal` targets, jump tables (`lui` + `addiu` + `addu` + `lw` + `jr` bounded by `sltiu`), constants built by `lui`+`addiu`/`ori`, data words that point at a prologue, and a final sweep for prologues nothing reaches (functions called through tables). A guess is rejected when what it reaches does not decode.

- PlayStation 1 front end (`r3000::decode`, `Elf::from_psx`, `Isa::R3000`): the R3000A (MIPS I, COP0, the GTE as COP2) answers with the same `Insn` as the R5900 decoder, so discovery, jump tables and the disassembler are shared; `Elf::from_psx` loads a `PS-X EXE` (header at 0x800, text at its address, entry from the header). `ps2rt::Disc` also reads raw 2352-byte `.bin` dumps and `.cue` sheets (the first track). Only discovery exists for the PS1: there is no code generator or runtime for it yet.

```
ps2-analyze info <exe>
ps2-analyze disasm <exe> <start> [count]
ps2-analyze functions <exe> [--list | --gaps]
ps2-analyze sdk <elf>
ps2-analyze ls <image>
ps2-analyze bios <exe>
ps2-analyze overlay <image#FILE> [--base 0xADDR] [--list]
```

`<exe>` is an ELF (PS2), a `PS-X EXE` (PS1, detected by its magic), or `image.cue#NAME`: the file NAME read from a disc image. `bios` lists the PS1 kernel call stubs (`A0`/`B0`/`C0` + function number). `overlay` analyses a code file the game loads at run time; without `--base` the load address is the one that most `jal` targets and `addiu sp,sp,-N` function starts agree on, and the command fails when none stands out.

## Generating and running code

```
ps2-gen <elf> <out-dir> [--namespace game] [--per-file 12000] [--stats] [--overlay NAME=FILE[@ADDRESS]]...
ps2-gen - <out-dir> --iso GAME.ISO --config config/SLPS_254.00.cfg
```

writes `game.hpp`, `game_table.cpp`, `game_NNN.cpp` and a `CMakeLists.txt` defining the static library `game_recomp`, which links `ps2rt`. Each function becomes `void f_XXXXXXXX(ps2rt::Cpu&)`; direct calls are C++ calls, branches are `goto`s, delay slots are copied beside the branch (the condition is evaluated before the slot when the slot could change it), jump tables become a `switch`, a branch or `j` to another function's entry becomes a tail call, and anything that needs a run-time lookup (`jalr`, `jr` through a register the analysis could not resolve) goes through `ps2rt::call`. Backward branches and function entries call `poll`, the point where the kernel may deliver interrupts or switch threads. The output is a translation of the player's executable: it is produced on the player's machine and must never be committed or distributed.

`--entry ADDRESS` (config line `entry ADDRESS`) adds a function entry that neither the call graph nor the sweep finds: an interrupt or DMA handler registered by address, a leaf routine without a prologue. The run stops with "call to ADDRESS, which is not the start of a recompiled function" when one is missing.

With `--iso` and `--config` the executable and the overlays are read from the player's disc image (the config names them; a `|` enters a CRI `.CVM` archive) and written next to the output; no tool outside this repository is needed.

**Overlays.** Some games load code from the disc while they run. `--overlay` translates such an image into its own namespace (`ov_NAME`) and registers it with `ps2rt::register_overlay` together with the size and hash of the file. A call into the overlay's address range runs its functions once the memory holds exactly that file; a disc read or an IOP transfer over the range deactivates it until the memory matches again, so overlays that share an address range (as Tales of Symphonia's battle, map and movie overlays do) coexist. Files starting with `MWo3` carry their own load address and the size of their code. In a config an overlay line is `overlay NAME PATH [offset=N size=N] [base=ADDRESS]`: `offset` and `size` take the overlay out of an archive file that holds many (the part of PATH from byte `offset`, `size` bytes long, read without reading the archive), `base` is the load address of a file without a header. `game_run --dump-mem stop ADDR BYTES FILE` writes main memory when the run ends or fails, to see what the game had loaded when it called into an overlay that is not registered.

A program loads the segments into `ps2rt::Memory`, calls `game::register_game()`, and runs its entry point either directly or, for a game, as the first thread of a `ps2rt::Kernel`:

```cpp
ps2rt::Memory mem; ps2rt::Kernel kernel(mem);
kernel.run([&](ps2rt::Cpu& c) { ps2rt::call(c, entry); });
```

`ps2rt` semantics worth knowing: 32-bit results sign-extend and the upper 64 bits of a register are kept; `add`/`addi`/`dadd` do not trap on overflow; the FPU and VU0 follow the EE's non-IEEE rules (no NaN/Inf, denormals as zero, round toward zero, results saturate); `eret` clears the exception bit of COP0 Status and returns to the caller (libkernel uses it as a return after `mtc0 ra,ErrorEPC`); `bc0t`/`bc0f` read as "satisfied" and `bc2f` as "VU0 idle"; VU0 micro programs (`vcallms`) fault; there is no address translation (KSEG0/KSEG1 alias physical memory, `0x70000000` is the scratchpad, `0x11004000` VU0 data memory, anything else goes to a `Hardware` object).

## The machine around the code

| Component | Files | What it does |
|---|---|---|
| EE kernel | `kernel*.cpp` | threads, semaphores, alarms, interrupt handlers, the system call table (in guest memory), vertical blank |
| EE hardware | `hardware.cpp` | timers, INTC, DMAC (normal, chain, scratchpad), VIF1/GIF/GS registers, SBUS |
| IOP (SIF level) | `iop*.cpp` | the SIF command channel and the RPC servers of the standard IOP modules (loadfile, fileio, iopheap, cdvd, pad, memory card, multitap) implemented natively, so the EE-side libraries run unchanged |
| IOP processor | `iopcpu*.cpp` | an R3000A interpreter, an IRX loader and the IOP kernel libraries (loadcore, sysmem, intrman, thbase, thsemap, thevent, timrman, sifman/sifcmd, libsd's hardware) for the modules a game brings itself (sound middleware); their RPC servers answer the EE |
| SPU2 | `spu2*.cpp` | ADPCM voices, ADSR, mixing and reverb, DMA, interrupts; its output goes to the sound device |
| GS | `gs*.cpp`, `gif.cpp` | the register file and primitive assembly, behind a `GsBackend` ([ADR 0005](docs/adr/0005-gs-host-backend.md)): a software rasterizer (the reference, default) on a thread of its own behind the GIF, with textured blits and triangles batched and drawn on several threads, or an OpenGL 3.3 backend (`--gs gl`, `gs_gl*.cpp`, EGL loaded at run time) |
| VIF1 / VU1 | `vif1*.cpp`, `vu1*.cpp` | unpack, MPG/MSCAL, XGKICK, the VU1 micro program interpreter with a pre-decoded pair cache and SSE2 FMAC routines ([ADR 0004](docs/adr/0004-vu1-engine-and-translation.md)) |
| IPU | `ipu*.cpp` | MPEG-1/2 macroblock decoding, CSC, FIFOs, DMA channels 3 and 4 (the channel 4 registers follow the transfer; it stops on STR=0 and resumes mid-tag) |
| Front-end | `frontend/` | SDL2 window, game controller and keyboard, sound device (optional, `-DPS2RT_FETCH_SDL=ON` downloads SDL2) |
| PS1 and PSP window | `sdl3/`, `ps1rt/runner/`, `psprt/runner/` | SDL3 and OpenGL 3.3 window, sound device, controllers, `settings.toml` and the [To-Recomp settings overlay](https://github.com/To-Recomp/overlay) (F1 or the pad's Guide button), shared by both runners (optional: `-DPS2RT_FETCH_SDL3=ON` downloads SDL3, `-DPS2RT_OVERLAY_DIR=` the overlay checkout) |

## Build and test

```
cmake -S . -B /var/tmp/ps2recomp-build -G Ninja && cmake --build /var/tmp/ps2recomp-build && ctest --test-dir /var/tmp/ps2recomp-build
```

The tests use synthetic executables and instruction words; no game data. `ps2rt_tests` checks instruction semantics against hand-worked values, `ps2rt_kernel_tests` the scheduler (on virtual time), and `ps2_e2e` builds a synthetic executable, translates it with `ps2-gen`, compiles the result against `ps2rt` and runs it.

**Timing a run.** `scripts/speed-run.sh --run game_run --exe GAME.ELF --iso GAME.ISO --script FILE ... [--stop-at 400] [--hash-at 100,200,300,380,400] [--tag NAME] [--out DIR] [-- RUNNER ARGS]` makes one headless run on guest time under `nice -n 19 ionice -c3` and prints the wall time, the load average before and after, the instructions and cycles of the process (`perf stat`, user space: they do not move with the load of a shared machine), the state hashes (two builds that print the same hashes computed and drew the same) and the runner's speed summary. Repeat it for three runs; one game instance at a time.

**Scratch build from a disc image.** `scripts/scratch-build.sh --work DIR --iso GAME.ISO --config GAME.cfg [--jobs N] [--no-build]` (or `--elf FILE`) builds `ps2-gen`, translates the executable and overlays, writes a CMake project that adds this checkout and builds `game_run`, all under DIR (keep it outside any git tree; delete it afterwards). The last output line is the path of `game_run`. Game repositories wrap it with their own config (see `toa-recomp/scripts/ps2-scratch.sh`).

## Running a translated executable

The generated project builds a `game_run` target (when `ps2recomp` is part of the same CMake build):

```
game_run <executable.elf> --iso GAME.ISO [--headless] [--wav FILE] [--memcard FILE] [--scale N] [--fullscreen]
         [--timeout SECONDS] [--screenshot SECONDS FILE.png] [--press BUTTON SECONDS HOLD] [--script FILE] [--control FIFO]
         [--hash-at SECONDS] [--stop-at SECONDS] [--realtime] [--gs-sync] [--ns-per-poll NS]
         [--gs software|gl|auto] [--vu-sync] [--vu-engine jit|fast|interp] [--gs-compare] [--gs-compare-at SECONDS] [--capture-gs SECONDS OPS FILE] [--capture-vu1 SECONDS RUNS FILE]
         [--dump-mem SECONDS|stop ADDR BYTES FILE] [--dump-iop SECONDS ADDR BYTES FILE] [--dump-vram SECONDS PSM BP BW X Y W H FILE.png]
         [--trace] [--trace-depth N] [--trace-first N] [--watch ADDR] [--watch-mem ADDR] [--profile] [--profile-thread N] [--speed]
         [--iop-log] [--iop-cpu-log] [--sys-log] [--hw-log] [--ipu-trace PREFIX] [--peek ADDR WORDS]
```

With SDL2 the game opens a window and reads the keyboard and a game controller (arrows, X/C/Z/S for cross/circle/square/triangle, Enter = start, Backspace = select, Q/W/E/R = L1/R1/L2/R2; F11 toggles full screen); without SDL2, or with `--headless`, it runs without one. `--press`, `--script`, `--screenshot` and `--timeout` script a run (a screenshot also writes the video memory as `FILE.png.vram.png`); `--control FIFO` reads commands while the game runs, one per line (`press BUTTON SECONDS` holds in wall-clock seconds, `dump ADDR BYTES FILE` writes memory to a file, `gstick X Y TIME` and `grstick X Y TIME` hold the left or right stick (-1 to 1, y positive is down) for TIME of the program's time, `gpress BUTTON TIME` in the program's time, seconds or `15f` frames, so the hold is the same number of frames at any speed; with `--pause-at SECONDS` the program stands still there and `run TIME` lets it go for exactly that long and holds it again, so a route can be typed against a stopped game and the log replays as a `--script` (ADR 0011: there is no state snapshot); `press` and `screenshot FILE.png` print the program's time they happened at, so a hand-driven route can be written down as a `--script`; `time`; `peek ADDR`), so a driver can look at each picture before it chooses the next input (create the FIFO with `mkfifo`, run with `--headless`); the debugging options print what the program does: calls, system calls, IOP and DMA traffic, where each thread spends its time, and the state of every thread when `--timeout` stops it.

**Threads.** The EE kernel passes the baton to one guest thread at a time through a condition variable per thread, the VU1 runs on a thread of its own (`--vu-sync` runs it on the thread that feeds the VIF, the reference: same hashes, [ADR 0008](docs/adr/0008-vu1-thread-and-kernel-baton.md)) and the GS on another behind the GIF. `--vu-engine jit|fast|interp` chooses how microprograms run: `jit` (the default where the CPU has AVX2: x86-64 Linux and Windows) writes the blocks of the block engine out as machine code ([ADR 0010](docs/adr/0010-vu1-machine-code.md)), `fast` is the block engine, which decodes each program once into basic blocks with the register interlock stalls worked out ahead of time ([ADR 0009](docs/adr/0009-vu1-block-engine.md)), `interp` the pair interpreter they fall back on and are checked against; all three leave the same machine.

**Store watch.** `game_run --watch-store LO HI [bulk]` reports every write to the physical range [LO, HI): the program's stores need a build with `PS2RT_STORE_WATCH` (a compare per store) and code generated with `ps2-gen --store-pc`, which records each store instruction's address before it runs, so a report names the instruction (`while running 0x002c4a34`), not only the last function entered; `scripts/scratch-build.sh --store-watch` does both. DMA, disc and IOP transfers are reported by `bulk` writers in any build. Add `--trace --trace-depth N` to see the calls before each report.

**IPU trace.** `game_run --ipu-trace PREFIX` writes `PREFIX`, one line per IPU command that ended (guest time in ns, command word, picture type, stream position in bits before and after, the value VDEC/FDEC returned, decode errors so far) and one line per channel 4 segment (address, quadwords, bytes the IPU had taken), and `PREFIX.es`, every byte the IPU's input took, so the stream can be compared with the one the game's player demultiplexed (the colour-conversion frames a player sends through the same channel show up as 430 KB runs after a `dma4` line of 26880 quadwords).

**Sound check.** `scripts/wav-check.py FILE.wav [--seconds S] [--min-rms R] [--min-active F] [--max-clip F]` measures the file `--wav` writes (length, RMS per second, peak, silence, clipping, dominant frequency) and fails when a given bound is not met.

**Speed.** `--speed` prints a line a second (guest frames per wall second, guest seconds per wall second, pictures shown, and the CPU seconds each machine thread used per second of guest time: the EE thread `ps2-ee`, the VU1 thread `ps2-vu1`, the GS thread `ps2-gs` and its row workers `ps2-gs-row`; Linux), the window title shows the same, and the summary at the end of every run says how many times real time the run took. On a machine shared with other jobs the CPU seconds per guest second are the figure to look at: a thread that needs more than one cannot keep up with real time.

**GS backends and replay checks.** `--gs software` (the default) draws with the reference rasterizer; `--gs auto` is `gl` in a window whose OpenGL context can be made and the backend works on, `software` otherwise (a headless run, a plain window; what the launcher uses); `--gs gl` draws on OpenGL 3.3 core (in a window the window's own context, which is also what shows the picture: the backend draws the video output straight from its surfaces, [ADR 0007](docs/adr/0007-speed-texels-presenting-fmac.md); headless, a window-less EGL context, which needs Mesa or a driver with surfaceless EGL; the picture is the same within the tolerances measured in ADR 0005, not byte for byte, which is why the software rasterizer stays the default), and `--gs-compare` runs both, the host backend as a shadow that receives the same register writes, and reports how far the pictures in the buffers drawn into are apart (`--gs-compare-at SECONDS` at chosen moments, always at `--stop-at`). `PS2RT_GS_FEATURES=1` prints a histogram of the drawing states of the run, `PS2RT_GL_DEBUG=1` checks the GL error and framebuffer status after every batch. `--capture-vu1 SECONDS RUNS FILE` and `--capture-gs SECONDS OPS FILE` write the microprogram runs or the GS stream of a window of the run (they contain what the program computed: keep them out of any repository); `ps2-replay vu1 FILE [--engine fast|ref] [--sse2]` and `ps2-replay gs FILE [--backend software|gl] [--compare] [--hash-every OPS]` run them again through one implementation and print hashes and times, so that two implementations can be compared on the same input without the game.

**Scripts and reproducibility.** Without `--realtime` (or with `--headless`) the machine runs on guest time: times on the command line are seconds (or frames, `300f`, a frame being 1/59.94 s) of the program's own clock, so a command line gives the same run on every machine, whatever its load, and `--hash-at SECONDS` prints a hash of main memory and of the GS's local memory at that moment (two builds that print the same hashes drew and computed the same). Loops the generator found to be pure waits (no store, no call to a known function, no trap) skip the passes that would only use up the rest of a time slice when one pass leaves the registers (VU0 included) as they were and was the only code that ran since the previous visit (`spin_poll`, on by default, `PS2RT_SPIN=0` turns it off): the guest is charged for them, and the memory and GS hashes of the US scripted run at every second from 380 to 400 s equal those of a run without the skip ([ADR 0006](docs/adr/0006-ee-thread-cost-and-the-spin-skip.md)).

## Limits

- Kernel patches that a program copies into kernel memory and installs with `SetSyscall` are not translated; the kernel's own implementation of that call number runs instead.
- Code that is generated or decompressed at run time, and overlays that are not listed to `ps2-gen`, fault with `not the start of a recompiled function`.
- Not verified against hardware or a reference emulator: the MMI multiply-accumulate family (`pmaddh`, `phmadh`, `phmsbh`, `pmulth`, `pdivbw` ...), the VU0 flag registers, the FPU's rounding on additions with very different exponents, the kernel error codes, the GS (mipmaps and antialiasing are ignored, the half-pixel convention rests on one game's sprite layout), the VU1's EFU latencies (the vf interlocks, flag, Q and branch timing follow PCSX2's VU interpreter; XGKICK reads VU memory at once, not over the cycles the GIF needs), the SPU2 (linear interpolation, reverb at half rate, MMIX bit layout) and the IPU (its IDCT is within one level of a reference IDCT, not bit exact; no concealment vectors, no 4:2:2/4:4:4). Instruction semantics follow the EE manuals and PCSX2's behaviour as I know it.
- The IOP processor model runs one instruction per clock without caches, and its kernel libraries cover what the modules of one game import (`sceSifCallRpc` from IOP code, `ioman`, `cdvdman` and `fileio` imports are not implemented).
- Memory card: slot 1 is an 8 MB image file (`--memcard`, default `memcard0.ps2` next to the program, created and formatted when missing; `ps2-memcard format|ls|free|fill FILE` formats or inspects an image, `fill` leaves N clusters free to test a program's full-card path); slot 2 and the multitap report nothing. Raw page access and bad-block handling are not emulated.
- `setjmp`/`longjmp` and any code that returns to an address other than its caller cannot work: a recompiled function returns to its C++ caller.
- Threads have separate VU0 register files, which a real EE does not.
- SDK identification is incomplete by design: only functions with a syscall or a self-naming/library string are found. A function that loads a message printed by a game's own code could be tagged wrongly if the message starts like an SDK one.
- Function ends are the extent of the reached code, not a proven boundary; five `jr` through a register remain unresolved on the reference executable.

License: GPL v3 (`LICENSE`).

## The PS1 and PSP window (SDL3)

The PlayStation and PSP runners (`ps1rt_runner`, `psprt_runner`) open one SDL3 window with an OpenGL 3.3 context (`sdl3/shell.cpp`), found as an installed SDL3, from `-DPS2RT_SDL3_SOURCE_DIR=` (built static inside the build) or with `-DPS2RT_FETCH_SDL3=ON`; without SDL3 they run headless. The PS2 runner still uses SDL2.

Settings come from `<data>/settings.toml`, the file the launcher and the overlay edit (the data folder is `$RECOMPLAUNCHER_DATA`): `[video] fullscreen, scale (1..6), filter ("nearest" or "linear")`, `[audio] volume (0..1), device`, `[overlay] language`, and the controls `[keys]` / `[pad]` (`up down left right south east west north l1 r1 l2 r2 start select`, names joined by `|`: SDL key names, and `A B X Y LB RB LT RT Start Back L3 R3 D-pad Up ... Left Stick Up ...` for the pad; a console ignores the controls it lacks). A missing file or key is the default; `--scale` and `--fullscreen` win over the file until the player changes that setting in the overlay. The file is read again once a second and after each change the overlay makes: the window size, full screen, filter, volume, sound device and bindings apply while the game runs. F11 toggles full screen, F9 swaps the disc (PS1), Escape quits.

The overlay is on when the runner has a manifest (`$TOREC_MANIFEST`: the game's `recomplauncher.json`, whose `config` and `settings` describe the pages) and was built with the overlay (`-DPS2RT_OVERLAY_DIR=<checkout of To-Recomp/overlay>`, found next to this checkout by default; `-DPS2RT_WITH_OVERLAY=OFF` builds without). Its Dear ImGui and nlohmann/json are downloaded, or taken from `FETCHCONTENT_SOURCE_DIR_IMGUI` and `FETCHCONTENT_SOURCE_DIR_NLOHMANN_JSON`. While it is open the game keeps running and sees a controller at rest; Restart starts the program again with the same arguments. `PS2RT_WINDOW_SHOT=DIR` writes the window (overlay included) as `DIR/shot-N.ppm` each time a file `DIR/shot` appears (a test aid). `tests/window_overlay.sh` drives the overlay with a controller made through `/dev/uinput`.
