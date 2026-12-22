# 0005: A pluggable GS backend and an OpenGL 3.3 host backend

Status: accepted; `--gs software` stays the default.

## Context

The GS (`runtime/src/gs*.cpp`) is a register file, a vertex queue, image transfers and a software rasterizer, driven by the GIF on a thread of its own. M12 measured it at about half of the process's samples. The 3DS runner has a host GPU backend ([tools ADR 0006](https://github.com/To-Recomp/tools/blob/main/docs/adr/0006-host-gpu-backend.md)); the same split is wanted here.

What the title asks of the GS (`PS2RT_GS_FEATURES=1`, 392 s of the US scripted run, 204 M primitives): 83 % triangle strips of one state (CT32 frame, Z16S depth, T8 or T4 CLUT texture, STQ, bilinear, alpha test `A >= 1` with AFAIL = FB_ONLY, blend `(Cs-Cd)*As+Cd`, fog, FBA), 8 % sprites (region-clamp CT32 blits that blend with the destination alpha as the factor or copy the frame), triangle fans for effects; no points, lines, dithering, destination alpha test or 24-bit frames.

## Decision

1. **The seam** is `GsBackend` (`gs_backend.hpp`): the Gs decodes registers, assembles primitives (strips and fans arrive as triangles) and runs transfers; a backend draws one primitive (`draw`, which may refuse) and keeps local memory the source of truth through two calls: `read_memory(lo, hi)` (something is about to read these bytes: make them current) and `write_memory(lo, hi)` (something wrote them: forget your pictures of them). Transfers, local copies, the display read circuits, `vram()`, state saves and the software fallback all go through them. The software rasterizer is the reference and the fallback for what a backend refuses (`dispatch_backend`: read what the primitive touches, draw in software, announce what changed). `Gs::set_shadow` forwards everything to a second Gs with its own memory and backend; `compare_shadow` then compares the buffers drawn into (`--gs-compare`).
2. **OpenGL 3.3 core, no link-time dependency.** `gs_gl_api.hpp` declares the entry points used and loads them from an EGL surfaceless context created at run time (`gs_gl_ctx.cpp`, `dlopen("libEGL.so.1")`, Linux and BSD; elsewhere the backend reports itself unavailable). The context is made current by `begin()`/`end()` around each entry point, so any thread can use it one at a time.
3. **Surfaces** are host textures (RGBA8 colour, D32F depth) keyed by (kind, format, address, width), as tall as what was drawn (rows in steps of a page row). State is kept **per 8 KiB page**: *dirty* (the host picture is newer) and *stale* (local memory is newer). A draw marks the pages of its box dirty; `read_memory` writes back only the dirty pages it covers, in runs; `write_memory` marks pages stale and drops their dirty state; before a primitive draws, the pages of its box that another surface over the same memory holds newer, or that are stale, are written back / read in. This is what lets the title's Z buffer memory hold textures while the Z buffer is in use.
4. **Textures** are decoded from local memory on first use (T8/T4/T8H/T4HL/T4HH through the CLUT as it is then; CT24/CT16 with TEXA) into RGBA8 and cached by (address, width, format, size, CLUT hash, TEXA) against a per-page write counter; a CT32 texture that is a host surface of the same geometry is sampled in place (render to texture), unless it is the frame being drawn.
5. **One shader** does texturing (all wrap modes, nearest and the GS's 4 bit bilinear weights, LOD selection between the two filters, no mipmaps), the four texture functions, fog, the alpha test and the output formats (CT32, CT24, CT16 quantised). Blending is fixed function when the equation maps to it (dual-source blending carries `As/128`); the rest (destination alpha as the factor, PABE, wrapping colour clamp, a fixed alpha above 128) is computed in the shader with the GS's integer arithmetic against a copy of the frame under the primitive (one primitive per batch).
6. **Refused (software draws it):** points and lines, the destination alpha test, dithering, partial frame masks, alpha-fail modes other than KEEP and FB_ONLY with a blend a failing pixel (alpha 0) leaves unchanged, a texture that is the frame being drawn, a frame that aliases its own depth buffer. Counted by reason in the exit summary.

## Measured

Same input, two implementations (`ps2-replay gs FILE --backend software|gl`, then `--compare`; four windows of the US run captured with `--capture-gs`, 6 to 8 M ops each; this machine: Ryzen 7 9800X3D with its iGPU, Mesa 26.3.2, load average 8 to 14):

| Window (guest s) | scene | software | gl | buffers equal / within 2 / within 8 / further |
|---|---|---|---|---|
| 80 | title screen | 1.2 s | 2.4 s | 78 / 11 / 6 / 5 % |
| 112 | movie (image uploads) | 0.5 s | 0.7 to 1.4 s | 100 / 0 / 0 / 0 % (hash equal) |
| 250 | bedroom | 1.6 s | 1.4 s | 96 / 2 / 0.4 / 0.9 % |
| 380 | courtyard walk | 1.3 s | 2.0 s | 88 / 9 / 2 / 0.9 % |

Tests (`ps2rt_gs_gl_tests`, run on radeonsi and llvmpipe): flat primitives, strips, sprites, depth test and the random scenes without textures or blending are byte for byte; nearest textures differ on far less than 0.03 % of the bytes (pixels on edges); bilinear, blending and fog within a few levels.

Whole run (`--stop-at 400`, three runs each, the machine shared): see toa-recomp `docs/platforms.md` (M13). The host backend burns about 40 % less CPU (user time 580 to 640 s against 950 to 1010 s) but the wall time is longer in the courtyard: the GS thread's cost there is texture decoding (a texture whose pages the host drew into), write-backs of pages shared with other surfaces and the primitives still refused.

## Consequences

- `--gs software` is the default until the host backend is both closer to the reference and faster. The picture differs by edge pixels, texture filter rounding, blend rounding (floating point factors) and Z precision (32 bit Z is a float, Z16 is exact).
- What would make it faster, in the order the profiles show them: decode texture pages once per page version instead of per texture (T8 decode is the top item in the courtyard), keep render-target textures in place when they are sampled at an offset inside a larger surface, a thread of its own for the context so that the GS thread never waits for a write-back, and replacing the CPU swizzle in write-back by a GPU pass.
- Not done: presenting on the host (the window still reads the frame through local memory), mipmaps and AA1 (as in the reference), points and lines.
