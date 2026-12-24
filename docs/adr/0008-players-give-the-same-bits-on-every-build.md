# 0008. A player gives the same bits on every build

Status: accepted.

A cross-machine difference of a PSP picture (a sprite texel row one ulp away) came from the CI runner's compiler fusing `a + b * c` into an FMA. The same exposure exists for every float that reaches a picture, a sound or game state.

Decisions:

- `ps1rt` and `psprt` carry `-ffp-contract=off` (`/clang:-ffp-contract=off` for clang-cl) as a PUBLIC compile option: it reaches the generated game code (the inline FPU and VFPU operations), the tests and the players. `-ffast-math`, `-Ofast`, `-funsafe-math-optimizations`, `-fassociative-math`, `-ffp-contract=fast` and `/fp:fast` in `CMAKE_CXX_FLAGS` stop the configuration.
- The C library's `sin`, `cos`, `pow`, `exp2`, `log2` and `asin` are not used by anything that reaches the output: `psprt/src/detmath.hpp` computes them in double with `+ - * /` and exactly rounded operations only (GE lighting and mipmap level, VFPU, ATRAC3plus window and gain tables). The MDEC's IDCT table is a literal and its colour conversion multiplies into tables first, so no sum has a product to fuse with.
- Tests with fixed hashes pin the result: `ps1rt_test_fp_golden` (MDEC colour conversion over every chroma pair, MDEC streams, SPU), `psprt_test_fp_golden` (detmath, ATRAC3plus channel units, VFPU), the GE sweeps `psprt_test_ge_golden` and the lighting sweep of `psprt_test_ge_raster`, the H.264 streams. CI runs the whole suite in a default build and with `-march=x86-64-v3 -mfma` (gcc and clang); with the contraction flag removed those builds fail in the ATRAC3plus, VFPU, GE and MDEC hashes.
- The game-code CMake of `top-recomp` refuses to configure against a `ps2recomp` whose `ps1rt`/`psprt` lack the flag.

The PS2 runtime (`ps2rt`: VU, GS, SPU2) is not covered by this decision.
