cmake_minimum_required(VERSION 3.20)
project(ps2recomp VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(PS2RT_CMAKE_DIR "${CMAKE_CURRENT_LIST_DIR}/cmake")
include(${PS2RT_CMAKE_DIR}/Utf8Manifest.cmake)

add_library(ps2recomp STATIC src/elf.cpp src/r5900.cpp src/r3000.cpp src/allegrex.cpp src/psp_module.cpp src/analysis.cpp src/sdk.cpp src/codegen.cpp src/codegen_r3000.cpp src/codegen_allegrex.cpp)
target_include_directories(ps2recomp PUBLIC include)
if(MSVC)
  target_compile_options(ps2recomp PRIVATE /W4)
else()
  target_compile_options(ps2recomp PRIVATE -Wall -Wextra)
endif()

# The run-time library recompiled code links against: CPU state, memory map, integer/MMI/FPU/VU0 semantics, EE kernel.
file(GLOB PS2RT_SOURCES CONFIGURE_DEPENDS runtime/src/*.cpp)
add_library(ps2rt STATIC ${PS2RT_SOURCES})
target_include_directories(ps2rt PUBLIC runtime/include)
target_include_directories(ps2rt PRIVATE runtime/src)
find_package(Threads REQUIRED)
target_link_libraries(ps2rt PUBLIC Threads::Threads ${CMAKE_DL_LIBS})
if(MSVC)
  target_compile_options(ps2rt PRIVATE /W4)
else()
  target_compile_options(ps2rt PRIVATE -Wall -Wextra)
endif()

# Window, sound device and controller (SDL2). Used by the runner of a generated game when present. SDL2 is taken from the system or,
# with -DPS2RT_FETCH_SDL=ON, downloaded and built.
option(PS2RT_WITH_SDL "Build the SDL2 front-end" ON)
option(PS2RT_FETCH_SDL "Download SDL2 when it is not installed" OFF)
if(PS2RT_WITH_SDL)
  find_package(SDL2 CONFIG QUIET)
  if(NOT SDL2_FOUND AND PS2RT_FETCH_SDL)
    include(FetchContent)
    set(SDL_SHARED OFF CACHE BOOL "" FORCE)
    set(SDL_STATIC ON CACHE BOOL "" FORCE)
    set(SDL_TEST OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(SDL2 URL https://github.com/libsdl-org/SDL/releases/download/release-2.32.8/SDL2-2.32.8.tar.gz)
    FetchContent_MakeAvailable(SDL2)
  endif()
  set(PS2RT_SDL_TARGET "")
  if(TARGET SDL2::SDL2)
    set(PS2RT_SDL_TARGET SDL2::SDL2)
  elseif(TARGET SDL2::SDL2-static)
    set(PS2RT_SDL_TARGET SDL2::SDL2-static)
  elseif(TARGET SDL2-static)
    set(PS2RT_SDL_TARGET SDL2-static)
  endif()
  if(PS2RT_SDL_TARGET)
    add_library(ps2rt_sdl STATIC frontend/sdl_frontend.cpp)
    target_include_directories(ps2rt_sdl PUBLIC frontend)
    target_link_libraries(ps2rt_sdl PUBLIC ps2rt ${PS2RT_SDL_TARGET})
    message(STATUS "ps2recomp: SDL2 front-end enabled")
  else()
    message(STATUS "ps2recomp: SDL2 not found, the runner has no window (-DPS2RT_FETCH_SDL=ON downloads it)")
  endif()
endif()

# Window, sound device, controllers and settings overlay of the PS1 and PSP players (SDL3, OpenGL 3.3): sdl3/, one library for both runners (ps2rt_shell). SDL3 is
# found as an installed package (CMake config), or built from PS2RT_SDL3_SOURCE_DIR (static, in this build: what the release archive of top-recomp carries for
# Windows), or downloaded with -DPS2RT_FETCH_SDL3=ON. Without SDL3 the two runners have no window. The PS2 runner above stays on SDL2.
option(PS2RT_WITH_SDL3 "Build the SDL3 window of the PS1 and PSP runners" ON)
option(PS2RT_FETCH_SDL3 "Download SDL3 when it is not installed" OFF)
set(PS2RT_SDL3_SOURCE_DIR "" CACHE PATH "SDL3 sources to build static inside this build")
# The settings overlay (To-Recomp/overlay: Dear ImGui over the window, edits settings.toml from the game's recomplauncher.json). Found next to this checkout or at
# PS2RT_OVERLAY_DIR; without it, or with -DPS2RT_WITH_OVERLAY=OFF, the window has no menu and settings.toml is still read. Its Dear ImGui and nlohmann/json come
# from FETCHCONTENT_SOURCE_DIR_IMGUI and FETCHCONTENT_SOURCE_DIR_NLOHMANN_JSON when set (no download then: `top prepare` gives them), else are downloaded.
option(PS2RT_WITH_OVERLAY "Build the settings overlay into the PS1 and PSP windows" ON)
set(PS2RT_OVERLAY_DIR "${CMAKE_CURRENT_LIST_DIR}/../overlay" CACHE PATH "Path to the To-Recomp/overlay checkout")
set(PS2RT_SDL3_TARGET "")
if(PS2RT_WITH_SDL3)
  if(PS2RT_SDL3_SOURCE_DIR)
    set(SDL_SHARED OFF CACHE BOOL "" FORCE)
    set(SDL_STATIC ON CACHE BOOL "" FORCE)
    set(SDL_TEST_LIBRARY OFF CACHE BOOL "" FORCE)
    set(SDL_TESTS OFF CACHE BOOL "" FORCE)
    set(SDL_EXAMPLES OFF CACHE BOOL "" FORCE)
    add_subdirectory(${PS2RT_SDL3_SOURCE_DIR} sdl3-src EXCLUDE_FROM_ALL)
  elseif(NOT TARGET SDL3::SDL3 AND NOT TARGET SDL3::SDL3-static)
    find_package(SDL3 CONFIG QUIET)
    if(NOT SDL3_FOUND AND PS2RT_FETCH_SDL3)
      include(FetchContent)
      set(SDL_SHARED OFF CACHE BOOL "" FORCE)
      set(SDL_STATIC ON CACHE BOOL "" FORCE)
      set(SDL_TEST_LIBRARY OFF CACHE BOOL "" FORCE)
      set(SDL_TESTS OFF CACHE BOOL "" FORCE)
      set(SDL_EXAMPLES OFF CACHE BOOL "" FORCE)
      FetchContent_Declare(SDL3 URL https://github.com/libsdl-org/SDL/releases/download/release-3.2.28/SDL3-3.2.28.tar.gz)
      FetchContent_MakeAvailable(SDL3)
    endif()
  endif()
  foreach(candidate SDL3::SDL3 SDL3::SDL3-static SDL3::SDL3-shared)
    if(NOT PS2RT_SDL3_TARGET AND TARGET ${candidate})
      set(PS2RT_SDL3_TARGET ${candidate})
    endif()
  endforeach()
  if(PS2RT_SDL3_TARGET)
    add_library(ps2rt_shell STATIC sdl3/shell.cpp sdl3/settings.cpp)
    target_include_directories(ps2rt_shell PUBLIC sdl3)
    target_compile_features(ps2rt_shell PRIVATE cxx_std_20)  # the overlay's headers
    target_link_libraries(ps2rt_shell PUBLIC ${PS2RT_SDL3_TARGET})
    if(MSVC AND CMAKE_CXX_COMPILER_ID MATCHES "Clang")
      target_compile_definitions(ps2rt_shell PRIVATE __PRFCHWINTRIN_H)  # SDL's headers include intrin.h; recent clang already has it
    endif()
    set(PS2RT_OVERLAY_ON OFF)
    if(PS2RT_WITH_OVERLAY AND EXISTS ${PS2RT_OVERLAY_DIR}/CMakeLists.txt)
      add_library(torecomp_sdl3 INTERFACE)
      target_link_libraries(torecomp_sdl3 INTERFACE ${PS2RT_SDL3_TARGET})
      set(TOREC_OVERLAY_TESTS OFF CACHE BOOL "" FORCE)
      set(TOREC_OVERLAY_UI ON CACHE BOOL "" FORCE)
      add_subdirectory(${PS2RT_OVERLAY_DIR} overlay EXCLUDE_FROM_ALL)
      target_link_libraries(ps2rt_shell PUBLIC torecomp_overlay)
      target_compile_definitions(ps2rt_shell PRIVATE PS2RT_OVERLAY)
      set(PS2RT_OVERLAY_ON ON)
      message(STATUS "ps2recomp: SDL3 window with the settings overlay (${PS2RT_OVERLAY_DIR})")
    else()
      message(STATUS "ps2recomp: SDL3 window without the settings overlay")
    endif()
  else()
    message(STATUS "ps2recomp: SDL3 not found, the PS1 and PSP runners have no window (-DPS2RT_FETCH_SDL3=ON downloads it)")
  endif()
endif()

# What a player sees and hears must not depend on the CPU or the compiler the player was built with. a*b+c fused into one rounding (FMA: x86-64-v3 and
# later, arm64, -march=native; clang fuses within a statement by default, gcc across statements) gives other texel and edge positions, MDEC colours
# and decoded sound than two roundings; so does any -ffast-math. ps1rt, psprt and with them the generated game code (the inline FPU/VFPU operations of
# ops.hpp) never contract: PUBLIC. The C library's sin, cos, pow, exp2 and log2 differ between platforms: psprt/src/detmath.hpp.
foreach(flags CMAKE_C_FLAGS CMAKE_CXX_FLAGS CMAKE_C_FLAGS_RELEASE CMAKE_CXX_FLAGS_RELEASE CMAKE_C_FLAGS_RELWITHDEBINFO CMAKE_CXX_FLAGS_RELWITHDEBINFO)
  if("${${flags}}" MATCHES "(-ffast-math|-Ofast|-funsafe-math-optimizations|-fassociative-math|-ffp-contract=fast|/fp:fast)")
    message(FATAL_ERROR "${flags} contains '${CMAKE_MATCH_1}': the pictures and sound would depend on the build (see CMakeLists.txt, FP options)")
  endif()
endforeach()
if(MSVC AND CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
  set(PLAYER_FP_OPTIONS /clang:-ffp-contract=off)
elseif(NOT MSVC)
  set(PLAYER_FP_OPTIONS -ffp-contract=off)
endif()

# ps1rt: run-time library of recompiled PlayStation 1 programs (machine, devices, BIOS HLE, dispatcher). One test program per
# ps1rt/tests/test_*.cpp.
file(GLOB PS1RT_SOURCES CONFIGURE_DEPENDS ps1rt/src/*.cpp)
add_library(ps1rt STATIC ${PS1RT_SOURCES})
target_include_directories(ps1rt PUBLIC ps1rt/include)
target_include_directories(ps1rt PRIVATE ps1rt/src)
target_link_libraries(ps1rt PUBLIC Threads::Threads)
if(MSVC)
  target_compile_options(ps1rt PRIVATE /W4)
else()
  target_compile_options(ps1rt PRIVATE -Wall -Wextra)
endif()
target_compile_options(ps1rt PUBLIC ${PLAYER_FP_OPTIONS})  # PUBLIC: the generated game code and the tests are compiled with it too

# psprt: run-time library of recompiled PSP programs (memory, kernel HLE, GE, VFPU, dispatcher). One test program per psprt/tests/test_*.cpp.
file(GLOB PSPRT_SOURCES CONFIGURE_DEPENDS psprt/src/*.cpp)
add_library(psprt STATIC ${PSPRT_SOURCES})
target_include_directories(psprt PUBLIC psprt/include)
target_include_directories(psprt PRIVATE psprt/src)
target_link_libraries(psprt PUBLIC Threads::Threads ps2recomp ps2rt)
if(MSVC)
  target_compile_options(psprt PRIVATE /W4)
  if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "Clang")  # clang-cl also sets MSVC but is not affected by the CL.exe crash; unoptimised it made the GE and the interpreter far too slow
    target_compile_options(psprt PRIVATE /Od)  # CL.exe 14.52 crashes (0xC0000005) optimising one of the psprt sources; no optimisation avoids it
  endif()
else()
  target_compile_options(psprt PRIVATE -Wall -Wextra)
endif()
target_compile_options(psprt PUBLIC ${PLAYER_FP_OPTIONS})  # PUBLIC: the generated game code (inline ops of the FPU and VFPU) and the tests are compiled with it too
include(CTest)  # BUILD_TESTING is defined by CTest: this block comes before the later include
if(BUILD_TESTING)
  file(GLOB PSPRT_TESTS CONFIGURE_DEPENDS psprt/tests/test_*.cpp)
  foreach(t ${PSPRT_TESTS})
    get_filename_component(tname ${t} NAME_WE)
    add_executable(psprt_${tname} ${t})
    target_link_libraries(psprt_${tname} PRIVATE psprt)
    target_include_directories(psprt_${tname} PRIVATE psprt/src)
    add_test(NAME psprt_${tname} COMMAND psprt_${tname})
  endforeach()
  # The rasteriser draws the bands of a large primitive on worker threads: the golden sweep must give the same pictures with every number of them
  # (a size of 1 pixel sends every primitive of 8 rows or more through the pool).
  foreach(n 2 4)
    add_test(NAME psprt_test_ge_golden_threads${n} COMMAND psprt_test_ge_golden)
    set_tests_properties(psprt_test_ge_golden_threads${n} PROPERTIES ENVIRONMENT "PSPRT_GE_THREADS=${n};PSPRT_GE_PAR_MIN=1")
  endforeach()
  # The SIMD row kernels must give the pictures of the scalar code: the same sweep with them off.
  add_test(NAME psprt_test_ge_golden_scalar COMMAND psprt_test_ge_golden)
  set_tests_properties(psprt_test_ge_golden_scalar PROPERTIES ENVIRONMENT "PSPRT_GE_SCALAR=1")
endif()

# The runner of a generated PSP game (see psprt/runner/runner.hpp): link it with the generated library and call psprt::run_game().
add_library(psprt_runner STATIC psprt/runner/runner.cpp)
target_include_directories(psprt_runner PUBLIC psprt/runner)
target_link_libraries(psprt_runner PUBLIC psprt)
if(PS2RT_SDL3_TARGET)
  target_sources(psprt_runner PRIVATE psprt/runner/sdl_frontend.cpp)
  target_compile_definitions(psprt_runner PUBLIC PSPRT_SDL)
  target_link_libraries(psprt_runner PUBLIC ps2rt_shell)
endif()
if(BUILD_TESTING)
  add_executable(ps2rt_settings_tests tests/test_settings.cpp sdl3/settings.cpp)
  target_include_directories(ps2rt_settings_tests PRIVATE sdl3)
  add_test(NAME ps2rt_settings_tests COMMAND ps2rt_settings_tests)
  add_executable(ps2rt_state_file_tests tests/test_state_file.cpp)
  target_link_libraries(ps2rt_state_file_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_state_file_tests COMMAND ps2rt_state_file_tests)
  add_executable(ps2rt_state_jobs_tests tests/test_state_jobs.cpp)
  target_link_libraries(ps2rt_state_jobs_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_state_jobs_tests COMMAND ps2rt_state_jobs_tests)
endif()
if(BUILD_TESTING AND PS2RT_SDL3_TARGET)
  # A virtual game controller through the real SDL front end (offscreen video driver with EGL, dummy audio driver; skipped without a GL context).
  add_executable(psprt_frontend_tests tests/test_psp_frontend.cpp)
  target_link_libraries(psprt_frontend_tests PRIVATE psprt_runner)
  target_include_directories(psprt_frontend_tests PRIVATE psprt/runner)
  add_test(NAME psprt_frontend_tests COMMAND psprt_frontend_tests)
  set_tests_properties(psprt_frontend_tests PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 60)
  # The overlay in that window, driven by a controller made through /dev/uinput that SDL's evdev backend opens (skipped without access to it).
  if(PS2RT_OVERLAY_ON AND UNIX AND NOT APPLE)
    add_executable(ps2rt_shell_overlay_test tests/test_shell_overlay.cpp)
    target_link_libraries(ps2rt_shell_overlay_test PRIVATE ps2rt_shell)
    add_test(NAME ps2rt_window_overlay COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/tests/window_overlay.sh $<TARGET_FILE:ps2rt_shell_overlay_test>
             ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/overlay-manifest.json)
    set_tests_properties(ps2rt_window_overlay PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 120)
  endif()
endif()

# The runner of a generated PS1 game (headless; see ps1rt/runner/runner.hpp): link it with the generated library and call run_game().
add_library(ps1rt_runner STATIC ps1rt/runner/runner.cpp)
target_include_directories(ps1rt_runner PUBLIC ps1rt/runner)
target_link_libraries(ps1rt_runner PUBLIC ps1rt ps2rt)
if(PS2RT_SDL3_TARGET)
  target_sources(ps1rt_runner PRIVATE ps1rt/runner/sdl_frontend.cpp)
  target_compile_definitions(ps1rt_runner PUBLIC PS1RT_SDL)
  target_link_libraries(ps1rt_runner PUBLIC ps2rt_shell)
endif()

add_executable(ps2-analyze tools/ps2_analyze.cpp)
target_link_libraries(ps2-analyze PRIVATE ps2recomp ps2rt)
ps2rt_utf8_manifest(ps2-analyze)
add_executable(ps2-gen tools/ps2_gen.cpp)
target_link_libraries(ps2-gen PRIVATE ps2recomp ps2rt)
ps2rt_utf8_manifest(ps2-gen)
add_executable(psp-gen tools/psp_gen.cpp)
target_link_libraries(psp-gen PRIVATE ps2recomp ps2rt)
add_executable(psp-movie-audio tools/psp_movie_audio.cpp)
target_link_libraries(psp-movie-audio PRIVATE psprt)
target_include_directories(psp-movie-audio PRIVATE psprt/src)
add_executable(ps2-replay tools/ps2_replay.cpp tests/vu1_ref/ref_vu1_core.cpp tests/vu1_ref/ref_vu1_lower.cpp tests/vu1_ref/ref_vu1_upper.cpp
               tests/vu1_ref/ref_vu1_efu.cpp)
target_link_libraries(ps2-replay PRIVATE ps2rt)
target_include_directories(ps2-replay PRIVATE runtime/src tests/vu1_ref)
add_executable(ps2-memcard tools/ps2_memcard.cpp)
target_link_libraries(ps2-memcard PRIVATE ps2rt)
ps2rt_utf8_manifest(ps2-memcard)
add_executable(ps1-gen tools/ps1_gen.cpp)
target_link_libraries(ps1-gen PRIVATE ps2recomp ps2rt)

include(CTest)
if(BUILD_TESTING)
  file(GLOB PS1RT_TESTS CONFIGURE_DEPENDS ps1rt/tests/test_*.cpp)
  foreach(t ${PS1RT_TESTS})
    get_filename_component(tname ${t} NAME_WE)
    add_executable(ps1rt_${tname} ${t})
    target_link_libraries(ps1rt_${tname} PRIVATE ps1rt)
    add_test(NAME ps1rt_${tname} COMMAND ps1rt_${tname})
  endforeach()
  # End to end for the PSP: the synthetic program runs as generated code and in the interpreter.
  set(E2E_PSP_DIR ${CMAKE_CURRENT_BINARY_DIR}/e2e_psp)
  add_executable(e2e_psp_program tests/e2e_psp_program.cpp)
  target_link_libraries(e2e_psp_program PRIVATE ps2recomp)
  add_custom_command(OUTPUT ${E2E_PSP_DIR}/e2e.elf
    COMMAND ${CMAKE_COMMAND} -E make_directory ${E2E_PSP_DIR}
    COMMAND e2e_psp_program ${E2E_PSP_DIR}/e2e.elf
    DEPENDS e2e_psp_program)
  add_custom_command(OUTPUT ${E2E_PSP_DIR}/game/game.hpp ${E2E_PSP_DIR}/game/game_000.cpp ${E2E_PSP_DIR}/game/game_table.cpp
    COMMAND psp-gen ${E2E_PSP_DIR}/e2e.elf ${E2E_PSP_DIR}/game
    DEPENDS psp-gen ${E2E_PSP_DIR}/e2e.elf)
  add_executable(psp_e2e tests/e2e_psp_run.cpp ${E2E_PSP_DIR}/game/game_000.cpp ${E2E_PSP_DIR}/game/game_table.cpp)
  target_include_directories(psp_e2e PRIVATE ${E2E_PSP_DIR}/game tests)
  target_link_libraries(psp_e2e PRIVATE psprt)
  add_test(NAME psp_e2e COMMAND psp_e2e ${E2E_PSP_DIR}/e2e.elf)

  add_executable(psp_tests tests/test_psp.cpp)
  target_link_libraries(psp_tests PRIVATE ps2recomp)
  add_test(NAME psp_tests COMMAND psp_tests)
  add_executable(ps2recomp_tests tests/test_main.cpp)
  target_link_libraries(ps2recomp_tests PRIVATE ps2recomp)
  add_test(NAME ps2recomp_tests COMMAND ps2recomp_tests)
  add_executable(ps2rt_tests tests/test_runtime.cpp)
  target_link_libraries(ps2rt_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_tests COMMAND ps2rt_tests)
  add_executable(ps2rt_kernel_tests tests/test_kernel.cpp)
  target_link_libraries(ps2rt_kernel_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_kernel_tests COMMAND ps2rt_kernel_tests)

  add_executable(ps2rt_iop_tests tests/test_iop.cpp)
  target_link_libraries(ps2rt_iop_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_iop_tests COMMAND ps2rt_iop_tests)
  add_executable(ps2rt_memcard_tests tests/test_memcard.cpp)
  target_link_libraries(ps2rt_memcard_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_memcard_tests COMMAND ps2rt_memcard_tests)
  add_executable(ps2rt_gs_tests tests/test_gs.cpp)
  target_include_directories(ps2rt_gs_tests PRIVATE runtime/src)
  target_link_libraries(ps2rt_gs_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_gs_tests COMMAND ps2rt_gs_tests)
  set_tests_properties(ps2rt_gs_tests PROPERTIES TIMEOUT 600)  # a lost wake-up in the row pool shows as a hang
  add_executable(ps2rt_vu1_engine_tests tests/test_vu1_engines.cpp tests/vu1_ref/ref_vu1_core.cpp tests/vu1_ref/ref_vu1_lower.cpp
                 tests/vu1_ref/ref_vu1_upper.cpp tests/vu1_ref/ref_vu1_efu.cpp)
  target_include_directories(ps2rt_vu1_engine_tests PRIVATE runtime/src tests/vu1_ref)
  target_link_libraries(ps2rt_vu1_engine_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_vu1_engine_tests COMMAND ps2rt_vu1_engine_tests)
  add_executable(ps2rt_speed_tests tests/test_speed.cpp)
  target_link_libraries(ps2rt_speed_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_speed_tests COMMAND ps2rt_speed_tests)
  add_executable(ps2rt_spin_tests tests/test_spin.cpp)
  target_link_libraries(ps2rt_spin_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_spin_tests COMMAND ps2rt_spin_tests)
  add_executable(ps2rt_gs_gl_tests tests/test_gs_gl.cpp)
  target_include_directories(ps2rt_gs_gl_tests PRIVATE runtime/src)
  target_link_libraries(ps2rt_gs_gl_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_gs_gl_tests COMMAND ps2rt_gs_gl_tests)
  add_executable(ps2rt_ipu_tests tests/test_ipu.cpp)
  target_link_libraries(ps2rt_ipu_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_ipu_tests COMMAND ps2rt_ipu_tests)
  add_executable(ps2rt_hardware_tests tests/test_hardware.cpp)
  target_link_libraries(ps2rt_hardware_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_hardware_tests COMMAND ps2rt_hardware_tests)
  add_executable(ps2rt_vu1_tests tests/test_vu1.cpp)
  target_link_libraries(ps2rt_vu1_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_vu1_tests COMMAND ps2rt_vu1_tests)
  if(TARGET ps2rt_sdl)
    add_executable(ps2rt_frontend_tests tests/test_frontend.cpp)
    target_link_libraries(ps2rt_frontend_tests PRIVATE ps2rt_sdl)
    add_test(NAME ps2rt_frontend_tests COMMAND ps2rt_frontend_tests)
    # The front end with a controller made through /dev/uinput that SDL's evdev backend opens (skipped without access to it).
    if(UNIX AND NOT APPLE)
      add_executable(ps2rt_frontend_uinput tests/test_frontend_uinput.cpp)
      target_link_libraries(ps2rt_frontend_uinput PRIVATE ps2rt_sdl)
      add_test(NAME ps2rt_window_pad COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/tests/window_pad.sh $<TARGET_FILE:ps2rt_frontend_uinput>)
      set_tests_properties(ps2rt_window_pad PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 60)
    endif()
  endif()
  add_executable(ps2rt_vu1_async_tests tests/test_vu1_async.cpp)
  target_link_libraries(ps2rt_vu1_async_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_vu1_async_tests COMMAND ps2rt_vu1_async_tests)
  add_executable(ps2rt_input_script_tests tests/test_input_script.cpp)
  target_link_libraries(ps2rt_input_script_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_input_script_tests COMMAND ps2rt_input_script_tests)
  add_executable(ps2rt_guest_log_tests tests/test_guest_log.cpp)
  target_link_libraries(ps2rt_guest_log_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_guest_log_tests COMMAND ps2rt_guest_log_tests)
  add_executable(ps2rt_spu2_tests tests/test_spu2.cpp)
  target_link_libraries(ps2rt_spu2_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_spu2_tests COMMAND ps2rt_spu2_tests)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_iopcpu.cpp)
    add_executable(ps2rt_iopcpu_tests tests/test_iopcpu.cpp)
    target_link_libraries(ps2rt_iopcpu_tests PRIVATE ps2rt)
    add_test(NAME ps2rt_iopcpu_tests COMMAND ps2rt_iopcpu_tests)
  endif()

  # scripts/speed-run.sh against a stand-in runner.
  find_program(PS2RT_BASH_SPEED bash)
  if(PS2RT_BASH_SPEED AND NOT WIN32)
    add_test(NAME ps2_speed_run_script COMMAND ${PS2RT_BASH_SPEED} ${CMAKE_CURRENT_SOURCE_DIR}/tests/speed_run_test.sh ${CMAKE_CURRENT_SOURCE_DIR})
  endif()

  find_program(PS2RT_PYTHON NAMES python3 python)
  if(PS2RT_PYTHON)
    add_test(NAME ps2_wav_check COMMAND ${PS2RT_PYTHON} ${CMAKE_CURRENT_SOURCE_DIR}/tests/wav_check_test.py ${CMAKE_CURRENT_SOURCE_DIR})
  endif()

  # scripts/scratch-build.sh up to the configured project (no compile), on the end-to-end executable.
  find_program(PS2RT_BASH bash)
  if(PS2RT_BASH AND NOT WIN32)
    add_test(NAME ps2_scratch_build COMMAND ${PS2RT_BASH} ${CMAKE_CURRENT_SOURCE_DIR}/tests/scratch_build_test.sh ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR}/e2e/e2e.elf $<TARGET_FILE:ps2-gen>)
    set_tests_properties(ps2_scratch_build PROPERTIES DEPENDS ps2_e2e)
  endif()

  # End to end: build a synthetic executable, translate it with ps2-gen, compile the result against ps2rt and run it.
  set(E2E_DIR ${CMAKE_CURRENT_BINARY_DIR}/e2e)
  add_executable(e2e_program tests/e2e_program.cpp)
  add_custom_command(OUTPUT ${E2E_DIR}/e2e.elf
    COMMAND e2e_program ${E2E_DIR}/e2e.elf
    DEPENDS e2e_program)
  add_custom_command(OUTPUT ${E2E_DIR}/game/game.hpp ${E2E_DIR}/game/game_000.cpp ${E2E_DIR}/game/game_table.cpp
    COMMAND ps2-gen ${E2E_DIR}/e2e.elf ${E2E_DIR}/game
    DEPENDS ps2-gen ${E2E_DIR}/e2e.elf)
  add_executable(ps2_e2e tests/e2e_run.cpp ${E2E_DIR}/game/game_000.cpp ${E2E_DIR}/game/game_table.cpp)
  target_include_directories(ps2_e2e PRIVATE ${E2E_DIR}/game)
  target_link_libraries(ps2_e2e PRIVATE ps2rt ps2recomp)
  add_test(NAME ps2_e2e COMMAND ps2_e2e ${E2E_DIR}/e2e.elf)

  # The generated runner on a program that faults while --control is blocked in `run`: it must print why and end, not hang.
  add_custom_command(OUTPUT ${E2E_DIR}/fault.elf
    COMMAND e2e_program --fault ${E2E_DIR}/fault.elf
    DEPENDS e2e_program)
  add_custom_command(OUTPUT ${E2E_DIR}/fault/game.hpp ${E2E_DIR}/fault/game_000.cpp ${E2E_DIR}/fault/game_table.cpp ${E2E_DIR}/fault/game_main.cpp
    COMMAND ps2-gen ${E2E_DIR}/fault.elf ${E2E_DIR}/fault
    DEPENDS ps2-gen ${E2E_DIR}/fault.elf)
  add_executable(ps2_fault_run ${E2E_DIR}/fault/game_main.cpp ${E2E_DIR}/fault/game_000.cpp ${E2E_DIR}/fault/game_table.cpp)
  target_include_directories(ps2_fault_run PRIVATE ${E2E_DIR}/fault)
  target_link_libraries(ps2_fault_run PRIVATE ps2rt ps2recomp)
  add_test(NAME ps2_runner_fault_control COMMAND ps2_fault_run ${E2E_DIR}/fault.elf --headless --control ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/run.flow)
  set_tests_properties(ps2_runner_fault_control PROPERTIES PASS_REGULAR_EXPRESSION "stopped: " TIMEOUT 60)

  # ps2-gen --store-pc: every store records its own address in Cpu::pc_hint (the store watch's report).
  set(E2ESP_DIR ${CMAKE_CURRENT_BINARY_DIR}/e2e_storepc)
  add_executable(e2e_storepc_program tests/e2e_storepc_program.cpp)
  add_custom_command(OUTPUT ${E2ESP_DIR}/e2e.elf
    COMMAND e2e_storepc_program ${E2ESP_DIR}/e2e.elf
    DEPENDS e2e_storepc_program)
  add_custom_command(OUTPUT ${E2ESP_DIR}/game/game.hpp ${E2ESP_DIR}/game/game_000.cpp ${E2ESP_DIR}/game/game_table.cpp
    COMMAND ps2-gen ${E2ESP_DIR}/e2e.elf ${E2ESP_DIR}/game --store-pc
    DEPENDS ps2-gen ${E2ESP_DIR}/e2e.elf)
  add_executable(ps2_e2e_storepc tests/e2e_storepc_run.cpp ${E2ESP_DIR}/game/game_000.cpp ${E2ESP_DIR}/game/game_table.cpp)
  target_include_directories(ps2_e2e_storepc PRIVATE ${E2ESP_DIR}/game)
  target_link_libraries(ps2_e2e_storepc PRIVATE ps2rt ps2recomp)
  add_test(NAME ps2_e2e_storepc COMMAND ps2_e2e_storepc ${E2ESP_DIR}/e2e.elf)

  # The same for the PlayStation 1: the synthetic PS-X EXE runs in the interpreter and as code generated by ps1-gen, and the machine
  # states must match.
  set(E2E1_DIR ${CMAKE_CURRENT_BINARY_DIR}/e2e_ps1)
  add_executable(e2e_ps1_program tests/e2e_ps1_program.cpp)
  add_custom_command(OUTPUT ${E2E1_DIR}/e2e.exe
    COMMAND e2e_ps1_program ${E2E1_DIR}/e2e.exe
    DEPENDS e2e_ps1_program)
  add_custom_command(OUTPUT ${E2E1_DIR}/game/game.hpp ${E2E1_DIR}/game/game_000.cpp ${E2E1_DIR}/game/game_table.cpp
    COMMAND ps1-gen ${E2E1_DIR}/e2e.exe ${E2E1_DIR}/game
    DEPENDS ps1-gen ${E2E1_DIR}/e2e.exe)
  add_executable(ps1_e2e tests/e2e_ps1_run.cpp ${E2E1_DIR}/game/game_000.cpp ${E2E1_DIR}/game/game_table.cpp)
  target_include_directories(ps1_e2e PRIVATE ${E2E1_DIR}/game)
  target_link_libraries(ps1_e2e PRIVATE ps1rt)
  add_test(NAME ps1_e2e COMMAND ps1_e2e ${E2E1_DIR}/e2e.exe)

  # Overlays of a PlayStation 1 program: a code slot in the executable, a second image for it and an overlay in another window; the
  # test loads them as the game does and checks which code runs (tests/e2e_ps1_overlay_run.cpp).
  set(E2E1O_DIR ${CMAKE_CURRENT_BINARY_DIR}/e2e_ps1_overlay)
  add_executable(e2e_ps1_overlay_program tests/e2e_ps1_overlay_program.cpp)
  add_custom_command(OUTPUT ${E2E1O_DIR}/e2e.exe ${E2E1O_DIR}/slot2.bin ${E2E1O_DIR}/eng.bin
    COMMAND e2e_ps1_overlay_program ${E2E1O_DIR}
    DEPENDS e2e_ps1_overlay_program)
  set(E2E1O_SOURCES game.hpp game_000.cpp game_table.cpp ov_slot0_000.cpp ov_slot0_table.cpp ov_slot2_000.cpp ov_slot2_table.cpp ov_eng_000.cpp ov_eng_table.cpp)
  set(E2E1O_GENERATED)
  foreach(f ${E2E1O_SOURCES})
    list(APPEND E2E1O_GENERATED ${E2E1O_DIR}/game/${f})
  endforeach()
  add_custom_command(OUTPUT ${E2E1O_GENERATED}
    COMMAND ps1-gen ${E2E1O_DIR}/e2e.exe ${E2E1O_DIR}/game --slot slot0=0x80010400-0x80010500
            --overlay slot2=${E2E1O_DIR}/slot2.bin@0x80010400 --overlay eng=${E2E1O_DIR}/eng.bin@0x80020000
    DEPENDS ps1-gen ${E2E1O_DIR}/e2e.exe ${E2E1O_DIR}/slot2.bin ${E2E1O_DIR}/eng.bin)
  set(E2E1O_CPP ${E2E1O_GENERATED})
  list(FILTER E2E1O_CPP INCLUDE REGEX "\\.cpp$")
  add_executable(ps1_overlay_e2e tests/e2e_ps1_overlay_run.cpp ${E2E1O_CPP})
  target_include_directories(ps1_overlay_e2e PRIVATE ${E2E1O_DIR}/game)
  target_link_libraries(ps1_overlay_e2e PRIVATE ps1rt)
  add_test(NAME ps1_overlay_e2e COMMAND ps1_overlay_e2e ${E2E1O_DIR}/e2e.exe ${E2E1O_DIR}/slot2.bin ${E2E1O_DIR}/eng.bin)
endif()
