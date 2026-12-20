cmake_minimum_required(VERSION 3.20)
project(ps2recomp VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(ps2recomp STATIC src/elf.cpp src/r5900.cpp src/analysis.cpp src/sdk.cpp src/codegen.cpp)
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
target_link_libraries(ps2rt PUBLIC Threads::Threads)
if(MSVC)
  target_compile_options(ps2rt PRIVATE /W4)
else()
  target_compile_options(ps2rt PRIVATE -Wall -Wextra)
endif()

add_executable(ps2-analyze tools/ps2_analyze.cpp)
target_link_libraries(ps2-analyze PRIVATE ps2recomp)
add_executable(ps2-gen tools/ps2_gen.cpp)
target_link_libraries(ps2-gen PRIVATE ps2recomp)

include(CTest)
if(BUILD_TESTING)
  add_executable(ps2recomp_tests tests/test_main.cpp)
  target_link_libraries(ps2recomp_tests PRIVATE ps2recomp)
  add_test(NAME ps2recomp_tests COMMAND ps2recomp_tests)
  add_executable(ps2rt_tests tests/test_runtime.cpp)
  target_link_libraries(ps2rt_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_tests COMMAND ps2rt_tests)
  add_executable(ps2rt_kernel_tests tests/test_kernel.cpp)
  target_link_libraries(ps2rt_kernel_tests PRIVATE ps2rt)
  add_test(NAME ps2rt_kernel_tests COMMAND ps2rt_kernel_tests)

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
endif()
