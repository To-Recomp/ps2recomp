#!/usr/bin/env bash
# Scratch build of a recompiled PS2 game from the player's own disc image. Game-agnostic.
#
#   scripts/scratch-build.sh --work DIR (--iso GAME.ISO --config GAME.cfg | --elf GAME.ELF) [--jobs N] [--no-build] [--build-type T] [--ps2-gen PATH] [--store-watch] [--cmake ARG]...
#
# Under DIR it builds ps2-gen (tools-build/), translates the executable and overlays (gen/), writes a CMake project that adds this
# checkout and the generated code (proj/), and builds the runner `game_run` (build/) with `nice -n 19 ionice -c3`. Nothing is
# written inside the repository. The generated sources are a translation of the player's executable: keep DIR outside any git tree
# and delete it when done. With --store-watch the code is generated with --store-pc and built with PS2RT_STORE_WATCH (slower; for `game_run --watch-store`). Each --cmake ARG goes to the configure step (`--cmake -DSDL2_DIR=DIR` or `--cmake -DPS2RT_FETCH_SDL=ON`: without SDL2 the runner has no window and runs as if headless). Prints the path of `game_run` on the last line. --no-build stops after configuring.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cmake_args=() gen_tool="" watch=0 work="" iso="" cfg="" elf="" jobs=4 build=1 type=Release
while [ $# -gt 0 ]; do
  case "$1" in
    --work) work="$2"; shift 2 ;;
    --iso) iso="$2"; shift 2 ;;
    --config) cfg="$2"; shift 2 ;;
    --elf) elf="$2"; shift 2 ;;
    --jobs) jobs="$2"; shift 2 ;;
    --no-build) build=0; shift ;;
    --ps2-gen) gen_tool="$2"; shift 2 ;;
    --store-watch) watch=1; shift ;;
    --cmake) cmake_args+=("$2"); shift 2 ;;
    --build-type) type="$2"; shift 2 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
[ -n "$work" ] || { echo "--work DIR is required" >&2; exit 2; }
if [ -n "$elf" ]; then
  [ -z "$iso$cfg" ] || { echo "--elf excludes --iso/--config" >&2; exit 2; }
elif [ -z "$iso" ] || [ -z "$cfg" ]; then
  echo "give --iso and --config, or --elf" >&2; exit 2
fi
case "$(cd "$(dirname "$work")" 2>/dev/null && pwd)/$(basename "$work")" in
  "$here"/*) echo "--work must be outside the repository" >&2; exit 2 ;;
esac
mkdir -p "$work"
work="$(cd "$work" && pwd)"
low() { nice -n 19 ionice -c3 "$@"; }

if [ -z "$gen_tool" ]; then
  cmake -S "$here" -B "$work/tools-build" -G Ninja -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE="$type" >/dev/null
  low cmake --build "$work/tools-build" -j"$jobs" --target ps2-gen
  gen_tool="$work/tools-build/ps2-gen"
fi

gen_flags=(--stats)
cxx_flags=""
if [ "$watch" = 1 ]; then gen_flags+=(--store-pc); cxx_flags="-DPS2RT_STORE_WATCH"; fi  # debugging aid: game_run --watch-store LO HI names the storing instruction
rm -rf "$work/gen"
if [ -n "$elf" ]; then
  "$gen_tool" "$elf" "$work/gen" "${gen_flags[@]}" >"$work/gen.log"
else
  "$gen_tool" - "$work/gen" --iso "$iso" --config "$cfg" "${gen_flags[@]}" >"$work/gen.log"
fi

mkdir -p "$work/proj"
cat >"$work/proj/CMakeLists.txt" <<EOF
cmake_minimum_required(VERSION 3.20)
project(ps2_scratch CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE $type)
endif()
add_subdirectory("$here" ps2 EXCLUDE_FROM_ALL)
add_subdirectory("$work/gen" gen)
EOF
cmake -S "$work/proj" -B "$work/build" -G Ninja -DBUILD_TESTING=OFF ${cxx_flags:+-DCMAKE_CXX_FLAGS="$cxx_flags"} ${cmake_args[@]+"${cmake_args[@]}"} >/dev/null
if [ "$build" = 1 ]; then
  start=$(date +%s)
  low cmake --build "$work/build" -j"$jobs" --target game_run
  echo "build: $(( $(date +%s) - start )) s" >&2
fi
echo "$work/build/gen/game_run"
