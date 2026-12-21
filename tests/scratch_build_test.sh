#!/usr/bin/env bash
# scripts/scratch-build.sh --no-build on a synthetic executable: argument checks, generated project, game_run target configured.
#   scratch_build_test.sh REPO_DIR ELF PS2_GEN
set -euo pipefail
repo="$1" elf="$2" gen="$3"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
script="$repo/scripts/scratch-build.sh"
if "$script" --iso a.iso --work "$work/w" >/dev/null 2>&1; then echo "--iso without --config accepted"; exit 1; fi
if "$script" --elf "$elf" --work "$repo/inside" >/dev/null 2>&1; then echo "work inside the repository accepted"; exit 1; fi
"$script" --elf "$elf" --work "$work/w" --no-build --jobs 2 --ps2-gen "$gen" >"$work/out" 2>&1 || { cat "$work/out"; exit 1; }
tail -1 "$work/out" | grep -q "/build/gen/game_run$"
grep -q "add_library(game_recomp" "$work/w/gen/CMakeLists.txt"
grep -q "game_run" "$work/w/build/build.ninja"
