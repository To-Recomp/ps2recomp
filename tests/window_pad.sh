#!/usr/bin/env bash
# A virtual game controller that SDL really opens (SPDX-License-Identifier: GPL-3.0-or-later).
#   window_pad.sh TEST_FRONTEND_UINPUT [VIDEO_DRIVER]
# Creates an Xbox 360 style pad through /dev/uinput (tests/devices/vpad.py), starts `test_frontend_uinput` (the PS2 front end on the dummy video driver, or the
# one given, the controller from the kernel through SDL's evdev backend) and presses buttons (Xbox B = east = PS2 circle), start, a shoulder, the D-pad, the stick and a trigger. Skipped (exit 77) without access to
# /dev/uinput or python3.
set -u
bin="$1"; here="$(cd "$(dirname "$0")" && pwd)"
[ -w /dev/uinput ] && command -v python3 >/dev/null || { echo "window_pad: no /dev/uinput access or no python3: skipped"; exit 77; }
dir="$(mktemp -d /tmp/window-pad.XXXXXX)"
fifo="$dir/cmd"; mkfifo "$fifo"
pad=""
cleanup() { [ -n "$pad" ] && { echo quit >&3; kill "$pad" 2>/dev/null; }; exec 3>&- 2>/dev/null; wait 2>/dev/null; rm -rf "$dir"; }
trap cleanup EXIT
python3 "$here/devices/vpad.py" --ready "$dir/ready" <"$fifo" 2>"$dir/pad.err" & pad=$!
exec 3>"$fifo"
for _ in $(seq 50); do [ -e "$dir/ready" ] && break; sleep 0.1; done
[ -e "$dir/ready" ] || { echo "window_pad: the virtual pad did not start"; cat "$dir/pad.err"; exit 1; }
SDL_AUDIODRIVER=dummy "$bin" "${2:-dummy}" >"$dir/out.log" 2>"$dir/err.log" & t=$!
for _ in $(seq 200); do grep -q PAD "$dir/out.log" && break; sleep 0.1; done
for step in "tap b 300" "tap start 300" "tap rb 300" "hat -1 0" "sleep 0.3" "hat 0 0" "axis lt 255" "sleep 0.3" "axis lt 0" "axis lx 32767" "axis ly -32767" "sleep 0.3" "axis lx 0" "axis ly 0"; do
  echo "$step" >&3; sleep 0.05
done
wait $t; rc=$?
cat "$dir/out.log" "$dir/err.log"
exit $rc
