#!/usr/bin/env bash
# The settings overlay in the PS1/PSP window with a game controller SDL really opens (SPDX-License-Identifier: GPL-3.0-or-later).
#   window_overlay.sh TEST_SHELL_OVERLAY MANIFEST [VIDEO_DRIVER]
# Creates an Xbox 360 style pad through /dev/uinput (tests/devices/vpad.py), starts test_shell_overlay on a scratch data folder and: opens the overlay with Guide,
# checks that a button pressed while it is open does not reach the game, moves to the window size and raises it with Right (settings.toml gets the new value and
# the window applies it), closes the overlay with B, checks that the button reaches the game again, opens it once more with Guide, and starts the program again on the
# same folder: it comes up with the new size. Skipped (exit 77) without access to /dev/uinput or python3, or without a window.
set -u
bin="$1"; manifest="$2"; driver="${3:-offscreen}"; here="$(cd "$(dirname "$0")" && pwd)"
[ -w /dev/uinput ] && command -v python3 >/dev/null || { echo "window_overlay: no /dev/uinput access or no python3: skipped"; exit 77; }
dir="$(mktemp -d /tmp/window-overlay.XXXXXX)"
fifo="$dir/cmd"; mkfifo "$fifo"; mkdir "$dir/data"
pad=""; prog=""
cleanup() { [ -n "$prog" ] && kill "$prog" 2>/dev/null; [ -n "$pad" ] && { echo quit >&3; kill "$pad" 2>/dev/null; }; exec 3>&- 2>/dev/null; wait 2>/dev/null; rm -rf "$dir"; }
trap cleanup EXIT
python3 "$here/devices/vpad.py" --ready "$dir/ready" <"$fifo" 2>"$dir/pad.err" & pad=$!
exec 3>"$fifo"
for _ in $(seq 50); do [ -e "$dir/ready" ] && break; sleep 0.1; done
[ -e "$dir/ready" ] || { echo "window_overlay: the virtual pad did not start"; cat "$dir/pad.err"; exit 1; }
send() { for step in "$@"; do echo "$step" >&3; sleep 0.25; done; }
start_program() {
  "$bin" "$manifest" "$dir/data" "$driver" >"$dir/out.log" 2>"$dir/err.log" & prog=$!
  for _ in $(seq 100); do grep -q READY "$dir/out.log" && return 0; kill -0 "$prog" 2>/dev/null || break; sleep 0.1; done
  wait "$prog"; rc=$?; [ "$rc" = 77 ] && { cat "$dir/err.log"; exit 77; }
  echo "window_overlay: the program did not start"; cat "$dir/out.log" "$dir/err.log"; exit 1
}
fail() { echo "FAIL: $*"; cat "$dir/out.log"; echo "--- settings.toml"; cat "$dir/data/settings.toml" 2>/dev/null; echo "--- stderr"; cat "$dir/err.log"; exit 1; }
last() { grep '^STATE' "$dir/out.log" | tail -1; }

start_program
grep -q 'START scale=3' "$dir/out.log" || fail "the default window size is not 3"
send "tap guide 150"; sleep 0.5
last | grep -q 'visible=1' || fail "Guide did not open the overlay"
send "tap x 150"; sleep 0.3
grep '^STATE' "$dir/out.log" | grep -q 'visible=1 actions=0x0040' && fail "a button reached the game while the overlay was open"
# Video page: the first row is "Full screen", the second "Window size": Down, then Right twice (3 -> 5).
send "hat 0 1" "hat 0 0" "hat 1 0" "hat 0 0" "hat 1 0" "hat 0 0"; sleep 0.8
last | grep -q 'scale=5' || fail "the slider did not apply the window size at once"
grep -q '^scale = 5' "$dir/data/settings.toml" || fail "settings.toml has no scale = 5"
send "tap b 150"; sleep 0.4
last | grep -q 'visible=0' || fail "B did not close the overlay"
send "tap a 200"; sleep 0.3
grep '^STATE' "$dir/out.log" | grep -q 'visible=0 actions=0x0010' || fail "the game did not see the button after the overlay closed"
send "tap guide 150"; sleep 0.4
last | grep -q 'visible=1' || fail "Guide did not open the overlay a second time"
send "tap guide 150"; sleep 0.4
last | grep -q 'visible=0' || fail "Guide did not close the overlay"
touch "$dir/data/stop"; wait "$prog"; prog=""; rm -f "$dir/data/stop"
# Restart: the folder keeps the choice.
start_program
grep -q 'START scale=5' "$dir/out.log" || fail "the window size did not survive the restart"
touch "$dir/data/stop"; wait "$prog"; prog=""
echo "window_overlay: passed"
