#!/usr/bin/env bash
# scripts/speed-run.sh with a stand-in runner that prints what game_run prints: argument checks, the arguments the runner gets, and the
# summary (wall time, load, hashes, speed lines) it writes.
#   speed_run_test.sh REPO_DIR
set -euo pipefail
repo="$1"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
script="$repo/scripts/speed-run.sh"

cat > "$work/fake_run" <<'FAKE'
#!/usr/bin/env bash
echo "args: $*" >&2
for a in "$@"; do [ "$a" = "--hash-at" ] && want=1 || { [ "${want:-0}" = 1 ] && echo "[hash] $a.000 s (guest clock $a.000021 s): ram 00000000000000aa gs 00000000000000bb" >&2; want=0; }; done
echo "speed: guest 400.00 s in 200.00 s of wall time = 2.000x real time; 23976 guest frames (119.9 per wall second), 0 pictures shown (0.0 per wall second)" >&2
exit 0
FAKE
chmod +x "$work/fake_run"

if "$script" --run "$work/fake_run" --exe a.elf --out "$work/o" >/dev/null 2>&1; then echo "missing --iso accepted"; exit 1; fi
if "$script" --bogus >/dev/null 2>&1; then echo "unknown argument accepted"; exit 1; fi

"$script" --run "$work/fake_run" --exe game.elf --iso game.iso --script a.txt --script b.txt --stop-at 30 --hash-at 10,20 --tag t1 --out "$work/o" -- --gs gl > "$work/out" 2>&1 || { cat "$work/out"; exit 1; }
grep -q '^tag t1 exit 0' "$work/out"
grep -q '^wall [0-9.]* s' "$work/out"
grep -q '^load average before: ' "$work/out"
grep -q '^\[hash\] 10.000 s: ram 00000000000000aa gs 00000000000000bb' "$work/out"
grep -q '^\[hash\] 20.000 s: ram' "$work/out"
grep -q '^speed: guest 400.00 s in 200.00 s of wall time = 2.000x' "$work/out"
# the runner got the game, the disc, a fresh card, the scripts, the hashes, the stop time, --speed and the extra arguments, in a headless run
args="$(grep '^args: ' "$work/o/t1.stderr")"
for want in "game.elf" "--iso game.iso" "--memcard $work/o/t1.card.ps2" "--headless" "--script a.txt --script b.txt" "--hash-at 10 --hash-at 20" "--stop-at 30" "--speed" "--gs gl"; do
  case "$args" in *"$want"*) ;; *) echo "runner arguments lack '$want': $args"; exit 1 ;; esac
done
[ ! -e "$work/o/t1.card.ps2" ] || { echo "the memory card the script made was left behind"; exit 1; }
[ -s "$work/o/t1.summary" ]
