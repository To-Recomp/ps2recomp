#!/usr/bin/env bash
# Times one scripted, deterministic run of a prepared PS2 game (headless, guest clock) and prints what the timing tables of the findings
# are made of: wall seconds, the load average before and after, instructions and cycles of the process (`perf stat`, user space: these
# do not move with the load of a shared machine), the state hashes at the chosen guest times (two builds that print the same hashes drew
# and computed the same) and the runner's own speed summary. Game-agnostic: the scripts and the runner come from the command line.
#
#   scripts/speed-run.sh --run GAME_RUN --exe SLUS_213.86 --iso DISC.ISO [--script FILE]... [--stop-at 400]
#                        [--hash-at 100,200,300,380,400] [--card FILE] [--tag NAME] [--out DIR] [-- EXTRA RUNNER ARGS]
#
# The card is a fresh image under --out (deleted afterwards) unless --card is given; it runs under `nice -n 19 ionice -c3`. One run, one
# game instance at a time: the caller repeats it for three runs. Output: DIR/TAG.stderr (everything the runner printed), DIR/TAG.summary.
set -euo pipefail

run="" exe="" iso="" card="" tag="run" out="." stop_at=400 hashes="100,200,300,380,400"
scripts=()
while [ $# -gt 0 ]; do
  case "$1" in
    --run) run="$2"; shift 2 ;;
    --exe) exe="$2"; shift 2 ;;
    --iso) iso="$2"; shift 2 ;;
    --script) scripts+=(--script "$2"); shift 2 ;;
    --stop-at) stop_at="$2"; shift 2 ;;
    --hash-at) hashes="$2"; shift 2 ;;
    --card) card="$2"; shift 2 ;;
    --tag) tag="$2"; shift 2 ;;
    --out) out="$2"; shift 2 ;;
    --) shift; break ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
[ -n "$run" ] && [ -n "$exe" ] && [ -n "$iso" ] || { echo "--run, --exe and --iso are required" >&2; exit 2; }
mkdir -p "$out"
own_card=0
if [ -z "$card" ]; then card="$out/$tag.card.ps2"; rm -f "$card"; own_card=1; fi

hash_args=()
IFS=, read -r -a hs <<< "$hashes"
for h in "${hs[@]}"; do hash_args+=(--hash-at "$h"); done

prefix=(nice -n 19 ionice -c3)
stat_file="$out/$tag.perf"
if command -v perf > /dev/null 2>&1 && perf stat -x, -e instructions:u -o /dev/null -- true > /dev/null 2>&1; then  # perf that cannot count (a container, perf_event_paranoid) is not used
  prefix+=(perf stat -x, -e instructions:u,cycles:u -o "$stat_file" --)
fi

load_before="$(cut -d' ' -f1-3 /proc/loadavg)"
start="$(date +%s.%N)"
set +e
"${prefix[@]}" "$run" "$exe" --iso "$iso" --memcard "$card" --headless "${scripts[@]}" "${hash_args[@]}" --stop-at "$stop_at" --speed "$@" > "$out/$tag.stdout" 2> "$out/$tag.stderr"
status=$?
set -e
end="$(date +%s.%N)"
load_after="$(cut -d' ' -f1-3 /proc/loadavg)"
[ "$own_card" = 1 ] && rm -f "$card"

{
  echo "tag $tag exit $status"
  awk -v a="$end" -v b="$start" 'BEGIN { printf "wall %.1f s\n", a - b }'
  echo "load average before: $load_before; after: $load_after"
  if [ -f "$stat_file" ]; then
    awk -F, '!/^#/ && NF > 2 { printf "%s %s\n", $3, $1 }' "$stat_file"
  fi
  grep -E '^\[hash\]' "$out/$tag.stderr" | sed 's/ (guest clock [^)]*)//' || true
  grep -E '^speed:' "$out/$tag.stderr" || true
} | tee "$out/$tag.summary"
exit "$status"
