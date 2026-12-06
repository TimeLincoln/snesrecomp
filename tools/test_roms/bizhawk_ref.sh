#!/usr/bin/env bash
# Generate local reference dumps with BizHawk (the BSNESv115+ core, accurate: FastPPU/FastDSP/FastCoprocessors off,
# entropy none, sound off) for the suite's "reference" verdicts: CACHE/refs/ID/{wram,aram,frame,...}_N.
#
#   tools/test_roms/bizhawk_ref.sh --bizhawk DIR [--rom NAME]... [--include-excluded] [--force] [--cache DIR]
#
# DIR is a BizHawk 2.11 install (EmuHawkMono.sh, a config.ini to start from). It runs on a virtual display (xvfb-run) with
# sound off, and any audio stream it still opens is muted (pactl). The references stay in the cache, never in the
# repository. Takes ~1-2 s per ROM (6400% speed). Not needed for ROMs whose verdict is a self-check.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CACHE=${SNESRECOMP_TEST_ROMS:-$HOME/.cache/snesrecomp-test-roms} BZ=${BIZHAWK_DIR:-} ARGS=() FORCE=()
while [ $# -gt 0 ]; do
    case "$1" in
        --bizhawk) BZ=$2; shift 2;;
        --cache) CACHE=$2; shift 2;;
        --rom) ARGS+=(--rom "$2"); shift 2;;
        --include-excluded) ARGS+=(--include-excluded); shift;;
        --force) FORCE=(--force); shift;;
        -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0;;
        *) echo "unknown argument: $1 (see --help)" >&2; exit 2;;
    esac
done
[ -n "$BZ" ] && [ -x "$BZ/EmuHawkMono.sh" ] || { echo "--bizhawk DIR (or BIZHAWK_DIR): a BizHawk install with EmuHawkMono.sh" >&2; exit 2; }
for t in xvfb-run python3; do command -v "$t" >/dev/null || { echo "missing tool: $t" >&2; exit 1; }; done
CACHE=$(realpath "$CACHE"); REFS=$CACHE/refs WORK=$CACHE/bizhawk-work
mkdir -p "$REFS" "$WORK"
n=$(python3 -I "$HERE/bizhawk_ref.py" list --cache "$CACHE" --refs "$REFS" --work "$WORK" ${ARGS[@]+"${ARGS[@]}"} ${FORCE[@]+"${FORCE[@]}"})
[ "$n" -gt 0 ] || { echo "references up to date"; exit 0; }
python3 -I "$HERE/bizhawk_ref.py" config "$BZ/config.ini" "$WORK/config.ini"
echo "BizHawk: $n ROM(s)"
export MONO_GC_PARAMS=nursery-size=1g,major=marksweep   # the libsnes core crashes at small GC nurseries
export REF_LIST="$WORK/list.tsv" REF_OUT="$REFS" SDL_AUDIODRIVER=dummy
# Mute whatever audio stream the emulator opens anyway (watcher stops when BizHawk exits).
mute_loop() {
    command -v pactl >/dev/null || return 0
    while :; do
        pactl list sink-inputs 2>/dev/null | awk '/^Sink Input #/{id=substr($3,2)} /application.process.binary|application.name/{ if (tolower($0) ~ /emuhawk|mono|bizhawk/) print id }' |
            sort -u | while read -r id; do pactl set-sink-input-mute "$id" 1 2>/dev/null || true; done
        sleep 2
    done
}
mute_loop & WATCH=$!
trap 'kill $WATCH 2>/dev/null || true' EXIT
rc=0
(cd "$BZ" && timeout "${BIZHAWK_TIMEOUT:-3000}" xvfb-run -a -s "-screen 0 1280x1024x24" ./EmuHawkMono.sh --config="$WORK/config.ini" --lua="$HERE/bizhawk_ref.lua") \
    > "$WORK/bizhawk.log" 2>&1 || rc=$?
kill $WATCH 2>/dev/null || true
bad=$(ls "$REFS" | grep -c 'LUA_ERROR\|\.partial' || true)
echo "BizHawk exit $rc; references in $REFS ($bad failed; log $WORK/bizhawk.log)"
[ "$rc" = 0 ] && [ "$bad" = 0 ]
