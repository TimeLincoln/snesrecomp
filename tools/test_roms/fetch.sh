#!/usr/bin/env bash
# Fetch the public test-ROM sources the suite runs, at pinned versions, into a cache directory outside the repository.
#
#   tools/test_roms/fetch.sh [--cache DIR] [--only gilyon|higan] [--verify]
#
# Cache: $SNESRECOMP_TEST_ROMS, else ~/.cache/snesrecomp-test-roms. Layout:
#   gilyon-snes-tests-v1.4/   release v1.4 zip of https://github.com/gilyon/snes-tests, SHA-256 checked, extracted
#   higan-snes-test-roms/     https://gitlab.com/higan/snes-test-roms at the pinned commit (commit and tree id checked)
# Each download is extracted into its own new directory. Nothing from them is executed, no hooks or submodules are
# run, and nothing from them goes into the repository. --verify checks what is already there and downloads nothing.
set -euo pipefail

GILYON_URL=https://github.com/gilyon/snes-tests/releases/download/v1.4/snes-tests.zip
GILYON_SHA256=c3a39e15a9f3789fe143e54dfa035c988204576eafacf97df8ff3546a917c5e9
HIGAN_URL=https://gitlab.com/higan/snes-test-roms
HIGAN_COMMIT=74d232e21825ee8ac347244484676de45b95d256
HIGAN_TREE=2acf97853c55adc0edd2a35300aff534cbf2f8e7

CACHE=${SNESRECOMP_TEST_ROMS:-$HOME/.cache/snesrecomp-test-roms} ONLY= VERIFY=0
while [ $# -gt 0 ]; do
    case "$1" in
        --cache) CACHE=$2; shift 2;;
        --only) ONLY=$2; shift 2;;
        --verify) VERIFY=1; shift;;
        -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0;;
        *) echo "unknown argument: $1 (see --help)" >&2; exit 2;;
    esac
done
mkdir -p "$CACHE"; CACHE=$(realpath "$CACHE")
rc=0

fetch_gilyon() {
    local dir=$CACHE/gilyon-snes-tests-v1.4 zip=$CACHE/downloads/gilyon-snes-tests-v1.4.zip
    if [ -f "$dir/.ok" ]; then echo "gilyon: present"; return; fi
    [ "$VERIFY" = 0 ] || { echo "gilyon: MISSING" >&2; rc=1; return; }
    mkdir -p "$CACHE/downloads"
    if [ ! -f "$zip" ] || [ "$(sha256sum "$zip" | cut -d' ' -f1)" != "$GILYON_SHA256" ]; then
        rm -f "$zip.part"; curl -fsSL --retry 3 -o "$zip.part" "$GILYON_URL"
        mv "$zip.part" "$zip"
    fi
    got=$(sha256sum "$zip" | cut -d' ' -f1)
    [ "$got" = "$GILYON_SHA256" ] || { echo "gilyon: SHA-256 mismatch ($got, expected $GILYON_SHA256)" >&2; rc=1; return; }
    rm -rf "$dir.part"; mkdir "$dir.part"
    unzip -q -d "$dir.part" "$zip"
    touch "$dir.part/.ok"; rm -rf "$dir"; mv "$dir.part" "$dir"
    echo "gilyon: fetched v1.4 into $dir"
}

fetch_higan() {
    local dir=$CACHE/higan-snes-test-roms
    if [ -f "$dir/.ok" ]; then echo "higan: present"; return; fi
    [ "$VERIFY" = 0 ] || { echo "higan: MISSING" >&2; rc=1; return; }
    rm -rf "$dir.part"; mkdir "$dir.part"
    # Only the pinned commit, no hooks, no LFS filters, no submodules.
    export GIT_LFS_SKIP_SMUDGE=1 GIT_TERMINAL_PROMPT=0
    git -C "$dir.part" init -q
    git -C "$dir.part" -c core.hooksPath=/dev/null fetch -q --depth 1 "$HIGAN_URL" "$HIGAN_COMMIT"
    [ "$(git -C "$dir.part" rev-parse FETCH_HEAD)" = "$HIGAN_COMMIT" ] || { echo "higan: wrong commit" >&2; rc=1; return; }
    [ "$(git -C "$dir.part" rev-parse 'FETCH_HEAD^{tree}')" = "$HIGAN_TREE" ] || { echo "higan: wrong tree" >&2; rc=1; return; }
    git -C "$dir.part" -c core.hooksPath=/dev/null -c core.fsmonitor=false checkout -q --detach FETCH_HEAD
    rm -rf "$dir.part/.git"
    touch "$dir.part/.ok"; rm -rf "$dir"; mv "$dir.part" "$dir"
    echo "higan: fetched $HIGAN_COMMIT into $dir"
}

case "$ONLY" in
    ""|gilyon) fetch_gilyon;;
esac
case "$ONLY" in
    ""|higan) fetch_higan;;
esac
exit $rc
