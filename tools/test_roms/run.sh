#!/usr/bin/env bash
# Run the test-ROM regression suite: build each ROM (interpreted and compiled), run it silently with the host-frame
# dump, apply its verdict, print a per-ROM table and a summary; exit 1 when any status differs from the manifest's.
#
#   tools/test_roms/run.sh [--tag TAG] [--rom NAME]... [--mode interp|compiled|both] [-j N] [options]
#
#   --tag TAG        only ROMs of one subsystem: cpu math ppu irq dma hdma smp dsp input cart sa1 gsu cx4 recompiler
#   --rom NAME       only ROMs whose id contains NAME (repeatable, case-insensitive)
#   --mode M         interp, compiled or both (default both)
#   -j N             parallel jobs (default 4, at most 8)
#   --list           show the selected ROMs and their expected statuses; run nothing
#   --accept         write the observed statuses into the manifest as the new expectations (the ratchet step)
#   --include-excluded   also run the nondeterministic ROMs the manifest excludes (informational)
#   --clean          delete each ROM's work dir after its run (default: keep, so a rerun only rebuilds what changed)
#   --cache DIR / --work DIR / --refs DIR / --framework DIR / --manifest FILE / --json FILE   see docs/TEST_ROMS.md
#
# First: tools/test_roms/fetch.sh. Builds and runs go in CACHE/work, never in the repository. The framework is built
# at its committed HEAD (build_rom.sh), so commit the change under test first.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0;; esac
exec python3 -I "$HERE/suite.py" "$@"
