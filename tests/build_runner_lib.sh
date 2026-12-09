#!/usr/bin/env bash
# build_runner_lib.sh OUTDIR: the runner's C sources, built once into the static libraries every C test links against.
#   OUTDIR/libsnesrecomp_runner.a       the default build's sources (runner/runner.cmake, SNESRECOMP_RUNNER_SOURCES)
#   OUTDIR/libsnesrecomp_runner_core.a  the same plus the SNESRECOMP_NEW_CORE block, every object compiled with -DSNESRECOMP_NEW_CORE=1
# Two configurations because the define changes what snes.c, cpu_state.c and others reference; the tests of the old core must not pull a
# member that wants the new core's symbols, and the core and shape tests need the members behind the define.
# A test lists its own objects and stubs before the library, so they win (the linker takes an archive member only for a symbol still
# undefined). A source that cannot be compiled on this host (a header it needs is absent) is left out and named in OUTDIR/runner_lib_skipped.txt.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${1:?usage: build_runner_lib.sh OUTDIR}"
CC="${CC:-gcc}"
J="${LIB_JOBS:-4}"
mkdir -p "$OUT/lib-obj"
SDLF=""   # the same choice run_c_tests.sh makes for the keybinds harness: SDL3 if pkg-config knows it, else SDL2, else none
if pkg-config --exists sdl3 2>/dev/null; then SDLF="$(pkg-config --cflags sdl3) -DSNESRECOMP_SDL3=1"
elif pkg-config --exists sdl2 2>/dev/null; then SDLF="$(pkg-config --cflags sdl2)"; fi
INC=(-I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/core" -I "$ROOT/runner/src/snes/queue" -I "$ROOT/runner/src/desktop"
     -I "$ROOT/tests/dma")   # tests/dma: the host fixture variables.h snes.c and cpu.c include
for d in "$ROOT"/external/shared-cores/*/include; do [ -d "$d" ] && INC+=(-I "$d"); done
FLAGS=(-std=gnu11 -O1 -w -ffunction-sections -fdata-sections -D_POSIX_C_SOURCE=200809L -DSDL_MAIN_HANDLED $SDLF "${INC[@]}")
: > "$OUT/runner_lib_skipped.txt"
export CC ROOT OUT LIB_FLAGS="${FLAGS[*]}"
for cfg in base core; do
    mkdir -p "$OUT/lib-obj/$cfg"
    python3 -I "$ROOT/tests/support/runner_sources.py" "$ROOT" "$cfg" > "$OUT/lib-obj/$cfg.lst"
    export CFG=$cfg; xargs -P "$J" -n1 "$ROOT/tests/support/cc_runner_obj.sh" < "$OUT/lib-obj/$cfg.lst"
    lib="$OUT/libsnesrecomp_runner$([ "$cfg" = core ] && echo _core).a"
    rm -f "$lib"
    ar rcs "$lib" $(ls "$OUT/lib-obj/$cfg/"*.o 2>/dev/null)
done
echo "runner libs: $(ls "$OUT"/*.a | wc -l) built, $(wc -l < "$OUT/runner_lib_skipped.txt") sources skipped (see $OUT/runner_lib_skipped.txt)"
