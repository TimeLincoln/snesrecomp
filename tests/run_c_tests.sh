#!/usr/bin/env bash
# Build and run the ROM-free C regression harnesses on a POSIX host.
set -euo pipefail
if [ -n "${KEEP_GOING:-}" ]; then
    # KEEP_GOING=1: run every section, record each failing command with its section, print a summary and fail at the end
    # (known failures stay visible without hiding the sections after them).
    set +e; set -E
    SECTION="(start)"; FAILS=()
    trap 'FAILS+=("$SECTION: line $LINENO: $BASH_COMMAND")' ERR
    trap 'if [ ${#FAILS[@]} -gt 0 ]; then echo; echo "=== KEEP_GOING summary: ${#FAILS[@]} failing command(s) ==="; printf "  %s\n" "${FAILS[@]}"; exit 1; fi' EXIT
    echo() { case "${1:-}" in ===*) SECTION="$1";; esac; builtin echo "$@"; }
fi

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${OUT:-$ROOT/build/c-tests}"
CC="${CC:-gcc}"
mkdir -p "$OUT"

# runner/src/sha256.c forwards to the shared recomp-mod-core hash (include <recomp_mod.h>, rmod_sha256_bytes, a C++ symbol in
# runtime.cpp): every harness that links sha256.c needs that header on the include path and the test shim (tests/support) in the link.
export CPATH="$ROOT/external/shared-cores/recomp-mod-core/include${CPATH:+:$CPATH}"
# The shim goes in an archive so the linker takes it only where rmod_sha256_bytes is still undefined (a compiler wrapper that
# injects its own stand-in, or a harness that defines it, then never sees a duplicate).
"$CC" -std=c11 -O1 -c "$ROOT/tests/support/rmod_sha256_shim.c" -o "$OUT/rmod_sha256_shim.o"
rm -f "$OUT/librmod_sha256_shim.a"
ar rcs "$OUT/librmod_sha256_shim.a" "$OUT/rmod_sha256_shim.o"
RMOD_SHA256_C="$OUT/librmod_sha256_shim.a"

# The runner's sources, built once into static libraries (tests/build_runner_lib.sh, the source list is runner/runner.cmake's). Every harness links
# one of them after its own objects and stubs, so a cross-file call a source gains never breaks a section that did not list the file: the linker
# takes an archive member only for a symbol still undefined. RLIB: the default build's sources; RLIB_CORE: the same with SNESRECOMP_NEW_CORE=1 and the
# new core's files (harnesses that compile -DSNESRECOMP_NEW_CORE or src/core). ctest-fast.py builds them once and sets RUNNER_LIB_DIR.
RUNNER_LIB_DIR="${RUNNER_LIB_DIR:-$OUT/runner-lib}"
if [ ! -f "$RUNNER_LIB_DIR/libsnesrecomp_runner_core.a" ]; then bash "$ROOT/tests/build_runner_lib.sh" "$RUNNER_LIB_DIR" || exit 1; fi
export RUNNER_LIB_DIR   # the shapes script finds the same libraries
RLIB="$RUNNER_LIB_DIR/libsnesrecomp_runner.a"
RLIB_CORE="$RUNNER_LIB_DIR/libsnesrecomp_runner_core.a"
# STUB_WINS: for a harness that replaces part of a source with a stub and still reaches a library member of that source only through a call the gc-sections
# pass removes from its own link (the linker pulls the member for the reference before gc-sections drops it): the objects and stubs given first win the
# symbols both define. Listed per harness below, never global.
STUB_WINS="-Wl,--allow-multiple-definition"

# stub_wins_cc <library> <the harness's compile and link command, without the compiler>
# The STUB_WINS link mode would also hide any other duplicate symbol, so every section that uses it declares, in tests/stub_wins_declared.txt under its output name, the exact
# global symbols its own objects define that the library defines too (the stubs that win). The command runs in a scratch directory with -save-temps=cwd so the harness's own objects are kept; nm then
# gives the global symbols that those objects define and a library member the link takes defines too (tests/stub_wins_dups.py: the linker's own archive rule,
# from nm of the objects and the library). The section fails when that set is not exactly the declared one: an undeclared duplicate (a real clash the flag would
# hide), or a declared stub that is no longer duplicated (a stale entry).
# STUB_WINS_REPORT=1 prints each section's duplicated set and checks nothing (to write the lists).
stub_wins_cc() {
    local lib="$1" name="" prev="" a; shift 1
    for a in "$@"; do [ "$prev" = "-o" ] && name="$(basename "$a")"; prev="$a"; done
    local dir="$OUT/stub-wins/$name"
    rm -rf "${dir:?}"; mkdir -p "$dir"
    ( cd "$dir" && "$CC" "$@" -save-temps=cwd ) || return 1
    local dups want
    dups="$(python3 -I "$ROOT/tests/stub_wins_dups.py" "$lib" "$dir"/*.o | LC_ALL=C sort -u)"
    if [ -n "${STUB_WINS_REPORT:-}" ]; then echo "STUB_WINS $name: $(echo $dups)"; return 0; fi
    local declared
    declared="$(grep -m1 -E "^$name:" "$ROOT/tests/stub_wins_declared.txt" | cut -d: -f2-)"
    grep -qE "^$name:" "$ROOT/tests/stub_wins_declared.txt" || { echo "STUB_WINS $name: no declared list in tests/stub_wins_declared.txt" >&2; return 1; }
    want="$(printf '%s\n' $declared | LC_ALL=C sort -u | sed '/^$/d')"
    if [ "$dups" != "$want" ]; then
        echo "STUB_WINS $name: the duplicated global symbols differ from the declared list" >&2
        echo "  undeclared duplicates: $(LC_ALL=C comm -23 <(printf '%s\n' $dups) <(printf '%s\n' $want) | tr '\n' ' ')" >&2
        echo "  declared but no longer duplicated: $(LC_ALL=C comm -13 <(printf '%s\n' $dups) <(printf '%s\n' $want) | tr '\n' ' ')" >&2
        return 1
    fi
}

LAUNCHER_LIBS=""
NET_LIBS=""
GC_SECTIONS_LINKER="-Wl,--gc-sections"
FIBER_PLATFORM_FLAGS=""
case "$(uname -s)" in
    Darwin) GC_SECTIONS_LINKER="-Wl,-dead_strip"; FIBER_PLATFORM_FLAGS="-Wno-error=deprecated-declarations" ;;
    # NET_LIBS: Winsock, the route table (rnet_platform.c) and BCryptGenRandom.
    MINGW*|MSYS*) LAUNCHER_LIBS="-lcomdlg32"; NET_LIBS="-lws2_32 -liphlpapi -lbcrypt" ;;
esac

echo "=== bounded audio report windows ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/audio/audio_report_test.c" "$ROOT/runner/src/audio_report.c" \
    -lm -o "$OUT/audio_report_test" "$RLIB" -lm
"$OUT/audio_report_test"

echo "=== launcher ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -D_POSIX_C_SOURCE=200809L -I "$ROOT/runner/src" \
    "$ROOT/tests/launcher/launcher_test.c" \
    "$ROOT/runner/src/launcher.c" \
    "$ROOT/runner/src/launcher_cache.c" \
    "$ROOT/runner/src/launcher_picker.c" \
    "$ROOT/runner/src/rom_image_verify.c" \
    "$ROOT/runner/src/rom_identity.c" \
    "$ROOT/runner/src/host_paths.c" \
    "$ROOT/runner/src/crc32.c" \
    "$ROOT/runner/src/sha1.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" \
    $LAUNCHER_LIBS \
    -o "$OUT/launcher_test" "$RLIB" -lm
"$OUT/launcher_test"

echo "=== ROM identity (wrong revision / unknown dump / archive messages) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/launcher/rom_identity_test.c" \
    "$ROOT/runner/src/rom_identity.c" \
    "$ROOT/runner/src/crc32.c" \
    "$ROOT/runner/src/sha1.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" \
    -o "$OUT/rom_identity_test" "$RLIB" -lm
(cd "$OUT" && ./rom_identity_test)

echo "=== Windows UTF-8 process code page (non-ASCII install paths) ==="
case "$(uname -s)" in
    MINGW*|MSYS*)
        # windres is a native program: hand it a Windows path.
        MANIFEST="$ROOT/runner/windows/snesrecomp_utf8.manifest"
        command -v cygpath >/dev/null 2>&1 && MANIFEST="$(cygpath -m "$MANIFEST")"
        printf '1 24 "%s"\n' "$MANIFEST" > "$OUT/utf8_manifest.rc"
        "${WINDRES:-windres}" "$OUT/utf8_manifest.rc" -O coff -o "$OUT/utf8_manifest.o"
        "$CC" -std=c11 -Wall -Wextra -Werror -O1 \
            "$ROOT/tests/host/utf8_codepage_test.c" "$OUT/utf8_manifest.o" \
            -o "$OUT/utf8_codepage_test" "$RLIB" -lm
        (cd "$OUT" && ./utf8_codepage_test)
        ;;
    *) echo "  (skipped: Windows only)" ;;
esac

echo "=== DSP capture cursor ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" "$ROOT/tests/audio_capture_cursor_test.c" \
    -o "$OUT/audio_capture_cursor_test" "$RLIB" -lm
"$OUT/audio_capture_cursor_test"

echo "=== MSU soundtrack routing ==="
"$CC" -std=c11 -Wall -Wextra -O1 \
    -D_POSIX_C_SOURCE=200809L -I "$ROOT/runner/src" \
    "$ROOT/tests/audio/msu_track_resolver_test.c" \
    "$ROOT/runner/src/snes/msu1.c" -lm -o "$OUT/msu_track_resolver_test" "$RLIB" -lm
(cd "$OUT" && ./msu_track_resolver_test)

echo "=== MSU-1 auto-detect and save state ==="
"$CC" -std=c11 -Wall -Wextra -O1 \
    -D_POSIX_C_SOURCE=200809L -I "$ROOT/runner/src" \
    "$ROOT/tests/audio/msu_auto_state_test.c" \
    "$ROOT/runner/src/snes/msu1.c" -lm -o "$OUT/msu_auto_state_test" "$RLIB" -lm
(cd "$OUT" && ./msu_auto_state_test)

echo "=== PPU sprite limits ==="
"$CC" -std=c11 -Wall -Wextra -O1 \
    -DSNESRECOMP_REVERSE_DEBUG=0 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_sprite_limit_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c" \
    "$ROOT/runner/src/snes/ppu_legacy.c" \
    -lm -o "$OUT/ppu_sprite_limit_test" "$RLIB" -lm
"$OUT/ppu_sprite_limit_test"

echo "=== PPU sprite geometry (rectangular sizes, X=-256) ==="
"$CC" -std=c11 -Wall -Wextra -O1 \
    -DSNESRECOMP_REVERSE_DEBUG=0 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_sprite_geometry_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c" \
    "$ROOT/runner/src/snes/ppu_legacy.c" \
    -lm -o "$OUT/ppu_sprite_geometry_test" "$RLIB" -lm
"$OUT/ppu_sprite_geometry_test"

echo "=== PPU sprite candidate sets vs the full OAM walk ==="
# The test includes ppu.c to reach its static evaluation functions.
# Default, the legacy walk (switch) and the per-line verify build (aborts on a stale set).
for SPRITE_VARIANT in "" "-DPPU_SPRITE_WALK_LEGACY=1" "-DPPU_SPRITE_LISTS_VERIFY=1"; do
"$CC" -std=c11 -Wall -Wextra -O1 \
    -DSNESRECOMP_REVERSE_DEBUG=0 $SPRITE_VARIANT \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_sprite_lists_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" \
    "$ROOT/runner/src/snes/ppu_legacy.c" \
    -lm -o "$OUT/ppu_sprite_lists_test" "$RLIB" -lm
"$OUT/ppu_sprite_lists_test"
done

echo "=== PPU modes 4-6 fall back to the compatibility renderer ==="
"$CC" -std=c11 -Wall -Wextra -O1     -DSNESRECOMP_REVERSE_DEBUG=0     -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes"     "$ROOT/tests/ppu/ppu_hires_mode_test.c"     "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c"     "$ROOT/runner/src/snes/ppu_legacy.c"     -lm -o "$OUT/ppu_hires_mode_test" "$RLIB" -lm
"$OUT/ppu_hires_mode_test"

echo "=== PPU hi-res surface (sub-screen column of modes 5/6 and pseudo hi-res) ==="
"$CC" -std=c11 -Wall -Wextra -O1 \
    -DSNESRECOMP_REVERSE_DEBUG=0 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_hires_surface_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c" \
    "$ROOT/runner/src/snes/ppu_legacy.c" \
    -lm -o "$OUT/ppu_hires_surface_test" "$RLIB" -lm
"$OUT/ppu_hires_surface_test"

echo "=== PPU hi-res surface (native Mode7 line) ==="
"$CC" -std=c11 -Wall -Wextra -O1 \
    -DSNESRECOMP_REVERSE_DEBUG=0 -DSNESRECOMP_LEGACY_MODE7_NATIVE=1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_hires_surface_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c" \
    "$ROOT/runner/src/snes/ppu_legacy.c" \
    -lm -o "$OUT/ppu_hires_surface_native_mode7_test" "$RLIB" -lm
"$OUT/ppu_hires_surface_native_mode7_test"

echo "=== PPU mosaic source grid at clipped window edges ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_mosaic_window_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu_legacy.c" \
    -lm -o "$OUT/ppu_mosaic_window_test" "$RLIB" -lm
"$OUT/ppu_mosaic_window_test"

echo "=== PPU sprite priority against BG1/BG2 in modes 1-3 ==="
"$CC" -std=c11 -Wall -Wextra -O1     -DSNESRECOMP_REVERSE_DEBUG=0     -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes"     "$ROOT/tests/ppu/ppu_obj_priority_test.c"     "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c"     "$ROOT/runner/src/snes/ppu_legacy.c"     -lm -o "$OUT/ppu_obj_priority_test" "$RLIB" -lm
"$OUT/ppu_obj_priority_test"

echo "=== PPU brightness rounds in the 5-bit domain ==="
"$CC" -std=c11 -Wall -Wextra -O1     -DSNESRECOMP_REVERSE_DEBUG=0     -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes"     "$ROOT/tests/ppu/ppu_brightness_test.c"     "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c"     "$ROOT/runner/src/snes/ppu_legacy.c"     -lm -o "$OUT/ppu_brightness_test" "$RLIB" -lm
"$OUT/ppu_brightness_test"

echo "=== PPU widescreen world-mirror band ==="
"$CC" -std=c11 -Wall -Wextra -O1     -DSNESRECOMP_REVERSE_DEBUG=0     -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes"     "$ROOT/tests/ppu/ppu_world_mirror_test.c"     "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c"     "$ROOT/runner/src/snes/ppu_legacy.c"     -lm -o "$OUT/ppu_world_mirror_test" "$RLIB" -lm
"$OUT/ppu_world_mirror_test"

echo "=== PPU widescreen elastic anchor band ==="
"$CC" -std=c11 -Wall -Wextra -O1     -DSNESRECOMP_REVERSE_DEBUG=0     -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes"     "$ROOT/tests/ppu/ppu_elastic_band_test.c"     "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c"     "$ROOT/runner/src/snes/ppu_legacy.c"     -lm -o "$OUT/ppu_elastic_band_test" "$RLIB" -lm
"$OUT/ppu_elastic_band_test"

echo "=== PPU bounded view anchoring ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_view_anchor_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c" \
    "$ROOT/runner/src/snes/ppu_legacy.c" \
    -lm -o "$OUT/ppu_view_anchor_test" "$RLIB" -lm
"$OUT/ppu_view_anchor_test"

echo "=== HD Mode 7 sampling and composition ==="
"$CC" -std=c11 -Wall -Wextra -O1 \
    -DSNESRECOMP_REVERSE_DEBUG=0 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_mode7_hd_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c" \
    "$ROOT/runner/src/snes/ppu_legacy.c" \
    -lm -o "$OUT/ppu_mode7_hd_test" "$RLIB" -lm
"$OUT/ppu_mode7_hd_test"

echo "=== PPU raster journal ==="
"$CC" -std=c11 -Wall -Wextra -O1     -DSNESRECOMP_REVERSE_DEBUG=0     -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes"     "$ROOT/tests/ppu/ppu_raster_journal_test.c"     "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c"     "$ROOT/runner/src/snes/ppu_legacy.c"     -lm -o "$OUT/ppu_raster_journal_test" "$RLIB" -lm

"$OUT/ppu_raster_journal_test"

echo "=== complete beam picture memory and port replay ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_picture_journal_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c" \
    "$ROOT/runner/src/snes/ppu_legacy.c" -lm -o "$OUT/ppu_picture_journal_test" "$RLIB" -lm
"$OUT/ppu_picture_journal_test"

echo "=== PPU VRAM access while drawing ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ppu/ppu_active_display_access_test.c" \
    "$ROOT/runner/src/snes/hd_jobs.c" "$ROOT/runner/src/snes/ppu.c" \
    "$ROOT/runner/src/snes/ppu_legacy.c" -lm -o "$OUT/ppu_active_display_access_test" "$RLIB" -lm
"$OUT/ppu_active_display_access_test"

echo "=== DMA / HDMA ==="
# sdd1.c is upstream's vendored S-DD1 decoder and is not -Werror clean here:
# sdd1.c:773 reads `(a16 >= 0x00 && 0)`, an always-true comparison on a
# uint16_t ANDed with 0, so the clause is dead. The product build does not
# use -Werror, so this only bites the harness. Exempted rather than edited:
# the file belongs to work still moving upstream, and quietly rewriting
# somebody else's condition is how a real intent ("disabled for now") gets
# lost. Worth reporting there.
"$CC" -std=c11 -Wall -Wextra -Werror -Wno-error=type-limits -O1 \
    -DSNESRECOMP_REVERSE_DEBUG=0 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dma/hdma_test.c" \
    "$ROOT/runner/src/snes/dma.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/hdma_test" "$RLIB" -lm
"$OUT/hdma_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -Wno-error=parentheses -Wno-error=unused-variable \
    -Wno-error=unused-const-variable -Wno-error=type-limits \
    -DSNESRECOMP_REVERSE_DEBUG=0 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dma/hdma_timing_test.c" \
    "$ROOT/runner/src/snes/dma.c" \
    "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/hdma_timing_test" "$RLIB" -lm
"$OUT/hdma_timing_test"

echo "=== live HDMA CPU stalls and mid-field channel/table changes ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dma/hdma_cpu_stall_test.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/hdma_cpu_stall_test" "$RLIB" -lm
"$OUT/hdma_cpu_stall_test"

echo "=== general DMA halt from the write's bus cycles (fast/slow ROM, one-byte next, word store) ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dma/dma_edge_test.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/dma_edge_test" "$RLIB" -lm
"$OUT/dma_edge_test"

echo "=== J7 filled log: DMA set-up/slots/tail, HDMA halt and refresh inside a long DMA as stretches in the cartridge's cycle log ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dma/dma_filled_log_test.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/dma_filled_log_test" "$RLIB" -lm
"$OUT/dma_filled_log_test" plain
for ref in bsnes fpga; do
  SNESRECOMP_TIMING_REF=$ref "$OUT/dma_filled_log_test" refresh
done

echo "=== H/V IRQ match clock against the bsnes irqPoll reference ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dma/irq_match_test.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/irq_match_test" "$RLIB" -lm
"$OUT/irq_match_test"
echo "=== last bus cycle of an instruction (widths, straddles, branches, stack) ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dma/last_cycle_test.c" "$ROOT/runner/src/snes/last_cycle.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    $GC_SECTIONS_LINKER "$ROOT/runner/src/ram_code_track.c" -o "$OUT/last_cycle_test" "$RLIB" -lm
"$OUT/last_cycle_test"

echo "=== multiply/divide latency at the access clock ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dma/muldiv_latency_test.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/muldiv_latency_test" "$RLIB" -lm
"$OUT/muldiv_latency_test"

echo "=== WAI wake clock (6-clock idle grid, IRQ and NMI phases) ==="
"$CC" -std=c11 -O1 -DSNESRECOMP_REVERSE_DEBUG=0 -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/frame_driver/wai_wake_test.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -lm -o "$OUT/wai_wake_test" "$RLIB" -lm
"$OUT/wai_wake_test" exact
"$OUT/wai_wake_test" plain
"$OUT/wai_wake_test" refresh

echo "=== beam frame driver: interrupt entry cost and poll timing ==="
for t in interrupt_entry_test exact_rules_test irq_approach_test irq_halt_test; do
stub_wins_cc "$RLIB" -std=c11 -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/frame_driver/$t.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -lm -o "$OUT/$t" $STUB_WINS "$RLIB" -lm
"$OUT/$t"
done

echo "=== event timeline dump (SNESRECOMP_EVENT_TIMELINE) ==="
"$CC" -std=c11 -D_POSIX_C_SOURCE=200809L -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/frame_driver/event_timeline_test.c" "$ROOT/runner/src/event_timeline.c" \
    -o "$OUT/event_timeline_test" "$RLIB" -lm
"$OUT/event_timeline_test"

echo "=== fiber snapshot (rewindable execution position) ==="
# Darwin exposes the POSIX context API but marks it deprecated.
"$CC" $FIBER_PLATFORM_FLAGS -std=c11 -Wall -Wextra -Werror -O1 \
    -D_POSIX_C_SOURCE=200809L \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/desktop" \
    "$ROOT/tests/host/fiber_snapshot_test.c" \
    "$ROOT/runner/src/desktop/fiber_compat.c" \
    -o "$OUT/fiber_snapshot_test" "$RLIB" -lm
"$OUT/fiber_snapshot_test"

echo "=== interpreter and bridge ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -D_POSIX_C_SOURCE=200809L -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/interp816/tier2_capture_test.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    -o "$OUT/tier2_capture_test" "$RLIB" -lm
(cd "$OUT" && ./tier2_capture_test disabled)
(cd "$OUT" && ./tier2_capture_test lifecycle)
(cd "$OUT" && ./tier2_capture_test)

"$CC" -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/interp816/interp816_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    -o "$OUT/interp816_test" "$RLIB" -lm
"$OUT/interp816_test"

"$CC" -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 \
    -D_POSIX_C_SOURCE=200809L -DSNESRECOMP_TIER2_TEST=1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/interp816/bridge_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp_bridge.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/snes/interp_handback_stats.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -lm "$ROOT/runner/src/snes/ram_code_capture.c" -o "$OUT/bridge_test" "$RLIB" -lm
BRIDGE_TEST_NO_PATTERN=1 "$OUT/bridge_test"   # the same cases with every cycle its own entry
"$OUT/bridge_test"

# The same fixture with the reverse-debugger step-loop variant compiled in (build switch on).
"$CC" -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 \
    -D_POSIX_C_SOURCE=200809L -DSNESRECOMP_TIER2_TEST=1 -DSNESRECOMP_REVERSE_DEBUG=1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/interp816/bridge_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp_bridge.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/snes/interp_handback_stats.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -lm "$ROOT/runner/src/snes/ram_code_capture.c" -o "$OUT/bridge_rdb_test" "$RLIB" -lm
"$OUT/bridge_rdb_test"

# And with the fused ROM read the product builds with: the step head's opcode lookup is shared with the interpreter's.
"$CC" -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 \
    -D_POSIX_C_SOURCE=200809L -DSNESRECOMP_TIER2_TEST=1 -DSNESRECOMP_INTERP_FUSED_ROM_READ=1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/interp816/bridge_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp_bridge.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/snes/interp_handback_stats.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -lm "$ROOT/runner/src/snes/ram_code_capture.c" -o "$OUT/bridge_fused_test" "$RLIB" -lm
"$OUT/bridge_fused_test"

echo "=== AOT cycle shape table (derived from interp816) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/interp816/aot_cycle_shapes_test.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    -o "$OUT/aot_cycle_shapes_test" "$RLIB" -lm

echo "=== interp816 decode at the start of an instruction (cycles known before it runs) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/interp816/decode_start_test.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    -o "$OUT/decode_start_test" "$RLIB" -lm
"$OUT/decode_start_test"
"$OUT/aot_cycle_shapes_test"

echo "=== interp816: the opcodes that read an engine switch (REF rows of the facts dump) are the opcodes on which the engines differ ==="
"$CC" -std=c11 -D_POSIX_C_SOURCE=200809L -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/interp816/insn_refs_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    -o "$OUT/insn_refs_test" "$RLIB" -lm
"$OUT/insn_refs_test"

echo "=== interp816 vs bsnes: bus sequence, addresses, values, registers (every opcode, every mode) ==="
"$CC" -std=c11 -D_POSIX_C_SOURCE=200809L -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src/snes" -I "$ROOT/tests/interp" -DIH_GOLDEN="\"$ROOT/tests/interp/golden/bsnes-v115-insn.trace\"" \
    "$ROOT/tests/interp816/interp_bsnes_conformance_test.c" "$ROOT/tests/interp/ih_golden.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    -o "$OUT/interp_bsnes_conformance_test" "$RLIB" -lm
"$OUT/interp_bsnes_conformance_test"

echo "=== interp816 behavior variants: bsnes base and mesence include (RMW dummy write, IRQ/NMI P, E-mode (dp,X); selection; pinned builds) ==="
"$CC" -std=gnu11 -D_POSIX_C_SOURCE=200809L -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/interp816/interp_mesence_test.c" \
    -o "$OUT/interp_mesence_test" "$RLIB" -lm
"$OUT/interp_mesence_test"
for pin in BSNES MESENCE; do   # a pinned build compiles only its variant (spec 6.2g)
    "$CC" -std=gnu11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 -DSNESRECOMP_PIN_BEHAVIOR_$pin \
        -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -c "$ROOT/runner/src/snes/interp816.c" -o "$OUT/interp816_pin_$pin.o"
done
# grep without -q reads all of nm's output: grep -q exits at the first match, nm dies of SIGPIPE and pipefail fails the check (exit 141)
nm "$OUT/interp816_pin_BSNES.o" | grep interp816_runOpcode_bsnes >/dev/null && ! nm "$OUT/interp816_pin_BSNES.o" | grep mesence >/dev/null && echo "pinned bsnes build: no mesence function"
nm "$OUT/interp816_pin_MESENCE.o" | grep interp816_runOpcode_mesence >/dev/null && ! nm "$OUT/interp816_pin_MESENCE.o" | grep bsnes >/dev/null && echo "pinned mesence build: no bsnes function"

echo "=== DSP-1 bus/core shell ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/runtime_dispatch/rom_image_identity_test.c" \
    "$ROOT/runner/src/snes/snes_other.c" "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" \
    -o "$OUT/rom_image_identity_test" "$RLIB" -lm
"$OUT/rom_image_identity_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dsp1/dsp1_header_test.c" \
    "$ROOT/runner/src/snes/snes_other.c" \
    -o "$OUT/dsp1_header_test" "$RLIB" -lm
"$OUT/dsp1_header_test"

echo "=== ExHiROM / ExLoROM header detection ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/exhirom/exhirom_header_test.c" \
    "$ROOT/runner/src/snes/snes_other.c" \
    -o "$OUT/exhirom_header_test" "$RLIB" -lm
"$OUT/exhirom_header_test"

echo "=== ExHiROM address mapping ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -O1 -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/exhirom/exhirom_map_test.c" \
    "$ROOT/runner/src/snes/snes_other.c" \
    "$ROOT/runner/src/snes/cart.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    "$ROOT/runner/src/snes/sa1.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -lm -o "$OUT/exhirom_map_test" $STUB_WINS "$RLIB" -lm

echo "=== ExLoROM address mapping ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -O1 -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/exhirom/exlorom_map_test.c" \
    "$ROOT/runner/src/snes/snes_other.c" \
    "$ROOT/runner/src/snes/cart.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    "$ROOT/runner/src/snes/sa1.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -lm -o "$OUT/exlorom_map_test" $STUB_WINS "$RLIB" -lm
"$OUT/exlorom_map_test"
"$OUT/exhirom_map_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/cart/chip_header_test.c" \
    "$ROOT/runner/src/snes/snes_other.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/chip_header_test" "$RLIB" -lm
"$OUT/chip_header_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dsp1/dsp1_test.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    -lm -o "$OUT/dsp1_test" "$RLIB" -lm
"$OUT/dsp1_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dsp1/dsp1_hle_test.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    -lm \
    -o "$OUT/dsp1_hle_test" "$RLIB" -lm
"$OUT/dsp1_hle_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    -DSNESRECOMP_DSP1_HLE=1 \
    "$ROOT/tests/dsp1/dsp1_hle_host_test.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    -lm \
    -o "$OUT/dsp1_hle_host_test" "$RLIB" -lm
(cd "$OUT" && env -u SNESRECOMP_DSP1_ROM ./dsp1_hle_host_test)

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dsp1/dsp1_firmware_test.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    -lm \
    -o "$OUT/dsp1_firmware_test" "$RLIB" -lm
"$OUT/dsp1_firmware_test"

# NEC DSP-2/3/4 loader (synthetic files only); built with and without HLE.
for hle in 0 1; do
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    -DSNESRECOMP_DSP1_HLE=$hle \
    "$ROOT/tests/dsp1/dsp1_variant_loader_test.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    -lm \
    -o "$OUT/dsp1_variant_loader_test_$hle" "$RLIB" -lm
"$OUT/dsp1_variant_loader_test_$hle"
done

# Real DSP-2/3/4 firmware smoke test: skips unless SNESRECOMP_DSPn_ROM is set.
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/dsp1/dsp1_variant_smoke_test.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    -lm \
    -o "$OUT/dsp1_variant_smoke_test" "$RLIB" -lm
"$OUT/dsp1_variant_smoke_test"

echo "=== SA-1 CPU, mapping and peripherals ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_header_test.c" \
    "$ROOT/runner/src/snes/snes_other.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_header_test" "$RLIB" -lm
"$OUT/sa1_header_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_test.c" \
    "$ROOT/runner/src/snes/sa1.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_test" "$RLIB" -lm
"$OUT/sa1_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -DSNESRECOMP_SA1_TIMER_NATIVE=1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_test.c" \
    "$ROOT/runner/src/snes/sa1.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_test_native" "$RLIB" -lm
"$OUT/sa1_test_native"

echo "=== SA-1 quiescence (cart_coproc_quiet_until) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_quiet_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_quiet_test" "$RLIB" -lm
"$OUT/sa1_quiet_test"

echo "=== SA-1 link (two-way queue: the S-CPU's IRQ line announced at the SA-1's clock) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_link_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_link_test" "$RLIB" -lm
"$OUT/sa1_link_test"

echo "=== SA-1 input queue (two-way queue: appends store, the SA-1 replays) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_queue_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_queue_test" "$RLIB" -lm
"$OUT/sa1_queue_test"

echo "=== SA-1 run until the raise, log cut after a boundary (S-CPU block merge, part 2) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_cut_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_cut_test" "$RLIB" -lm
"$OUT/sa1_cut_test"

echo "=== SA-1 measurement tooling (P0 counters, trace hash) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_p0_test.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_p0_test" "$RLIB" -lm
"$OUT/sa1_p0_test"

echo "=== coprocessor quiet-until, per chip ==="
"$CC" -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Wno-type-limits -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/cart/coproc_quiet_test.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" "$ROOT/runner/src/snes/snes_other.c" \
    "$ROOT/runner/src/snes/sa1.c" "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -lm -o "$OUT/coproc_quiet_test" "$RLIB" -lm
"$OUT/coproc_quiet_test"

echo "=== repeat entry of skipped wait-loop laps == stepped laps (log, hash, SA-1 view) ==="
"$CC" -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Wno-type-limits -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/cart/pattern_rep_test.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" "$ROOT/runner/src/snes/snes_other.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -lm -o "$OUT/pattern_rep_test" "$RLIB" -lm
"$OUT/pattern_rep_test" hash
"$OUT/pattern_rep_test" nohash

echo "=== lazy coprocessor sync, per chip ==="
"$CC" -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Wno-type-limits -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/cart/coproc_lazy_test.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" "$ROOT/runner/src/snes/snes_other.c" \
    "$ROOT/runner/src/snes/sa1.c" "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -lm -o "$OUT/coproc_lazy_test" "$RLIB" -lm
"$OUT/coproc_lazy_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/timer_span_test.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_timer_span_test" "$RLIB" -lm
"$OUT/sa1_timer_span_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 -DSNESRECOMP_INTERP_PAGE_TALLY=1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_timing_test.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_timing_test" "$RLIB" -lm
SNESRECOMP_SA1_TIMING=accurate "$OUT/sa1_timing_test"
SNESRECOMP_SA1_TIMING=fast "$OUT/sa1_timing_test"

echo "=== SA-1 interrupt entry log (pinned per timing model) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_interrupt_entry_test.c" \
    "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_interrupt_entry_test" "$RLIB" -lm
SNESRECOMP_SA1_TIMING=accurate "$OUT/sa1_interrupt_entry_test"
SNESRECOMP_SA1_TIMING=fast "$OUT/sa1_interrupt_entry_test"
SNESRECOMP_SA1_TIMING=hybrid "$OUT/sa1_interrupt_entry_test"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_dma_test.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_dma_test" "$RLIB" -lm
for mode in accurate fast hybrid; do
  SNESRECOMP_SA1_TIMING=$mode "$OUT/sa1_dma_test"
done

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_filled_log_test.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_filled_log_test" "$RLIB" -lm
for mode in accurate fast; do
  SNESRECOMP_SA1_TIMING=$mode "$OUT/sa1_filled_log_test"
done

echo "=== SA-1 pattern locks (the S-CPU's compiled instructions as one entry each, appended through the one log call) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_pattern_lock_test.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_pattern_lock_test" "$RLIB" -lm
for mode in accurate fast; do
  SNESRECOMP_SA1_TIMING=$mode "$OUT/sa1_pattern_lock_test"
done
# the same run with the answers hashed (SA1_ANSWER_HASH): grant hits are hashed as the answer a lookup gives and compared to it
"$CC" -std=c11 -Wall -Wextra -Werror -O1 -DSA1_ANSWER_HASH \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_pattern_lock_test.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
 "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_pattern_lock_test_hash" "$RLIB" -lm
SNESRECOMP_SA1_TIMING=accurate "$OUT/sa1_pattern_lock_test_hash"

echo "=== SA-1 compiled code (compiled instructions against the interpreter; designs/sa1-compile.md) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 -DSA1C_EDGE_HOOK \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/sa1/sa1_compiled_test.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_compiled_test" "$RLIB" -lm
SNESRECOMP_SA1_TIMING=accurate "$OUT/sa1_compiled_test"
(cd "$ROOT" && python3 -m pytest tests/v2/test_sa1_target.py -q)
for mode in fast hybrid; do
  SNESRECOMP_SA1_TIMING=$mode "$OUT/sa1_test"
done

echo "=== manual joypad serial protocol ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/joypad/manual_joypad_test.c" \
    "$ROOT/runner/src/snes/joypad.c" \
    -o "$OUT/manual_joypad_test" "$RLIB" -lm
"$OUT/manual_joypad_test"

echo "=== automatic joypad register byte order ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/joypad/auto_joypad_test.c" \
    "$ROOT/runner/src/snes/joypad.c" \
    -o "$OUT/auto_joypad_test" "$RLIB" -lm
"$OUT/auto_joypad_test"

echo "=== port device layer (PortSet: latch, clock, empty port, automatic read, dev_port.h rows) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/joypad/port_set_test.c" \
    "$ROOT/runner/src/snes/joypad.c" \
    -o "$OUT/port_set_test" "$RLIB" -lm
"$OUT/port_set_test"

echo "=== Super Multitap protocol ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/joypad/multitap_test.c" \
    "$ROOT/runner/src/snes/joypad.c" \
    -o "$OUT/multitap_test" "$RLIB" -lm
"$OUT/multitap_test"

echo "=== S-CPU bus-time log: the one append call ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_LOG_CHECK=1 -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/cart" \
    "$ROOT/tests/cart/cpu_log_test.c" \
    "$ROOT/runner/src/snes/cart.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/cpu_log_test" $STUB_WINS "$RLIB" -lm
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -O1 -DNDEBUG -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/cart" \
    "$ROOT/tests/cart/cpu_log_lean_test.c" \
    "$ROOT/runner/src/snes/cart.c" \
    $GC_SECTIONS_LINKER "$ROOT/runner/src/ram_code_track.c" -o "$OUT/cpu_log_lean_test" $STUB_WINS "$RLIB" -lm
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -O1 -DNDEBUG -DSNESRECOMP_POLL_PROBE=1 -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/cart" \
    "$ROOT/tests/cart/desync_counter_test.c" \
    "$ROOT/runner/src/snes/cart.c" \
    $GC_SECTIONS_LINKER "$ROOT/runner/src/ram_code_track.c" -o "$OUT/desync_counter_test" $STUB_WINS "$RLIB" -lm
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_LOG_CHECK=1 -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/cart" \
    "$ROOT/tests/cart/timing_audit_test.c" \
    "$ROOT/runner/src/snes/cart.c" \
    $GC_SECTIONS_LINKER "$ROOT/runner/src/ram_code_track.c" -o "$OUT/timing_audit_test" $STUB_WINS "$RLIB" -lm
"$OUT/timing_audit_test" 2>/dev/null
"$OUT/desync_counter_test"
"$OUT/cpu_log_lean_test"
"$OUT/cpu_log_test"

echo "=== LoROM Game Pak RAM read/write symmetry ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -O1 -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/cart" \
    "$ROOT/tests/cart/cart_lorom_sram_test.c" \
    "$ROOT/runner/src/snes/cart.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/cart_lorom_sram_test" $STUB_WINS "$RLIB" -lm
"$OUT/cart_lorom_sram_test"

echo "=== header SRAM size decoding ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/cart/sram_size_header_test.c" \
    "$ROOT/runner/src/snes/snes_other.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sram_size_header_test" "$RLIB" -lm
"$OUT/sram_size_header_test"

echo "=== unmapped cartridge reads return open bus ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/cart" \
    "$ROOT/tests/cart/cart_unmapped_read_test.c" \
    "$ROOT/runner/src/cpu_state.c" \
    "$ROOT/runner/src/snes/cart.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/cart_unmapped_read_test" $STUB_WINS "$RLIB" -lm
"$OUT/cart_unmapped_read_test"

echo "=== RAM-code write tracking: regions, generations, the bounded write log (check build and release) ==="
for RCT_DEF in -DSNESRECOMP_LOG_CHECK=1 -DSNESRECOMP_LOG_CHECK=0; do
"$CC" -std=c11 -Wall -Wextra -Werror -O1 $RCT_DEF \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/ram_code/ram_code_track_test.c" "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/ram_code_track_test" "$RLIB" -lm
"$OUT/ram_code_track_test" "$OUT/ram_code_track_test.log"
done

echo "=== RAM-code write tracking: S-CPU stores (cpu_write8/16, block-move byte runs, direct helpers) ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/cart" -I "$ROOT/tests/ram_code" \
    "$ROOT/tests/ram_code/ram_code_cpu_write_test.c" \
    "$ROOT/runner/src/cpu_state.c" \
    "$ROOT/runner/src/snes/cart.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/ram_code_cpu_write_test" $STUB_WINS "$RLIB" -lm
"$OUT/ram_code_cpu_write_test"

echo "=== RAM-code write tracking: DMA, HDMA, WMDATA, reset fill, state load (real dma.c + snes.c) ==="
"$CC" -std=c11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/ram_code" \
    "$ROOT/tests/ram_code/ram_code_snes_write_test.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" \
    "$ROOT/runner/src/snes/sdd1.c" "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/ram_code_snes_write_test" "$RLIB" -lm
"$OUT/ram_code_snes_write_test"

echo "=== RAM-code write tracking: SA-1 I-RAM/BW-RAM (S-CPU port, SA-1 stores, SA-1 DMA, reset) ==="
"$CC" -std=c11 -Wall -Wextra -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ram_code/ram_code_sa1_write_test.c" \
    "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/ram_code_sa1_write_test" "$RLIB" -lm
"$OUT/ram_code_sa1_write_test"

echo "=== RAM images and the wait-loop contract (ram_image_at, ram_region_gen) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/ram_code/ram_images_test.c" "$ROOT/runner/src/ram_images.c" "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/ram_images_test" "$RLIB" -lm
"$OUT/ram_images_test"

echo "=== RAM-code capture recorder: ranges, entries, versions, image bytes ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/ram_code/ram_code_capture_test.c" "$ROOT/runner/src/snes/ram_code_capture.c" \
    -o "$OUT/ram_code_capture_test" "$RLIB" -lm
"$OUT/ram_code_capture_test"

echo "=== ROM page table equals the per-access derivation (all cart types, register writes, state load) ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/cart" \
    "$ROOT/tests/cart/cart_rom_page_table_test.c" \
    "$ROOT/runner/src/snes/cart.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -o "$OUT/cart_rom_page_table_test" $STUB_WINS "$RLIB" -lm
"$OUT/cart_rom_page_table_test"

echo "=== bus class table equals the per-access classifiers (every address, every cart type) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/cart/bus_class_table_test.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/bus_class_table_test" "$RLIB" -lm
"$OUT/bus_class_table_test"

echo "=== Cx4 bus/event log (default off, observation only) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/cx4_buslog_test.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    -lm -o "$OUT/cx4_buslog_test" "$RLIB" -lm
"$OUT/cx4_buslog_test" "$OUT/cx4_buslog_test.log"

echo "=== Timing reference switch (accessor default, Cx4 page-load cost per value) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/cx4_timing_ref_test.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    -lm -o "$OUT/cx4_timing_ref_test" "$RLIB" -lm
"$OUT/cx4_timing_ref_test"

echo "=== announce channel ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/announce_test.c" \
    "$ROOT/runner/src/snes/announce.c" \
    -o "$OUT/announce_test" "$RLIB" -lm
"$OUT/announce_test"

echo "=== 65816 shape table with edges, per timing model (derived from interp816) ==="
sed -n '/^uint32_t cpu_region_speed/,/^}/p' "$ROOT/runner/src/cpu_state.c" | sed '1i #include <stdint.h>\nint g_memsel;' > "$OUT/cpu_region_speed_copy.c"
"$CC" -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
    -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" \
    "$ROOT/tests/interp816/shape65_test.c" "$OUT/cpu_region_speed_copy.c" \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" \
    -o "$OUT/shape65_test" "$RLIB" -lm
"$OUT/shape65_test"

echo "=== queue members (Rules 9-11 interface) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 -DQM_CHECK=1 \
    -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" \
    "$ROOT/tests/queue/qm_test.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" \
    "$ROOT/runner/src/snes/announce.c" \
    -o "$OUT/qm_test" "$RLIB" -lm
"$OUT/qm_test"
"$CC" -std=c11 -Wall -Wextra -Werror -O2 -DNDEBUG -c -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" \
    "$ROOT/runner/src/snes/queue/qm_base.c" -o "$OUT/qm_base_release.o"

echo "=== new timing core (SNESRECOMP_NEW_CORE): log, scheduler, segments, events, S-CPU, bridge, save ==="
CORE_SRC="$ROOT/runner/src/core"
SHP="$ROOT/runner/src/snes/shapes"
sed -n '/^uint32_t cpu_region_speed/,/^}/p' "$ROOT/runner/src/cpu_state.c" | sed '1i #include <stdint.h>\nint g_memsel;' > "$OUT/cpu_region_speed_copy.c"
CORE_CFLAGS="-std=c11 -Wall -Wextra -Werror -O1 -Wno-unused-parameter -DSNESRECOMP_NEW_CORE -I $ROOT/runner/src/snes -I $ROOT/runner/src/snes/queue -I $CORE_SRC"
# the members of the core that need no 65816 tables
"$CC" $CORE_CFLAGS "$ROOT/tests/core/log_test.c" "$CORE_SRC/core_log.c" "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_log_test" "$RLIB_CORE" -lm
"$OUT/core_log_test"
"$CC" $CORE_CFLAGS "$ROOT/tests/core/sched_test.c" "$CORE_SRC/core_sched.c" "$CORE_SRC/core_link.c" "$CORE_SRC/core_log.c" "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_sched_test" "$RLIB_CORE" -lm
"$OUT/core_sched_test"
"$CC" $CORE_CFLAGS "$ROOT/tests/core/segment_test.c" "$CORE_SRC/core_segment.c" "$CORE_SRC/core_sched.c" "$CORE_SRC/core_link.c" "$CORE_SRC/core_log.c" "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_segment_test" "$RLIB_CORE" -lm
"$OUT/core_segment_test"
# the shared device-CPU component (core_dev_cpu.h): recording bus, decode-ahead validation, step-row unit, catch-up loop on a synthetic device
"$CC" $CORE_CFLAGS "$ROOT/tests/core/dev_cpu_test.c" "$CORE_SRC/core_dev_cpu.c" "$CORE_SRC/core_segment.c" "$CORE_SRC/core_sched.c" "$CORE_SRC/core_link.c" "$CORE_SRC/core_log.c" "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_dev_cpu_test" "$RLIB_CORE" -lm
"$OUT/core_dev_cpu_test"
"$CC" $CORE_CFLAGS "$ROOT/tests/core/events_test.c" "$CORE_SRC/core_events.c" "$CORE_SRC/core_segment.c" "$CORE_SRC/core_sched.c" "$CORE_SRC/core_link.c" "$CORE_SRC/core_log.c" "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_events_test" "$RLIB_CORE" -lm
# the generic link (spec 7.4a): two synthetic participants, no device
"$CC" $CORE_CFLAGS "$ROOT/tests/core/link_test.c" "$CORE_SRC/core_link.c" "$CORE_SRC/core_sched.c" "$CORE_SRC/core_save.c" "$CORE_SRC/core_log.c" "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_link_test" "$RLIB_CORE" -lm
"$OUT/core_link_test"
"$OUT/core_events_test"
# the S-CPU wrapper, bridge and save framework: every core file plus the 65816 tables and interp816
# the core without the board (core_board.c, core_ppu.c, core_apu.c, core_sa1.c link the cart, PPU and APU leaves, which only the board harnesses pull from the runner library; core_run.c builds the board, core_capture.c watches it)
CORE_NO_BOARD=$(ls "$CORE_SRC"/core_*.c | grep -v -e "/core_board\.c$" -e "/core_ppu\.c$" -e "/core_apu\.c$" -e "/core_sa1\.c$" -e "/core_gsu\.c$" -e "/core_cx4\.c$" -e "/core_dsp1\.c$" -e "/core_sdd1\.c$" -e "/core_msu1\.c$" -e "/core_run\.c$" -e "/core_capture\.c$" -e "/core_video\.c$")
for t in scpu scpu_wait bridge bridge_irq bridge_cycles block_fastrom idle_variant save idle_irq startup_log refresh_member_end block_table access_clock scpu_eval; do
    "$CC" $CORE_CFLAGS "$ROOT/tests/core/${t}_test.c" $CORE_NO_BOARD \
        "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
        "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" \
        "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
        "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
        "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_${t}_test" "$RLIB_CORE" -lm
    "$OUT/core_${t}_test"
done
# the plain board (core_board): the S-CPU wrapper on WRAM, the cart leaf and the I/O registers; the leaves come from the runner library; video: the host video (core_video); input: the host's controllers (core_run_set_input)
for t in board ppu irq apu apu_phase reset_entry refresh_cycle bsnes_exec dma_cut_join dma_refresh_order dma_sample_order soft_reset em_case state halt_predict halt_effects halt_slot run video input reftrace audio sa1 sa1_dev sa1_wrapper sa1_read; do
    "$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -DIH_ROOT="\"$ROOT\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" "$ROOT/tests/core/${t}_test.c" "$CORE_SRC"/core_*.c \
        "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
        "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
        "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
        "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
        "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_${t}_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lm
    "$OUT/core_${t}_test"
done
# the compiled tier's glue (core_compiled.c) comes from the runner library alone: no core source on the command line
"$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS "$ROOT/tests/core/compiled_link_test.c" -o "$OUT/core_compiled_link_test" $GC_SECTIONS_LINKER "$RLIB_CORE" -lm
"$OUT/core_compiled_link_test"
# the runner entry with the compiled tier: a synthetic ROM through tools/newcore_build.py (analyzer, front end, emitter, gcc -shared), loaded and run
# against the interpreted run (-rdynamic: the module resolves the glue in the harness)
"$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wl,--export-dynamic-symbol='ce_*' -DIH_ROOT="\"$ROOT\"" -DRC_WORK="\"$OUT/run_compiled\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" \
    "$ROOT/tests/core/run_compiled_test.c" "$CORE_SRC"/core_*.c \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
    "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_run_compiled_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lm -ldl
"$OUT/core_run_compiled_test"
# a model is a (behavior, timing) pair: a named model runs its own behavior variant (interpreter, table, compiled module); an emulation-mode RMW tells them apart
"$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wno-unused-function -Wl,--export-dynamic-symbol='ce_*' -DIH_ROOT="\"$ROOT\"" -DRC_WORK="\"$OUT/model_pair\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" \
    "$ROOT/tests/core/model_pair_test.c" "$CORE_SRC"/core_*.c \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
    "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_model_pair_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lm -ldl
"$OUT/core_model_pair_test"
# a halt's bus effects before the accesses after its edge in both tiers (spec 4.2, I6): the same build path, its own work directory
"$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wl,--export-dynamic-symbol='ce_*' -DIH_ROOT="\"$ROOT\"" -DRC_WORK="\"$OUT/halt_effects_compiled\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" -I "$ROOT/tests/core" \
    "$ROOT/tests/core/halt_effects_compiled_test.c" "$CORE_SRC"/core_*.c \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
    "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_halt_effects_compiled_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lm -ldl
"$OUT/core_halt_effects_compiled_test"
# the DMA family's rules between requests (D12 cut, D14 join, MD7, D16) in both tiers: interpreted = compiled = merged (dma_cut_join_test.c checks the mechanics)
"$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wl,--export-dynamic-symbol='ce_*' -DIH_ROOT="\"$ROOT\"" -DRC_WORK="\"$OUT/dma_cut_join_compiled\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" -I "$ROOT/tests/core" \
    "$ROOT/tests/core/dma_cut_join_compiled_test.c" "$CORE_SRC"/core_*.c \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
    "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_dma_cut_join_compiled_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lm -ldl
"$OUT/core_dma_cut_join_compiled_test"
# the VRAM data-port gate (the board supplies the PPU the beam and tags an HDMA write) in both tiers, every (execution, cost) pair: the same build path, its own work directory
"$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wl,--export-dynamic-symbol='ce_*' -DIH_ROOT="\"$ROOT\"" -DRC_WORK="\"$OUT/ppu_beam_compiled\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" -I "$ROOT/tests/core" \
    "$ROOT/tests/core/ppu_beam_compiled_test.c" "$CORE_SRC"/core_*.c \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
    "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_ppu_beam_compiled_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lm -ldl
"$OUT/core_ppu_beam_compiled_test"
# the PPU's read side while it displays (the beam hook answers $2138 / $213B per ppu_access_rule, $2116 / $2117 / $2139 / $213A per ppu_vram_read_gate) in both tiers, every (execution, cost) pair
"$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wl,--export-dynamic-symbol='ce_*' -DIH_ROOT="\"$ROOT\"" -DRC_WORK="\"$OUT/ppu_display_reads_compiled\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" -I "$ROOT/tests/core" \
    "$ROOT/tests/core/ppu_display_reads_compiled_test.c" "$CORE_SRC"/core_*.c \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
    "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_ppu_display_reads_compiled_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lm -ldl
"$OUT/core_ppu_display_reads_compiled_test"
# the tiers on an SA-1 board: an S-CPU read of SA-1 space published up to its point (spec 4.6 option A), merged blocks with the S-CPU's
# current-block record, cut at such a read and resumed (spec 6.15): the same build path, its own work directory
"$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wl,--export-dynamic-symbol='ce_*' -DIH_ROOT="\"$ROOT\"" -DRC_WORK="\"$OUT/sa1_read_compiled\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" -I "$ROOT/tests/core" \
    "$ROOT/tests/core/sa1_read_compiled_test.c" "$CORE_SRC"/core_*.c \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
    "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_sa1_read_compiled_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lm -ldl
"$OUT/core_sa1_read_compiled_test"
# tracked code on the board (every WRAM write path, the running-range exit rule, mirror-bank images, re-entry after a hand-back) and the runtime
# capture (designs/core-capture.md): synthetic ROMs through tools/newcore_build.py, compiled == interpreted under every timing model
"$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wl,--export-dynamic-symbol='ce_*' -DIH_ROOT="\"$ROOT\"" -DRC_WORK="\"$OUT/capture\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" \
    "$ROOT/tests/core/capture_test.c" "$CORE_SRC"/core_*.c \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
    "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/cpu_region_speed_copy.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/core_capture_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lm -ldl
"$OUT/core_capture_test"

echo "=== gpu ppu (raw Vulkan, pass A): extension rule, fuzz against the software drawer, scenes, the new core's video, with the compiled tier ==="
# designs/vulkan-ppu.md. Needs glslc, the Vulkan headers and loader at build time (optional: without them the section says SKIP and why),
# and a Vulkan device at run time (the CPU one, Mesa's lavapipe, is preferred: SNESRECOMP_GPU_DEVICE overrides; with no device at all each
# test prints SKIP with the reason). The tests compare the GPU picture with the software drawer's, byte for byte.
GPU_SRC="$ROOT/runner/src/gpu"
if ! command -v glslc >/dev/null 2>&1; then
    echo "SKIP gpu ppu: glslc not found (shaderc / the Vulkan SDK); nothing was built or compared"
elif ! printf '#include <vulkan/vulkan.h>\nint main(void){return vkCreateInstance==0;}\n' | "$CC" -x c - -o "$OUT/gpu_vk_probe" -lvulkan >/dev/null 2>&1; then
    echo "SKIP gpu ppu: the Vulkan headers or loader (libvulkan) are missing; nothing was built or compared"
else
    mkdir -p "$OUT/gpu"
    glslc --target-env=vulkan1.1 -O -mfmt=c "$GPU_SRC/shaders/ppu_pass_a.comp" -o "$OUT/gpu/ppu_pass_a.spv.inc"
    GPU_CFLAGS="-std=c11 -Wall -Wextra -Werror -O2 -ffunction-sections -fdata-sections -I $ROOT/runner/src -I $ROOT/runner/src/snes -I $GPU_SRC -I $OUT/gpu"
    for f in ppu ppu_legacy hd_jobs; do
        "$CC" -std=c11 -O1 -w -ffunction-sections -fdata-sections -DSNESRECOMP_REVERSE_DEBUG=0 -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
            -c "$ROOT/runner/src/snes/$f.c" -o "$OUT/gpu/$f.o"
    done
    "$CC" $GPU_CFLAGS "$ROOT/tests/gpu/gpu_vk_ext_test.c" "$GPU_SRC/gpu_vk.c" -o "$OUT/gpu_vk_ext_test" -lvulkan
    "$OUT/gpu_vk_ext_test"
    for t in gpu_ppu_fuzz gpu_ppu_scenes; do
        "$CC" $GPU_CFLAGS "$ROOT/tests/gpu/${t}_test.c" "$GPU_SRC/gpu_ppu.c" "$GPU_SRC/gpu_vk.c" "$OUT/gpu/ppu.o" "$OUT/gpu/ppu_legacy.o" "$OUT/gpu/hd_jobs.o" \
            -o "$OUT/${t}_test" $GC_SECTIONS_LINKER "$RLIB" -lvulkan -lm
        "$OUT/${t}_test"
    done
    SHP="$ROOT/runner/src/snes/shapes"
    sed -n '/^uint32_t cpu_region_speed/,/^}/p' "$ROOT/runner/src/cpu_state.c" | sed '1i #include <stdint.h>\nint g_memsel;' > "$OUT/gpu/region_speed.c"
    "$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wno-unused-function -DSNESRECOMP_GPU_PPU -I "$ROOT/runner/src" -I "$ROOT/tests/dma" -I "$GPU_SRC" -I "$OUT/gpu" \
        "$ROOT/tests/gpu/gpu_video_test.c" "$GPU_SRC/gpu_ppu.c" "$GPU_SRC/gpu_vk.c" "$CORE_SRC"/core_*.c \
        "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
        "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
        "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
        "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/gpu/region_speed.c" \
        "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/gpu_video_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lvulkan -lm
    "$OUT/gpu_video_test"
    # the GPU drawer with the compiled tier: run_compiled_test's ROM built into a module (tools/newcore_build.py), --gpu-ppu verify against the interpreted picture
    "$CC" -ffunction-sections -fdata-sections $CORE_CFLAGS -Wno-unused-function -DSNESRECOMP_GPU_PPU -Wl,--export-dynamic-symbol='ce_*' \
        -DIH_ROOT="\"$ROOT\"" -DRC_WORK="\"$OUT/gpu_compiled\"" -I "$ROOT/runner/src" -I "$ROOT/tests/dma" -I "$GPU_SRC" -I "$OUT/gpu" \
        "$ROOT/tests/gpu/gpu_compiled_test.c" "$GPU_SRC/gpu_ppu.c" "$GPU_SRC/gpu_vk.c" "$CORE_SRC"/core_*.c \
        "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
        "$SHP/shape_registry.c" "$SHP/dma_shape.c" "$SHP/scpu_dma_shapes.c" "$SHP/halt_shapes.c" "$SHP/bus_timing.c" "$SHP/dev_shape.c" "$SHP/scpu_timing.c" "$SHP/apu_timing.c" \
        "$SHP/source_summary.c" "$SHP/device_use.c" "$SHP/fx3_shapes.c" "$SHP/fx3_dev_timing.c" \
        "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/gpu/region_speed.c" \
        "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/gpu_compiled_test" $GC_SECTIONS_LINKER $STUB_WINS "$RLIB_CORE" -lvulkan -lm -ldl
    "$OUT/gpu_compiled_test"
fi

echo "=== host video: the new core's session in the desktop host (SDL offscreen; designs/host-video.md step B) ==="
# host_main.c's NewCoreSessionMain on the synthetic ROM of tests/core/video_test.c: the field picture, rendering on vs off, headless capture; input_rom.h's ROM with --input-script.
# Needs SDL and OpenGL (the host links its GL presenter); skipped where they are absent. No window on screen, no audio device.
NCS_CORE="$ROOT/runner/src/core"
NCS_SHP="$ROOT/runner/src/snes/shapes"
sed -n '/^uint32_t cpu_region_speed/,/^}/p' "$ROOT/runner/src/cpu_state.c" | sed '1i #include <stdint.h>\nint g_memsel;' > "$OUT/ncs_region_speed.c"
NCS_SDL=""
if pkg-config --exists sdl3 2>/dev/null; then NCS_SDL="sdl3"; NCS_BACKEND="-DSNESRECOMP_SDL3=1"
elif pkg-config --exists sdl2 2>/dev/null; then NCS_SDL="sdl2"; NCS_BACKEND=""; fi
if [ -n "$NCS_SDL" ] && pkg-config --exists gl 2>/dev/null; then
    NCS_INC=(-I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$NCS_CORE" -I "$ROOT/runner/src/snes/queue" -I "$ROOT/runner/src/desktop" -I "$ROOT/tests/dma"
             -I "$ROOT/third_party" -I "$ROOT/third_party/gl_core")
    for d in "$ROOT"/external/shared-cores/*/include; do [ -d "$d" ] && NCS_INC+=(-I "$d"); done
    NCS_D="$ROOT/runner/src/desktop"
    # shellcheck disable=SC2046
    "$CC" -std=gnu11 -O1 -w -ffunction-sections -fdata-sections -DSNESRECOMP_NEW_CORE=1 -DSDL_MAIN_HANDLED $(pkg-config --cflags "$NCS_SDL") $NCS_BACKEND "${NCS_INC[@]}" \
        "$ROOT/tests/host/new_core_session_test.c" "$NCS_CORE"/core_*.c \
        "$NCS_D/opengl.c" "$NCS_D/glsl_shader.c" "$NCS_D/hd_gpu.c" "$ROOT/third_party/gl_core/gl_core_3_1.c" \
        "$NCS_D/host_clock.c" "$NCS_D/frame_views.c" "$NCS_D/secondary_views.c" "$NCS_D/presentation_history.c" "$NCS_D/config.c" \
        "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
        "$NCS_SHP/shape_registry.c" "$NCS_SHP/dma_shape.c" "$NCS_SHP/scpu_dma_shapes.c" "$NCS_SHP/halt_shapes.c" "$NCS_SHP/bus_timing.c" "$NCS_SHP/dev_shape.c" "$NCS_SHP/scpu_timing.c" "$NCS_SHP/apu_timing.c" \
        "$NCS_SHP/source_summary.c" "$NCS_SHP/device_use.c" "$NCS_SHP/fx3_shapes.c" "$NCS_SHP/fx3_dev_timing.c" \
        "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/ncs_region_speed.c" \
        "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" "$ROOT/external/shared-cores/recomp-persistence-core/src/atomic_file.c" -o "$OUT/new_core_session_test" $GC_SECTIONS_LINKER $STUB_WINS \
        "$RLIB_CORE" $(pkg-config --libs "$NCS_SDL" gl) -lm -ldl
    env -u DISPLAY -u WAYLAND_DISPLAY SDL_VIDEODRIVER=offscreen SDL_AUDIODRIVER=dummy "$OUT/new_core_session_test"
else
    echo "  (skipped: no SDL2/SDL3 or OpenGL pkg-config)"
fi

echo "=== interp harness: conformance of the S-CPU (core_scpu on interp816) against the bsnes reference, every behavior x timing pair ==="
IH_SRC="$ROOT/runner/src/core"; IH_SHP="$ROOT/runner/src/snes/shapes"
# the S-CPU core without the board (core_board/core_ppu/core_apu link the cart, PPU and APU leaves; core_run builds the board): the harness drives core_scpu on synthetic memory
IH_CORE=$(ls "$IH_SRC"/core_*.c | grep -v -e "/core_board\.c$" -e "/core_ppu\.c$" -e "/core_apu\.c$" -e "/core_sa1\.c$" -e "/core_gsu\.c$" -e "/core_cx4\.c$" -e "/core_dsp1\.c$" -e "/core_sdd1\.c$" -e "/core_msu1\.c$" -e "/core_run\.c$" -e "/core_capture\.c$" -e "/core_video\.c$")
sed -n '/^uint32_t cpu_region_speed/,/^}/p' "$ROOT/runner/src/cpu_state.c" | sed '1i #include <stdint.h>\nint g_memsel;' > "$OUT/interp_harness_region_speed.c"
"$CC" -std=c11 -Wall -Wextra -Werror -O1 -Wno-unused-parameter -DSNESRECOMP_NEW_CORE -DIH_GOLDEN="\"$ROOT/tests/interp/golden/bsnes-v115-insn.trace\"" \
    -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" -I "$IH_SRC" -I "$ROOT/tests/interp" \
    "$ROOT/tests/interp/interp_harness_conformance_test.c" "$ROOT/tests/interp/ih_fixture.c" "$ROOT/tests/interp/ih_golden.c" $IH_CORE \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$IH_SHP/shape_registry.c" "$IH_SHP/dma_shape.c" "$IH_SHP/scpu_dma_shapes.c" "$IH_SHP/halt_shapes.c" "$IH_SHP/bus_timing.c" "$IH_SHP/dev_shape.c" "$IH_SHP/scpu_timing.c" \
    "$IH_SHP/source_summary.c" "$IH_SHP/device_use.c" "$IH_SHP/fx3_shapes.c" "$IH_SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/interp_harness_region_speed.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/interp_harness_conformance_test" "$RLIB_CORE" -lm
"$OUT/interp_harness_conformance_test"

echo "=== interp harness: per-model checks (fpga and bsnes sample points, halt landings, mesence behavior placeholder) ==="
IH_SRC="$ROOT/runner/src/core"; IH_SHP="$ROOT/runner/src/snes/shapes"
# the S-CPU core without the board (core_board/core_ppu/core_apu link the cart, PPU and APU leaves; core_run builds the board): the harness drives core_scpu on synthetic memory
IH_CORE=$(ls "$IH_SRC"/core_*.c | grep -v -e "/core_board\.c$" -e "/core_ppu\.c$" -e "/core_apu\.c$" -e "/core_sa1\.c$" -e "/core_gsu\.c$" -e "/core_cx4\.c$" -e "/core_dsp1\.c$" -e "/core_sdd1\.c$" -e "/core_msu1\.c$" -e "/core_run\.c$" -e "/core_capture\.c$" -e "/core_video\.c$")
sed -n '/^uint32_t cpu_region_speed/,/^}/p' "$ROOT/runner/src/cpu_state.c" | sed '1i #include <stdint.h>\nint g_memsel;' > "$OUT/interp_harness_region_speed.c"
"$CC" -std=c11 -Wall -Wextra -Werror -O1 -Wno-unused-parameter -DSNESRECOMP_NEW_CORE \
    -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" -I "$IH_SRC" -I "$ROOT/tests/interp" \
    "$ROOT/tests/interp/interp_harness_models_test.c" "$ROOT/tests/interp/ih_fixture.c" $IH_CORE \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$IH_SHP/shape_registry.c" "$IH_SHP/dma_shape.c" "$IH_SHP/scpu_dma_shapes.c" "$IH_SHP/halt_shapes.c" "$IH_SHP/bus_timing.c" "$IH_SHP/dev_shape.c" "$IH_SHP/scpu_timing.c" \
    "$IH_SHP/source_summary.c" "$IH_SHP/device_use.c" "$IH_SHP/fx3_shapes.c" "$IH_SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/interp_harness_region_speed.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/interp_harness_models_test" "$RLIB_CORE" -lm
"$OUT/interp_harness_models_test"

echo "=== interp harness: tier equality (I6; the compiled tier is the new emitter's), tier hand-back, opcode coverage ==="
IH_SRC="$ROOT/runner/src/core"; IH_SHP="$ROOT/runner/src/snes/shapes"
# the S-CPU core without the board (core_board/core_ppu/core_apu link the cart, PPU and APU leaves; core_run builds the board): the harness drives core_scpu on synthetic memory
IH_CORE=$(ls "$IH_SRC"/core_*.c | grep -v -e "/core_board\.c$" -e "/core_ppu\.c$" -e "/core_apu\.c$" -e "/core_sa1\.c$" -e "/core_gsu\.c$" -e "/core_cx4\.c$" -e "/core_dsp1\.c$" -e "/core_sdd1\.c$" -e "/core_msu1\.c$" -e "/core_run\.c$" -e "/core_capture\.c$" -e "/core_video\.c$")
sed -n '/^uint32_t cpu_region_speed/,/^}/p' "$ROOT/runner/src/cpu_state.c" | sed '1i #include <stdint.h>\nint g_memsel;' > "$OUT/interp_harness_region_speed.c"
"$CC" -std=c11 -Wall -Wextra -Werror -O1 -Wno-unused-parameter -DSNESRECOMP_NEW_CORE -rdynamic -DIH_ROOT="\"$ROOT\"" -DIH_WORK="\"$OUT/ih_compiled\"" \
    -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" -I "$IH_SRC" -I "$ROOT/tests/interp" \
    "$ROOT/tests/interp/interp_harness_tier_test.c" "$ROOT/tests/interp/ih_fixture.c" "$ROOT/tests/interp/ih_tier.c" "$ROOT/tests/interp/ih_compiled.c" $IH_CORE \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" \
    "$IH_SHP/shape_registry.c" "$IH_SHP/dma_shape.c" "$IH_SHP/scpu_dma_shapes.c" "$IH_SHP/halt_shapes.c" "$IH_SHP/bus_timing.c" "$IH_SHP/dev_shape.c" "$IH_SHP/scpu_timing.c" \
    "$IH_SHP/source_summary.c" "$IH_SHP/device_use.c" "$IH_SHP/fx3_shapes.c" "$IH_SHP/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" "$OUT/interp_harness_region_speed.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/interp_harness_tier_test" "$RLIB_CORE" -lm -ldl
"$OUT/interp_harness_tier_test"
# without the analyzer the compiled tier cannot compile a program: the test must fail at once (nonzero, one clear message), not report a departure
# per program (its output goes to a file: the message is the expected one here)
if SNESRECOMP_NATIVE_ANALYZER="$OUT/absent/snesrecomp-analyze" "$OUT/interp_harness_tier_test" > "$OUT/interp_harness_tier_noanalyzer.log" 2>&1; then
    echo "FAIL interp harness tier: it passed without an analyzer (see $OUT/interp_harness_tier_noanalyzer.log)"; exit 1
elif ! grep -q "^FAIL interp harness tier: no analyzer binary at $OUT/absent/snesrecomp-analyze" "$OUT/interp_harness_tier_noanalyzer.log"; then
    echo "FAIL interp harness tier: without an analyzer it failed without the message (see $OUT/interp_harness_tier_noanalyzer.log)"; exit 1
else
    echo "interp harness tier without an analyzer: fails at once with the message: ok"
fi

echo "=== device shape tables: S-CPU (math unit, H/V IRQ, NMI, beam flags, auto-joypad, latch) at both timing references ==="
"$CC" -std=gnu11 -O1 -Wall -Wextra -DSNESRECOMP_REVERSE_DEBUG=0 -ffunction-sections -fdata-sections \
    -I "$ROOT/tests/dma" -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" -I "$ROOT/runner/src/snes/shapes" \
    "$ROOT/tests/shapes/scpu_timing_test.c" "$ROOT/runner/src/snes/shapes/dev_shape.c" "$ROOT/runner/src/snes/shapes/shape_registry.c" "$ROOT/runner/src/snes/shapes/scpu_timing.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -lm -o "$OUT/scpu_timing_test" "$RLIB_CORE" -lm
"$OUT/scpu_timing_test" bsnes
"$OUT/scpu_timing_test" fpga

echo "=== device shape tables: SA-1 (arithmetic, bit port, timer, message/IRQ registers) ==="
for REF in bsnes fpga; do
"$CC" -std=gnu11 -O1 -Wall -Wextra \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" -I "$ROOT/runner/src/snes/shapes" \
    "$ROOT/tests/shapes/sa1_timing_test.c" "$ROOT/runner/src/snes/shapes/dev_shape.c" "$ROOT/runner/src/snes/shapes/shape_registry.c" "$ROOT/runner/src/snes/shapes/sa1_timing.c" \
    "$ROOT/runner/src/snes/tier2_capture.c" "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/sa1_timing_shapes_test" "$RLIB_CORE" -lm
"$OUT/sa1_timing_shapes_test" $REF
done

echo "=== device shape tables: S-DD1 decompressor rate ==="
"$CC" -std=gnu11 -O1 -Wall -Wextra \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" -I "$ROOT/runner/src/snes/shapes" \
    "$ROOT/tests/shapes/sdd1_timing_test.c" "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/snes/shapes/dev_shape.c" "$ROOT/runner/src/snes/shapes/shape_registry.c" "$ROOT/runner/src/snes/shapes/sdd1_timing.c" \
    -o "$OUT/sdd1_timing_shapes_test" "$RLIB_CORE" -lm
"$OUT/sdd1_timing_shapes_test" bsnes
"$OUT/sdd1_timing_shapes_test" fpga

echo "=== device shape tables: Super FX device side (start, code cache, buffers, pixel flush, STOP/IRQ) ==="
for REF in bsnes fpga; do
"$CC" -std=gnu11 -O1 -Wall -Wextra -Wno-unused-function -Wno-unused-variable \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" -I "$ROOT/runner/src/snes/shapes" \
    "$ROOT/tests/shapes/superfx_dev_timing_test.c" "$ROOT/runner/src/snes/shapes/dev_shape.c" "$ROOT/runner/src/snes/shapes/shape_registry.c" "$ROOT/runner/src/snes/shapes/superfx_dev_timing.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/ram_code_track.c" \
    -o "$OUT/superfx_dev_timing_test" "$RLIB_CORE" -lm
"$OUT/superfx_dev_timing_test" $REF
done

echo "=== device shape tables: MSU-1 (no busy timing, 44.1 kHz source) ==="
for REF in bsnes fpga; do
"$CC" -std=gnu11 -O1 -Wall -Wextra \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" -I "$ROOT/runner/src/snes/shapes" \
    "$ROOT/tests/shapes/msu1_timing_test.c" "$ROOT/runner/src/snes/msu1.c" \
    "$ROOT/runner/src/snes/shapes/dev_shape.c" "$ROOT/runner/src/snes/shapes/shape_registry.c" "$ROOT/runner/src/snes/shapes/msu1_timing.c" \
    -o "$OUT/msu1_timing_shapes_test" "$RLIB_CORE" -lm
"$OUT/msu1_timing_shapes_test" $REF
done

echo "=== port wait (SPC700 port announcements, poll-loop plan) ==="
for APU_NATIVE in 0 1; do
"$CC" -std=c11 -Wall -Wextra -Werror -O1 -DSNESRECOMP_APU_NATIVE=$APU_NATIVE \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/spc" \
    "$ROOT/tests/port_wait/port_wait_test.c" \
    "$ROOT/runner/src/snes/apu.c" \
    "$ROOT/runner/src/snes/spc.c" \
    "$ROOT/runner/src/snes/dsp.c" \
    "$ROOT/runner/src/snes/dsp_clock.c" \
    "$ROOT/runner/src/snes/announce.c" \
    -o "$OUT/port_wait_test_$APU_NATIVE" "$RLIB" -lm
"$OUT/port_wait_test_$APU_NATIVE"
done

echo "=== runtime dispatch ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/runtime_dispatch/known_lle_entry_test.c" \
    "$ROOT/runner/src/cpu_state.c" \
    "$ROOT/runner/src/snes/cart.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    "$ROOT/runner/src/snes/sa1.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    $GC_SECTIONS_LINKER -lm -o "$OUT/known_lle_entry_test" $STUB_WINS "$RLIB" -lm
"$OUT/known_lle_entry_test"

echo "=== RAM image dispatch ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/runtime_dispatch/ram_image_dispatch_test.c" \
    "$ROOT/runner/src/cpu_state.c" \
    "$ROOT/runner/src/snes/cart.c" \
    "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    "$ROOT/runner/src/snes/sa1.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/snes/interp816.c" \
    "$ROOT/runner/src/ram_code_track.c" "$ROOT/runner/src/ram_images.c" \
    $GC_SECTIONS_LINKER -lm -o "$OUT/ram_image_dispatch_test" $STUB_WINS "$RLIB" -lm
"$OUT/ram_image_dispatch_test"

echo "=== production diagnostic gates ==="
stub_wins_cc "$RLIB" -std=c11 -Wall -Wextra -Werror \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/runtime_dispatch/diagnostic_gates_test.c" \
    "$ROOT/runner/src/common_cpu_infra.c" \
    $GC_SECTIONS_LINKER -o "$OUT/diagnostic_gates_test" $STUB_WINS "$RLIB" -lm
"$OUT/diagnostic_gates_test"

echo "=== rollback state digest ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/netplay/rb_state_digest_test.c" \
    "$ROOT/runner/src/netplay/snes_state_digest.c" \
    "$ROOT/runner/src/snes/joypad.c" \
    "$ROOT/runner/src/snes/apu.c" \
    "$ROOT/runner/src/snes/spc.c" \
    "$ROOT/runner/src/snes/dsp.c" \
    "$ROOT/runner/src/snes/dsp_clock.c" \
    "$ROOT/runner/src/crc32.c" \
    -o "$OUT/rb_state_digest_test" "$RLIB" -lm
"$OUT/rb_state_digest_test"

echo "=== APU guest-time pacing ==="
"$CC" -std=c11 -Wall -Wextra -Werror \
    -Wno-error=unknown-pragmas -Wno-error=comment \
    -ffunction-sections -fdata-sections \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/runtime_dispatch/apu_port_guest_time_test.c" \
    "$ROOT/runner/src/snes/apu.c" \
    "$ROOT/runner/src/snes/spc.c" \
    "$ROOT/runner/src/snes/dsp.c" \
    "$ROOT/runner/src/snes/dsp_clock.c" \
    $GC_SECTIONS_LINKER -o "$OUT/apu_port_guest_time_test" "$RLIB" -lm
"$OUT/apu_port_guest_time_test"

echo "=== SPC700 DIV and ADDW ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -Wno-error=unknown-pragmas -Wno-error=comment \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/spc/spc_div_addw_test.c" \
    "$ROOT/runner/src/snes/apu.c" \
    "$ROOT/runner/src/snes/spc.c" \
    "$ROOT/runner/src/snes/dsp.c" \
    "$ROOT/runner/src/snes/dsp_clock.c" \
    -o "$OUT/spc_div_addw_test" "$RLIB" -lm

echo "=== SPC700 bus pattern and timer phase ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -Wno-error=unknown-pragmas -Wno-error=comment \
    -DSNESRECOMP_SPC_BUS_LOG \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/spc/spc_bus_test.c" \
    "$ROOT/runner/src/snes/apu.c" \
    "$ROOT/runner/src/snes/spc.c" \
    "$ROOT/runner/src/snes/dsp.c" \
    "$ROOT/runner/src/snes/dsp_clock.c" \
    -o "$OUT/spc_bus_test" "$RLIB" -lm
"$OUT/spc_bus_test"
"$OUT/spc_div_addw_test"

echo "=== SPC700 fast and general variants (TEST register) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -Wno-error=unknown-pragmas -Wno-error=comment \
    -DSNESRECOMP_SPC_BUS_LOG \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/spc/spc_path_test.c" \
    "$ROOT/runner/src/snes/apu.c" \
    "$ROOT/runner/src/snes/spc.c" \
    "$ROOT/runner/src/snes/dsp.c" \
    "$ROOT/runner/src/snes/dsp_clock.c" \
    -o "$OUT/spc_path_test" "$RLIB" -lm
"$OUT/spc_path_test"

echo "=== benchmark helper ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/benchmark/benchmark_helper_test.c" \
    "$ROOT/runner/src/benchmark.c" \
    -o "$OUT/benchmark_helper_test_phaseoff" "$RLIB" -lm
"$OUT/benchmark_helper_test_phaseoff"

"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -DSNESRECOMP_BENCHMARK_PHASES=1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/benchmark/benchmark_helper_test.c" \
    "$ROOT/runner/src/benchmark.c" \
    -o "$OUT/benchmark_helper_test_phaseon" "$RLIB" -lm
"$OUT/benchmark_helper_test_phaseon"

echo "=== audio trace history modes ==="
for mode in 0 1 2 3; do
    "$CC" -std=c11 -Wall -Wextra -Werror -O1 \
        -D_POSIX_C_SOURCE=200809L \
        -DSNESRECOMP_AUDIO_TRACE_HISTORY="$mode" \
        -I "$ROOT/runner/src" \
        "$ROOT/tests/audio/audio_trace_history_test.c" \
        "$ROOT/runner/src/audio_trace.c" \
        -o "$OUT/audio_trace_history_test_$mode" "$RLIB" -lm
    (cd "$OUT" && "./audio_trace_history_test_$mode")
done

echo "=== audio trace stats clock gate ==="
for mode in 0 1 2 3; do
    "$CC" -std=c11 -Wall -Wextra -Werror -O1 \
        -D_POSIX_C_SOURCE=200809L \
        -DSNESRECOMP_AUDIO_TRACE_HISTORY="$mode" \
        -DSNESRECOMP_AUDIO_TRACE_TEST_WALL_MS=1 \
        -DSNESRECOMP_AUDIO_TRACE_TEST_FOPEN=1 \
        -DSNESRECOMP_AUDIO_TRACE_TEST_GETENV=1 \
        -I "$ROOT/runner/src" \
        "$ROOT/tests/audio/audio_trace_clock_gate_test.c" \
        "$ROOT/runner/src/audio_trace.c" \
        -o "$OUT/audio_trace_clock_gate_test_$mode" "$RLIB" -lm
    (cd "$OUT" && env -u SNESRECOMP_AUDIO_STATS \
        "./audio_trace_clock_gate_test_$mode" off)
    (cd "$OUT" && env -u SNESRECOMP_AUDIO_STATS \
        "./audio_trace_clock_gate_test_$mode" snap)
    (cd "$OUT" && env -u SNESRECOMP_AUDIO_STATS \
        "./audio_trace_clock_gate_test_$mode" off-empty)
    (cd "$OUT" && env -u SNESRECOMP_AUDIO_STATS \
        "./audio_trace_clock_gate_test_$mode" snap-empty)
    (cd "$OUT" && env -u SNESRECOMP_AUDIO_STATS \
        "./audio_trace_clock_gate_test_$mode" off-zero)
    (cd "$OUT" && env -u SNESRECOMP_AUDIO_STATS \
        "./audio_trace_clock_gate_test_$mode" snap-zero)
    (cd "$OUT" && env SNESRECOMP_AUDIO_STATS=1 \
        "./audio_trace_clock_gate_test_$mode" stderr)
    (cd "$OUT" && env SNESRECOMP_AUDIO_STATS="audio_trace_clock_gate_stats_$mode.log" \
        "./audio_trace_clock_gate_test_$mode" path)
    (cd "$OUT" && env SNESRECOMP_AUDIO_STATS="audio_trace_clock_gate_fail_$mode.log" \
        SNESRECOMP_AUDIO_TRACE_TEST_FOPEN_FAIL=1 \
        "./audio_trace_clock_gate_test_$mode" open-fail)
done

echo "=== SNES lobby caps (widescreen keys over recomp-net's client) ==="
# The lobby client moved to recomp-net (its codec/state-machine test is
# lib/recomp-net tests/lobby_client_test.c). This compiles the SNES adapter
# together with the real client to test the SNES keys end to end.
"$CC" -std=c11 -Wall -Wextra -O1 \
    -D_POSIX_C_SOURCE=200809L -D_DEFAULT_SOURCE \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/lobby" \
    -I "$ROOT/lib/recomp-net/include" -I "$ROOT/lib/recomp-net/src" \
    "$ROOT/tests/netplay/snes_lobby_caps_test.c" \
    "$ROOT/lib/recomp-net/src/chat/rnet_chat_filter.c" \
    "$ROOT/lib/recomp-net/src/chat/rnet_chat_report.c" \
    "$ROOT/lib/recomp-net/src/platform/rnet_platform.c" \
    "$ROOT/lib/recomp-net/src/platform/rnet_stun.c" \
    "$ROOT/lib/recomp-net/src/nat/rnet_host_relay.c" \
    "$ROOT/lib/recomp-net/src/nat/rnet_host_ice.c" \
    "$ROOT/lib/recomp-net/src/nat/rnet_sig_hold.c" \
    "$ROOT/lib/recomp-net/src/lobby/rnet_ice_rtt.c" \
    $NET_LIBS -o "$OUT/snes_lobby_caps_test" "$RLIB" -lm
"$OUT/snes_lobby_caps_test"

echo "=== keybinds: the runner-layout keyboard word ==="
# Needs SDL headers for the scancode enum only (no window, no device). Skipped
# rather than failed where they are absent, like the OSD test below.
KB_SDL_CFLAGS=""; KB_SDL_LIBS=""; KB_SDL_DEF=""
if pkg-config --exists sdl3 2>/dev/null; then
    KB_SDL_CFLAGS="$(pkg-config --cflags sdl3)"
    KB_SDL_LIBS="$(pkg-config --libs sdl3)"
    KB_SDL_DEF="-DSNESRECOMP_SDL3=1"
elif pkg-config --exists sdl2 2>/dev/null; then
    KB_SDL_CFLAGS="$(pkg-config --cflags sdl2)"
    KB_SDL_LIBS="$(pkg-config --libs sdl2)"
fi
if [ -n "$KB_SDL_LIBS" ]; then
    # SDL_MAIN_HANDLED: as for config.ini below, and for keybinds.c too, which
    # is built with the same flags. On Windows sdl2.pc renames main to
    # SDL_main and SDL_main.h declares SDL_main(int, char **), which clashes
    # with these harnesses' int main(void); handled, it does not, and
    # SDL2main's WinMain still calls it.
    "$CC" -std=c11 -Wall -Wextra -O1 -DSDL_MAIN_HANDLED $KB_SDL_DEF $KB_SDL_CFLAGS \
        -I "$ROOT/runner/src" \
        "$ROOT/tests/joypad/keybinds_runner_layout_test.c" \
        "$ROOT/runner/src/keybinds.c" \
        $KB_SDL_LIBS -o "$OUT/keybinds_runner_layout_test" "$RLIB" -lm
    ( cd "$OUT" && ./keybinds_runner_layout_test )
    "$CC" -std=c11 -Wall -Wextra -O1 -DSDL_MAIN_HANDLED $KB_SDL_DEF $KB_SDL_CFLAGS \
        -I "$ROOT/runner/src" \
        "$ROOT/tests/joypad/keybinds_appimage_test.c" \
        "$ROOT/runner/src/keybinds.c" \
        $KB_SDL_LIBS -o "$OUT/keybinds_appimage_test" "$RLIB" -lm
    "$OUT/keybinds_appimage_test"
else
    echo "  (skipped: no SDL headers)"
fi

echo "=== config.ini round trip (launcher-editable settings) ==="
# Needs SDL headers for the keycode names config.c resolves [KeyMap] through
# (no window, no device). Skipped rather than failed where they are absent.
if [ -n "$KB_SDL_LIBS" ]; then
    # SDL_MAIN_HANDLED: config.h reaches SDL through sdl_compat.h, and SDL
    # would otherwise rename main() out from under this harness.
    "$CC" -std=c11 -Wall -Wextra -O1 -DSDL_MAIN_HANDLED $KB_SDL_DEF $KB_SDL_CFLAGS \
        -I "$ROOT/runner/src" -I "$ROOT/runner/src/desktop" \
        "$ROOT/tests/host/config_roundtrip_test.c" \
        -I "$ROOT/external/shared-cores/recomp-input-core/include" \
        "$ROOT/external/shared-cores/recomp-input-core/src/recomp_input.c" \
        "$ROOT/runner/src/desktop/config.c" \
        "$ROOT/runner/src/util.c" \
        $KB_SDL_LIBS -o "$OUT/config_roundtrip_test" "$RLIB" -lm
    ( cd "$OUT" && ./config_roundtrip_test )
else
    echo "  (skipped: no SDL headers)"
fi

echo "=== standalone save-state browser (no netplay helper) ==="
if [ -n "$KB_SDL_LIBS" ] && command -v cmake >/dev/null; then
    STANDALONE_SDL=SDL2
    if [ -n "$KB_SDL_DEF" ]; then STANDALONE_SDL=SDL3; fi
    cmake -S "$ROOT/tests/netplay/standalone" -B "$OUT/standalone-menu" \
        -DCMAKE_C_COMPILER="$CC" -DSNESRECOMP_SDL_BACKEND="$STANDALONE_SDL"
    cmake --build "$OUT/standalone-menu" --parallel 2
    ctest --test-dir "$OUT/standalone-menu" --output-on-failure
else
    echo "  (skipped: needs SDL headers and CMake)"
fi

echo "=== mod runtime: presentation_only is not compared by netplay ==="
# C++ because mod_runtime is C++, and it is compiled here rather than mocked so
# the real manifest parser, the real effective-set text and the real adopt
# sweep are what the cases run against. The fixture catalog is written into
# $OUT by the test itself, so this stays ROM-free and leaves nothing in the
# source tree.
"${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 \
    -I "$ROOT/runner/src" \
    -x c++ "$ROOT/tests/netplay/mod_presentation_only_test.c" \
    "$ROOT/runner/src/mod_runtime.cpp" \
    -I "$ROOT/external/shared-cores/recomp-mod-core/include" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/runtime.cpp" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_crc32.c" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_sha256.c" \
    "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/crc32.c" \
    "$ROOT/runner/src/rom_identity.c" "$ROOT/runner/src/sha1.c" \
    -o "$OUT/mod_presentation_only_test"
rm -rf "$OUT/mod_presentation_only_fixture"
"$OUT/mod_presentation_only_test" "$OUT/mod_presentation_only_fixture"

echo "=== PPU tile-address accessor expressions ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/ppu/ppu_bg_tile_adr_test.c" \
    -o "$OUT/ppu_bg_tile_adr_test" "$RLIB" -lm
"$OUT/ppu_bg_tile_adr_test"

echo "=== mod runtime: exceptions stay inside the C boundary ==="
"${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/mod_resources/c_boundary_test.cpp" \
    -x c++ "$ROOT/runner/src/mod_runtime.cpp" \
    -I "$ROOT/external/shared-cores/recomp-mod-core/include" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/runtime.cpp" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_crc32.c" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_sha256.c" \
    "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/crc32.c" \
    "$ROOT/runner/src/rom_identity.c" "$ROOT/runner/src/sha1.c" \
    -o "$OUT/mod_c_boundary_test"
(cd "$OUT" && ./mod_c_boundary_test)

echo "=== mod runtime: input transforms ==="
"${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/mod_resources/input_transform_test.cpp" \
    -x c++ "$ROOT/runner/src/mod_runtime.cpp" \
    -I "$ROOT/external/shared-cores/recomp-mod-core/include" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/runtime.cpp" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_crc32.c" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_sha256.c" \
    "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/crc32.c" \
    "$ROOT/runner/src/rom_identity.c" "$ROOT/runner/src/sha1.c" \
    -o "$OUT/mod_input_transform_test"
(cd "$OUT" && ./mod_input_transform_test)

echo "=== mod runtime: long and UTF-8 catalog paths ==="
"${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/mod_resources/long_path_test.cpp" \
    -x c++ "$ROOT/runner/src/mod_runtime.cpp" \
    -I "$ROOT/external/shared-cores/recomp-mod-core/include" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/runtime.cpp" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_crc32.c" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_sha256.c" \
    "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" \
    "$ROOT/runner/src/crc32.c" \
    "$ROOT/runner/src/rom_identity.c" "$ROOT/runner/src/sha1.c" \
    -o "$OUT/mod_long_path_test"
"$OUT/mod_long_path_test" "$OUT"

echo "=== mod runtime: feature requirements enable and drop together ==="
# The launcher provider needs recomp-ui's header, which a game checkout
# carries beside this one (or RECOMP_UI_DIR names).
RECOMP_UI_SRC="${RECOMP_UI_DIR:-$ROOT/../recomp-ui}/src"
if [ -f "$RECOMP_UI_SRC/recomp_launcher.h" ]; then
    "${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 -DRECOMP_LAUNCHER \
        -I "$ROOT/runner/src" -I "$RECOMP_UI_SRC" \
        "$ROOT/tests/mod_resources/feature_requires_test.cpp" \
        -x c++ "$ROOT/runner/src/mod_runtime.cpp" \
    -I "$ROOT/external/shared-cores/recomp-mod-core/include" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/runtime.cpp" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_crc32.c" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_sha256.c" \
        "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" \
        "$ROOT/runner/src/crc32.c" \
        "$ROOT/runner/src/rom_identity.c" "$ROOT/runner/src/sha1.c" \
        -o "$OUT/mod_feature_requires_test"
    "$OUT/mod_feature_requires_test" "$OUT/mod_feature_requires_fixture"
    "${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 -DRECOMP_LAUNCHER \
        -I "$ROOT/runner/src" -I "$RECOMP_UI_SRC" \
        "$ROOT/tests/mod_resources/exclusive_plugin_test.cpp" \
        -x c++ "$ROOT/runner/src/mod_runtime.cpp" \
    -I "$ROOT/external/shared-cores/recomp-mod-core/include" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/runtime.cpp" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_crc32.c" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_sha256.c" \
        "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" \
        "$ROOT/runner/src/crc32.c" \
        "$ROOT/runner/src/rom_identity.c" "$ROOT/runner/src/sha1.c" \
        -o "$OUT/mod_exclusive_plugin_test"
    "$OUT/mod_exclusive_plugin_test" "$OUT/mod_exclusive_plugin_fixture"
    "${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 -DRECOMP_LAUNCHER \
        -I "$ROOT/runner/src" -I "$RECOMP_UI_SRC" \
        "$ROOT/tests/mod_resources/distinct_options_test.cpp" \
        -x c++ "$ROOT/runner/src/mod_runtime.cpp" \
        "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" "$ROOT/runner/src/snes/tier2_capture.c" \
        "$ROOT/runner/src/crc32.c" \
        "$ROOT/runner/src/rom_identity.c" "$ROOT/runner/src/sha1.c" \
        -o "$OUT/mod_distinct_options_test"
    DISTINCT_FIXTURE=$(mktemp -d "$OUT/mod-distinct-options.XXXXXX")
    "$OUT/mod_distinct_options_test" "$DISTINCT_FIXTURE/catalog"
    "${CXX:-g++}" -std=c++17 -Wall -Wextra -O1 -DRECOMP_LAUNCHER \
        -I "$ROOT/runner/src" -I "$RECOMP_UI_SRC" \
        "$ROOT/tests/mod_resources/msu_file_selection_test.cpp" \
        -x c++ "$ROOT/runner/src/mod_runtime.cpp" \
    -I "$ROOT/external/shared-cores/recomp-mod-core/include" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/runtime.cpp" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_crc32.c" \
    "$ROOT/external/shared-cores/recomp-mod-core/src/rmod_sha256.c" \
        "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" \
        "$ROOT/runner/src/crc32.c" \
        "$ROOT/runner/src/rom_identity.c" "$ROOT/runner/src/sha1.c" \
        -o "$OUT/mod_msu_file_selection_test"
    "$OUT/mod_msu_file_selection_test" "$OUT/mod_msu_file_selection_fixture"
else
    echo "  (skipped: no recomp-ui; set RECOMP_UI_DIR)"
fi

echo "=== host OSD (FPS readout / turbo / toasts) ==="
# Needs SDL for its clock only (no window; SDL_INIT_TIMER). Skipped rather than
# failed where SDL headers are absent, so this stays a ROM-free harness that
# also runs on a machine without the game's build deps.
OSD_SDL_CFLAGS=""
OSD_SDL_LIBS=""
OSD_SDL_BACKEND=""
if pkg-config --exists sdl3 2>/dev/null; then
    OSD_SDL_CFLAGS="$(pkg-config --cflags sdl3)"
    OSD_SDL_LIBS="$(pkg-config --libs sdl3)"
    OSD_SDL_BACKEND="-DSNESRECOMP_SDL3=1"
elif pkg-config --exists sdl2 2>/dev/null; then
    OSD_SDL_CFLAGS="$(pkg-config --cflags sdl2)"
    OSD_SDL_LIBS="$(pkg-config --libs sdl2)"
    OSD_SDL_BACKEND=""
fi
if [ -n "$OSD_SDL_LIBS" ]; then
    # shellcheck disable=SC2086
    # SDL_MAIN_HANDLED: as for the keybinds harnesses (main() on Windows).
    "$CC" -std=c11 -Wall -Wextra -O1 -DSDL_MAIN_HANDLED \
        -I "$ROOT/runner/src" -I "$ROOT/runner/src/desktop" \
        $OSD_SDL_CFLAGS $OSD_SDL_BACKEND \
        "$ROOT/tests/osd/osd_test.c" \
        "$ROOT/runner/src/snes_osd.c" \
        $OSD_SDL_LIBS -o "$OUT/osd_test" "$RLIB" -lm
    "$OUT/osd_test"
else
    echo "  (skipped: no SDL2/SDL3 pkg-config)"
fi

echo "=== account secret path (rebuild must not sign you out) ==="
# _GNU_SOURCE: rnet_auth.c uses getaddrinfo, and the test uses mkdtemp.
"$CC" -std=gnu11 -Wall -Wextra -O1 -D_GNU_SOURCE \
    -I "$ROOT/lib/recomp-net/include" -I "$ROOT/lib/recomp-net/src" \
    "$ROOT/tests/auth/secret_path_test.c" \
    "$ROOT/lib/recomp-net/src/auth/rnet_auth.c" \
    "$ROOT/lib/recomp-net/src/auth/rnet_open_url.c" \
    "$ROOT/lib/recomp-net/src/auth/rnet_sha256.c" \
    "$ROOT/lib/recomp-net/src/platform/rnet_platform.c" \
    -lpthread $NET_LIBS -o "$OUT/secret_path_test" "$RLIB" -lm
"$OUT/secret_path_test"

echo "=== rewind ring (ordering, clamping, what commit discards) ==="
# The snapshot API is stubbed, so this tests the ring rather than re-testing
# the save format the save-state menu already exercises.
"$CC" -std=gnu11 -Wall -Wextra -O1 -D_GNU_SOURCE \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/rewind/rewind_test.c" \
    "$ROOT/runner/src/snes_rewind.c" \
    "$ROOT/runner/src/snes_overlay_draw.c" \
    -o "$OUT/rewind_test" "$RLIB" -lm
"$OUT/rewind_test"

echo "=== Super FX state and presentation isolation ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/superfx/enhancement_opt_in_test.c" \
    "$ROOT/runner/src/snes/superfx.c" \
    -o "$OUT/superfx_state_test" "$RLIB" -lm
"$OUT/superfx_state_test"

echo "=== program module registry ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/program_module/program_module_test.c" \
    "$ROOT/runner/src/program_module.c" \
    "$ROOT/runner/src/ram_images.c" "$ROOT/runner/src/ram_code_track.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" \
    -o "$OUT/program_module_test" "$RLIB" -lm
"$OUT/program_module_test"

echo "=== ROM patch (IPS/BPS) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/rom_patch/rom_patch_test.c" \
    "$ROOT/runner/src/rom_patch.c" \
    "$ROOT/runner/src/crc32.c" \
    -o "$OUT/rom_patch_test" "$RLIB" -lm
"$OUT/rom_patch_test"

echo "=== content variants + selector ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/third_party" \
    -DSNESRECOMP_ENABLE_MODS=0 \
    "$ROOT/tests/content_variant/content_variant_test.c" \
    "$ROOT/runner/src/content_variant.c" \
    "$ROOT/runner/src/variant_selector.c" \
    "$ROOT/runner/src/program_module.c" \
    "$ROOT/runner/src/ram_images.c" "$ROOT/runner/src/ram_code_track.c" \
    "$ROOT/runner/src/rom_patch.c" \
    "$ROOT/runner/src/crc32.c" \
    "$ROOT/runner/src/sha256.c" "$RMOD_SHA256_C" \
    "$ROOT/runner/src/snes_overlay_draw.c" \
    -o "$OUT/content_variant_test" "$RLIB" -lm
(cd "$OUT" && "$OUT/content_variant_test")

echo "=== Super FX fpga timing reference vs measured GSU microtests ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/superfx/fpga_microtest.c" \
    -o "$OUT/superfx_fpga_microtest" "$RLIB" -lm
"$OUT/superfx_fpga_microtest" "$ROOT/tests/superfx/fpga_microtests.txt"

echo "=== Super FX overclock ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 -D_GNU_SOURCE \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/superfx/overclock_test.c" \
    "$ROOT/runner/src/snes/superfx.c" \
    -o "$OUT/superfx_overclock_test" "$RLIB" -lm
"$OUT/superfx_overclock_test"

echo "=== Super FX signal wait hookup ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 -D_GNU_SOURCE \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/superfx/signal_wait_test.c" \
    "$ROOT/runner/src/snes/superfx.c" \
    -o "$OUT/superfx_signal_wait_test" "$RLIB" -lm
"$OUT/superfx_signal_wait_test"

echo "=== Cx4 signal wait hookup ==="
"$CC" -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Wno-type-limits -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/cart/signal_wait_chips_test.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" "$ROOT/runner/src/snes/snes_other.c" \
    "$ROOT/runner/src/snes/sa1.c" "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/ram_code_track.c" \
    -lm -o "$OUT/signal_wait_chips_test" "$RLIB" -lm
"$OUT/signal_wait_chips_test"

echo "=== Super FX PC hooks ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/superfx/pc_hook_test.c" \
    "$ROOT/runner/src/snes/superfx.c" \
    -o "$OUT/superfx_pc_hook_test" "$RLIB" -lm
"$OUT/superfx_pc_hook_test"

echo "=== Super FX behavior variants (bsnes base, mesence overrides; ops table, pinned builds) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/superfx/behavior_variant_test.c" \
    -o "$OUT/superfx_behavior_variant_test" "$RLIB" -lm
"$OUT/superfx_behavior_variant_test"
for PIN in BSNES MESENCE; do
"$CC" -std=c11 -Wall -Wextra -Werror -O2 -DSNESRECOMP_PIN_BEHAVIOR_$PIN \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -c "$ROOT/runner/src/snes/superfx.c" -o "$OUT/superfx_pin_$PIN.o"
done

echo "=== Super FX loop variants (hooked/plain step, replay deadline, guard) vs the per-instruction loop ==="
for TRACE in 0 1; do
"$CC" -std=c11 -Wall -Wextra -Werror -O1 -DSNESRECOMP_TRACE=$TRACE \
    -I "$ROOT/runner/src" \
    "$ROOT/tests/superfx/loop_variants_test.c" \
    -o "$OUT/superfx_loop_variants_test_$TRACE" "$RLIB" -lm
"$OUT/superfx_loop_variants_test_$TRACE"
done

# Both include common_rtl.c whole; -fwhole-program drops the host entry
# points they do not exercise instead of linking the full runtime. Its
# desktop config header needs SDL headers, not the library. -Umain undoes the
# -Dmain=SDL_main that sdl2.pc carries on Windows (no SDL2main is linked here
# to call SDL_main); SDL_MAIN_HANDLED keeps SDL_main.h from renaming main()
# again.
RTL_UNIT_FLAGS="$(pkg-config --cflags sdl2) -Umain -DSDL_MAIN_HANDLED -std=c11 -O2 -flto -fwhole-program -ffunction-sections -fdata-sections -DSNESRECOMP_TRACE=0 -D_POSIX_C_SOURCE=200809L -I $ROOT/runner/src/desktop -I $ROOT/runner/src -I $ROOT/external/shared-cores/recomp-persistence-core/include"

echo "=== audio delivery + console reset ==="
stub_wins_cc "$RLIB" $RTL_UNIT_FLAGS "$ROOT/tests/audio_delivery_test.c" \
    "$ROOT/runner/src/snes/dsp.c" "$ROOT/runner/src/snes/dsp_clock.c" "$ROOT/runner/src/audio_trace.c" \
    -Wl,--gc-sections -lm -o "$OUT/audio_delivery_test" $STUB_WINS "$RLIB" -lm
"$OUT/audio_delivery_test"

echo "=== APU port word writes on the master-clock timeline ==="
stub_wins_cc "$RLIB" $RTL_UNIT_FLAGS "$ROOT/tests/audio_apu_word_write_test.c" \
    "$ROOT/runner/src/snes/dsp.c" "$ROOT/runner/src/snes/dsp_clock.c" "$ROOT/runner/src/audio_trace.c" \
    "$ROOT/runner/src/snes/apu.c" "$ROOT/runner/src/snes/spc.c" \
    -Wl,--gc-sections -lm -o "$OUT/audio_apu_word_write_test" $STUB_WINS "$RLIB" -lm
"$OUT/audio_apu_word_write_test"

echo "=== device shape tables: APU (timers, DSP sample clock, port visibility) at both timing references ==="
for REF in bsnes fpga; do
stub_wins_cc "$RLIB_CORE" $RTL_UNIT_FLAGS -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/apu_timing_test.c" \
    "$ROOT/runner/src/snes/dsp.c" "$ROOT/runner/src/snes/dsp_clock.c" "$ROOT/runner/src/audio_trace.c" \
    "$ROOT/runner/src/snes/apu.c" "$ROOT/runner/src/snes/spc.c" \
    "$ROOT/runner/src/snes/shapes/dev_shape.c" "$ROOT/runner/src/snes/shapes/shape_registry.c" "$ROOT/runner/src/snes/shapes/apu_timing.c" \
    -Wl,--gc-sections -lm -o "$OUT/apu_timing_shapes_test" $STUB_WINS "$RLIB_CORE" -lm
"$OUT/apu_timing_shapes_test" $REF
done

echo "=== master-clock APU timeline default and opt-out ==="
"$CC" $RTL_UNIT_FLAGS "$ROOT/tests/apu_master_clock_default_test.c" \
    "$ROOT/runner/src/snes/dsp.c" "$ROOT/runner/src/snes/dsp_clock.c" "$ROOT/runner/src/audio_trace.c" \
    -Wl,--gc-sections -lm -o "$OUT/apu_master_clock_default_test" "$RLIB" -lm
for mode in default env0 env1 envempty api_false api_over_env; do
    "$OUT/apu_master_clock_default_test" "$mode"
done

echo "=== host pacing by master clocks run ==="
"$CC" $RTL_UNIT_FLAGS "$ROOT/tests/apu_pace_periods_test.c" -lm -o "$OUT/apu_pace_periods_test" "$RLIB" -lm
"$OUT/apu_pace_periods_test"

echo "=== SA-1 window access after a DRAM refresh stall ==="
stub_wins_cc "$RLIB" $RTL_UNIT_FLAGS -I "$ROOT/runner/src/snes" -I "$ROOT/tests/dma" \
    "$ROOT/tests/sa1/sa1_access_refresh_test.c" \
    "$ROOT/runner/src/snes/snes.c" "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/sdd1.c" \
    "$ROOT/runner/src/snes/dsp.c" "$ROOT/runner/src/snes/dsp_clock.c" "$ROOT/runner/src/audio_trace.c" \
    "$ROOT/runner/src/ram_code_track.c" \
    -Wl,--gc-sections -lm -o "$OUT/sa1_access_refresh_test" $STUB_WINS "$RLIB" -lm
"$OUT/sa1_access_refresh_test"

echo "=== DMA snapshot layouts ==="
"$CC" $RTL_UNIT_FLAGS "$ROOT/tests/dma_snapshot_test.c" \
    "$ROOT/runner/src/snes/dma.c" \
    -Wl,--gc-sections -lm -o "$OUT/dma_snapshot_test" "$RLIB" -lm
"$OUT/dma_snapshot_test"

echo "=== SPC700 shape table (generated from the core, per timing reference) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -Wno-error=unknown-pragmas -Wno-error=comment \
    -DSNESRECOMP_SPC_BUS_LOG \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/spc" \
    "$ROOT/tests/shapes/spc_shapes_test.c" \
    "$ROOT/runner/src/snes/shapes/spc_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" \
    "$ROOT/runner/src/snes/apu.c" \
    "$ROOT/runner/src/snes/spc.c" \
    "$ROOT/runner/src/snes/dsp.c" \
    "$ROOT/runner/src/snes/dsp_clock.c" \
    -o "$OUT/spc_shapes_test" "$RLIB_CORE" -lm
"$OUT/spc_shapes_test"

echo "=== SPC700 mesence table (rules of MesenCE's step functions) vs the bsnes table, and its event rows ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -Wno-error=unknown-pragmas -Wno-error=comment \
    -DSNESRECOMP_SPC_BUS_LOG \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/tests/spc" \
    "$ROOT/tests/shapes/spc_mesence_test.c" \
    "$ROOT/runner/src/snes/shapes/spc_mesence.c" \
    "$ROOT/runner/src/snes/shapes/spc_shapes.c" \
    "$ROOT/runner/src/snes/shapes/apu_timing.c" \
    "$ROOT/runner/src/snes/shapes/dev_shape.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/apu.c" \
    "$ROOT/runner/src/snes/spc.c" \
    "$ROOT/runner/src/snes/dsp.c" \
    "$ROOT/runner/src/snes/dsp_clock.c" \
    -o "$OUT/spc_mesence_test" "$RLIB_CORE" -lm
"$OUT/spc_mesence_test"

echo "=== Cx4 shape table (generated from the core, per timing reference) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O2 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/shapes/cx4_shapes_test.c" \
    "$ROOT/runner/src/snes/shapes/cx4_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" \
    "$ROOT/runner/src/snes/shapes/chip_shapes.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    -lm -o "$OUT/cx4_shapes_test" "$RLIB_CORE" -lm
"$OUT/cx4_shapes_test"


echo "=== Cx4 mesence table (rules of MesenCE's Cx4::Exec) vs an independent model of its Step/bus machine, and vs the bsnes and fpga tables ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O2 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/shapes/cx4_mesence_test.c" \
    "$ROOT/runner/src/snes/shapes/cx4_mesence.c" \
    "$ROOT/runner/src/snes/shapes/cx4_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/shapes/chip_shapes.c" \
    "$ROOT/runner/src/snes/cx4.c" \
    -lm -o "$OUT/cx4_mesence_test" "$RLIB_CORE" -lm
"$OUT/cx4_mesence_test"
echo "=== DSP-1 shape table (generated from the LLE core, per timing reference) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/shapes/dsp1_shapes_test.c" \
    "$ROOT/runner/src/snes/shapes/dsp1_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" \
    "$ROOT/runner/src/snes/shapes/chip_shapes.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    -lm -o "$OUT/dsp1_shapes_test" "$RLIB_CORE" -lm

echo "=== DSP-1 mesence table (rules of NecDsp::Run) vs a model of its target-cycle loop and the probed tables ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O1 \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/shapes/dsp1_mesence_test.c" \
    "$ROOT/runner/src/snes/shapes/dsp1_mesence.c" \
    "$ROOT/runner/src/snes/shapes/dsp1_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/shapes/chip_shapes.c" \
    "$ROOT/runner/src/snes/dsp1.c" \
    "$ROOT/runner/src/snes/dsp1_hle.c" \
    -lm -o "$OUT/dsp1_mesence_test" "$RLIB_CORE" -lm
"$OUT/dsp1_mesence_test"
"$OUT/dsp1_shapes_test"

echo "=== Super FX shape table (generated from the core with the probe hook, per timing reference) ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O2 -DSNESRECOMP_SUPERFX_PROBE \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" \
    "$ROOT/tests/shapes/superfx_shapes_test.c" \
    "$ROOT/runner/src/snes/queue/qm_base.c" \
    "$ROOT/runner/src/snes/shapes/superfx_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/shapes/chip_shapes.c" \
    "$ROOT/runner/src/snes/superfx.c" \
    -lm -o "$OUT/superfx_shapes_test" "$RLIB_CORE" -lm

echo "=== Super FX: instruction table checked against the device table (the device table owns the parameters) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O2 -DSNESRECOMP_SUPERFX_PROBE \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/shapes" \
    "$ROOT/tests/shapes/superfx_shapes_devcheck.c" \
    "$ROOT/runner/src/snes/shapes/superfx_shapes.c" \
    "$ROOT/runner/src/snes/shapes/chip_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/shapes/dev_shape.c" \
    "$ROOT/runner/src/snes/shapes/superfx_dev_timing.c" \
    "$ROOT/runner/src/snes/superfx.c" \
    -lm -o "$OUT/superfx_shapes_devcheck" "$RLIB_CORE" -lm
"$OUT/superfx_shapes_devcheck" > "$OUT/superfx_shapes_devcheck.log" || { cat "$OUT/superfx_shapes_devcheck.log"; exit 1; }
grep -v "^ok" "$OUT/superfx_shapes_devcheck.log"
"$OUT/superfx_shapes_test"

echo "=== Super FX bsnes model: instruction table and device table against the bsnes Super FX rules (written from the bsnes source), core departures pinned ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O2 -DSNESRECOMP_SUPERFX_PROBE \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/shapes" \
    "$ROOT/tests/shapes/superfx_bsnes_source_test.c" \
    "$ROOT/runner/src/snes/shapes/superfx_shapes.c" \
    "$ROOT/runner/src/snes/shapes/chip_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/shapes/dev_shape.c" \
    "$ROOT/runner/src/snes/shapes/superfx_dev_timing.c" \
    "$ROOT/runner/src/snes/superfx.c" \
    -lm -o "$OUT/superfx_bsnes_source_test" "$RLIB_CORE" -lm
"$OUT/superfx_bsnes_source_test"

echo "=== FX3 table (MesenCE rules) vs its parent, the Super FX table: every difference explained and pinned ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O2 -DSNESRECOMP_SUPERFX_PROBE \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/shapes" \
    "$ROOT/tests/shapes/fx3_vs_superfx_test.c" \
    "$ROOT/runner/src/snes/shapes/fx3_shapes.c" \
    "$ROOT/runner/src/snes/shapes/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/shapes/superfx_dev_timing.c" \
    "$ROOT/runner/src/snes/shapes/dev_shape.c" \
    "$ROOT/runner/src/snes/shapes/superfx_shapes.c" \
    "$ROOT/runner/src/snes/shapes/chip_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/superfx.c" \
    -lm -o "$OUT/fx3_vs_superfx_test" "$RLIB_CORE" -lm

echo "=== GSU mesence table (the FX3 derivation at ratio 1:1, step edges) vs the FX3 table and the Super FX tables ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O2 -DSNESRECOMP_SUPERFX_PROBE \
    -I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/shapes" \
    "$ROOT/tests/shapes/gsu_mesence_test.c" \
    "$ROOT/runner/src/snes/shapes/gsu_mesence.c" \
    "$ROOT/runner/src/snes/shapes/fx3_shapes.c" \
    "$ROOT/runner/src/snes/shapes/fx3_dev_timing.c" \
    "$ROOT/runner/src/snes/shapes/superfx_dev_timing.c" \
    "$ROOT/runner/src/snes/shapes/dev_shape.c" \
    "$ROOT/runner/src/snes/shapes/superfx_shapes.c" \
    "$ROOT/runner/src/snes/shapes/chip_shapes.c" \
    "$ROOT/runner/src/snes/shapes/shape_registry.c" \
    "$ROOT/runner/src/snes/superfx.c" \
    -lm -o "$OUT/gsu_mesence_test" "$RLIB_CORE" -lm
"$OUT/gsu_mesence_test"
"$OUT/fx3_vs_superfx_test"

echo "=== shape tables of the new timing core (DMA, halts, bus timing) vs the old core ==="
bash "$ROOT/tests/shapes/run_shapes_tests.sh" "$ROOT" "$OUT/shapes"
