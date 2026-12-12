#!/usr/bin/env bash
# Shape tables of the new timing core (runner/src/snes/shapes): each table is compared with what the old core charges, per timing reference.
# Usage: run_shapes_tests.sh [ROOT [OUT]]   (called by run_c_tests.sh)
set -euo pipefail
ROOT="${1:-$(cd "$(dirname "$0")/../.." && pwd)}"
OUT="${2:-$ROOT/build/shapes-tests}"
CC="${CC:-gcc}"
mkdir -p "$OUT"
SH="$ROOT/runner/src/snes/shapes"
INC=(-I "$ROOT/runner/src" -I "$ROOT/runner/src/snes" -I "$ROOT/runner/src/snes/shapes" -I "$ROOT/external/shared-cores/recomp-mod-core/include")
COMMON=("$SH/dma_shape.c" "$SH/shape_registry.c")
GC="-Wl,--gc-sections"
# the runner's static library with the new core (tests/build_runner_lib.sh): linked after each test's own objects, which win (see run_c_tests.sh)
RUNNER_LIB_DIR="${RUNNER_LIB_DIR:-$OUT/runner-lib}"
if [ ! -f "$RUNNER_LIB_DIR/libsnesrecomp_runner_core.a" ]; then bash "$ROOT/tests/build_runner_lib.sh" "$RUNNER_LIB_DIR" || exit 1; fi
RLIB_CORE="$RUNNER_LIB_DIR/libsnesrecomp_runner_core.a"

echo "=== shapes: S-CPU general DMA and HDMA vs snes.c/dma.c ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 -ffunction-sections -fdata-sections -I "$ROOT/tests/dma" "${INC[@]}" \
    "$ROOT/tests/shapes/scpu_dma_shapes_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" "$ROOT/runner/src/snes/sdd1.c" "$ROOT/runner/src/ram_code_track.c" \
    $GC -o "$OUT/scpu_dma_shapes_test" "$RLIB_CORE" -lm 2> "$OUT/scpu_dma_shapes_test.cc.log" || { cat "$OUT/scpu_dma_shapes_test.cc.log"; exit 1; }
for ref in bsnes fpga; do for mode in main noalign refresh; do
  SNESRECOMP_TIMING_REF=$ref "$OUT/scpu_dma_shapes_test" $([ $mode = main ] || echo $mode) 2>&1 | grep -v "dma hash" | sed "s/^/[$ref] /"
done; done

echo "=== shapes: S-DD1 DMA entry and the shared edge helpers ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/sdd1_dma_shapes_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" "$SH/sdd1_dma_shapes.c" \
    -o "$OUT/sdd1_dma_shapes_test" "$RLIB_CORE" -lm
"$OUT/sdd1_dma_shapes_test" 2>&1 | grep -v "dma hash"

echo "=== shapes: S-DD1 mesence rows (events, DMA) vs MesenCE's rules and the leaf's register behavior ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 "${INC[@]}" "$ROOT/tests/shapes/sdd1_mesence_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" "$SH/sdd1_dma_shapes.c" "$SH/sdd1_timing.c" "$SH/sdd1_mesence.c" "$SH/dev_shape.c" \
    "$ROOT/runner/src/snes/sdd1.c" -I "$ROOT/runner/src/snes/queue" -o "$OUT/sdd1_mesence_test" "$RLIB_CORE" -lm 2> "$OUT/sdd1_mesence_test.cc.log" || { cat "$OUT/sdd1_mesence_test.cc.log"; exit 1; }
"$OUT/sdd1_mesence_test" 2>&1 | grep -v "^\[sdd1\|sdd1 mesence events"

echo "=== shapes: SA-1 DMA and character conversion vs sa1.c (accurate, fast, hybrid) ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 "${INC[@]}" "$ROOT/tests/shapes/sa1_dma_shapes_test.c" "${COMMON[@]}" "$SH/sa1_dma_shapes.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/ram_code_track.c" -o "$OUT/sa1_dma_shapes_test" "$RLIB_CORE" -lm
for m in accurate fast hybrid; do SNESRECOMP_SA1_TIMING=$m "$OUT/sa1_dma_shapes_test" 2>&1 | grep -v "dma hash"; done

echo "=== shapes: Cx4 DMA vs cx4.c (bsnes and fpga) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/cx4_dma_shapes_test.c" "${COMMON[@]}" "$SH/cx4_dma_shapes.c" \
    "$ROOT/runner/src/snes/cx4.c" -lm -o "$OUT/cx4_dma_shapes_test" "$RLIB_CORE" -lm
"$OUT/cx4_dma_shapes_test" 2>&1 | grep -v "dma .* hash"

echo "=== shapes: Cx4 mesence DMA vs MesenCE's ProcessDma rules and the leaf core ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/cx4_mesence_dma_test.c" "${COMMON[@]}" "$SH/cx4_dma_shapes.c" \
    "$ROOT/runner/src/snes/cx4.c" -lm -o "$OUT/cx4_mesence_dma_test" "$RLIB_CORE" -lm
"$OUT/cx4_mesence_dma_test" 2>&1 | grep -v "dma .* hash\|^\[cx4"

echo "=== behavior variants: Cx4 (bsnes and mesence includes, selection, LD P, DMA lock and cut, savestate) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/cx4_behavior_test.c" -lm -o "$OUT/cx4_behavior_test" "$RLIB_CORE" -lm
"$OUT/cx4_behavior_test"
for pin in BSNES MESENCE; do   # a pinned build compiles only its include (spec 6.2g)
  "$CC" -std=gnu11 -Wall -Wextra -Werror -O1 -DSNESRECOMP_PIN_BEHAVIOR_$pin "${INC[@]}" -c "$ROOT/runner/src/snes/cx4.c" -o "$OUT/cx4_pin_$pin.o"
done
# grep without -q reads all of nm's output: grep -q exits at the first match, nm dies of SIGPIPE and pipefail fails the check (exit 141)
nm "$OUT/cx4_pin_BSNES.o" | grep cx4_main_bsnes >/dev/null && ! nm "$OUT/cx4_pin_BSNES.o" | grep mesence >/dev/null && echo "pinned bsnes build: no mesence function"
nm "$OUT/cx4_pin_MESENCE.o" | grep cx4_main_mesence >/dev/null && ! nm "$OUT/cx4_pin_MESENCE.o" | grep cx4_main_bsnes >/dev/null && echo "pinned mesence build: no bsnes function"

echo "=== behavior variants: the chip cores' resolver equals the registry's; S-DD1 (bsnes and mesence includes, bank masks, read-through) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/behavior_variant_test.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" -o "$OUT/behavior_variant_test" "$RLIB_CORE" -lm
"$OUT/behavior_variant_test"
"$CC" -std=gnu11 -Wall -Wextra -O1 "${INC[@]}" "$ROOT/tests/shapes/sdd1_behavior_test.c" -o "$OUT/sdd1_behavior_test" "$RLIB_CORE" -lm 2> "$OUT/sdd1_behavior_test.cc.log" || { cat "$OUT/sdd1_behavior_test.cc.log"; exit 1; }
"$OUT/sdd1_behavior_test"
for pin in BSNES MESENCE; do
  "$CC" -std=gnu11 -O1 -DSNESRECOMP_PIN_BEHAVIOR_$pin "${INC[@]}" -c "$ROOT/runner/src/snes/sdd1.c" -o "$OUT/sdd1_pin_$pin.o"
done
nm "$OUT/sdd1_pin_BSNES.o" | grep sdd1_read_bsnes >/dev/null && ! nm "$OUT/sdd1_pin_BSNES.o" | grep mesence >/dev/null && echo "pinned bsnes S-DD1: no mesence function"

echo "=== shapes: SA-1 mesence tables (events with the model gaps, bus classes and sampled conflicts, DMA, instruction shapes with step edges) ==="
sed -n '/^uint32_t cpu_region_speed/,/^}/p' "$ROOT/runner/src/cpu_state.c" | sed '1i #include <stdint.h>\nint g_memsel;' > "$OUT/sa1_mesence_crs.c"
"$CC" -std=gnu11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/sa1_mesence_test.c" "$OUT/sa1_mesence_crs.c" "${COMMON[@]}" \
    "$SH/sa1_insn_shapes.c" "$SH/sa1_dma_shapes.c" "$SH/bus_timing.c" "$SH/sa1_timing.c" "$SH/sa1_mesence.c" "$SH/dev_shape.c" \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/sa1_mesence_test" "$RLIB_CORE" -lm
"$OUT/sa1_mesence_test"

echo "=== shapes: SA-1 instruction tables of bsnes and fpga (shared cycle lists, the bsnes entry without vector reads, step edges) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/sa1_insn_shapes_test.c" "$OUT/sa1_mesence_crs.c" "${COMMON[@]}" \
    "$SH/sa1_insn_shapes.c" "$SH/sa1_dma_shapes.c" "$SH/bus_timing.c" "$SH/sa1_timing.c" "$SH/sa1_mesence.c" "$SH/dev_shape.c" \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/announce.c" -o "$OUT/sa1_insn_shapes_test" "$RLIB_CORE" -lm
"$OUT/sa1_insn_shapes_test"

echo "=== shapes: S-CPU halts (refresh, HDMA init and line, DMA-start delay) vs snes.c/dma.c ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 -ffunction-sections -fdata-sections -I "$ROOT/tests/dma" "${INC[@]}" \
    "$ROOT/tests/shapes/halt_shapes_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" "$SH/halt_shapes.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" "$ROOT/runner/src/snes/sdd1.c" "$ROOT/runner/src/ram_code_track.c" \
    $GC -o "$OUT/halt_shapes_test" "$RLIB_CORE" -lm 2> "$OUT/halt_shapes_test.cc.log" || { cat "$OUT/halt_shapes_test.cc.log"; exit 1; }
for ref in bsnes fpga; do for mode in main refresh; do
  SNESRECOMP_TIMING_REF=$ref "$OUT/halt_shapes_test" $([ $mode = main ] || echo $mode) 2>&1 | grep -v "halt hashes\|delay grid" | sed "s/^/[$ref] /"
done; done

echo "=== shapes: the 4-clock question (refresh publication and HDMA placement) vs interp_bridge.c ==="
"$CC" -std=gnu11 -Wall -Wextra -Wno-unused-parameter -O1 -D_POSIX_C_SOURCE=200809L -DSNESRECOMP_TIER2_TEST=1 "${INC[@]}" \
    "$ROOT/tests/shapes/halt_edge_test.c" "$SH/halt_shapes.c" "$SH/shape_registry.c" "$SH/dma_shape.c" "$SH/scpu_dma_shapes.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/sha256.c" "$ROOT/runner/src/snes/tier2_capture.c" "$ROOT/runner/src/snes/interp_bridge.c" \
    "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp_handback_stats.c" "$ROOT/runner/src/snes/cx4.c" "$ROOT/runner/src/ram_code_track.c" \
    "$ROOT/runner/src/snes/ram_code_capture.c" -lm -o "$OUT/halt_edge_test" "$RLIB_CORE" -lm
"$OUT/halt_edge_test" 2>&1 | grep "halt_edge_test:\|FAIL"

echo "=== shapes: bus timing (S-CPU region speeds, SA-1 memories and hold windows) ==="
awk '/^uint32_t cpu_region_speed\(uint32_t adr\) \{/{p=1} p{print} p&&/^}/{exit}' "$ROOT/runner/src/cpu_state.c" > "$OUT/cpu_region_speed.inc"
"$CC" -std=gnu11 -Wall -Wextra -O1 -I "$OUT" "${INC[@]}" "$ROOT/tests/shapes/bus_timing_test.c" "$SH/bus_timing.c" "$SH/shape_registry.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/ram_code_track.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" -lm -o "$OUT/bus_timing_test" "$RLIB_CORE" -lm 2> "$OUT/bus_timing_test.cc.log" || { cat "$OUT/bus_timing_test.cc.log"; exit 1; }
for m in accurate fast hybrid; do SNESRECOMP_SA1_TIMING=$m "$OUT/bus_timing_test" 2>&1 | grep -v "bus hashes\|first fetch"; done
SNESRECOMP_TIMING_REF=fpga "$OUT/bus_timing_test" 2>&1 | grep -v "bus hashes\|first fetch"
# the Python copy (recompiler/snes_cycles.py region_speed) over the same pages
"$OUT/bus_timing_test" dump | python3 -I -c '
import sys
sys.path.insert(0, sys.argv[1])
from snes_cycles import region_speed
bad = 0
for line in sys.stdin:
    ms, a, v = line.split()
    if region_speed(int(a, 16), int(ms)) != int(v): bad += 1; print("FAIL: snes_cycles.py region_speed differs at", ms, a, v)
print("bus_timing python copy: " + ("FAIL" if bad else "PASS"))
sys.exit(1 if bad else 0)' "$ROOT/recompiler"

echo "=== shapes: behavior and timing axes (compose, difference list, per-axis switches) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/axes_test.c" "${COMMON[@]}" "$SH/ref_diffs.c" "$SH/scpu_dma_shapes.c" "$SH/sa1_dma_shapes.c" \
    "$SH/sdd1_dma_shapes.c" "$SH/cx4_dma_shapes.c" "$SH/halt_shapes.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" -o "$OUT/axes_test" "$RLIB_CORE" -lm
"$OUT/axes_test"

echo "=== shapes: one table set per device keyed by class (S-CPU, S-DD1) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/device_sets_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" "$SH/sdd1_dma_shapes.c" \
    "$SH/halt_shapes.c" "$SH/bus_timing.c" "$SH/dev_shape.c" "$SH/scpu_timing.c" "$SH/sdd1_timing.c" -I "$OUT" -o "$OUT/device_sets_test" "$RLIB_CORE" -lm
"$OUT/device_sets_test"

echo "=== shapes: the fpga tables take the fpga core's values (set-up, refresh and HDMA points, HDMA seen at cycle start + 3) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/fpga_values_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" "$SH/halt_shapes.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" -o "$OUT/fpga_values_test" "$RLIB_CORE" -lm
"$OUT/fpga_values_test"

echo "=== shapes: the bsnes tables against the bsnes source (DMA/HDMA formulas, halt landing, field citations, gaps) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/dma_bsnes_source_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" "$SH/halt_shapes.c" "$SH/dev_shape.c" "$SH/scpu_timing.c" "$SH/sa1_dma_shapes.c" "$SH/cx4_dma_shapes.c" "$SH/bus_timing.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" -o "$OUT/dma_bsnes_source_test" "$RLIB_CORE" -lm
"$OUT/dma_bsnes_source_test"

echo "=== shapes: the mesence S-CPU DMA/HDMA/halt/PPU-counter tables vs a simulation of MesenCE's mechanism ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/mesence_dma_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" "$SH/halt_shapes.c" "$SH/dev_shape.c" "$SH/scpu_timing.c" "$SH/sa1_dma_shapes.c" "$SH/cx4_dma_shapes.c" "$SH/bus_timing.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" -o "$OUT/mesence_dma_test" "$RLIB_CORE" -lm
"$OUT/mesence_dma_test"

echo "=== shapes: the mesence S-CPU event and unit rows (IRQ, NMI, \$4212, auto-joypad, ALU) vs transcriptions of MesenCE's counters ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/mesence_events_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" "$SH/halt_shapes.c" "$SH/dev_shape.c" "$SH/scpu_timing.c" "$SH/sa1_dma_shapes.c" "$SH/cx4_dma_shapes.c" "$SH/bus_timing.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" -o "$OUT/mesence_events_test" "$RLIB_CORE" -lm
"$OUT/mesence_events_test"

echo "=== shapes: the mesence model in the registry; device sets for a subset of models (FX3 native mesence, opt-in elsewhere) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/model_registry_test.c" "$SH/fx3_shapes.c" "$SH/fx3_dev_timing.c" "$SH/superfx_dev_timing.c" "$SH/dev_shape.c" "$SH/shape_registry.c" "$SH/device_use.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" -o "$OUT/model_registry_test" "$RLIB_CORE" -lm
"$OUT/model_registry_test"

echo "=== shapes: the mesence S-CPU bus rows vs MesenCE's master-clock table ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/mesence_bus_test.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" -o "$OUT/mesence_bus_test" "$RLIB_CORE" -lm
"$OUT/mesence_bus_test"

echo "=== shapes: the mesence 65816 cycle lists vs an independent model of MesenCE's access sequence ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" -I "$ROOT/tests/shapes" "$ROOT/tests/shapes/mesence_scpu_shapes_test.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/mesence_scpu_shapes_test" "$RLIB_CORE" -lm
"$OUT/mesence_scpu_shapes_test"

echo "=== shapes: behavior-variant keys (65816 keys whose access sequence differs between behavior models; timing ignored) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/shape65_variants_test.c" "$ROOT/runner/src/snes/shape65_variants.c" \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" \
    "$ROOT/runner/src/snes/interp816.c" -o "$OUT/shape65_variants_test" "$RLIB_CORE" -lm
"$OUT/shape65_variants_test"
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 -DS65V_MAIN "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/runner/src/snes/shape65_variants.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" \
    -o "$OUT/shape65_variant_keys" "$RLIB_CORE" -lm
"$OUT/shape65_variant_keys" > "$OUT/shape65_variant_keys.txt"   # the generator's list (one line per key); the count goes to stderr

echo "=== shapes: the mesence cut rules (HDMA, DMA, refresh, IRQ/NMI) vs a simulation of MesenCE's mechanism ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/mesence_cut_rules_test.c" "$ROOT/runner/src/snes/queue/qm_base.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/mesence_cut_rules_test" "$RLIB_CORE" -lm
"$OUT/mesence_cut_rules_test"

echo "=== shapes: device set metadata (parent, model source, experimental flag) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/device_flags_test.c" "$SH/shape_registry.c" -o "$OUT/device_flags_test" "$RLIB_CORE" -lm
"$OUT/device_flags_test"

echo "=== shapes: FX3 instruction table (MesenCE rules, ratio 1:4) vs an independent model of MesenCE's accounting ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O2 "${INC[@]}" "$ROOT/tests/shapes/fx3_shapes_test.c" "$SH/fx3_shapes.c" "$SH/fx3_dev_timing.c" "$SH/superfx_dev_timing.c" "$SH/dev_shape.c" "$SH/shape_registry.c" -o "$OUT/fx3_shapes_test" "$RLIB_CORE" -lm
"$OUT/fx3_shapes_test"

echo "=== shapes: FX3 device event rows (start, STOP, MERGE commands, ROM/RAM rules, VCR) per MesenCE ==="
"$CC" -std=c11 -Wall -Wextra -Werror -O2 "${INC[@]}" "$ROOT/tests/shapes/fx3_dev_timing_test.c" "$SH/fx3_dev_timing.c" "$SH/fx3_shapes.c" "$SH/superfx_dev_timing.c" "$SH/dev_shape.c" "$SH/shape_registry.c" -o "$OUT/fx3_dev_timing_test" "$RLIB_CORE" -lm
"$OUT/fx3_dev_timing_test"

echo "=== shapes: mixed pairs (behavior model's access sequence timed by the timing model; borrowed timing marked) ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/mixed_pair_test.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/mixed_pair_test" "$RLIB_CORE" -lm
"$OUT/mixed_pair_test"

echo "=== shapes: em_frame (device cost table, device execution-model unit, base + override, hashes, builder) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/em_frame_test.c" "$ROOT/runner/src/snes/em_frame.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/em_frame_test" "$RLIB_CORE" -lm
"$OUT/em_frame_test"

echo "=== shapes: em_frame per-pair cache (entries built once for the selected pair; identity with today's tables) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/em_cache_test.c" "$ROOT/runner/src/snes/em_frame.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/em_cache_test" "$RLIB_CORE" -lm
"$OUT/em_cache_test"

echo "=== shapes: edge cache (shape65_edges_cached = shape65_edges_at memoized; check mode on every key x extras x random lengths, 4 tables on one cache) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/edge_cache_test.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/edge_cache_test" "$RLIB_CORE" -lm
"$OUT/edge_cache_test"

echo "=== shapes: em_scpu (the S-CPU's cost table and execution-model unit: resolved view = the old descriptors, 9 pairs) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/em_scpu_test.c" "$ROOT/runner/src/snes/em_frame.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/em_scpu_test" "$RLIB_CORE" -lm
"$OUT/em_scpu_test"

echo "=== shapes: em_model (the neutral execution-model header: each engine's unit gives every row once, resolved views equal the pre-refactor ones, new rows need a case) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" -DSNES_SRC_DIR=\"$ROOT/runner/src/snes\" "$ROOT/tests/shapes/em_model_test.c" "$ROOT/runner/src/snes/em_frame.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/em_model_test" "$RLIB_CORE" -lm
"$OUT/em_model_test"

echo "=== shapes: em_insn_rules (the unit's instruction-behavior rows: resolved view = the compiled instances, citations, cited values) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/em_insn_rules_test.c" "$ROOT/runner/src/snes/em_frame.c" "$ROOT/runner/src/snes/shape65.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/em_insn_rules_test" "$RLIB_CORE" -lm
"$OUT/em_insn_rules_test"

echo "=== shapes: interrupt cut-rule kinds (sample in cycle starts, double-step cycles, halt lock, NMI-enable kind) vs a transcription of MesenCE's per-start logic ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/cut_rule_kinds_test.c" "$ROOT/runner/src/snes/queue/qm_base.c" \
    "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/cut_rule_kinds_test" "$RLIB_CORE" -lm
"$OUT/cut_rule_kinds_test"

echo "=== shapes: source attribution (behavior_source / timing_source per entry and device; native, cycle-borrowed, device-borrowed; run-log summary) ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/source_attribution_test.c" "$SH/source_summary.c" "$SH/shape_registry.c" "$SH/device_use.c" "$SH/fx3_shapes.c" "$SH/fx3_dev_timing.c" "$SH/scpu_dma_shapes.c" "$SH/dma_shape.c" "$SH/halt_shapes.c" "$SH/scpu_timing.c" "$SH/dev_shape.c" \
    "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/source_attribution_test" "$RLIB_CORE" -lm
"$OUT/source_attribution_test"

echo "=== shapes: the execution models' values (ShapeScpuPoints) against their references (bsnes v115, MesenCE, fpga facts), one check per model ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" -I "$ROOT/runner/src/snes/queue" "$ROOT/tests/shapes/exec_model_values_test.c" "$SH/scpu_dma_shapes.c" "$SH/dma_shape.c" \
    "$SH/shape_registry.c" "$SH/halt_shapes.c" "$SH/scpu_timing.c" "$SH/apu_timing.c" "$SH/dev_shape.c" "$ROOT/runner/src/snes/shape65.c" "$ROOT/runner/src/snes/shape_model.c" \
    "$ROOT/runner/src/snes/shape_models_builtin.c" "$ROOT/runner/src/snes/aot_cycle_shapes.c" "$ROOT/runner/src/snes/interp816.c" -o "$OUT/exec_model_values_test" "$RLIB_CORE" -lm
"$OUT/exec_model_values_test"
