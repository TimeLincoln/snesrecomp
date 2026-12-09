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

echo "=== shapes: S-CPU general DMA and HDMA vs snes.c/dma.c ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 -DSNESRECOMP_REVERSE_DEBUG=0 -ffunction-sections -fdata-sections -I "$ROOT/tests/dma" "${INC[@]}" \
    "$ROOT/tests/shapes/scpu_dma_shapes_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" \
    "$ROOT/runner/src/snes/dma.c" "$ROOT/runner/src/snes/snes.c" "$ROOT/runner/src/snes/sdd1.c" "$ROOT/runner/src/ram_code_track.c" \
    $GC -o "$OUT/scpu_dma_shapes_test" 2> "$OUT/scpu_dma_shapes_test.cc.log" || { cat "$OUT/scpu_dma_shapes_test.cc.log"; exit 1; }
for ref in bsnes fpga; do for mode in main noalign refresh; do
  SNESRECOMP_TIMING_REF=$ref "$OUT/scpu_dma_shapes_test" $([ $mode = main ] || echo $mode) 2>&1 | grep -v "dma hash" | sed "s/^/[$ref] /"
done; done

echo "=== shapes: S-DD1 DMA entry and the shared edge helpers ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/sdd1_dma_shapes_test.c" "${COMMON[@]}" "$SH/scpu_dma_shapes.c" "$SH/sdd1_dma_shapes.c" \
    -o "$OUT/sdd1_dma_shapes_test"
"$OUT/sdd1_dma_shapes_test" 2>&1 | grep -v "dma hash"

echo "=== shapes: SA-1 DMA and character conversion vs sa1.c (accurate, fast, hybrid) ==="
"$CC" -std=gnu11 -Wall -Wextra -O1 "${INC[@]}" "$ROOT/tests/shapes/sa1_dma_shapes_test.c" "${COMMON[@]}" "$SH/sa1_dma_shapes.c" \
    "$ROOT/runner/src/snes/interp816.c" "$ROOT/runner/src/ram_code_track.c" -o "$OUT/sa1_dma_shapes_test"
for m in accurate fast hybrid; do SNESRECOMP_SA1_TIMING=$m "$OUT/sa1_dma_shapes_test" 2>&1 | grep -v "dma hash"; done

echo "=== shapes: Cx4 DMA vs cx4.c (bsnes and fpga) ==="
"$CC" -std=gnu11 -Wall -Wextra -Werror -O1 "${INC[@]}" "$ROOT/tests/shapes/cx4_dma_shapes_test.c" "${COMMON[@]}" "$SH/cx4_dma_shapes.c" \
    "$ROOT/runner/src/snes/cx4.c" -lm -o "$OUT/cx4_dma_shapes_test"
"$OUT/cx4_dma_shapes_test" 2>&1 | grep -v "dma .* hash"
