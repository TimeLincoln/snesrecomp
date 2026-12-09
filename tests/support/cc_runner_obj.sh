#!/usr/bin/env bash
# cc_runner_obj.sh SRC: one object of the runner library (called by build_runner_lib.sh through xargs). Environment: CC, ROOT, OUT, CFG, LIB_FLAGS.
f="$1"; o="$OUT/lib-obj/$CFG/$(echo "$f" | tr / _).o"; def=()
[ "$CFG" = core ] && def=(-DSNESRECOMP_NEW_CORE=1)
# shellcheck disable=SC2086
"$CC" $LIB_FLAGS "${def[@]}" -c "$ROOT/runner/$f" -o "$o" 2> "$o.err" || echo "$CFG $f: $(grep -m1 error "$o.err" | cut -c1-160)" >> "$OUT/runner_lib_skipped.txt"
