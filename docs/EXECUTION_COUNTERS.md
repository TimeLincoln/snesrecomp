# Execution counters

The exit line, `interp_stats` (debug server) and the post-mortem
`execution_share` section report the same counters
(`InterpExecutionShareGet`, `runner/src/snes/interp_bridge.c`).

```
{"snesrecomp_execution":{"event":"exit","frame":N,"native_dispatches":..,
 "dispatch_misses":..,"native_bus_cycles":..,"interpreted_bus_cycles":..,
 "interpreted_instructions":..,"tier_downs":..,"native_service_fallbacks":..,
 "scpu_interpreted_cycles":..,"scpu_interpreted_instructions":..,
 "scpu_native_cycles":..,"scpu_idle_replayed_cycles":..,
 "sa1_interpreted_cycles":..,"sa1_interpreted_instructions":..,
 "native_resumes":..}}
```

## S-CPU, in `g_cpu.cycles` units

Every cycle charged to `g_cpu.cycles` is exactly one of three kinds:

| Counter | Kind |
|---|---|
| `scpu_interpreted_cycles` / `scpu_interpreted_instructions` | Charged per opcode by the bridge's interpreter loop. |
| `scpu_idle_replayed_cycles` | Charged without running an opcode: a declared idle poll replayed to the master deadline ([IDLE_POLL.md](IDLE_POLL.md)), and the synthesized wait loop in the bridge. Not interpreted and not compiled. |
| `scpu_native_cycles` | The rest: `g_cpu.cycles - interpreted - replayed`. Charged by generated code. |

`native_resumes` counts compiled resumes taken from a resume record (the
bridge continues a frame a deadline suspended in generated code).

Aliases kept from before the split: `interpreted_bus_cycles` =
`scpu_interpreted_cycles`, `interpreted_instructions` =
`scpu_interpreted_instructions`, `native_bus_cycles` = `scpu_native_cycles`.

## Coprocessor

`sa1_interpreted_cycles` / `sa1_interpreted_instructions` count the SA-1
core's interpreted opcodes. The SA-1 runs on its own clock, so these are in
SA-1 cycles (including bus wait states) and are never compared with
`g_cpu.cycles`. Only the SA-1 runs the interpreter among coprocessors; a new
interpreter-driven core reports through `interp816_account()` under its own
`Interp816Domain`.

## Compatibility note

Before the split, `interpreted_bus_cycles` and `interpreted_instructions` came
from a total over every interpreter instance, so on SA-1 titles they included
the SA-1's own program, `native_bus_cycles` clamped to 0 and the interpreted
share to 100%. They now cover the S-CPU only. On titles without an SA-1 the
values are unchanged except that cycles charged without running an opcode
(idle replay) are no longer counted as native.

## Handback and resume counters (`SNESRECOMP_HANDBACK_STATS=FILE`)

Off unless the variable is set at startup; then `FILE` is written at exit
(`runner/src/snes/interp_handback_stats.c`). Unset, each hook is one branch
on `g_interp_hb_stats_on` and nothing is counted or written. Text format,
one record per line:

- `steps N`: interpreted S-CPU instructions observed.
- `inplace N`: data instructions run in place inside a compiled frame by `interp_bridge_step_in_place`
  (`SNESRECOMP_HANDBACK_INPLACE=1`, default off); they are not unwinds and are counted in `scpu_interpreted_*`
  like any interpreted opcode.
- `dropped N`: counts lost to a full table (0 in normal runs).
- `cls C NAME COUNT CYCLES`: cause classes 1-7. `COUNT` is the unwinds (for
  class 7, the nested interpreter runs); `CYCLES` are the interpreted cycles
  the interpreter ran after the unwind until its S rose above the unwind's S.
  1 deadline at a refresh stop, 2 deadline at the hard stop, 3 deadline at an
  IRQ latch, 4 handback of the instruction in place, 5 transfer out of the
  variant's CFG, 6 other (RTI, yield primitive), 7 nested interpreter for a
  call without a compiled body.
- `reason KIND NAME COUNT`: the first interpreter step after an unwind of
  `KIND` (`deadline` = classes 1-3, `handback` = 4-6) and what the resume
  block did: `taken`, `no_record`, `skipped_in_place`, `record_s_mismatch`,
  `record_pc_mismatch`, `no_variant`, `emulation`.
- `run LEN RUNS INSNS CYCLES`: compiled runs entered by a resume, bucketed by
  compiled instructions run (`LEN` is the bucket, e.g. `5-8`).
- `at CLS PC24 UNWINDS CYCLES`: per resume PC and class, unordered.

Each cycle is counted once, on the innermost tagged frame, so the `CYCLES` of
the `at` lines of a class sum to that class's `cls` total (less any dropped).
Read the file with `awk '$1=="cls"' FILE`.
