# Native whole-program analyzer

This crate is snesrecomp's whole-program analyzer. It emits the stable
format-3 `ProgramManifest`; the Python emitter consumes that manifest and
remains responsible for generated C.

It is the only analyzer. `tools/v2_emit.py` (and `snesrecomp_cli.py generate`)
build the release executable on first use when it is missing, and fail loudly
if it cannot be built or rejects an input; nothing falls back to a different
analyzer. `--analysis-backend auto|native` is still accepted and means native;
`python` is an error.

## Build

Install rustup, then run from the repository root. The checked-in toolchain
file selects the same Rust version and components used by CI:

```sh
python tools/build_native_analyzer.py --test
```

The helper performs locked release builds and produces:

- Windows: `recompiler-rs/target/release/snesrecomp-analyze.exe`
- Linux/macOS: `recompiler-rs/target/release/snesrecomp-analyze`

CI builds and tests Windows x86-64, Linux x86-64, and macOS arm64 executables.
Each workflow run publishes downloadable archives; published GitHub releases
receive the same archives as release assets. A downloaded binary can live
anywhere when `SNESRECOMP_NATIVE_ANALYZER` points to it; a path named that way
must exist and is never rebuilt.

## Use

```sh
python tools/v2_emit.py --rom game.sfc --cfg-dir recomp \
  --out-dir src/gen --cfg-roots
```

`--max-insns` and `--max-nodes` are passed through to the analyzer.

### `--decode-graph FILE`

`snesrecomp-analyze --decode-graph FILE` additionally writes the per-instruction
decode of every manifest node, for consumers that need the instructions and not
only the node summaries (the new compiler front end, `recompiler/newcore`). It
is additive: the manifest bytes are identical with and without the flag
(`tests/newcore/test_decode_graph.py` compares them), and nothing else about the
analysis changes.

`FILE` is one line of JSON, `{"format_version": 1, "nodes": {...}}`, keyed by
the manifest's node keys (`"008000:M1X1"`, so the key set equals the manifest's).
Each node holds:

- `entry`: `{pc24, m, x}`.
- `insns`: one object per decoded instruction (an instruction decoded under
  several keys appears once per key): `pc24`, `m`, `x`, `p_stack` (the decode
  key's PHP/PLP context, a list of `[m, x]` pairs), `opcode`, `mnem`, `mode`,
  `length`, `bytes` (lowercase hex, read through the reloc regions, so RAM
  images give their bytes), `successors` (decode keys `{pc24, m, x, p_stack}`),
  `const_z_fold` (`"jump"`/`"fall"` for a branch the analyzer folded on a known
  Z, else null), and the dispatch and call facts the analyzer already computed:
  `dispatch_kind`, `dispatch_entries`, `dispatch_local_goto`, `dispatch_call`,
  `dispatch_runtime`, `terminal_jsr`.
- `boundary_exits`: `{site, target}` pairs where decoding stopped at a callee
  boundary.
- `unknown_callee_exit_sites`: `{site, target, m, x}` for calls whose exit
  state is unproven.

The graph carries no emulation-mode (E) state: the analyzer decodes in native
mode, and a consumer that tracks E does so over these instructions.
`recompiler/newcore/frontend.py` is the consumer's driver.


`tools/v2_compare_analysis.py` compares two manifests at the emission
compatibility boundary, for checking an analyzer change against a baseline;
`--strict-summaries` also compares diagnostic graph details.

## History

The native analyzer replaced the original Python analyzer. On the 2026-07-18
Mega Man X static-coverage workload the Python analysis took 402.5 seconds and
the native analysis 14.6-15.7 seconds (25.7-27.6x faster), producing the same
4,561 variants, exit facts and AOT/LLE split; driving the emitter with either
manifest produced byte-identical C. Super Metroid was 48.2 s against 2.6 s.

The Python analyzer stayed as an `auto`-mode fallback for the rollout. It was
retired on 2026-09-24: every title regenerates with the native analyzer, the
fallback had drifted (it lacked rules the native analyzer gained, so a checkout
without the binary silently produced a different, less safe program), and a
second analyzer made the generated code depend on whether the binary happened
to be built. Its manifest-level regressions were ported to run against this
analyzer (`tests/v2/test_analysis_tool.py`, `test_program_analysis.py`) and its
exit-equation solver tests to this crate's unit tests.

Replacing the Python emitter is a separate project and should require
generated-C and gameplay equivalence gates.
