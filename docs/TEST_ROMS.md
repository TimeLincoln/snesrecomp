# Test-ROM regression suite

`tools/test_roms/` runs public hardware test ROMs through the framework's own tooling (`tools/build_rom`), interpreted and
compiled, and compares each result with what the manifest says it should be. It is the check for fixes to one subsystem
(CPU, math unit, PPU, IRQ, DMA, HDMA, SMP, DSP, input, cart, SA-1, GSU, Cx4): run the ROMs of that tag, before and after.

Nothing from the ROM sources is stored in the repository: no ROM, no expected picture, no BizHawk output, no dump. The
repository holds scripts, `manifest.json` (ROM file names, SHA-256 of the files, frame counts, verdict rules, expected
statuses, one-line reasons) and this page.

## Use

```
tools/test_roms/fetch.sh                       # once: downloads into ~/.cache/snesrecomp-test-roms (SNESRECOMP_TEST_ROMS or --cache)
tools/test_roms/run.sh                         # everything, both modes
tools/test_roms/run.sh --tag irq --mode interp # one subsystem, interpreter only
tools/test_roms/run.sh --rom SPC700 -j 8       # ROMs by name (substring of the id; repeatable)
tools/test_roms/run.sh --list --tag hdma       # what would run, and what is expected of it
```

`run.sh` builds the framework at its committed HEAD (`build_rom.sh --framework`): commit the change under test first. It
prints one row per ROM and mode, then per-tag counts and a `SUMMARY:` line, and exits 1 when any status differs from the
manifest (or a run broke), 0 otherwise. The tags are `cpu math ppu irq dma hdma smp dsp input cart sa1 gsu cx4` and
`recompiler` (a compiled build that fails).

Machine-heavy: wrap it as the machine requires (`heavy.sh tools/test_roms/run.sh ...`). `-j` defaults to 4 and is capped at 8.

Columns: `status` is what happened (`pass`, `fail`, `build-fail`, `error` = the run or a verdict reader broke, `skip` = ROM
not available), `expected` what the manifest says, `outcome`:

| outcome | meaning |
|---|---|
| ok | as expected |
| FIXED | a known failure now passes: run with `--accept` to lock it in |
| REGRESSED | an expected pass fails |
| CHANGED | a known failure fails differently (for example a build failure that became a wrong result) |
| NEW | the manifest has no expectation yet |
| ERROR | the run produced no dump, or a verdict reader failed |
| info | an excluded ROM (only with `--include-excluded`) |

The ratchet: after a fix, `run.sh --tag X --accept` rewrites the expected statuses of the ROMs it ran (new known failures
get an `unclassified` reason to be edited by hand). Commit the manifest change with the fix.

## What runs

`build_rom.sh` builds each ROM into `CACHE/work/ID-MODE/` (one work dir per ROM and mode: the mod-catalog check refuses a
different ROM in an already built executable). `interp` is `--interpreted` (compile nothing), `compiled` the default
build (compile list seeded from the ROM, `instruction_blocks`/`region_paced`/`aot_resume`). A stamp (framework commit,
ROM SHA-256) lets a rerun reuse the build; a new framework commit uses `build_rom.sh --rebuild` (incremental, regenerates the C only when
the recompiler changed). A work dir is about 140 MB; `--clean` deletes each after its run. A cold build is about 25 s
with ccache.

The ROM then runs headless and silent (`SDL_AUDIODRIVER=dummy`, `SDL_VIDEODRIVER=dummy`, no window) with
`SNESRECOMP_HOST_FRAME_DUMP=N,M,...` and `SNESRECOMP_HOST_FRAME_DUMP_DIR`. The runner (`runner/src/desktop/headless_tas.c`)
writes `wram_N.bin`, `sram_N.bin`, `aram_N.bin`, `vram_N.bin`, `cgram_N.bin`, `oam_N.bin`, `ppu_N.bin` and `frame_N.png` (the
last presented frame, 256x224 with `--capture-out`/`--capture-size`) after **host** frame N has run, then exits after the
last listed one. These are the `SNESRECOMP_RAM_SAVE` / `SNESRECOMP_PPU_DUMP` files (same code), but N counts host frames,
so ROMs that never poll the controllers work. Unset, the option costs one cached `getenv` per frame. The suite uses
`ppu.ini` (no aspect-ratio change, mode 7 HD off, `NewRenderer = 0`, `NoSpriteLimits = 0`) so the picture is the 256x224 native
one with the hardware's per-line sprite limits. `NoSpriteLimits` is an enhancement: the key's value when absent is 0, but the
config a new project is written with (`host_main.c`, the template) sets `NoSpriteLimits = 1`, so a ROM run through a project's
own config.ini is not at the hardware limit unless that is changed; the suite always pins it. The environment of a run
has every `SNESRECOMP_*` variable removed first.

## Verdict readers (`verdict`, `tools/test_roms/verdict.py`)

| kind | pass when |
|---|---|
| `text` | the tile-map text in VRAM (low byte of each word) contains a `pass` string and no `fail` string (blargg's `Passed` / `Failed #N`) |
| `cgram` | CGRAM colour 0 equals `pass` (the jonasquinn and KungFuFurby test images end in blue `$7C00` on success, red `$001F` on failure; the test id is in SRAM) |
| `bytes` | every byte rule holds (`equals`, `equal_to`, `in` on WRAM or SRAM; for example SA-1 `TestFinished` at WRAM `$000000` = 1, or the factory test's direct-page bytes `$62..$73,$75` = `$FF`) |
| `sram_ref` | the first `len` bytes of cartridge RAM equal the BizHawk dump's (ROMs that store their results in SRAM; the remaining RAM is power-on fill) |
| `picture` | the last frame equals the ROM's own expected PNG from the fetched tree at 5 bits per channel (PeterLemon) |
| `reference` | WRAM (except `$0000-$000F` and the stack page) and the picture (5 bits per channel; a 512x448 reference sampled to 256x224) equal a locally generated BizHawk dump at every listed frame |

Every ROM with a reference also reports `ref` (match/differ) as an informational column, so the reference comparison is
visible even where the gating verdict is a self-check. Self-checks are preferred where the ROM states its own result;
`reference` is used where it does not (or its result is not interpretable: some ROMs print `Failed` on correct hardware).

## Sources and pins (`fetch.sh`)

| source | pin | check |
|---|---|---|
| gilyon/snes-tests | release v1.4 `snes-tests.zip` | SHA-256 of the zip |
| higan snes-test-roms (gitlab) | commit `74d232e21825ee8ac347244484676de45b95d256` | commit and tree id; every ROM's SHA-256 is in the manifest and checked on each run |
| factory test ROM | env `SNESRECOMP_TEST_ROM_FACTORY` (path) | skipped when unset |
| RetroRegen SNES test | env `SNESRECOMP_TEST_ROM_RETROREGEN` (path) | skipped when unset |

Each download is extracted into its own new directory and nothing in it is executed (no hooks, no submodules, no LFS).
`fetch.sh --verify` checks the cache without downloading.

## References (`bizhawk_ref.sh`, optional)

```
tools/test_roms/bizhawk_ref.sh --bizhawk ~/path/to/BizHawk-2.11 [--rom NAME] [--force]
```

Runs BizHawk (BSNESv115+ core, FastPPU/FastDSP/FastCoprocessors off, entropy none, `SoundEnabled=false`, on `xvfb-run`)
over the ROMs with a `reference` verdict (or `--include-excluded`) and writes `CACHE/refs/ID/{wram,aram,frame,...}_N`. It mutes any audio stream
the emulator opens (pactl) and stops its watcher on exit. Without references, `reference` ROMs report `error: no reference` and
`ref` is `none`; the self-check ROMs do not need them.

## Excluded ROMs

`excluded` entries do not run unless `--include-excluded` (then informational only): the undisbeliever INIDISP/HDMA
glitch ROMs and S-CPU-A DMA bug tests (glitches that are nondeterministic on hardware; a few dots of timing decide the
picture), `test_noise` (random), `ppubusact` (animated, made for logic-analyzer capture), and the menu-driven
`snestest_082506` ROMs (`test_oam`, `test_dot_timing`, `test_vram_timing` wait for a button press).

## Baseline (integration, framework as of the commit that added the suite)

156 ROMs gate the suite (34 more are excluded), 2 builds each; the 3 gilyon ROMs and the 2 optional ROMs are among them
(the optional ones only when their environment variable is set; the counts below include them).

| mode | pass | known fail | build fail |
|---|---|---|---|
| interp | 93 | 63 | 0 |
| compiled | 78 | 62 | 16 (tag `recompiler`: `regen_project: maximum recursion depth exceeded`, `recompiler/v2/cfg.py`) |

Known failures by tag (interp / compiled): cpu 4/4, math 7/7, ppu 7/6, irq 13/13, dma 5/5, hdma 13/13, smp 8/8, dsp 1/1,
input 2/2, cart 1/1, sa1 2/2; gsu 31/31 and cx4 1/1 all pass. Interpreted and compiled runs of every ROM that builds
compiled are byte-identical (the suite records a digest of the dumps per run in the `--json` output).

The reference comparison (BizHawk BSNESv115+) over all 185 unique higan ROMs, run with `--include-excluded` and the
references of `bizhawk_ref.sh`, gives 99 matching and 86 differing (as in the earlier survey); the gating verdicts differ
from that count where a ROM states its own result.

Run times (24 cores, shared machine, `-j 4`): the first full run, 376 builds and runs, 2020 s; a rerun with the builds cached,
312 jobs, 505 s (16 of them are the compiled builds that fail, which are retried each time); one tag, cold, `--tag math`
(16 jobs) 98 s, warm 22 s, interpreter only and warm 13 s. A run is about 3 s per ROM; a build about 20 s.
