"""newcore_build.py: the new compiler's pipeline on one ROM, end to end (designs/new-emitter.md, designs/frontend.md; spec 1.4).

    python3 -I tools/newcore_build.py --rom ROM --out-dir OUT [--cfg-dir DIR] [--name NAME] [--no-so] [--cc CC] [--opt=FLAG]
                                      [--part-labels N] [--shards N] [--jobs N]
                                      [--cli] [--runner-lib DIR] [--analyzer-arg=ARG ...] [--roots FILE]

ROM -> the analyzer (--decode-graph) -> the front end (recompiler/newcore/frontend.py: block table, report) -> the emitter
(recompiler/newcore/emit.py: the module as C functions of at most --part-labels labels, spread over --shards files) -> OUT/NAME.c (tables,
router) and OUT/NAME_partK.c -> objects, --jobs at a time -> OUT/NAME.so (gcc -shared, the module's symbol NAME: a CeModule, core_compiled.h). The runner entry
(core_run.h: --module OUT/NAME.so) loads it and runs it bound to the plain board's S-CPU. Generic: no game knowledge; the cfg dir is optional (none: an
empty bank file, the analyzer's defaults). The cfg's live_operand and mod_operand sites are read at run time (C42). Nothing of the ROM is copied: the
analyzer reads it in place, the outputs hold code, tables, counts and hashes.

--analyzer-arg=ARG passes an option to the analyzer (repeatable, the = form; e.g. --all-cfg-roots: every cfg func is a root, --unproven-calls: calls whose
callee exit is unproven are compiled with the return checked at run time).
A cfg force_lle on a CPU vector target is ignored (the front end's --vector-entries): the target is compiled as a root; each one is printed and
listed in build.json "vector_entries" {force_lle_ignored, pc24}. Every other cfg force_lle is ignored too (designs/core-capture.md G8): each is
printed ("force_lle ignored at $PC") and listed in build.json "force_lle" {ignored, pc24}.
--roots FILE: extra roots, one PC24:M:X:E per line (the capture's roots.txt, designs/core-capture.md G6; '#' comments and blank lines
skipped): the analyzer gets them as OUT/roots-analyzer.txt (PC24:M:X, --roots-file), the program pass enters each with its E values;
build.json "roots" {file, roots}.
Outputs in OUT: NAME.c, NAME.so (unless --no-so), build.json (format 1: the front end's report under "frontend", the module's counts under
"module", the ignored vector force_lle under "vector_entries", the cfg dir, the analyzer options and the number of live operand PCs), the front
end's block_table.c / report.json / analysis/ / facts/.
--cli: also OUT/core_run_cli, the runner entry's command line (core_run_main) linked from this tree's sources and the runner library (--runner-lib
DIR, built there by tests/build_runner_lib.sh when missing), exporting the glue (ce_*) the module resolves when it is loaded.
"""
from __future__ import annotations

import argparse
import json
import os
import resource
import shlex
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "recompiler"))
from newcore import emit, frontend  # noqa: E402

BUILD_VERSION = 1
CFLAGS = ["-std=c11", "-fPIC", "-w", "-DSNESRECOMP_NEW_CORE"]


def includes() -> list:
    return ["-I", os.path.join(ROOT, "runner", "src", "snes"), "-I", os.path.join(ROOT, "runner", "src", "snes", "queue"),
            "-I", os.path.join(ROOT, "runner", "src", "core")]


def compile_so(c_paths, so_path: str, cc: str, opt: str, jobs: int = 8) -> None:
    """Each translation unit to an object (jobs at a time), then the shared object."""
    def one(c):
        o = c[:-2] + ".o"
        r = subprocess.run([*shlex.split(cc), *CFLAGS, opt, *includes(), "-c", c, "-o", o], capture_output=True, text=True)
        if r.returncode != 0:
            raise RuntimeError(f"C compile of {os.path.basename(c)} failed: {r.stderr.strip()[:2000]}")
        return o
    with ThreadPoolExecutor(max_workers=max(1, jobs)) as ex:
        objs = list(ex.map(one, c_paths))
    r = subprocess.run([*shlex.split(cc), "-shared", *objs, "-o", so_path], capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"link failed: {r.stderr.strip()[:2000]}")


def build_cli(out_dir: str, lib_dir: str, cc: str) -> str:
    """OUT/core_run_cli: core_run_main over this tree's core sources and the runner library (the board harness's link, tests/run_c_tests.sh)."""
    lib = os.path.join(lib_dir, "libsnesrecomp_runner_core.a")
    if not os.path.isfile(lib):
        subprocess.run(["bash", os.path.join(ROOT, "tests", "build_runner_lib.sh"), lib_dir], check=True)
    src = os.path.join(ROOT, "runner", "src")
    core, shp = os.path.join(src, "core"), os.path.join(src, "snes", "shapes")
    speed = os.path.join(out_dir, "cpu_region_speed_copy.c")
    with open(os.path.join(src, "cpu_state.c")) as fh:
        text = fh.read()
    start = text.index("uint32_t cpu_region_speed")
    end = text.index("\n}", start) + 2
    with open(speed, "w") as fh:
        fh.write("#include <stdint.h>\nint g_memsel;\n" + text[start:end] + "\n")
    sources = [os.path.join(ROOT, "tools", "newcore_run_main.c"), *sorted(os.path.join(core, f) for f in os.listdir(core) if f.startswith("core_") and f.endswith(".c")),
               *(os.path.join(src, "snes", f) for f in ("shape65.c", "shape_model.c", "shape_models_builtin.c", "aot_cycle_shapes.c", "interp816.c")),
               *(os.path.join(shp, f) for f in ("shape_registry.c", "dma_shape.c", "scpu_dma_shapes.c", "halt_shapes.c", "bus_timing.c", "dev_shape.c",
                                                 "scpu_timing.c", "apu_timing.c", "spc_shapes.c", "source_summary.c", "device_use.c", "fx3_shapes.c", "fx3_dev_timing.c")),
               speed, os.path.join(src, "snes", "queue", "qm_base.c"), os.path.join(src, "snes", "announce.c")]
    exe = os.path.join(out_dir, "core_run_cli")
    # the glue a module calls (ce_*) is exported; the sources named here win over their library copies (the board harness's link)
    cmd = [*shlex.split(cc), "-std=c11", "-O2", "-w", "-ffunction-sections", "-fdata-sections", "-Wl,--export-dynamic-symbol=ce_*", "-DSNESRECOMP_NEW_CORE",
           *includes(), "-I", src, "-I", os.path.join(ROOT, "tests", "dma"), *sources, "-o", exe, "-Wl,--gc-sections", "-Wl,--allow-multiple-definition",
           lib, "-lm", "-ldl"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"CLI link failed: {r.stderr.strip()[:2000]}")
    return exe


def read_roots(path: str):
    """A roots file (PC24:M:X:E per line): (pc24 -> E values, [(pc24, m, x, e)])."""
    keys = []
    with open(path) as fh:
        for n, line in enumerate(fh, 1):
            t = line.split("#", 1)[0].strip()
            if not t:
                continue
            p = t.split(":")
            try:
                pc, m, x, e = int(p[0], 16) & 0xFFFFFF, int(p[1]), int(p[2]), int(p[3])
                if len(p) != 4 or m not in (0, 1) or x not in (0, 1) or e not in (0, 1):
                    raise ValueError
            except (ValueError, IndexError):
                raise ValueError(f"{path}:{n}: a root is PC24:M:X:E (hex pc, 0/1 flags), got {t!r}") from None
            keys.append((pc, m, x, e))
    root_e = {}
    for pc, _, _, e in keys:
        root_e.setdefault(pc, set()).add(e)
    return {pc: sorted(es) for pc, es in root_e.items()}, keys


def run(rom: str, out_dir: str, cfg_dir: str | None = None, name: str = "ce_module", so: bool = True, cc: str = "gcc", opt: str = "-O1",
        cli: bool = False, runner_lib: str | None = None, analyzer_args=(), part_labels: int = 2048, shards: int = 32, jobs: int = 8,
        roots: str | None = None) -> dict:
    if not os.path.isfile(rom):
        raise FileNotFoundError(f"no ROM at {rom}")
    if not name.isidentifier():
        raise ValueError(f"--name must be a C identifier, got {name!r}")
    os.makedirs(out_dir, exist_ok=True)
    cfg = cfg_dir
    if cfg is None:                                             # no cfg: one empty bank file (the analyzer needs a bank*.cfg; its defaults otherwise)
        cfg = os.path.join(out_dir, "cfg-empty")
        os.makedirs(cfg, exist_ok=True)
        with open(os.path.join(cfg, "bank00.cfg"), "w") as fh:
            fh.write("bank = 00\n")
    analyzer_args = list(analyzer_args)
    root_e, nroots = None, 0
    if roots is not None:
        root_e, keys = read_roots(roots)
        nroots = len(keys)
        ra = os.path.join(out_dir, "roots-analyzer.txt")
        with open(ra, "w") as fh:
            fh.write("".join(f"{pc:06X}:{m}:{x}\n" for pc, m, x in sorted({(p, m, x) for p, m, x, _ in keys})))
        analyzer_args += ["--roots-file", ra]
    rep, prog, facts, d = frontend.build(rom, cfg, out_dir, analyzer_args=analyzer_args, root_e_extra=root_e)
    live = frozenset(d.live_operand | d.mod_operand)
    mod = emit.emit_module(prog, facts, emit.EmitOptions(name=name, rom_ranges=(), live_pcs=live, part_labels=part_labels, shards=shards))
    c_paths = []
    for fname, text in mod.files:
        c_paths.append(os.path.join(out_dir, fname))
        with open(c_paths[-1], "w") as fh:
            fh.write(text)
    so_path, secs = None, None
    if so:
        so_path = os.path.join(out_dir, name + ".so")
        t0 = time.monotonic()
        compile_so(c_paths, so_path, cc, opt, jobs)
        secs = round(time.monotonic() - t0, 2)
    out = {"format_version": BUILD_VERSION, "cfg_dir": cfg_dir, "analyzer_args": list(analyzer_args), "live_pcs": len(live), "frontend": rep,
           "vector_entries": rep["vector_entries"], "force_lle": rep["force_lle"],
           "roots": {"file": roots, "roots": nroots} if roots is not None else None,
           "module": {"name": name, "labels": mod.labels, "entries": mod.entries, "blocks": mod.blocks, "flagged": mod.flagged,
                      "trait_only": mod.trait_only, "c_file": name + ".c", "c_files": [f for f, _ in mod.files], "c_bytes": len(mod.c),
                      "parts": mod.parts, "cross": mod.cross, "part_labels": part_labels, "compile_seconds": secs,
                      "max_child_rss_kb": resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss,
                      "so_file": os.path.basename(so_path) if so_path else None}}
    if cli:
        out["cli"] = os.path.basename(build_cli(out_dir, runner_lib or os.path.join(out_dir, "runner-lib"), cc))
    with open(os.path.join(out_dir, "build.json"), "w") as fh:
        json.dump(out, fh, indent=1, sort_keys=True)
        fh.write("\n")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="new compiler: ROM -> analyzer -> front end -> emitter -> C module -> shared object")
    ap.add_argument("--rom", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--cfg-dir", default=None, help="the cfg dir (bank*.cfg, ram_images.cfg); none: the analyzer's defaults")
    ap.add_argument("--name", default="ce_module", help="the module's C symbol (and file names)")
    ap.add_argument("--no-so", action="store_true", help="write the C module only")
    ap.add_argument("--cc", default=os.environ.get("CC", "gcc"))
    ap.add_argument("--opt", default="-O1", help="optimization flag for the module")
    ap.add_argument("--cli", action="store_true", help="also link OUT/core_run_cli (the runner entry that loads the module)")
    ap.add_argument("--runner-lib", default=None, help="dir of libsnesrecomp_runner_core.a for --cli (built there when missing)")
    ap.add_argument("--part-labels", type=int, default=2048, help="labels per C function (0: one function)")
    ap.add_argument("--shards", type=int, default=32, help="translation units the functions are spread over")
    ap.add_argument("--jobs", type=int, default=8, help="compiles at once")
    ap.add_argument("--analyzer-arg", action="append", default=[], help="an option passed to the analyzer (repeatable; write --analyzer-arg=--all-cfg-roots)")
    ap.add_argument("--roots", default=None, help="extra roots: a file of PC24:M:X:E lines (the capture's roots.txt)")
    a = ap.parse_args(argv)
    try:
        r = run(a.rom, a.out_dir, a.cfg_dir, a.name, not a.no_so, a.cc, a.opt, a.cli, a.runner_lib, a.analyzer_arg, a.part_labels, a.shards, a.jobs, a.roots)
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as e:
        print(f"newcore_build: {e}", file=sys.stderr)
        return 1
    m, v = r["module"], r["frontend"]["variants"]
    for pc in r["vector_entries"]["pc24"]:
        print(f"newcore_build: force_lle ignored on vector entry ${pc:06X} (compiled as a root)")
    for pc in r["force_lle"]["pc24"]:
        print(f"newcore_build: force_lle ignored at ${pc:06X}")
    print(f"newcore_build: {m['name']}: {m['labels']} labels, {m['entries']} entries, {m['blocks']} blocks in {m['parts']} functions over "
          f"{len(m['c_files'])} files ({m['cross']} cross-function transfers), compile {m['compile_seconds']}s, max child RSS {m['max_child_rss_kb']} KB, "
          f"{m['flagged']} with per-model bodies; "
          f"variants {v['compiled']} compiled, {v['interpreted']} interpreted; reasons {r['frontend']['reasons']['instructions']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
