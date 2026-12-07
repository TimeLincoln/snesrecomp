#!/usr/bin/env python3
"""Generate the compiled SA-1 code of a ROM (designs/sa1-compile.md).

    python3 tools/sa1c_generate.py --rom GAME.sfc --out PROJECT/src/gen/sa1c [--cfg PROJECT/recomp] [--entry PC24[:M:X]] [--shapes FILE]

Does nothing for a ROM that is not an SA-1 cartridge (header map mode $23 with chip type $32-$35) unless --force. The output
directory holds sa1c_gen_NNN.c, sa1c_gen.h and sa1c_gen_table.c; the CMake glob in runner/runner.cmake adds `<gen>/sa1c/*.c`
to the game target. Entry points, in order: the SA-1's reset/NMI/IRQ vectors found as `LDA #imm / STA $2203..$2208` byte
patterns in the ROM, `sa1_entry <pc24> [m x]` lines of any *.cfg in --cfg, --entry arguments; every JSR/JSL target found by
descent is a function entry too. Shapes: tools/sa1c/shapes_dump.c is built with the host C compiler and run (cached under
--cache, default the output directory's parent) so the inline timing comes from interp816's own table; --shapes names a ready dump.
The report lists the instructions left to the interpreter and why (`sa1c_report.txt` next to the sources, not compiled in).
"""
import argparse
import hashlib
import os
import pathlib
import re
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "recompiler"))
sys.path.insert(0, str(ROOT / "recompiler" / "v2"))

from v2 import sa1_shapes, sa1_target  # noqa: E402

SNES = ROOT / "runner" / "src" / "snes"
DUMP_SOURCES = [ROOT / "tools" / "sa1c" / "shapes_dump.c", SNES / "aot_cycle_shapes.c", SNES / "interp816.c"]


def is_sa1_rom(rom: bytes) -> bool:
    """Header at $7FC0 (LoROM-like, the SA-1 maps its header there) with map mode $23 and a chip type of $32-$35."""
    for base in (0x7FC0, 0xFFC0):
        if len(rom) > base + 0x20 and (rom[base + 0x15] & 0x2F) == 0x23 and 0x32 <= rom[base + 0x16] <= 0x35:
            return True
    return False


def scan_vector_writes(rom: bytes):
    """ROM-wide byte patterns for the SA-1's vector setup: `A9 lo hi 8D 03 22` (16-bit) or two 8-bit LDA/STA pairs, for
    CRV $2203, CNV $2205 and CIV $2207. Heuristic: a false hit only compiles code nobody runs, a miss is covered by sa1_entry lines."""
    out = {}
    for kind, reg in (("reset", 0x03), ("nmi", 0x05), ("irq", 0x07)):
        lo_store = bytes([0x8D, reg, 0x22])
        hi_store = bytes([0x8D, reg + 1, 0x22])
        pat16 = re.compile(re.escape(b"\xA9") + b"(.)(.)" + re.escape(lo_store), re.S)
        pat8 = re.compile(re.escape(b"\xA9") + b"(.)" + re.escape(lo_store) + re.escape(b"\xA9") + b"(.)" + re.escape(hi_store), re.S)
        for m in pat16.finditer(rom):
            out.setdefault(kind, []).append(m.group(1)[0] | (m.group(2)[0] << 8))
        for m in pat8.finditer(rom):
            out.setdefault(kind, []).append(m.group(1)[0] | (m.group(2)[0] << 8))
    return out


def cfg_entries(cfg_dir):
    lines = []
    if cfg_dir and pathlib.Path(cfg_dir).is_dir():
        for p in sorted(pathlib.Path(cfg_dir).glob("*.cfg")):
            lines += p.read_text(errors="replace").splitlines()
    return sa1_target.parse_sa1_entries(lines)


def ensure_shapes(cache_dir: pathlib.Path, cc: str = None) -> str:
    """The shape dump text, built from the sources (a hash of them names the cache file)."""
    h = hashlib.sha256()
    for p in DUMP_SOURCES + [SNES / "aot_cycle_shapes.h", SNES / "interp816.h"]:
        h.update(p.read_bytes())
    cache_dir.mkdir(parents=True, exist_ok=True)
    dump = cache_dir / f"sa1c_shapes_{h.hexdigest()[:16]}.txt"
    if dump.exists():
        return dump.read_text()
    cc = cc or os.environ.get("CC", "cc")
    with tempfile.TemporaryDirectory() as tmp:
        exe = pathlib.Path(tmp) / "shapes_dump"
        subprocess.run([cc, "-O1", "-std=c11", "-I", str(SNES), "-I", str(ROOT / "runner" / "src"),
                        *map(str, DUMP_SOURCES), "-o", str(exe)], check=True)
        text = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    dump.write_text(text)
    return text


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rom", required=True, type=pathlib.Path)
    ap.add_argument("--out", required=True, type=pathlib.Path)
    ap.add_argument("--cfg", type=pathlib.Path)
    ap.add_argument("--entry", action="append", default=[], help="PC24[:M:X] (hex; M, X default 1)")
    ap.add_argument("--shapes", type=pathlib.Path)
    ap.add_argument("--cache", type=pathlib.Path)
    ap.add_argument("--force", action="store_true", help="generate for a ROM whose header does not say SA-1")
    args = ap.parse_args(argv)
    rom = args.rom.read_bytes()
    if len(rom) & 0x3FF == 0x200:
        rom = rom[0x200:]                     # copier header
    if not is_sa1_rom(rom) and not args.force:
        print("sa1c_generate: not an SA-1 cartridge, nothing to do")
        return 0
    vectors = {k: v[0] for k, v in scan_vector_writes(rom).items()}
    seeds = sa1_target.vector_seeds(vectors)
    seeds += cfg_entries(args.cfg)
    for e in args.entry:
        parts = e.split(":")
        seeds.append((int(parts[0], 16) & 0xFFFFFF, int(parts[1]) if len(parts) > 1 else 1, int(parts[2]) if len(parts) > 2 else 1))
    if not seeds:
        print("sa1c_generate: no SA-1 entry point found (no vector writes in the ROM, no sa1_entry lines); writing an empty table")
    cache = args.cache or args.out.parent
    shapes = sa1_shapes.Shapes.parse(args.shapes.read_text() if args.shapes else ensure_shapes(cache / ".sa1c-cache"))
    files, skipped = sa1_target.generate(rom, seeds, shapes)
    sa1_target.write_units(files, args.out)
    n_files = len([f for f in files if f.startswith("sa1c_gen_0")])
    reasons = {}
    for k, why in sorted(skipped.items()):
        reasons.setdefault(why, []).append(k)
    report = [f"{len(skipped)} instruction variants left to the interpreter"]
    for why, keys in sorted(reasons.items(), key=lambda kv: -len(kv[1])):
        report.append(f"{len(keys):6d}  {why}   e.g. {keys[0][0]:06X} m={keys[0][1]} x={keys[0][2]}")
    (args.out.parent / "sa1c_report.txt").write_text("\n".join(report) + "\n")
    print(f"sa1c_generate: {n_files} function file(s), {len(skipped)} instruction variant(s) left to the interpreter; report: {args.out.parent / 'sa1c_report.txt'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
