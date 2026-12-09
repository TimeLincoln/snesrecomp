"""The front-end driver (designs/frontend.md §0): one command from a ROM and a cfg dir to a block table and a report.

    python3 -I -m newcore.frontend --rom ROM --cfg-dir CFGDIR --out-dir OUT   (with recompiler/ on PYTHONPATH)

Steps: locate (or build) the analyzer; run it with --decode-graph on the ROM; read the cfg dir (bank*.cfg directives, ram_routine lines,
ram_images.cfg) and the ROM's vector table; build the shape-table facts; call program.build_program; write OUT/block_table.c
(block_table.write_c), OUT/report.json and the analyzer's two files under OUT/analysis/. No ROM or game data is copied anywhere but the
analyzer's own inputs; the report holds counts, addresses and hashes only.

The analyzer runs with --vector-entries: a cfg force_lle on a CPU vector target (the ROM's vector table, native and emulation) is ignored, the
target analyzed and compiled as a root (entered with the E of the slots that point at it); force_lle elsewhere stays. The new core times that
code; the cfgs of the old pipeline forced it interpreted because the old compiler could not.
It also runs with --ignore-cfg-force-lle (user decision 2026-12-09, designs/core-capture.md G8): every other cfg force_lle is ignored too;
each is listed in the report under force_lle {ignored, pc24} (the comparison of the tiers catches any problem). Extra roots with their
E (the capture's roots.txt, G6) come through build(root_e_extra=...): the analyzer gets PC24:M:X, the program pass enters them with those E.

Report (format_version 1, sorted keys, deterministic): rom {size, vector_table_offset}; manifest {roots, nodes, lle_only};
variants {total, compiled, interpreted, by_e}; blocks {total, members, flagged, by_end}; reasons {instructions, variants} (interpreter
reason -> count); vector_entries {force_lle_ignored: count, pc24: [the vector targets whose force_lle was ignored]}; ram_images [{space,
base, exec_bank, length, fnv1a64, compiled, entries}], ram_overlays; force_lle {ignored, pc24}; wait_loops [{variant, head_pc24, close_pc24, members, reads}]; block_table {file,
symbol, blocks, ram_images}.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from collections import Counter
from typing import Dict, Iterable, List, Optional

from newcore import block_table as bt
from newcore import cfg_directives as cd
from newcore import program as fp
from newcore import ram_images as ri
from newcore import shape_facts as sf

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
ENV_ANALYZER = "SNESRECOMP_NATIVE_ANALYZER"
ENV_RAM_IMAGES = "SNESRECOMP_RAM_IMAGES_CFG"
REPORT_VERSION = 1
_SPACE_NAMES = {bt.SPACE_WRAM: "wram", bt.SPACE_SA1_IRAM: "iram", bt.SPACE_SA1_BWRAM: "bwram"}


def locate_analyzer(build: bool = True, root: str = ROOT) -> str:
    """$SNESRECOMP_NATIVE_ANALYZER (must exist; never rebuilt), else recompiler-rs/target/release/snesrecomp-analyze, built with
    tools/build_native_analyzer.py when missing and `build` is set."""
    named = os.environ.get(ENV_ANALYZER)
    if named:
        if not os.path.isfile(named):
            raise FileNotFoundError(f"{ENV_ANALYZER}={named} does not exist")
        return named
    exe = os.path.join(root, "recompiler-rs", "target", "release", "snesrecomp-analyze")
    if not os.path.isfile(exe):
        if not build:
            raise FileNotFoundError(f"no analyzer at {exe}; run tools/build_native_analyzer.py or set {ENV_ANALYZER}")
        subprocess.run([sys.executable, "-I", os.path.join(root, "tools", "build_native_analyzer.py")], check=True)
    if not os.path.isfile(exe):
        raise FileNotFoundError(exe)
    return exe


def strip_copier_header(data: bytes) -> bytes:
    """rom.rs load_rom: a 512-byte copier header is dropped."""
    return data[512:] if len(data) % 1024 == 512 else data


def _header_score(d: bytes, base: int, nibble: int) -> int:
    if base + 0x40 > len(d):
        return -1
    s = 4 if d[base + 0x15] & 0x0F == nibble else 0
    reset = d[base + 0x3C] | d[base + 0x3D] << 8
    s += 2 if reset >= 0x8000 and reset != 0xFFFF else 0
    comp, chk = d[base + 0x1C] | d[base + 0x1D] << 8, d[base + 0x1E] | d[base + 0x1F] << 8
    return s + (2 if comp ^ chk == 0xFFFF else 0)


def vector_table_offset(d: bytes) -> int:
    """rom.rs vector_table_offset (detect_rom_mapping), ported: the file offset of the 32-byte native/emulation vector table."""
    if len(d) >= 0x8000 and d[0x7FD5] == 0x23 and d[0x7FD6] in (0x34, 0x35):
        return 0x7FE0                                                      # SA-1
    lo, hi = _header_score(d, 0x7FC0, 0), _header_score(d, 0xFFC0, 1)
    if len(d) >= 0x410000 and d[0x40FFD5] & 0x0F == 5:
        ex = _header_score(d, 0x40FFC0, 5)
        if ex > 0 and ex + 4 > max(lo, hi):
            return 0x40FFE0                                                # ExHiROM
    if len(d) >= 0x408000:
        nib = d[0x407FD5] & 0x0F
        if ((nib == 0 or (nib == 2 and d[0x407FD6] >> 4 != 4)) and (d[0x407FFC] | d[0x407FFD] << 8) >= 0x8000
                and not (d[0x7FD6] >> 4 != 0 and lo > 0) and _header_score(d, 0x407FC0, nib) + 4 > max(lo, hi)):
            return 0x407FE0                                                # ExLoROM
    return 0xFFE0 if hi > lo else 0x7FE0                                   # HiROM, else LoROM / S-DD1


# vector table slots (offset in the 32-byte table, E the CPU is in when it takes them): native COP, BRK, ABORT, NMI, IRQ; emulation COP, ABORT,
# NMI, RESET, IRQ/BRK
VECTOR_SLOTS = ((0x04, 0), (0x06, 0), (0x08, 0), (0x0A, 0), (0x0E, 0), (0x14, 1), (0x18, 1), (0x1A, 1), (0x1C, 1), (0x1E, 1))


def vector_entry_e(rom: bytes, off: int) -> Dict[int, List[int]]:
    """Bank-$00 vector target pc24 -> the E values of the slots that point at it."""
    out: Dict[int, set] = {}
    for o, e in VECTOR_SLOTS:
        out.setdefault(rom[off + o] | rom[off + o + 1] << 8, set()).add(e)
    return {pc: sorted(es) for pc, es in out.items()}


def run_analyzer(exe: str, rom: str, cfg_dir: str, out_dir: str, ram_images: bool = True, extra: Optional[List[str]] = None):
    """Run the analyzer with --decode-graph; returns (manifest, decode graph, their file paths)."""
    adir = os.path.join(out_dir, "analysis")
    os.makedirs(adir, exist_ok=True)
    man, graph = os.path.join(adir, "manifest.json"), os.path.join(adir, "decode_graph.json")
    cmd = [exe, "--rom", rom, "--cfg-dir", cfg_dir, "--manifest", man, "--decode-graph", graph, "--vector-entries", "--ignore-cfg-force-lle",
           *(extra or [])]
    if not ram_images:
        cmd.append("--no-ram-images")
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"analyzer failed ({r.returncode}): {r.stderr.strip() or r.stdout.strip()}")
    with open(man) as fh, open(graph) as gh:
        return json.load(fh), json.load(gh), (man, graph)


def read_cfg_dir(cfg_dir: str, ram_images: bool = True):
    """(directives, ram_routines) of the cfg dir: bank<HH>.cfg files in sorted order (the analyzer's), then ram_images.cfg."""
    names = sorted(n for n in os.listdir(cfg_dir) if n.startswith("bank") and n.endswith(".cfg") and _is_hex(n[4:-4]))
    ds, routines = [], []
    for n in names:
        with open(os.path.join(cfg_dir, n)) as fh:
            text = fh.read()
        ds.append(cd.parse_bank_cfg(text, int(n[4:-4], 16)))
        routines += ri.parse_cfg(text)
    extra = os.environ.get(ENV_RAM_IMAGES) or os.path.join(cfg_dir, "ram_images.cfg")
    if ram_images and os.path.isfile(extra):
        with open(extra) as fh:
            routines += ri.parse_cfg(fh.read())
    return cd.merge(ds), routines


def _is_hex(s: str) -> bool:
    try:
        int(s, 16)
        return bool(s)
    except ValueError:
        return False


def _report(rom: bytes, off: int, manifest: dict, prog: fp.Program, table: bt.BlockTable, sel: ri.Selection, file: str, symbol: str) -> dict:
    blocks = [b for bl in prog.blocks.values() for b in bl]
    compiled = sum(1 for v in prog.variants.values() if v.reason is None)
    loops = [{"variant": f"{vk.pc24:06X}:M{vk.m}X{vk.x}E{vk.e}", "head_pc24": w.head.pc24, "close_pc24": w.close.pc24, "members": len(w.members),
              "reads": [{"pc24": r.pc.pc24 if hasattr(r.pc, "pc24") else r.pc, "mode": r.mode, "address": r.address, "index": r.index}
                        for r in w.reads]}
             for vk in sorted(prog.wait_loops) for w in prog.wait_loops[vk]]
    return {
        "format_version": REPORT_VERSION,
        "rom": {"size": len(rom), "vector_table_offset": off},
        "manifest": {"roots": len(manifest["roots"]), "nodes": len(manifest["nodes"]),
                     "lle_only": sum(1 for n in manifest["nodes"].values() if n["disposition"] == "lle_only")},
        "variants": {"total": len(prog.variants), "compiled": compiled, "interpreted": len(prog.variants) - compiled,
                     "by_e": {str(e): n for e, n in sorted(Counter(vk.e for vk in prog.variants).items())}},
        "blocks": {"total": len(blocks), "members": sum(len(b.members) for b in blocks), "flagged": sum(1 for b in blocks if b.variant),
                   "by_end": dict(sorted(Counter(b.end for b in blocks).items()))},
        "reasons": {"instructions": dict(prog.reasons), "variants": dict(prog.variant_reasons)},
        "ram_images": [{"space": _SPACE_NAMES[i.space], "base": i.base, "exec_bank": i.exec_bank, "length": len(i.data), "fnv1a64": f"{i.hash64:016x}",
                        "compiled": i.compiled, "entries": len(i.entries)} for i in sel.images],
        "ram_overlays": len(sel.overlays),
        "wait_loops": loops,
        "block_table": {"file": file, "symbol": symbol, "blocks": len(table.blocks), "ram_images": len(table.images)},
    }


def run(rom_path: str, cfg_dir: str, out_dir: str, *, symbol: str = "g_block_table", ram_images: bool = True, build_analyzer: bool = True,
        analyzer: Optional[str] = None) -> dict:
    """The whole front end on one ROM; writes OUT/block_table.c and OUT/report.json, returns the report."""
    return build(rom_path, cfg_dir, out_dir, symbol=symbol, ram_images=ram_images, build_analyzer=build_analyzer, analyzer=analyzer)[0]


def build(rom_path: str, cfg_dir: str, out_dir: str, *, symbol: str = "g_block_table", ram_images: bool = True, build_analyzer: bool = True,
          analyzer: Optional[str] = None, analyzer_args: Optional[List[str]] = None, root_e_extra: Optional[Dict[int, Iterable[int]]] = None):
    """run(), returning (report, program, facts, directives): what the emitter needs (tools/newcore_build.py). analyzer_args: extra analyzer
    options (e.g. --all-cfg-roots, --unproven-calls), passed through. root_e_extra: pc24 -> E values of roots the caller gave the analyzer
    (--roots-file), added to the E the program pass derives."""
    with open(rom_path, "rb") as fh:
        rom = strip_copier_header(fh.read())
    os.makedirs(out_dir, exist_ok=True)
    exe = analyzer or locate_analyzer(build=build_analyzer)
    manifest, graph, _ = run_analyzer(exe, rom_path, cfg_dir, out_dir, ram_images, analyzer_args)
    off = vector_table_offset(rom)
    if off + 0x20 > len(rom):
        raise ValueError(f"the ROM ends before its vector table at 0x{off:X}")
    if "vector_entries" not in manifest or "force_lle_ignored" not in manifest:
        raise RuntimeError(f"the analyzer {exe} does not take --vector-entries or --ignore-cfg-force-lle (rebuild it: tools/build_native_analyzer.py)")
    ignored = sorted(manifest["vector_entries"]["force_lle_ignored"])
    ves = vector_entry_e(rom, off)
    d, routines = read_cfg_dir(cfg_dir, ram_images)
    sel = ri.select(routines)
    facts = sf.build(out_dir=os.path.join(out_dir, "facts"))
    prog = fp.build_program(manifest, graph, facts, vectors=cd.vectors_from_rom(rom, off), ram=sel, hle_pcs=d.hle_pcs, hook_pcs=d.hook_pcs,
                            root_e={pc: ves[pc] for pc in ignored}, root_e_extra=root_e_extra)
    table = prog.table()
    with open(os.path.join(out_dir, "block_table.c"), "w") as fh:
        fh.write(bt.write_c(table, symbol))
    rep = _report(rom, off, manifest, prog, table, sel, "block_table.c", symbol)
    rep["vector_entries"] = {"force_lle_ignored": len(ignored), "pc24": ignored}
    fl = sorted(manifest["force_lle_ignored"])
    rep["force_lle"] = {"ignored": len(fl), "pc24": fl}
    with open(os.path.join(out_dir, "report.json"), "w") as fh:
        json.dump(rep, fh, indent=1, sort_keys=True)
        fh.write("\n")
    return rep, prog, facts, d


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="new compiler front end: ROM + cfg dir -> block table + report")
    ap.add_argument("--rom", required=True)
    ap.add_argument("--cfg-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--symbol", default="g_block_table", help="C symbol of the block table")
    ap.add_argument("--no-ram-images", action="store_true", help="ignore ram_routine lines (also passed to the analyzer)")
    ap.add_argument("--no-build", action="store_true", help="fail instead of building a missing analyzer")
    a = ap.parse_args(argv)
    try:
        rep = run(a.rom, a.cfg_dir, a.out_dir, symbol=a.symbol, ram_images=not a.no_ram_images, build_analyzer=not a.no_build)
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as e:
        print(f"frontend: {e}", file=sys.stderr)
        return 1
    v, b = rep["variants"], rep["blocks"]
    print(f"frontend: {v['total']} variants ({v['compiled']} compiled, {v['interpreted']} interpreted), {b['total']} blocks, "
          f"{len(rep['ram_images'])} RAM images, {len(rep['wait_loops'])} wait loops; reasons {rep['reasons']['instructions']}; "
          f"report {os.path.join(a.out_dir, 'report.json')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
