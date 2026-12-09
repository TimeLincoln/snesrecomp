"""Synthetic inputs for the front end's oracle tests: a LoROM image assembled from bytes placed at bank $00 addresses, a cfg dir, and a run
of the real analyzer (recompiler-rs, unchanged) on them. No game code or data: every byte is written by the test.

The analyzer binary: $SNESRECOMP_NATIVE_ANALYZER, else recompiler-rs/target/release/snesrecomp-analyze; tests that need it skip when
neither exists (building it is heavy: tools/build_native_analyzer.py, under the memory-capped scope)."""
import json
import os
import subprocess
from typing import Dict, Iterable, Optional

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def analyzer_path() -> Optional[str]:
    p = os.environ.get("SNESRECOMP_NATIVE_ANALYZER") or os.path.join(ROOT, "recompiler-rs", "target", "release", "snesrecomp-analyze")
    return p if os.path.isfile(p) else None


def lorom(code: Dict[int, bytes], reset: int = 0x8000, nmi: int = 0, irq: int = 0, emu_nmi: int = 0, emu_irq: int = 0) -> bytes:
    """32 KiB LoROM: `code` maps bank-$00 addresses ($8000-$FFBF) to bytes; header and vectors filled in."""
    rom = bytearray(0x8000)
    for adr, b in code.items():
        off = adr - 0x8000
        assert 0 <= off and off + len(b) <= 0x7FC0, hex(adr)
        rom[off:off + len(b)] = b
    rom[0x7FC0:0x7FD5] = b"SYNTHETIC TEST       "
    rom[0x7FD5], rom[0x7FD7] = 0x20, 0x08
    for off, v in ((0x7FEA, nmi), (0x7FEE, irq), (0x7FFA, emu_nmi), (0x7FFE, emu_irq), (0x7FFC, reset)):
        rom[off], rom[off + 1] = v & 0xFF, v >> 8
    return bytes(rom)


def analyze(tmp, rom: bytes, bank00: str = "", files: Optional[Dict[str, str]] = None, roots: Iterable[str] = (),
            args: Iterable[str] = ()) -> dict:
    """Run the analyzer; returns the manifest (format 3)."""
    exe = analyzer_path()
    assert exe, "no analyzer binary"
    d = os.path.join(str(tmp), "an")
    os.makedirs(os.path.join(d, "cfg"), exist_ok=True)
    with open(os.path.join(d, "rom.sfc"), "wb") as fh:
        fh.write(rom)
    with open(os.path.join(d, "cfg", "bank00.cfg"), "w") as fh:
        fh.write("bank = 00\n" + bank00)
    for name, text in (files or {}).items():
        with open(os.path.join(d, "cfg", name), "w") as fh:
            fh.write(text)
    cmd = [exe, "--rom", os.path.join(d, "rom.sfc"), "--cfg-dir", os.path.join(d, "cfg"), "--manifest", os.path.join(d, "m.json"), *args]
    for r in roots:
        cmd += ["--root", r]
    subprocess.run(cmd, check=True, capture_output=True, text=True)
    with open(os.path.join(d, "m.json")) as fh:
        return json.load(fh)


def analyze_with_graph(tmp, rom: bytes, **kw):
    """(manifest, decode graph) of one analyzer run (--decode-graph)."""
    g = os.path.join(str(tmp), "graph.json")
    args = list(kw.pop("args", ())) + ["--decode-graph", g]
    man = analyze(tmp, rom, args=args, **kw)
    with open(g) as fh:
        return man, json.load(fh)
