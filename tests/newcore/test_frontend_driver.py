"""The front-end driver (recompiler/newcore/frontend.py; designs/frontend.md §0): runs the analyzer with --decode-graph on a ROM given at run
time, reads the cfg dir and the ROM vector table, calls build_program, and writes the block table plus a JSON report. End to end on synthetic
ROMs only (tests/newcore/synth.py); the real analyzer runs."""
import json
import os
import shutil
import subprocess
import sys

import pytest

from newcore import block_table as bt
from newcore import frontend as fe

import synth

pytestmark = [pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary"),
              pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc (shape facts)")]

CLC_XCE = bytes([0x18, 0xFB])
STP, NOP, RTS, RTI = 0xDB, 0xEA, 0x60, 0x40


def write_inputs(tmp, code, vec=None, bank00="", files=None):
    rom = synth.lorom(code, **(vec or {}))
    d = os.path.join(str(tmp), "in")
    os.makedirs(os.path.join(d, "cfg"))
    with open(os.path.join(d, "g.sfc"), "wb") as fh:
        fh.write(rom)
    with open(os.path.join(d, "cfg", "bank00.cfg"), "w") as fh:
        fh.write("bank = 00\n" + bank00)
    for n, t in (files or {}).items():
        with open(os.path.join(d, "cfg", n), "w") as fh:
            fh.write(t)
    return os.path.join(d, "g.sfc"), os.path.join(d, "cfg")


CODE = {0x8000: CLC_XCE + bytes([0xC2, 0x30, 0x20, 0x20, 0x80, 0xAD, 0x12, 0x42, 0x10, 0xFB, STP]),    # JSR; wait loop on $4212; STP
        0x8020: bytes([0xE2, 0x30, 0xA5, 0x10, 0xD0, 0x02, 0x85, 0x12, RTS]),
        0x8040: bytes([RTI])}


def test_run_writes_report_and_block_table(tmp_path):
    rom, cfg = write_inputs(tmp_path, CODE, vec={"nmi": 0x8040})
    out = tmp_path / "out"
    rep = fe.run(rom, cfg, str(out))
    on_disk = json.load(open(out / "report.json"))
    assert on_disk == rep
    assert rep["format_version"] == 1
    assert rep["rom"]["vector_table_offset"] == 0x7FE0 and rep["rom"]["size"] == 0x8000
    assert rep["manifest"]["roots"] >= 2 and rep["manifest"]["nodes"] >= 3
    v = rep["variants"]
    assert v["total"] == v["compiled"] + v["interpreted"] and v["total"] >= rep["manifest"]["nodes"]
    assert rep["blocks"]["total"] >= v["compiled"] and sum(rep["blocks"]["by_end"].values()) == rep["blocks"]["total"]
    assert rep["reasons"]["instructions"] == {} and rep["reasons"]["variants"] == {}
    assert rep["ram_images"] == []
    assert len(rep["wait_loops"]) >= 1 and rep["wait_loops"][0]["reads"][0]["address"] == 0x4212
    c = (out / "block_table.c").read_text()
    assert '#include "core_block_table.h"' in c and "QmBlockTable g_block_table" in c
    assert rep["block_table"] == {"file": "block_table.c", "symbol": "g_block_table", "blocks": rep["blocks"]["total"], "ram_images": 0}


def test_deterministic_and_inputs_untouched(tmp_path):
    rom, cfg = write_inputs(tmp_path, CODE, vec={"nmi": 0x8040})
    before = open(rom, "rb").read()
    a, b = tmp_path / "a", tmp_path / "b"
    fe.run(rom, cfg, str(a))
    fe.run(rom, cfg, str(b))
    assert (a / "report.json").read_bytes() == (b / "report.json").read_bytes()
    assert (a / "block_table.c").read_bytes() == (b / "block_table.c").read_bytes()
    assert open(rom, "rb").read() == before


def test_reasons_ram_images_and_hle(tmp_path):
    data = bytes([NOP, 0x6B])
    line = f"ram_routine wram:7E2000 M1X1 {bt.fnv1a64(data):016x} {data.hex()}"
    code = {0x8000: CLC_XCE + bytes([0x22, 0x00, 0x20, 0x7E, 0x20, 0x30, 0x80, STP]), 0x8030: bytes([NOP, RTS])}
    rom, cfg = write_inputs(tmp_path, code, bank00="hle_func 8030 helper\n", files={"ram_images.cfg": line + "\n"})
    rep = fe.run(rom, cfg, str(tmp_path / "out"))
    assert rep["ram_images"] == [{"space": "wram", "base": 0x7E2000, "exec_bank": None, "length": 2, "fnv1a64": f"{bt.fnv1a64(data):016x}", "compiled": True,
                                  "entries": 1}]
    assert rep["ram_overlays"] == 0
    assert rep["reasons"]["instructions"].get("hle_no_time_model", 0) >= 1
    assert rep["block_table"]["ram_images"] == 1
    off = fe.run(rom, cfg, str(tmp_path / "off"), ram_images=False)
    assert off["ram_images"] == []


def test_vector_table_offset_follows_the_analyzers_mapping():
    rom = synth.lorom({})
    assert fe.vector_table_offset(rom) == 0x7FE0
    hi = bytearray(0x10000)
    hi[0xFFD5] = 0x21
    hi[0xFFFC:0xFFFE] = b"\x00\x80"
    assert fe.vector_table_offset(bytes(hi)) == 0xFFE0
    assert fe.strip_copier_header(b"\0" * 512 + rom) == rom


def test_analyzer_is_located_or_built(tmp_path, monkeypatch):
    real = synth.analyzer_path()
    monkeypatch.setenv("SNESRECOMP_NATIVE_ANALYZER", str(tmp_path / "nope"))
    with pytest.raises(FileNotFoundError):                      # a named analyzer is never rebuilt
        fe.locate_analyzer(build=True)
    monkeypatch.setenv("SNESRECOMP_NATIVE_ANALYZER", real)
    assert fe.locate_analyzer(build=False) == real


def test_cli(tmp_path):
    rom, cfg = write_inputs(tmp_path, CODE, vec={"nmi": 0x8040})
    out = tmp_path / "out"
    env = dict(os.environ, PYTHONPATH=os.path.join(synth.ROOT, "recompiler"))
    r = subprocess.run([sys.executable, "-m", "newcore.frontend", "--rom", rom, "--cfg-dir", cfg, "--out-dir", str(out), "--symbol", "g_t"],
                       capture_output=True, text=True, env={k: v for k, v in env.items()})
    assert r.returncode == 0, r.stderr
    assert json.load(open(out / "report.json"))["block_table"]["symbol"] == "g_t"
    assert "QmBlockTable g_t" in (out / "block_table.c").read_text()
    assert "variants" in r.stdout
    bad = subprocess.run([sys.executable, "-m", "newcore.frontend", "--rom", rom + ".missing", "--cfg-dir", cfg, "--out-dir", str(out)],
                         capture_output=True, text=True, env=env)
    assert bad.returncode != 0
