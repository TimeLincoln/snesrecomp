"""The new pipeline's build script (tools/newcore_build.py): ROM -> analyzer (--decode-graph) -> front end -> emitter -> C module -> gcc -shared, generic
(a ROM path and an out dir, no game knowledge). Synthetic ROMs only (tests/newcore/synth.py); the real analyzer runs. The run of a built module on the
board is tests/core/run_compiled_test.c's."""
import json
import os
import shutil
import subprocess
import sys

import pytest

import synth

pytestmark = [pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary"),
              pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")]

SCRIPT = os.path.join(synth.ROOT, "tools", "newcore_build.py")
STP, NOP, RTS, RTI = 0xDB, 0xEA, 0x60, 0x40
# native mode, JSR to a routine with a wait loop on $4212, NMI handler; a live_operand LDA # in the routine
CODE = {0x8000: bytes([0x18, 0xFB, 0xC2, 0x30, 0x20, 0x20, 0x80, 0x80, 0xFB]),
        0x8020: bytes([0xE2, 0x30, 0xA9, 0x05, 0xAD, 0x12, 0x42, 0x10, 0xFB, 0x85, 0x12, RTS]),
        0x8040: bytes([NOP, RTI])}


def build(tmp, *args, cfg=None):
    os.makedirs(str(tmp), exist_ok=True)
    rom = os.path.join(str(tmp), "rom.sfc")
    with open(rom, "wb") as fh:
        fh.write(synth.lorom(CODE, nmi=0x8040))
    out = os.path.join(str(tmp), "out")
    cmd = [sys.executable, "-I", SCRIPT, "--rom", rom, "--out-dir", out, *args]
    if cfg is not None:
        d = os.path.join(str(tmp), "cfg")
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "bank00.cfg"), "w") as fh:
            fh.write("bank = 00\n" + cfg)
        cmd += ["--cfg-dir", d]
    r = subprocess.run(cmd, capture_output=True, text=True)
    return r, out, rom


def test_builds_module_and_shared_object_without_cfg(tmp_path):
    r, out, rom = build(tmp_path)
    assert r.returncode == 0, r.stderr + r.stdout
    c = open(os.path.join(out, "ce_module.c")).read()
    assert '#include "core_compiled_ops.h"' in c and "const CeModule ce_module = {" in c
    so = os.path.join(out, "ce_module.so")
    assert os.path.isfile(so)
    syms = subprocess.run(["nm", "-D", "--defined-only", so], capture_output=True, text=True, check=True).stdout.split()
    assert "ce_module" in syms
    rep = json.load(open(os.path.join(out, "build.json")))
    assert rep["format_version"] == 1
    fe = rep["frontend"]
    assert fe["variants"]["compiled"] >= 3 and fe["reasons"]["instructions"] == {}
    m = rep["module"]
    assert m["name"] == "ce_module" and m["labels"] >= 10 and m["entries"] >= m["labels"] // 2 and m["blocks"] >= 3
    assert m["c_file"] == "ce_module.c" and m["so_file"] == "ce_module.so"
    assert rep["cfg_dir"] is None and rep["live_pcs"] == 0
    assert "ce_module" in r.stdout and "labels" in r.stdout
    # nothing of the ROM is copied into the out dir (the analyzer reads it where it is)
    rom_bytes = open(rom, "rb").read()
    for root, _, files in os.walk(out):
        for f in files:
            assert open(os.path.join(root, f), "rb").read() != rom_bytes


def test_cfg_live_operand_name_and_no_so(tmp_path):
    r, out, _ = build(tmp_path, "--name", "ce_x", "--no-so", cfg="live_operand 8022\n")
    assert r.returncode == 0, r.stderr + r.stdout
    c = open(os.path.join(out, "ce_x.c")).read()
    assert "const CeModule ce_x = {" in c
    assert not os.path.exists(os.path.join(out, "ce_x.so"))
    rep = json.load(open(os.path.join(out, "build.json")))
    assert rep["live_pcs"] == 2 and rep["module"]["so_file"] is None    # the site and its mirror


def test_deterministic(tmp_path):
    a = build(tmp_path / "a", "--no-so")
    b = build(tmp_path / "b", "--no-so")
    assert a[0].returncode == 0 and b[0].returncode == 0
    assert open(os.path.join(a[1], "ce_module.c")).read() == open(os.path.join(b[1], "ce_module.c")).read()


def test_refuses_missing_rom(tmp_path):
    r = subprocess.run([sys.executable, "-I", SCRIPT, "--rom", str(tmp_path / "none.sfc"), "--out-dir", str(tmp_path / "o")], capture_output=True, text=True)
    assert r.returncode != 0 and "newcore_build:" in r.stderr


def test_analyzer_args_pass_through(tmp_path):
    """--analyzer-arg=ARG reaches the analyzer: --all-cfg-roots makes a cfg func (code no vector reaches) a root, compiled."""
    cfg = "func Orphan 8060\n"
    global CODE
    saved = CODE
    CODE = {**saved, 0x8060: bytes([0xE2, 0x30, 0xA9, 0x01, 0x85, 0x30, RTS])}
    try:
        plain = build(tmp_path / "a", "--no-so", cfg=cfg)
        roots = build(tmp_path / "b", "--no-so", "--analyzer-arg=--all-cfg-roots", cfg=cfg)
    finally:
        CODE = saved
    assert plain[0].returncode == 0 and roots[0].returncode == 0, roots[0].stderr
    a = json.load(open(os.path.join(plain[1], "build.json")))
    b = json.load(open(os.path.join(roots[1], "build.json")))
    assert b["analyzer_args"] == ["--all-cfg-roots"] and a["analyzer_args"] == []
    assert b["frontend"]["manifest"]["roots"] == a["frontend"]["manifest"]["roots"] + 1
    assert "008060" not in open(os.path.join(plain[1], "ce_module.c")).read()
    assert "008060" in open(os.path.join(roots[1], "ce_module.c")).read()


def test_shards_part_labels_and_build_measures(tmp_path):
    """--part-labels / --shards: the module as several C functions in several translation units, compiled in parallel (--jobs) and linked into one
    shared object; build.json lists the files, the parts and cross-function transfers, the compile's wall time and its largest child's peak RSS."""
    r, out, _ = build(tmp_path, "--part-labels", "2", "--shards", "3", "--jobs", "2")
    assert r.returncode == 0, r.stderr + r.stdout
    rep = json.load(open(os.path.join(out, "build.json")))
    m = rep["module"]
    assert m["c_files"] == ["ce_module.c", "ce_module_part0.c", "ce_module_part1.c", "ce_module_part2.c"]
    assert all(os.path.isfile(os.path.join(out, f)) for f in m["c_files"])
    assert m["parts"] >= 3 and m["cross"] > 0 and m["part_labels"] == 2
    assert m["compile_seconds"] >= 0 and m["max_child_rss_kb"] > 0
    syms = subprocess.run(["nm", "-D", "--defined-only", os.path.join(out, "ce_module.so")], capture_output=True, text=True, check=True).stdout.split()
    assert "ce_module" in syms



def module_c(out: str) -> str:
    rep = json.load(open(os.path.join(out, "build.json")))
    return "".join(open(os.path.join(out, f)).read() for f in rep["module"]["c_files"])


def test_force_lle_ignored_on_vector_entries(tmp_path):
    """A cfg force_lle on a CPU vector target (reset; the NMI as its execution mirror) is ignored: the target is analyzed and compiled as a root,
    and each one is printed and listed in build.json."""
    r, out, _ = build(tmp_path, "--no-so", cfg="force_lle 008000\nforce_lle 808040\n")
    assert r.returncode == 0, r.stderr + r.stdout
    rep = json.load(open(os.path.join(out, "build.json")))
    assert rep["vector_entries"] == {"force_lle_ignored": 2, "pc24": [0x8000, 0x8040]}
    assert rep["frontend"]["vector_entries"] == rep["vector_entries"]
    assert "force_lle ignored on vector entry $008000" in r.stdout and "force_lle ignored on vector entry $008040" in r.stdout
    c = module_c(out)
    assert "008000" in c and "008020" in c and "008040" in c
    assert rep["frontend"]["reasons"]["instructions"] == {} and rep["frontend"]["variants"]["interpreted"] == 0


def test_force_lle_elsewhere_ignored(tmp_path):
    """Every cfg force_lle is ignored by the new pipeline (user decision 2026-12-09, designs/core-capture.md G8): the JSR target $8020 is
    compiled; each one is printed and listed in build.json "force_lle" (vector targets stay under "vector_entries")."""
    r, out, _ = build(tmp_path, "--no-so", cfg="force_lle 008020\nforce_lle 008000\n")
    assert r.returncode == 0, r.stderr + r.stdout
    rep = json.load(open(os.path.join(out, "build.json")))
    assert rep["vector_entries"] == {"force_lle_ignored": 1, "pc24": [0x8000]}
    assert rep["force_lle"] == {"ignored": 1, "pc24": [0x8020]} and rep["frontend"]["force_lle"] == rep["force_lle"]
    assert "force_lle ignored at $008020" in r.stdout
    assert rep["frontend"]["reasons"]["instructions"].get("lle_only", 0) == 0 and "008020" in module_c(out)


def test_roots_with_e(tmp_path):
    """--roots FILE (PC24:M:X:E per line, the capture's roots.txt, G6): each root is analyzed (the analyzer gets PC24:M:X) and compiled
    with its E; a root given with both E values gets both."""
    code = dict(CODE)
    code[0x8060] = bytes([0xE8, 0xE8, 0x6B])                      # INX INX RTL: reached by nothing static
    roots = os.path.join(str(tmp_path), "roots.txt")
    os.makedirs(str(tmp_path), exist_ok=True)
    with open(roots, "w") as fh:
        fh.write("008060:1:1:1\n008060:1:1:0\n# comment\n\n")
    rom = os.path.join(str(tmp_path), "rom.sfc")
    with open(rom, "wb") as fh:
        fh.write(synth.lorom(code, nmi=0x8040))
    out = os.path.join(str(tmp_path), "out")
    r = subprocess.run([sys.executable, "-I", SCRIPT, "--rom", rom, "--out-dir", out, "--no-so", "--roots", roots], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr + r.stdout
    c = module_c(out)
    lines = [ln for ln in c.splitlines() if "/* 008060 " in ln]
    assert any("E1 M1 X1" in ln for ln in lines) and any("E0 M1 X1" in ln for ln in lines)
    rep = json.load(open(os.path.join(out, "build.json")))
    assert rep["roots"] == {"file": roots, "roots": 2}
    bad = os.path.join(str(tmp_path), "bad.txt")
    with open(bad, "w") as fh:
        fh.write("008060:1:1\n")
    r = subprocess.run([sys.executable, "-I", SCRIPT, "--rom", rom, "--out-dir", out, "--no-so", "--roots", bad], capture_output=True, text=True)
    assert r.returncode != 0 and "PC24:M:X:E" in r.stderr


def test_ram_image_at_a_mirror_bank(tmp_path):
    """A RAM image with exec=00 compiles at bank $00: its labels and its tracked range are at the execution address."""
    data = bytes([0xE8, 0x6B])
    h = 0xCBF29CE484222325
    for x in data:
        h = ((h ^ x) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    d = os.path.join(str(tmp_path), "cfg")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "ram_images.cfg"), "w") as fh:
        fh.write(f"ram_routine wram:7E0100 M1X1 {h:016x} {data.hex()} entries=000100:M1X1 exec=00\n")
    r, out, _ = build(tmp_path, "--no-so", cfg="")
    assert r.returncode == 0, r.stderr + r.stdout
    c = module_c(out)
    assert "/* 000100 E8" in c and "{ 0x000100u, 2u," in c and "7E0100" not in c
    rep = json.load(open(os.path.join(out, "build.json")))
    assert [(i["base"], i["exec_bank"]) for i in rep["frontend"]["ram_images"]] == [(0x7E0100, 0)]
