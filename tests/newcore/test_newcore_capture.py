"""The runtime capture's contents and the capture-to-compile loop (tools/newcore_capture.py; designs/core-capture.md §1, §2) on the synthetic
capture ROM (capture_roms.py): code copied to RAM by DMA, MVN and a store loop, generated and self-modifying code, dispatch the analysis
cannot follow, entry misses (another M/X, E=1, the mirror bank). The loop converges, and the final module equals the interpreter under
every model. Needs the analyzer and gcc (the run CLI is linked from this tree)."""
import json
import os
import shutil
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import capture_roms  # noqa: E402
import synth  # noqa: E402

TOOL = os.path.join(synth.ROOT, "tools", "newcore_capture.py")
pytestmark = [pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary"),
              pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")]


@pytest.fixture(scope="module")
def looped(tmp_path_factory):
    base = tmp_path_factory.mktemp("capture")
    rom, _ = capture_roms.capture_rom()
    (base / "rom.sfc").write_bytes(rom)
    (base / "cfg").mkdir()
    (base / "cfg" / "bank00.cfg").write_text("bank = 00\n")
    tree = sorted(os.listdir(os.path.join(synth.ROOT, "tools"))) + sorted(os.listdir(HERE))
    r = loop(base, max_iter=4)
    assert sorted(os.listdir(os.path.join(synth.ROOT, "tools"))) + sorted(os.listdir(HERE)) == tree   # nothing written into the tree
    assert sorted(os.listdir(base)) == ["cfg", "rom.sfc", "work"]                                      # nor beside the work dir
    return base, r


def loop(base, max_iter, model="bsnes"):
    env = dict(os.environ, SNESRECOMP_NATIVE_ANALYZER=synth.analyzer_path())
    return subprocess.run([sys.executable, "-I", TOOL, "--rom", str(base / "rom.sfc"), "--work", str(base / "work"), "--cfg-dir", str(base / "cfg"),
                           "--frames", "12", "--max-iter", str(max_iter), "--model", model, "--analyzer-arg=--all-cfg-roots", "--analyzer-arg=--unproven-calls",
                           "--final-models", "bsnes,fpga,mesence", "--jobs", "4", "--runner-lib", str(base / "work" / "runner-lib")],
                          capture_output=True, text=True, env=env, timeout=1800)


def test_converges_equal(looped):
    base, r = looped
    assert r.returncode == 0, r.stdout + r.stderr
    rounds = json.load(open(base / "work" / "capture" / "rounds.json"))
    assert len(rounds) == 2                                     # round 1 finds everything; round 2 adds nothing
    assert all(x["equal"] for x in rounds)
    assert rounds[0]["new_images"] == 4 and rounds[0]["new_roots"] > 0
    assert rounds[1]["new_images"] == rounds[1]["new_roots"] == rounds[1]["grown_images"] == 0
    assert rounds[1]["share"] > rounds[0]["share"]
    assert rounds[1]["classes"]["ram"] < rounds[0]["classes"]["ram"]   # the imaged copies run compiled
    assert json.load(open(base / "work" / "capture" / "final.json"))["models"] == {"bsnes": True, "fpga": True, "mesence": True}
    assert "converged after 2 rounds" in r.stdout


def ranges(base, rnd):
    cap = json.load(open(base / "work" / f"round{rnd}" / "capture.json"))
    return cap, {x["exec_pc24"]: x for x in cap["ram_code"]}


def test_ram_code(looped):
    base, _ = looped
    cap, by = ranges(base, 1)
    assert cap["format"] == 2 and cap["overflow"] == {"ram": 0, "roots": 0, "steps": 0}
    assert sum(cap["classes"].values()) == cap["interp_steps"]
    rom = (base / "rom.sfc").read_bytes()
    a, b, c, d, e, f = (by[p] for p in (0x7E4000, 0x7E4100, 0x7E4200, 0x7E4300, 0x7E4400, 0x7E4500))
    assert a["writer"]["kind"] == "dma_port" and a["writer"]["src"] == 0xC000 and bytes.fromhex(a["bytes"]) == rom[0x4000:0x4008]
    assert b["writer"]["kind"] == "mvn" and b["writer"]["src"] == 0x00C010 + 0 and bytes.fromhex(b["bytes"]) == rom[0x4010:0x4015]
    assert c["writer"]["kind"] == "cpu" and bytes.fromhex(c["bytes"]) == rom[0x4020:0x4025]
    assert d["writer"]["kind"] == "cpu" and d["bytes"] == "a95a85436b"
    for x in (a, b, c, d):
        assert not x["modified"] and x["entries"] and all((en["e"], en["m"], en["x"]) == (0, 1, 1) for en in x["entries"])
    assert e["modified"] and f["modified"]                     # the self-modifying code and the trampoline: changed between runs
    assert len(e["insns"][0]["versions"]) >= 2
    images = (base / "work" / "capture" / "ram_images.cfg").read_text().splitlines()
    imaged = sorted(ln.split()[1] for ln in images if ln.startswith("ram_routine"))
    assert imaged == ["wram:7E4000", "wram:7E4100", "wram:7E4200", "wram:7E4300"]
    report = (base / "work" / "capture" / "report.txt").read_text()
    assert "$7E4400+10: changed while it ran" in report and "$7E4500+4: changed while it ran" in report


# a computed-pointer dispatch in a compiled node leaves its target as a NO_ENTRY hand-back; in an interpreted one the capture sees the dynamic transfer itself
DYNAMIC = ("dynamic", "no entry")


def test_roots(looped):
    base, _ = looped
    cap, _ = ranges(base, 1)
    roots = {(x["pc24"], x["e"], x["m"], x["x"]): x["how"] for x in cap["roots"]}
    for pc in (0xC100, 0xC110, 0xC120, 0xC130):                 # JSR (abs,X), JML [abs], RTS dispatch through computed pointers
        assert roots.get((pc, 0, 1, 1)) in DYNAMIC
    assert roots.get((0xC140, 0, 1, 1)) == roots.get((0xC150, 0, 1, 1)) == "from ram"   # the trampoline's two targets
    assert roots.get((0xC200, 0, 0, 1)) in DYNAMIC            # another M
    assert roots.get((0xC220, 1, 1, 1)) in DYNAMIC            # E=1
    assert roots.get((0x80C210, 0, 1, 1)) in DYNAMIC          # the mirror bank
    assert all(x["pc24"] & 0xFFFF >= 0x8000 for x in cap["roots"])
    lines = (base / "work" / "capture" / "roots.txt").read_text().split()
    assert "80C210:1:1:0" in lines and "00C200:0:1:0" in lines and "00C220:1:1:1" in lines   # the E=1 root too: a named model runs its own behavior
    # round 2: every entry the capture found has its root, the E=1 one included: no entry misses it
    cap2, _ = ranges(base, 2)
    miss = {(s["pc24"], s["e"], s["m"], s["x"]) for s in cap2["steps"] if s["class"] == "entry_miss"}
    assert (0xC220, 1, 1, 1) not in miss


def test_rerun_continues(looped):
    base, _ = looped
    r = loop(base, max_iter=2)
    assert r.returncode == 0, r.stdout + r.stderr
    rounds = json.load(open(base / "work" / "capture" / "rounds.json"))
    assert len(rounds) == 3 and rounds[2]["new_roots"] == rounds[2]["new_images"] == 0


def test_capture_and_rounds_record_the_pair(looped):
    # spec 6.14 (fix/module-pair-bind): the capture records the run's (behavior, timing) pair and its table hashes, and whether the module was bound
    # under it; every round row carries the pair of its capture
    base, _ = looped
    cap, _ = ranges(base, 1)
    pair = cap["pair"]
    assert pair["behavior"] == "bsnes" and pair["timing"] == "bsnes" and cap["module_bound"] is True
    assert len(pair["insn_hash"]) == 16 and len(pair["tables_hash"]) == 16 and int(pair["insn_hash"], 16) and int(pair["tables_hash"], 16)
    rounds = json.load(open(base / "work" / "capture" / "rounds.json"))
    assert all(r["pair"] == pair for r in rounds)


def test_rounds_of_another_pair_are_refused(looped):
    # the loop never mixes rounds of different pairs: rerun on the same work dir under fpga, its first round's capture is refused and nothing merged
    base, _ = looped
    before = (base / "work" / "capture" / "rounds.json").read_text(), (base / "work" / "capture" / "roots.txt").read_text()
    r = loop(base, max_iter=1, model="fpga")
    assert r.returncode == 1, r.stdout + r.stderr
    assert "not mixed" in r.stdout and "(fpga, fpga)" in r.stdout and "(bsnes, bsnes)" in r.stdout
    assert ((base / "work" / "capture" / "rounds.json").read_text(), (base / "work" / "capture" / "roots.txt").read_text()) == before


def test_pair_check_unit():
    sys.path.insert(0, os.path.join(synth.ROOT, "tools"))
    import newcore_capture as nc
    a = {"behavior": "bsnes", "timing": "bsnes", "insn_hash": "1" * 16, "tables_hash": "2" * 16}
    b = dict(a, timing="fpga")
    assert nc.pair_conflict([{"round": 1, "pair": a}], a) is None
    assert "(bsnes, fpga)" in nc.pair_conflict([{"round": 1, "pair": a}], b)
    assert "tables" in nc.pair_conflict([{"round": 1, "pair": a}], dict(a, tables_hash="3" * 16))
    assert "no pair" in nc.pair_conflict([{"round": 1}], a)      # a row from before the pair was recorded
    assert nc.pair_conflict([], b) is None
