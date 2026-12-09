"""The 65816 shape table (runner/src/snes/shape65.c, generated from interp816) against the hand-written Python model and against
today's generated merged blocks (CpuAotBlkInsn). Nothing here changes either side: the agreements are asserted, every known
disagreement is listed explicitly so a new one fails the test."""
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_region_pacing import _emit  # noqa: E402
from v2 import bus_pattern  # noqa: E402
import snes65816 as d  # noqa: E402
import snes_cycles  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
S = REPO / "runner" / "src" / "snes"

pytestmark = pytest.mark.skipif(shutil.which("cc") is None and shutil.which("gcc") is None, reason="no C compiler")


@pytest.fixture(scope="module")
def table(tmp_path_factory):
    exe = tmp_path_factory.mktemp("shape65") / "dump"
    cc = shutil.which("gcc") or shutil.which("cc")
    src = [REPO / "tools/shapes/shape65_dump.c", S / "shape65.c", S / "shape_model.c", S / "shape_models_builtin.c",
           S / "aot_cycle_shapes.c", S / "interp816.c"]
    subprocess.run([cc, "-std=c11", "-O1", "-I", str(S), "-I", str(S / "queue"), *map(str, src), "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.splitlines()
    t = {"S": {}, "I": {}, "H": {}}
    for ln in out:
        f = ln.split()
        if f[0] == "S":
            t["S"][tuple(map(int, f[1:4]))] = int(f[4])
        elif f[0] == "I":
            t["I"][(int(f[1]), int(f[2]))] = (int(f[3]), int(f[4]))
        else:
            t["H"][f[1]] = f[2]
    return t


def _mode(e, m, x):
    return 0 if e else 1 + (0 if m else 2) + (0 if x else 1)


# the conditional-branch opcodes and BRA: bsnes (and so interp816 since fix/interp-bsnes, and the table) adds an internal cycle for a taken
# branch that crosses a page in emulation mode (the table's CROSS key bit); snes_cycles.py takes it as branch_page_cross.
BRANCH_PAGE_CROSS_E = {0x10, 0x30, 0x50, 0x70, 0x80, 0x90, 0xB0, 0xD0, 0xF0}


def test_python_model_agrees_with_the_table_except_the_listed(table):
    bad, listed = [], []
    for (op, mode, x), n in table["S"].items():
        if op in (0x44, 0x54):
            continue   # block moves: the model's cost is per byte moved, the table's one iteration
        e, m, xx = int(mode == 0), int(mode <= 2), int(mode in (0, 1, 3))
        branch = op in BRANCH_PAGE_CROSS_E
        h = snes_cycles.instr_cpu_cycles(op, m=m, x=xx, e=e, dp_low_nonzero=bool(x & 1), index_page_cross=bool(x & 2) and not branch,
                                         branch_taken=bool(x & 4), branch_page_cross=bool(x & 2) and branch)
        if h != n:
            bad.append((op, mode, x, h, n))
        if e and branch and (x & 2):
            listed.append(op)   # the table has the CROSS key bit on exactly these opcodes in emulation mode
    assert not bad, bad[:10]
    assert set(listed) == BRANCH_PAGE_CROSS_E


def test_python_region_speed_equals_the_bus_rule():
    # the rule the table's bsnes/fpga models carry (shape_models_builtin.c), as the independent oracle in shape65_test.c checks it in C
    for a in range(0, 0x1000000, 0x101):
        for ms in (0, 1):
            bank, adr = a >> 16, a & 0xFFFF
            if a & 0x408000:
                want = 6 if (a & 0x800000 and ms) else 8
            elif (a + 0x6000) & 0x4000:
                want = 8
            elif (a - 0x4000) & 0x7E00:
                want = 6
            else:
                want = 12
            assert snes_cycles.region_speed(a, ms) == want, (hex(a), ms)


# ---- generated merged blocks vs the table ----
_SKIP = {"RTS", "RTL", "RTI", "BRK", "COP", "WAI", "STP", "XCE", "WDM", "PLP", "CLI", "SEI", "REP", "SEP"}


def _members():
    """(op, m, x, bytes) for every no-access member shape the generator can merge."""
    out = []
    for op, (mnem, mode, _spec) in d.opcode_table().items():
        if mode not in (d.IMP, d.ACC, d.IMM) or mnem in _SKIP or op == 0xEA:
            continue
        for m, x in ((1, 1), (1, 0), (0, 1), (0, 0)):
            insn = d.decode_insn(bytes([op, 0x00, 0x00, 0x60]), 0, 0x8000, 0, m, x)
            if insn:
                out.append((op, m, x, bytes([op]) + b"\x00" * (insn.length - 1)))
    return out


def _blocks(monkeypatch, op, m, x, body):
    monkeypatch.setattr(bus_pattern, "board_has_consumer", lambda rom, mapping: True)
    monkeypatch.setattr(bus_pattern, "PUBLISH_GRANULARITY", "block")
    return _emit((body + b"\xEA\xEA\x60").hex(), m=m, x=x)


def test_generated_blocks_compose_to_the_emitted_offsets(monkeypatch, table):
    """Each run is (insn, NOP, NOP): the shape table's cycles for its members, summed, equal the head's `cpu->cycles +=` charge, and
    the member list carries the same (op, m, x, len). Differences are collected and asserted equal to the known list."""
    nop = {mode: table["S"][(0xEA, mode, 0)] for mode in range(5)}
    seen = 0
    for op, m, x, body in _members():
        src = _blocks(monkeypatch, op, m, x, body)
        if "cpu_aot_blk_enter(cpu, _bk," not in src:
            continue
        lab = re.search(r"(L_8000_\w+):\n", src).group(1)
        if lab + "_i:" not in src:
            continue
        head = src[src.index(lab + ":"):src.index(lab + "_i:")]
        if "_bk[]" not in head:
            continue
        ents = re.search(r"_bk\[\] = \{ (.*?) \};", head).group(1)
        mem = [tuple(int(v.strip().rstrip("u"), 0) for v in e.split(","))
               for e in re.findall(r"\{([^{}]*)\}", ents)]
        assert [(e[1]) for e in mem[:3]] == [op, 0xEA, 0xEA]
        charge = int(re.search(r"cpu->cycles \+= (\d+);", head).group(1))
        mode = _mode(False, m, x)
        want = sum(table["S"][(e[1], mode, 0)] for e in mem)
        assert charge == want, (hex(op), m, x, charge, want)
        # the cumulative first-cycle offsets the runtime derives (cpu_aot_blk_enter: ci[]) from the table
        offs = [0]
        for e in mem:
            offs.append(offs[-1] + table["S"][(e[1], mode, 0)])
        assert offs[-1] == charge
        # the block's mx carries M and X but not E (inventory 12c)
        assert all((e[2] & 3) == (m << 1 | x) for e in mem)
        seen += 1
    assert seen > 60


def test_e_is_missing_from_the_member_key(table):
    """CpuAotBlkInsn.mx has no E bit. The emulation-mode shape (extras 0) differs from the native M1X1 one only for BRK, COP and RTI,
    none of which is a block member today, so the missing bit is harmless for the generated blocks: the list below is the whole
    exposure (a member added later that differs must carry E in its shape id)."""
    diff = sorted(op for op in range(256) if table["S"][(op, 0, 0)] != table["S"][(op, 1, 0)])
    assert diff == [0x00, 0x02, 0x40]
    assert not {op for op, _m, _x, _ in _members()} & set(diff)


def test_interrupt_entry_is_an_entry_of_its_own(table):
    for mode in range(5):
        n, used = table["I"][(1, mode)]
        # bsnes interrupt(): read(PC), idle, the pushes (3 in emulation mode: PB only when native; 4 native), 2 vector reads = 7 / 8 cycles,
        # all of them on the bus; interp816 reports the same count
        want = 7 if mode == 0 else 8
        assert n == want and used == want
        # the wait entries (WAI_IDLE, STP_IDLE) are one internal cycle, published one per step while the CPU waits or is stopped
        assert table["I"][(3, mode)] == (1, 1) and table["I"][(4, mode)] == (1, 1)
    assert set(table["H"]) >= {"bsnes", "fpga"} and table["H"]["bsnes"] != table["H"]["fpga"]
