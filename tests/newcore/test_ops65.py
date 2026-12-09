"""The front end's 65816 opcode table (recompiler/newcore/ops65.py) against the analyzer's (recompiler-rs/src/insn.rs, read as text): the
same mnemonic and length for every opcode at every (M, X), and E forcing 8-bit immediates. The analyzer is the oracle (frontend.md §8)."""
import os
import re

from newcore import ops65

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def _analyzer_table():
    src = open(os.path.join(ROOT, "recompiler-rs", "src", "insn.rs")).read()
    body = src[src.index("fn build_opcode_table"):]
    fixed = {int(o, 16): (mn, int(n)) for o, mn, n in re.findall(r'\(0x([0-9A-F]{2}), "(\w+)", \w+, (\d)\)', body)}
    mdep = {int(o, 16): mn for o, mn in re.findall(r'\(0x([0-9A-F]{2}), "(\w+)"\)', body[body.index("let m_dep"):body.index("let x_dep")])}
    xdep = {int(o, 16): mn for o, mn in re.findall(r'\(0x([0-9A-F]{2}), "(\w+)"\)', body[body.index("let x_dep"):body.index("let x_dep") + 200])}
    return fixed, mdep, xdep


def test_same_mnemonic_and_length_as_the_analyzer():
    fixed, mdep, xdep = _analyzer_table()
    assert len(fixed) + len(mdep) + len(xdep) == 256
    for op in range(256):
        for m in (0, 1):
            for x in (0, 1):
                if op in fixed:
                    want = fixed[op]
                elif op in mdep:
                    want = (mdep[op], 2 if m else 3)
                else:
                    want = (xdep[op], 2 if x else 3)
                assert (ops65.mnem(op), ops65.length(op, m, x)) == want, (hex(op), m, x)


def test_emulation_forces_8bit_immediates():
    assert ops65.length(0xA9, 0, 0, e=1) == 2 and ops65.length(0xA2, 0, 0, e=1) == 2
    assert ops65.length(0xA9, 0, 0) == 3


def test_classes():
    assert ops65.store_width_flag(0x8D) == "m" and ops65.store_width_flag(0x8E) == "x" and ops65.store_width_flag(0xEE) == "m"
    assert ops65.store_width_flag(0x1A) is None and ops65.store_width_flag(0xAD) is None   # INC A, LDA abs
    assert not ops65.writes_carry(0xA9) and ops65.writes_carry(0x18) and ops65.writes_carry(0xC9)
    assert 0xD0 in ops65.TRANSFERS and 0x22 in ops65.TRANSFERS and 0xCB not in ops65.TRANSFERS
