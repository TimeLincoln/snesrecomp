"""Wait and poll loops of the new front end (recompiler/newcore/wait_loops.py; designs/frontend.md §5, spec 7.4): one declarative recognizer
replacing idle_loops / idle_skip / poll_loops. It proves the static shape (a short pure cycle back to its head) and idempotence, and
records the members' shape ids and the reads; no timing (no cycle costs, no DL/cross step flags) and no loop kind (port, beam, chip
status: the runtime's wait tables decide that). Synthetic instruction streams."""
import dataclasses
import shutil

import pytest

from newcore import block_table as bt
from newcore import blocks as fb
from newcore import shape_facts as sf
from newcore import wait_loops as wl

pytestmark = pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc (shape facts)")


@pytest.fixture(scope="module")
def facts(tmp_path_factory):
    return sf.build(out_dir=str(tmp_path_factory.mktemp("facts")))


def loop(items, pc=0x008100, e=0, m=1, x=1, close_to_head=True, lle_at=None):
    """A cycle: items run straight; the last is a branch back to the first. Branches other than the last leave to $8F00."""
    keys, p = [], pc
    for op, operand in items:
        keys.append(fb.IKey(p, e, m, x))
        p += 1 + len(operand)
    out_key = fb.IKey(0x008F00, e, m, x)
    ins = []
    for n, (op, operand) in enumerate(items):
        last = n == len(items) - 1
        fall = None if last and op == 0x80 else (keys[n + 1] if not last else fb.IKey(p, e, m, x))
        targets = ()
        if last and close_to_head:
            targets = (keys[0],)
        elif op in (0x10, 0x30, 0x50, 0x70, 0x90, 0xB0, 0xD0, 0xF0, 0x80):
            targets = (out_key,)
        ins.append(fb.Insn(keys[n], op, bytes(operand), fall=fall, targets=targets, lle=("e_unknown" if n == lle_at else None)))
    return ins


BEQ, BNE, BRA = (0xF0, b"\x00"), (0xD0, b"\x00"), (0x80, b"\x00")


def test_beam_status_wait(facts):
    ins = loop([(0xAD, b"\x12\x42"), (0x29, b"\x80"), BEQ])                     # LDA $4212; AND #$80; BEQ head
    rows = wl.find_wait_loops(ins, facts)
    assert len(rows) == 1
    r = rows[0]
    assert r.head == ins[0].key and r.close == ins[2].key
    assert r.members == tuple((fb.shape_of(i, facts)) for i in ins)
    assert r.reads == (wl.Read(0x008100, "abs", 0x4212, None),)


def test_port_handshake_and_a_leaving_branch(facts):
    ins = loop([(0xAD, b"\x40\x21"), (0xCD, b"\x00\x02"), (0xF0, b"\x00"), BRA])   # LDA $2140; CMP $0200; BEQ out; BRA head
    rows = wl.find_wait_loops(ins, facts)
    assert len(rows) == 1 and [rd.address for rd in rows[0].reads] == [0x2140, 0x0200]


def test_indexed_read_with_an_unchanged_index(facts):
    ins = loop([(0xBD, b"\x00\x30"), BNE])                                        # LDA $3000,X; BNE head
    assert wl.find_wait_loops(ins, facts)[0].reads == (wl.Read(0x008100, "abs,x", 0x3000, "X"),)
    ins = loop([(0xA6, b"\x10"), (0xBD, b"\x00\x30"), BNE])                       # LDX $10 first: the address moves
    assert wl.find_wait_loops(ins, facts) == []


@pytest.mark.parametrize("items", [
    [(0x8D, b"\x00\x20"), BNE],                     # a store
    [(0xEE, b"\x00\x20"), BNE],                     # a counter in memory
    [(0xAD, b"\x00\x20"), (0xE8, b""), BNE],        # INX: counts
    [(0x20, b"\x00\x90"), BNE],                     # a call
    [(0xAD, b"\x00\x20"), (0x69, b"\x01"), BNE],    # ADC
    [(0xEA, b""), BNE],                             # Z is the previous lap's (not set in this one)
    [(0xAA, b""), (0xAD, b"\x10\x00"), BNE],        # TAX reads A, which the lap overwrites later: not idempotent
    [(0xAD, b"\x00\x20"), (0xC2, b"\x20"), BNE],    # a width change
    [(0xAD, b"\x00\x20")] * 8 + [BNE],              # longer than 8
])
def test_refused(facts, items):
    assert wl.find_wait_loops(loop(items), facts) == []


def test_interpreted_or_inner_branches_refuse(facts):
    assert wl.find_wait_loops(loop([(0xAD, b"\x12\x42"), BEQ], lle_at=0), facts) == []
    ins = loop([(0xAD, b"\x12\x42"), (0xF0, b"\x00"), BNE])
    ins[1] = dataclasses.replace(ins[1], targets=(ins[0].key,))                    # BEQ back to the head as well
    # the cycle closed by BNE has a branch that stays inside it: refused; the cycle closed by the BEQ (LDA; BEQ) is a row
    assert [r.close.pc24 for r in wl.find_wait_loops(ins, facts)] == [0x008103]


def test_compare_of_an_unwritten_register_is_fine(facts):
    ins = loop([(0xCD, b"\x00\x02"), BNE])                                        # CMP $0200; BNE: A is not written
    assert len(wl.find_wait_loops(ins, facts)) == 1


def test_rows_hold_no_timing(facts):
    names = [f.name for f in dataclasses.fields(wl.WaitLoop)] + [f.name for f in dataclasses.fields(wl.Read)]
    for word in ("cycle", "cost", "clock", "step", "speed", "kind"):
        assert not any(word in n for n in names), (word, names)
    r = wl.find_wait_loops(loop([(0xA5, b"\x10"), BNE]), facts)[0]
    assert r.members[0] == (bt.s65_key(0xA5, 1), bt.X_DL)                          # DL stays a runtime extra of the shape, not a step flag
