"""Pure poll loops on an APU port: which loops the emitter lets wait on announced port writes."""
import pytest

import snes65816 as d

from _helpers import REPO  # noqa: F401  (puts recompiler/ on sys.path)
from v2 import poll_loops as P

AT = 0x8100


def _insns(code: str, m: int = 1, x: int = 1):
    blob = bytes.fromhex(code.replace(" ", ""))
    rom = bytearray([0xEA] * 0x10000)
    off = d.rom_offset(0, AT)
    rom[off:off + len(blob)] = blob
    close = AT + len(blob) - 2
    return P.decode_loop(bytes(rom), 0, AT, close, m, x), bytes(rom), close


def _rec(code, m=1, x=1):
    insns, _, _ = _insns(code, m, x)
    return None if insns is None else P.recognize(insns, m, x)


def test_cmp_port_bne_8_and_16_bit():
    r = _rec("CD4021 D0FB", m=1)                       # CMP $2140 / BNE
    assert r and r.ports == (0,) and r.port_reads == 1 and r.head == AT
    r = _rec("CD4021 D0FB", m=0)                       # 16-bit: ports 0 and 1
    assert r and r.ports == (0, 1) and r.port_reads == 2
    r = _rec("CD4321 D0FB", m=0)                       # $2143 + 1 wraps onto port 0
    assert r and r.ports == (0, 3)


def test_lda_port_cmp_dp_bne():
    assert _rec("AD4021 C510 D0F9")                    # LDA $2140 / CMP $10 / BNE


@pytest.mark.parametrize("code", [
    "AD4021 30FB",      # LDA $2140 / BMI (loops while negative)
    "AD4021 10FB",                                              # BPL
    "AD4021 F0FB",                                              # BEQ
    "2C4021 30FB",                                              # BIT $2140 / BMI
    "2C4021 70FB",                                              # BIT / BVS
    "AF40 2100 D0F9" if False else "AF402100 D0FA",             # LDA $002140 (long) / BNE
    "AE4021 E010 D0F9",                                         # LDX $2140 / CPX #$10 (8-bit X) / BNE
    "AD4021 2910 D0F9",                                         # LDA port / AND #$10 / BNE
])
def test_accepted_shapes(code):
    assert _rec(code), code


def test_exit_branch_inside_the_loop():
    assert _rec("AD4021 F001 C510 D0F7") is None   # forward branch into the loop's own body is not an exit
    r = _rec("AD4021 F010 C510 D0F7")              # BEQ out, then compare and branch back
    assert r and r.head == AT


@pytest.mark.parametrize("code,why", [
    ("CD4021 8510 D0F9", "store in the body"),
    ("CD4021 8D4021 D0F6", "store to the port"),
    ("CD4021 E610 D0F9", "read-modify-write"),
    ("CD4021 E8 D0FA", "counter"),
    ("CD4021 AA D0FA", "register transfer"),
    ("CD4021 20009D D0F5", "call"),
    ("CD4021 48 D0FA", "push"),
    ("CD4021 E220 D0F8", "mode change"),
    ("AD4021 D0FB D0FD", "second branch is not a branch back to the head"),
    ("BD4021 D0FB", "indexed port read"),
    ("C510 D0FC", "no port read"),
    ("AD0042 D0FB", "not an APU port"),
    ("AD1242 D0FB", "$4212 is not an APU port"),
    ("D0FE", "branch only"),
    ("1A D0FD", "no read at all"),
    ("CD4021 F0FB 8000", "no flag set before a later branch"),
])
def test_rejected(code, why):
    assert _rec(code) is None, why


def test_unknown_branch_target():
    # The closing branch goes somewhere other than the head.
    insns, _, _ = _insns("CD4021 D0FC")                # back into the operand: head decode differs
    assert insns is None or P.recognize(insns, 1, 1) is None
    insns, _, _ = _insns("CD4021 D000")                # forward by 0: falls to the next insn
    assert insns is None or P.recognize(insns, 1, 1) is None


def test_register_rewritten_after_its_read_is_rejected():
    # CMP reads A, then LDA rewrites it: iteration j+1 compares a different A than iteration j: not idempotent.
    assert _rec("CD4021 A910 D0F8") is None             # LDA #$10 after CMP (and no port after)
    assert _rec("C510 AD4021 D0F9") is None             # CMP reads A before the LDA of the same iteration rewrites it
    # AND on A before any load: A changes every iteration (EOR even alternates).
    assert _rec("4D4021 D0FB") is None                  # EOR $2140 / BNE
    assert _rec("2D4021 D0FB") is None                  # AND $2140 / BNE
    assert _rec("AD4021 4D4021 D0F8")                   # LDA then EOR: determined by the port alone


def test_branch_testing_a_carried_flag():
    # BCC first: C comes from the previous iteration's CMP.
    assert _rec("9004 CD4021 D0F9") is None


def test_hook_line_text():
    insns, rom, close = _insns("CD4021 D0FB")
    assert P.hook_line(rom, 0, AT, close, 1, 1) == "interp_bridge_port_wait(cpu, 0x008100u);"
    insns, rom, close = _insns("CD4021 8510 D0F9")
    assert P.hook_line(rom, 0, AT, close, 1, 1) is None
