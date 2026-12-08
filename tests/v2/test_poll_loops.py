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


# ---- beam-status loops ($4210 RDNMI, $4211 TIMEUP, $4212 HVBJOY; designs/beam-wait.md) ----

def _beam(code, m=1, x=1):
    r = _rec(code, m, x)
    return r if r is not None and r.kind == 'beam' else None


@pytest.mark.parametrize("code,regs", [
    ("AD1242 10FB", (0x4212,)),                  # LDA $4212 / BPL: vblank wait
    ("AD1242 30FB", (0x4212,)),                  # LDA $4212 / BMI: wait for the end of vblank
    ("AD1242 2940 F0F9", (0x4212,)),             # LDA $4212 / AND #$40 / BEQ: hblank wait
    ("AD1242 2901 D0F9", (0x4212,)),             # joypad busy wait
    ("2C1242 70FB", (0x4212,)),                  # BIT $4212 / BVS
    ("AF124200 10FA", (0x4212,)),                # long read
    ("AD1042 10FB", (0x4210,)),                  # LDA $4210 / BPL: wait for the NMI flag
    ("2C1042 10FB", (0x4210,)),                  # BIT $4210 / BPL
    ("AD1042 2980 F0F9", (0x4210,)),             # LDA $4210 / AND #$80 / BEQ
    ("AD1142 10FB", (0x4211,)),                  # TIMEUP wait
    ("AD1142 2980 F0F9", (0x4211,)),
])
def test_beam_forms(code, regs):
    r = _beam(code)
    assert r and r.beam_regs == regs and r.ports == (), code


def test_beam_two_unclearing_reads():
    r = _beam("AD1242 2940 F0F9")
    assert r and r.port_reads == 1


@pytest.mark.parametrize("code,why", [
    ("AD1042 30FB", "$4210: BMI loops while the flag is SET: a lap that reads it set stays in the loop"),
    ("AD1142 30FB", "same on $4211"),
    ("AD1042 2980 D0F9", "AND #$80 / BNE loops while set"),
    ("AD1042 2901 F0F9", "the tested bit is not the flag"),
    ("AD1042 29FF F0F9", "a mask with the other bits: exit does not follow the flag alone"),
    ("AD1042 C910 D0F9", "a compare of the raw value"),
    ("AD1042 AD1242 10F8", "the branch tests another register's flags"),
    ("AD1042 AD1142 10F8", "two read-to-clear reads"),
    ("2C1042 70FB", "BVS tests bit 6, not the flag"),
    ("AD1042 8000", "no exit branch"),
    ("AD1242 AD4021 10F8", "a beam read and an APU port read in one loop"),
    ("AD1242 3004 C510 10F7", "an exit branch before a later write of flags: the exit lap would leave an earlier lap's"),
    ("AD1242 8510 10F9", "a store in the body"),
])
def test_beam_rejected(code, why):
    assert _beam(code) is None, why


def test_beam_exit_branch_after_the_body():
    # the exit branch is the last thing before the closing branch: the exit lap runs the whole body
    r = _beam("AD1242 C510 3002 10F7")
    assert r and r.beam_regs == (0x4212,)


def test_beam_16_bit_reads_refused():
    assert _beam("AD1242 10FB", m=0) is None       # a 16-bit load reads $4212 and $4213
    assert _beam("AD1042 10FB", m=0) is None


def test_apu_class_unchanged():
    r = _rec("AD4021 D0FB")
    assert r and r.kind == 'apu' and r.beam_regs == ()


def test_beam_hook_line(monkeypatch):
    monkeypatch.delenv('SNESRECOMP_BEAM_WAIT', raising=False)
    monkeypatch.delenv('SNESRECOMP_EMIT_BEAM_LAPS', raising=False)
    _, rom, close = _insns("AD1242 10FB")
    h = P.hook_line(rom, 0, AT, close, 1, 1)
    # the lap that just ended must have run whole, in this frame, with no interrupt since (the idle skip's guard)
    assert h == ("if (_idle_last == 0x008100u && _idle_irq == interp_bridge_edge_irq_count()) interp_bridge_beam_wait(cpu, 0x008100u); "
                 "_idle_last = 0x008100u; _idle_irq = interp_bridge_edge_irq_count();")
    assert P.hook_kind(rom, 0, AT, close, 1, 1) == 'beam'
    monkeypatch.setenv('SNESRECOMP_BEAM_WAIT', '0')
    assert P.hook_line(rom, 0, AT, close, 1, 1) is None
    monkeypatch.setenv('SNESRECOMP_EMIT_BEAM_LAPS', '1')
    assert P.hook_line(rom, 0, AT, close, 1, 1) == "interp_bridge_beam_lap(cpu, 0x008100u);"
    monkeypatch.delenv('SNESRECOMP_BEAM_WAIT')
    assert P.hook_line(rom, 0, AT, close, 1, 1).startswith("interp_bridge_beam_lap(cpu, 0x008100u); if (_idle_last")
    # a read-to-clear loop that stays on a set flag gets no hook
    _, rom2, close2 = _insns("AD1042 30FB")
    assert P.hook_line(rom2, 0, AT, close2, 1, 1) is None


# ---- the SA-1 class: loops that read memory only the SA-1 (or the S-CPU's own writes) changes ----
@pytest.mark.parametrize("code,spans", [
    ("AD0030 D0FB", (('iram', 0x3000, 0x3001),)),                         # LDA $3000 / BNE
    ("AD0060 F0FB", (('bwram', 0x6000, 0x6001),)),                        # LDA $6000 / BEQ
    ("AF000040 D0FA", (('bwram', 0x0000, 0x0001),)),                      # LDA $400000 (long, BW-RAM bank) / BNE
    ("CD1031 D0FB", (('iram', 0x3110, 0x3111),)),                         # CMP $3110 / BNE
])
def test_sa1_class(code, spans):
    r = _rec(code)
    assert r and r.kind == 'sa1' and r.sa1_spans == spans and r.ports == ()


def test_sa1_16_bit_and_edges():
    r = _rec("AD0030 D0FB", m=0)
    assert r and r.sa1_spans == (('iram', 0x3000, 0x3002),)
    assert _rec("AD FF37 D0FA".replace(" ", ""), m=0) is None      # a 16-bit read across the end of I-RAM
    assert _rec("AD0023 D0FB") is None                                # the SA-1's registers have no write announcement
    assert _rec("ADFF5F D0FA", m=0) is None                           # across the start of the BW-RAM window: $5FFF,$6000


def test_sa1_one_class_per_loop():
    assert _rec("AD0030 CD4021 D0F8") is None                         # an SA-1 read and an APU port read


def test_sa1_refused_shapes():
    assert _rec("AD0030 8D0031 D0F8") is None                         # a store in the body
    assert _rec("BD0030 D0FB") is None                                # indexed
    assert _rec("A510 D0FC") is None                                  # direct page only: no SA-1 read


def test_sa1_hook_line_goes_through_the_idle_skip(monkeypatch):
    from v2 import idle_skip as IS
    monkeypatch.delenv('SNESRECOMP_SA1_POLL_WAIT', raising=False)
    _, rom, close = _insns("AD0030 D0FB")
    assert P.hook_kind(rom, 0, AT, close, 1, 1) == 'sa1'
    assert P.hook_line(rom, 0, AT, close, 1, 1) is None               # the idle skip's guard carries the call
    h = IS.hook_line(rom, 0, AT, close, 1, 1)
    assert h and "interp_bridge_sa1_poll_wait(cpu, 0x008100u);" in h and "idle_loop_ff" not in h
    monkeypatch.setenv('SNESRECOMP_SA1_POLL_WAIT', '0')
    h = IS.hook_line(rom, 0, AT, close, 1, 1)
    assert h and "interp_bridge_idle_loop_ff(cpu, 0x008100u, UINT64_MAX)" in h and "sa1_poll_wait" not in h
