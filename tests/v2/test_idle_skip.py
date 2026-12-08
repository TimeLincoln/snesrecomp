"""Compiled idle skip (on by default; SNESRECOMP_EMIT_IDLE_SKIP=0 turns it off): the back edge of a table wait loop calls interp_bridge_idle_loop_ff only
when an iteration is provably idempotent (guard 3). The runtime side (stops at the next event exactly as spinning does) is
the bridge test's "compiled tier's entry" case (tests/interp816/bridge_test.c, S30)."""
from _helpers import make_lorom_bank0
from v2.emit_function import emit_function
from v2 import idle_skip
from v2 import poll_loops as pl

HOOK = 'if (_idle_last == 0x008000u && _idle_irq == interp_bridge_edge_irq_count()) interp_bridge_idle_loop_ff(cpu, 0x008000u, UINT64_MAX);'
WAIT = bytes([0xA5, 0x10, 0xF0, 0xFC, 0x60])            # LDA $10 / BEQ head / RTS: A is overwritten each lap
CARRY = bytes([0x8A, 0xA6, 0x10, 0xF0, 0xFB, 0x60])      # TXA / LDX $10 / BEQ head: X is read, then rewritten, per lap


def _emit(code, on, monkeypatch):
    if on:
        monkeypatch.delenv('SNESRECOMP_EMIT_IDLE_SKIP', raising=False)
    else:
        monkeypatch.setenv('SNESRECOMP_EMIT_IDLE_SKIP', '0')
    return emit_function(make_lorom_bank0({0x8000: code}), bank=0, start=0x8000, entry_m=1, entry_x=1)


def test_idempotent_loop_skips(monkeypatch):
    assert HOOK in _emit(WAIT, True, monkeypatch)


def test_switch_off(monkeypatch):
    assert 'interp_bridge_idle_loop_ff' not in _emit(WAIT, False, monkeypatch)


def test_non_idempotent_loop_is_refused(monkeypatch):
    assert 'interp_bridge_idle_loop_ff' not in _emit(CARRY, True, monkeypatch)
    rom = make_lorom_bank0({0x8000: CARRY})
    insns = pl.decode_loop(rom, 0, 0x8000, 0x8003, 1, 1)
    assert insns is not None and not idle_skip.idempotent(insns)


def test_branch_on_a_flag_the_lap_did_not_set_is_refused():
    rom = make_lorom_bank0({0x8000: bytes([0xEA, 0xF0, 0xFD, 0x60])})   # NOP / BEQ head: Z carries over
    insns = pl.decode_loop(rom, 0, 0x8000, 0x8001, 1, 1)
    assert insns is not None and not idle_skip.idempotent(insns)
