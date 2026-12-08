"""Compiled idle skip: the back edge of a table wait loop calls the runtime's idle fast-forward.

The idle-loop table (v2/idle_loops.py) proves the static shape of a wait loop; the runtime checks addresses, registers and the
next event (docs/IDLE_POLL.md). The interpreter also requires that the state repeated. Compiled code has no such history, so
the emitter proves it (guard 3): an iteration is idempotent when every register it writes is overwritten before it is read,
and every flag a branch tests was set earlier in the same iteration. Then the state after any iteration is the state after
the previous one, and skipping whole iterations changes nothing but the clock. A loop that does not prove this is refused:
no hook is emitted.
"""
from __future__ import annotations

import os
from typing import Optional, Sequence

import snes65816 as d
from v2 import idle_loops as il
from v2 import poll_loops as pl

def idle_skip_enabled() -> bool:
    """SNESRECOMP_EMIT_IDLE_SKIP: on by default; =0 turns the compiled idle skip off."""
    return os.environ.get('SNESRECOMP_EMIT_IDLE_SKIP', '') != '0'


_LOAD = {'LDA': 'A', 'LDX': 'X', 'LDY': 'Y'}
_CMP = {'CMP': 'A', 'CPX': 'X', 'CPY': 'Y'}
_SETS = {'LDA': 'NZ', 'LDX': 'NZ', 'LDY': 'NZ', 'AND': 'NZ', 'ORA': 'NZ', 'EOR': 'NZ',
         'CMP': 'NZC', 'CPX': 'NZC', 'CPY': 'NZC', 'BIT': 'NVZ'}
_BRANCH_FLAG = {0x10: 'N', 0x30: 'N', 0x50: 'V', 0x70: 'V', 0x90: 'C', 0xB0: 'C', 0xD0: 'Z', 0xF0: 'Z'}
# opcode -> (reads, writes, flags set)
_PLAIN = {0xAA: ('A', 'X', 'NZ'), 0xA8: ('A', 'Y', 'NZ'), 0x8A: ('X', 'A', 'NZ'), 0x98: ('Y', 'A', 'NZ'),
          0x9B: ('X', 'Y', 'NZ'), 0xBB: ('Y', 'X', 'NZ'), 0xBA: ('', 'X', 'NZ'), 0x7B: ('', 'A', 'NZ'),
          0x3B: ('', 'A', 'NZ'), 0x18: ('', '', 'C'), 0x38: ('', '', 'C'), 0xB8: ('', '', 'V'), 0xEA: ('', '', '')}


def _effects(insn):
    """(registers read, registers written, flags set) by a non-branch instruction, or None if unknown."""
    if insn.opcode in _PLAIN:
        return _PLAIN[insn.opcode]
    mn = insn.mnem
    rd = wr = ''
    if mn in _LOAD:
        wr = _LOAD[mn]
    elif mn in _CMP:
        rd = _CMP[mn]
    elif mn in ('AND', 'ORA', 'EOR'):
        rd = wr = 'A'
    elif mn == 'BIT':
        rd = '' if insn.mode == d.IMM else 'A'
    else:
        return None
    idx = il._INDEX_OF_MODE.get(insn.mode)
    if idx:
        rd += idx
    sets = 'Z' if (mn == 'BIT' and insn.mode == d.IMM) else _SETS[mn]
    return rd, wr, sets


def idempotent(insns: Sequence) -> bool:
    """`insns`: head..closing branch in address order. True when guard 3 holds."""
    if not insns:
        return False
    last = insns[-1]
    if last.opcode not in _BRANCH_FLAG and last.opcode != 0x80:
        return False
    body = insns[:-1]
    all_written = set()
    for insn in body:
        if insn.opcode not in _BRANCH_FLAG:
            e = _effects(insn)
            if e is None:
                return False
            all_written.update(e[1])
    written, flags = set(), set()
    for insn in body:
        if insn.opcode in _BRANCH_FLAG:
            if _BRANCH_FLAG[insn.opcode] not in flags:
                return False          # tests a flag the previous lap left
            continue
        rd, wr, sets = _effects(insn)
        if any(r in all_written and r not in written for r in rd):
            return False              # reads a register this lap rewrites, before the rewrite
        written.update(wr)
        flags.update(sets)
    if last.opcode in _BRANCH_FLAG and _BRANCH_FLAG[last.opcode] not in flags:
        return False
    return True


def hook_line(rom: bytes, bank: int, head: int, close: int, m: int, x: int) -> Optional[str]:
    """The C statement for the taken edge of the branch at `close` back to `head`, or None (not a table loop, or not idempotent)."""
    if head > close or close - head > il.MAX_BYTES:
        return None
    try:
        off = d.rom_offset(bank, head)
    except Exception:
        return None
    if off is None or off < 0 or il._loop_at(rom, off, off + (close - head), m, x) is None:
        return None
    insns = pl.decode_loop(rom, bank, head, close, m, x)
    if insns is None or not idempotent(insns):
        return None
    # The lap that just ended must have run whole, in this frame, with nothing taken in it: the previous back edge of this
    # same loop was passed in this frame (a frame entered mid-lap, or by an unwind-resume after an interrupt, has none) and no
    # interrupt was taken at an edge since. Memory the lap read is then what the next lap reads.
    h = f"0x{(bank << 16) | head:06X}u"
    # A loop that reads SA-1 memory waits on the SA-1's announced writes first (interp_bridge_sa1_poll_wait), else as the idle skip does.
    call = "interp_bridge_sa1_poll_wait(cpu, " + h + ")" if pl.sa1_enabled() and pl.hook_kind(rom, bank, head, close, m, x) == 'sa1' \
        else f"interp_bridge_idle_loop_ff(cpu, {h}, UINT64_MAX)"
    return (f"if (_idle_last == {h} && _idle_irq == interp_bridge_edge_irq_count()) "
            f"{call}; "
            f"_idle_last = {h}; _idle_irq = interp_bridge_edge_irq_count();")
