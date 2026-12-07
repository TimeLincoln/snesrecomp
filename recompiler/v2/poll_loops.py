"""Pure poll loops on an APU port: loops a compiled build may wait out instead of spinning.

"Port writes announce themselves; compiled poll loops wait on them" (designs/LATER.md, two-way queue). The SPC700's writes
to $2140-$2143 are announced entries; a loop that only reads such a port (and flags/RAM), compares it and branches back can
be charged whole iterations up to the next announced change (runner/src/snes/port_wait_core.h). That is exact only when:

- every instruction is a load/compare/bit test/AND/ORA/EOR with an immediate, direct-page, absolute or long operand (no
  indexing, no stores, pushes, calls, counters, transfers, flag or mode changes), or a conditional branch;
- the cycle closes with a branch back to its head, every other branch leaves the loop;
- one read is an APU port: absolute $2140-$217F (the data bank is checked when the loop runs) or long in banks $00-$3F/$80-$BF;
- an iteration is a function of the port bytes alone and is idempotent: the first access of every register the body writes is
  a full overwrite (a load), and every flag a branch tests was set earlier in the same iteration. Then the registers and flags
  after any iteration that saw the same port bytes are those the previous one left.

Whether the other reads are stable memory, the cycle costs, and the next event are decided at run time by the same table and
limit the idle-loop skip uses (docs/IDLE_POLL.md); this module only proves the shape. The emitter calls `hook_line` at the
branch that closes such a loop.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence

import snes65816 as d

MAX_INSNS = 8

_LOADS = {'LDA': 'A', 'LDX': 'X', 'LDY': 'Y'}
_COMPARES = {'CMP': 'A', 'CPX': 'X', 'CPY': 'Y'}
_LOGIC = {'AND', 'ORA', 'EOR'}
_READ_MODES = {d.IMM, d.DP, d.ABS, d.LONG}
# Flags each instruction sets (N V Z C).
_SETS = {'LDA': 'NZ', 'LDX': 'NZ', 'LDY': 'NZ', 'AND': 'NZ', 'ORA': 'NZ', 'EOR': 'NZ',
         'CMP': 'NZC', 'CPX': 'NZC', 'CPY': 'NZC', 'BIT': 'NVZ'}
# Conditional branch opcode -> flag tested.
_BRANCH_FLAG = {0x10: 'N', 0x30: 'N', 0x50: 'V', 0x70: 'V', 0x90: 'C', 0xB0: 'C', 0xD0: 'Z', 0xF0: 'Z'}
_BRA = 0x80


@dataclass(frozen=True)
class PollLoop:
    head: int            # 16-bit address of the first instruction
    close: int           # 16-bit address of the closing branch
    ports: tuple         # APU port numbers (0-3) the body reads, sorted
    port_reads: int      # port read bytes per iteration


def _port_of(insn, width: int):
    """Port numbers read by `insn` if its operand is an APU port, else None (a non-port operand) or () (unknown)."""
    if insn.mode == d.ABS:
        adr = insn.operand & 0xFFFF
    elif insn.mode == d.LONG:
        bank = (insn.operand >> 16) & 0xFF
        if not (bank <= 0x3F or 0x80 <= bank <= 0xBF):
            return None
        adr = insn.operand & 0xFFFF
    else:
        return None
    if not (0x2140 <= adr <= 0x217F):
        return None
    return tuple((adr + j) & 3 for j in range(width))


def _width(insn, m: int, x: int) -> int:
    if insn.mode == d.IMM:
        return 0
    if insn.mnem in ('LDX', 'LDY', 'CPX', 'CPY'):
        return 1 if x else 2
    return 1 if m else 2


def recognize(insns: Sequence, m: int, x: int) -> Optional[PollLoop]:
    """`insns`: the decoded instructions from the loop head to the closing branch, in address order (objects with
    addr, opcode, mnem, mode, operand, length). `m`, `x`: the widths they were decoded with."""
    if not insns or len(insns) > MAX_INSNS:
        return None
    head = insns[0].addr & 0xFFFF
    last = insns[-1]
    close = last.addr & 0xFFFF
    end = close + last.length
    # Contiguous, and the closing branch goes back to the head.
    pc = head
    for insn in insns:
        if (insn.addr & 0xFFFF) != pc:
            return None
        pc += insn.length
    if last.opcode not in _BRANCH_FLAG and last.opcode != _BRA:
        return None
    if last.operand != head:
        return None
    ports = set()
    port_reads = 0
    written = set()
    first_read = set()
    touched = set()
    flags = set()
    for insn in insns[:-1]:
        op = insn.opcode
        if op in _BRANCH_FLAG:
            if _BRANCH_FLAG[op] not in flags:
                return None            # tests a flag the iteration has not set yet: it carries over from the last one
            if head <= insn.operand < end:
                return None            # must leave the loop
            continue
        mn = insn.mnem
        if insn.mode not in _READ_MODES:
            return None
        reads, writes = set(), set()
        if mn in _LOADS:
            writes.add(_LOADS[mn])
        elif mn in _COMPARES:
            reads.add(_COMPARES[mn])
        elif mn in _LOGIC:
            reads.add('A'); writes.add('A')
        elif mn == 'BIT':
            reads.add('A')
        else:
            return None
        width = _width(insn, m, x)
        if width:
            p = _port_of(insn, width)
            if p is not None:
                ports.update(p)
                port_reads += width
        for r in reads:
            if r not in touched:
                first_read.add(r)
        touched |= reads | writes
        written |= writes
        # BIT #imm sets only Z.
        sets = 'Z' if (mn == 'BIT' and insn.mode == d.IMM) else _SETS[mn]
        flags.update(sets)
    if not port_reads or port_reads > 4:
        return None
    if written & first_read:
        return None                    # a register the body rewrites is read before it is overwritten: not idempotent
    return PollLoop(head, close, tuple(sorted(ports)), port_reads)


def decode_loop(rom: bytes, bank: int, head: int, close: int, m: int, x: int) -> Optional[list]:
    """The instructions of head..close (the branch at `close` is the last) decoded from the ROM image, or None."""
    insns = []
    pc = head
    while pc <= close:
        if len(insns) >= MAX_INSNS:
            return None
        try:
            off = d.rom_offset(bank, pc)
        except Exception:
            return None
        if off is None or off < 0:
            return None
        insn = d.decode_insn(rom, off, pc, bank, m, x)
        if insn is None:
            return None
        insns.append(insn)
        pc += insn.length
    if not insns or (insns[-1].addr & 0xFFFF) != close:
        return None
    return insns


def hook_line(rom: bytes, bank: int, head: int, close: int, m: int, x: int) -> Optional[str]:
    """The C statement the emitter puts on the taken edge of the branch at `close` back to `head`, or None."""
    if head > close or close - head > 32:
        return None
    insns = decode_loop(rom, bank, head, close, m, x)
    if insns is None or recognize(insns, m, x) is None:
        return None
    return f"interp_bridge_port_wait(cpu, 0x{(bank << 16) | head:06X}u);"
