"""Pure poll loops on an APU port, a beam-status register or SA-1 memory: loops a compiled build may wait out instead of spinning.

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

import os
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


BEAM_REGS = (0x4210, 0x4211, 0x4212)    # RDNMI, TIMEUP, HVBJOY: the beam-status registers (designs/beam-wait.md)
_CLEARS = (0x4210, 0x4211)              # a read that finds bit 7 set clears it


@dataclass(frozen=True)
class PollLoop:
    head: int            # 16-bit address of the first instruction
    close: int           # 16-bit address of the closing branch
    ports: tuple         # APU port numbers (0-3) the body reads, sorted (empty for a beam loop)
    port_reads: int      # port read bytes per iteration (beam loops: beam register reads)
    kind: str = 'apu'    # 'apu': waits on announced SPC700 port writes; 'beam': waits on the beam-status registers; 'sa1': waits on SA-1 writes
    beam_regs: tuple = ()  # the beam registers ($4210-$4212) a 'beam' loop reads, sorted
    sa1_spans: tuple = ()  # the SA-1 memory/register ranges a 'sa1' loop reads: (space, lo, hi), space 'iram' | 'bwram' (hi exclusive)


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


def _beam_reg_of(insn, width: int):
    """The beam-status register read by `insn` (width 1 only), else None."""
    if width != 1:
        return None
    if insn.mode == d.ABS:
        adr = insn.operand & 0xFFFF
    elif insn.mode == d.LONG:
        bank = (insn.operand >> 16) & 0xFF
        if not (bank <= 0x3F or 0x80 <= bank <= 0xBF):
            return None
        adr = insn.operand & 0xFFFF
    else:
        return None
    return adr if adr in BEAM_REGS else None


# What the S-CPU sees of an SA-1 board that only SA-1 writes change (the S-CPU's own writes are the consumer's: it never polls past one):
# I-RAM $3000-$37FF and the BW-RAM window $6000-$7FFF (and banks $40-$4F). The SA-1's registers ($2300-$230F) are not here: their bits also
# change with no SA-1 write (a timer, a DMA end), so no write announcement stands for them.
_SA1_RANGES = (('iram', 0x3000, 0x3800), ('bwram', 0x6000, 0x8000))


def _sa1_of(insn, width: int):
    """(space, lo, hi) of the SA-1 range `insn`'s operand reads (the whole read inside one range), None when it reads none, () when it
    straddles a range edge (refused)."""
    if not width:
        return None
    if insn.mode == d.ABS:
        bank = None
    elif insn.mode == d.LONG:
        bank = (insn.operand >> 16) & 0xFF
    else:
        return None
    adr = insn.operand & 0xFFFF
    if bank is not None and 0x40 <= bank <= 0x4F:
        return ('bwram', adr, adr + width) if adr + width <= 0x10000 else ()
    if bank is not None and not (bank <= 0x3F or 0x80 <= bank <= 0xBF):
        return None
    for space, lo, hi in _SA1_RANGES:
        if lo <= adr < hi:
            return (space, adr, adr + width) if adr + width <= hi else ()
        if adr < lo < adr + width:
            return ()
    return None


def _touches_beam(insn, width: int) -> bool:
    """A memory read whose bytes overlap $4210-$4212 (a 16-bit read of those is refused: its flags mix registers)."""
    if insn.mode not in (d.ABS, d.LONG) or not width:
        return False
    if insn.mode == d.LONG and not (((insn.operand >> 16) & 0xFF) <= 0x3F or 0x80 <= ((insn.operand >> 16) & 0xFF) <= 0xBF):
        return False
    adr = insn.operand & 0xFFFF
    return any(0x4210 <= ((adr + j) & 0xFFFF) <= 0x4212 for j in range(width))


def _flag_exits(insns, head: int, end: int) -> bool:
    """A loop that reads a register which clears its flag on read: whenever the lap's read finds bit 7 set, the lap leaves the
    loop. The value is followed abstractly: LDA/LDX/LDY/BIT of the register leave N = bit 7, AND #$80 of it leaves Z = not bit 7;
    every branch must test one of those flags (a flag from anywhere else is refused: the lap could stay on it)."""
    tag = {'A': None, 'X': None, 'Y': None}      # 'v': the raw value, 'v80': value & $80
    fl = {'N': None, 'V': None, 'Z': None, 'C': None}   # flag -> function of bit 7, or None (unknown)
    last = insns[-1]
    for insn in insns[:-1]:
        op = insn.opcode
        if op in _BRANCH_FLAG:
            f = fl[_BRANCH_FLAG[op]]
            if f is None:
                return False
            take_if = 1 if op in (0x30, 0x70, 0xB0, 0xF0) else 0
            if f(1) == take_if:
                return True                      # taken, and a non-closing branch leaves (checked by the caller)
            continue
        mn = insn.mnem
        reg = None
        if insn.mode in (d.ABS, d.LONG):
            a = insn.operand & 0xFFFF
            if a in _CLEARS:
                reg = a
        if mn in _LOADS:
            r = _LOADS[mn]
            tag[r] = 'v' if reg is not None else None
            fl['N'] = (lambda b: b) if reg is not None else None
            fl['Z'] = None
        elif mn == 'BIT':
            fl['N'] = (lambda b: b) if reg is not None else None
            fl['V'] = None
            fl['Z'] = None
        elif mn in _COMPARES:
            fl['N'] = fl['Z'] = fl['C'] = None
        elif mn == 'AND':
            if reg is None and insn.mode == d.IMM and (insn.operand & 0xFFFF) == 0x80 and tag['A'] in ('v', 'v80'):
                tag['A'] = 'v80'
                fl['N'] = lambda b: b
                fl['Z'] = lambda b: 1 - b
            else:
                tag['A'] = None
                fl['N'] = fl['Z'] = None
        else:                                    # ORA, EOR
            tag['A'] = None
            fl['N'] = fl['Z'] = None
    # The closing branch: taken stays in the loop.
    f = fl[_BRANCH_FLAG[last.opcode]] if last.opcode in _BRANCH_FLAG else None
    if last.opcode == _BRA or f is None:
        return False
    take_if = 1 if last.opcode in (0x30, 0x70, 0xB0, 0xF0) else 0
    return f(1) != take_if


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
    beam = []
    sa1 = []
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
            sp = _sa1_of(insn, width)
            if sp == ():
                return None                # a read across the edge of an SA-1 range
            if sp is not None:
                sa1.append(sp)
            if _touches_beam(insn, width):
                b = _beam_reg_of(insn, width)
                if b is None:
                    return None            # a 16-bit read across the beam registers
                beam.append(b)
        for r in reads:
            if r not in touched:
                first_read.add(r)
        touched |= reads | writes
        written |= writes
        # BIT #imm sets only Z.
        sets = 'Z' if (mn == 'BIT' and insn.mode == d.IMM) else _SETS[mn]
        flags.update(sets)
    if written & first_read:
        return None                    # a register the body rewrites is read before it is overwritten: not idempotent
    if beam:
        if port_reads or len(beam) > 4:
            return None                # one class per loop
        # The lap that sees the change leaves the loop and must leave what stepping leaves: it has to run every instruction of the
        # body (no exit branch before a register or flag write), or a register an earlier lap wrote would show a value of that lap.
        seen_branch = False
        for insn in insns[:-1]:
            if insn.opcode in _BRANCH_FLAG:
                seen_branch = True
            elif seen_branch:
                return None
        clears = [b for b in beam if b in _CLEARS]
        if clears and (len(clears) != 1 or len(beam) != 1 or not _flag_exits(insns, head, end)):
            return None                # a read that clears the flag: the lap that sees it set must leave the loop
        return PollLoop(head, close, (), len(beam), 'beam', tuple(sorted(set(beam))))
    if sa1:
        if port_reads or len(sa1) > 4:
            return None                # one class per loop
        seen_branch = False
        for insn in insns[:-1]:
            if insn.opcode in _BRANCH_FLAG:
                seen_branch = True
            elif seen_branch:
                return None            # the lap that sees the change must run every instruction (as for a beam loop)
        return PollLoop(head, close, (), len(sa1), 'sa1', (), tuple(sorted(set(sa1))))
    if not port_reads or port_reads > 4:
        return None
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


def hook_kind(rom: bytes, bank: int, head: int, close: int, m: int, x: int) -> Optional[str]:
    """'apu', 'beam', 'sa1' or None for the loop head..close."""
    if head > close or close - head > 32:
        return None
    insns = decode_loop(rom, bank, head, close, m, x)
    r = recognize(insns, m, x) if insns is not None else None
    return r.kind if r else None


def hook_line(rom: bytes, bank: int, head: int, close: int, m: int, x: int) -> Optional[str]:
    """The C statement the emitter puts on the taken edge of the branch at `close` back to `head`, or None."""
    if head > close or close - head > 32:
        return None
    insns = decode_loop(rom, bank, head, close, m, x)
    r = recognize(insns, m, x) if insns is not None else None
    if r is None:
        return None
    if r.kind == 'beam':
        return beam_hook_line(bank, head)
    if r.kind == 'sa1':
        return None                # the idle skip's hook (v2/idle_skip.py) calls the SA-1 wait first when sa1_enabled()
    return f"interp_bridge_port_wait(cpu, 0x{(bank << 16) | head:06X}u);"


def beam_enabled() -> bool:
    """SNESRECOMP_BEAM_WAIT: on by default; =0 emits no beam-wait hook (the runtime switch of the same name also turns the wait off)."""
    return os.environ.get('SNESRECOMP_BEAM_WAIT', '') != '0'


def sa1_enabled() -> bool:
    """SNESRECOMP_SA1_POLL_WAIT: on by default; =0 emits the idle skip's plain hook for these loops (the runtime switch of the same name also turns the wait off)."""
    return os.environ.get('SNESRECOMP_SA1_POLL_WAIT', '') != '0'


def beam_hook_line(bank: int, head: int) -> Optional[str]:
    """The statement the emitter puts on the taken edge of a beam-status loop, or None.

    The lap that just ended must have run whole, in this frame, with no interrupt taken since (the same guard as the idle skip,
    v2/idle_skip.py): a frame entered mid-lap has not left the registers a whole lap leaves."""
    h = f"0x{(bank << 16) | head:06X}u"
    count = ''
    if os.environ.get('SNESRECOMP_EMIT_BEAM_LAPS', '') == '1':
        count = f"interp_bridge_beam_lap(cpu, {h}); "      # measurement build: laps per loop, printed at exit
    if not beam_enabled():
        return count.strip() or None
    return (f"{count}if (_idle_last == {h} && _idle_irq == interp_bridge_edge_irq_count()) "
            f"interp_bridge_beam_wait(cpu, {h}); "
            f"_idle_last = {h}; _idle_irq = interp_bridge_edge_irq_count();")
