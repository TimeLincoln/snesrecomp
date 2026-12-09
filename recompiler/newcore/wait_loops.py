"""Wait and poll loops of the new front end (designs/frontend.md §5; spec 7.4: recognized wait loops are converted declaratively per chip,
by the queue's table-driven waits, and the result equals polling exactly).

One recognizer replaces the old idle_loops / idle_skip / poll_loops, and keeps only their timing-free proofs (checklist B50-B52):
- shape: a cycle of at most MAX_INSNS compiled instructions that runs straight from its head to a branch back to the head; every other
  branch in it leaves the cycle; every instruction is a load, compare, BIT, AND/ORA/EOR (immediate, direct page, absolute or long, plain
  or indexed), a register transfer, CLC/SEC/CLV, NOP or a branch: nothing that stores, pushes, pulls, calls, returns, jumps through
  memory, moves blocks, waits, changes M/X/E/I/D/DB/D or counts;
- an indexed read does not follow, in the lap, a write of its index register (its address is a function of the head's registers);
- idempotence: every register the lap writes is written before it is read in the lap, and every flag a branch tests is set earlier in
  the lap. Then the state after any lap that read the same bytes is the state after the previous one.
A row holds the members' shape ids (with their runtime extras) and the reads; never a cycle cost, a step flag or the loop's kind (APU port,
beam status, chip status, RAM): the runtime's wait tables (ChipWaitHook ranges and masks, the port and beam waits) decide the kind, so a new
register or chip is a runtime table row and needs no change here. The emitter hooks the closing branch.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Set, Tuple

from newcore import blocks as fb
from newcore import ops65
from newcore.shape_facts import Facts

MAX_INSNS = 8

_READ_MNEMS = {"LDA": "A", "LDX": "X", "LDY": "Y"}
_COMPARES = {"CMP": "A", "CPX": "X", "CPY": "Y", "BIT": "A"}
_LOGIC = {"AND", "ORA", "EOR"}
_MODES = {"imm", "immx", "dp", "dp,x", "dp,y", "abs", "abs,x", "abs,y", "long", "long,x"}
# opcode -> (register read, register written, flags set)
_PLAIN = {0xAA: ("A", "X", "NZ"), 0xA8: ("A", "Y", "NZ"), 0x8A: ("X", "A", "NZ"), 0x98: ("Y", "A", "NZ"), 0x9B: ("X", "Y", "NZ"),
          0xBB: ("Y", "X", "NZ"), 0xBA: ("S", "X", "NZ"), 0x7B: ("D", "A", "NZ"), 0x3B: ("S", "A", "NZ"),
          0x18: ("", "", "C"), 0x38: ("", "", "C"), 0xB8: ("", "", "V"), 0xEA: ("", "", "")}
_BRANCH_FLAG = {0x10: "N", 0x30: "N", 0x50: "V", 0x70: "V", 0x90: "C", 0xB0: "C", 0xD0: "Z", 0xF0: "Z", 0x80: ""}


@dataclass(frozen=True)
class Read:
    pc: int                  # the reading instruction
    mode: str                # addressing form (the analyzer's names)
    address: int             # the static operand: dp offset, 16-bit absolute, or 24-bit long
    index: Optional[str]     # "X" / "Y" for indexed forms


@dataclass(frozen=True)
class WaitLoop:
    head: fb.IKey
    close: fb.IKey                              # the branch back to the head (the emitter's hook)
    members: Tuple[Tuple[int, int], ...]        # (shape key, runtime extras) per instruction, head first
    reads: Tuple[Read, ...]


def _effects(i: fb.Insn) -> Optional[Tuple[str, str, str, Optional[Read]]]:
    """(registers read, registers written, flags set, memory read) of a non-branch body instruction; None if not allowed."""
    if i.opcode in _PLAIN:
        r, w, f = _PLAIN[i.opcode]
        return r, w, f, None
    mn, md = ops65.OPS[i.opcode]
    if md not in _MODES:
        return None
    idx = "X" if md.endswith(",x") else ("Y" if md.endswith(",y") else None)
    rd = None
    if md not in ("imm", "immx"):
        b = i.operand
        adr = b[0] if md.startswith("dp") else (b[0] | b[1] << 8 if md.startswith("abs") else b[0] | b[1] << 8 | b[2] << 16)
        rd = Read(i.key.pc24, md, adr, idx)
    reads = idx or ""
    if mn in _READ_MNEMS:
        return reads, _READ_MNEMS[mn], "NZ", rd
    if mn in _COMPARES:
        return reads + _COMPARES[mn], "", ("Z" if mn == "BIT" and md == "imm" else ("NVZ" if mn == "BIT" else "NZC")), rd
    if mn in _LOGIC:
        return reads + "A", "A", "NZ", rd
    return None


def _check(body: Sequence[fb.Insn], inside: Set[fb.IKey]) -> Optional[Tuple[Read, ...]]:
    first: Dict[str, str] = {}
    written: Set[str] = set()
    flags: Set[str] = set()
    reads: List[Read] = []
    for n, i in enumerate(body):
        if i.lle is not None or i.image != body[0].image:
            return None
        if i.opcode in _BRANCH_FLAG:
            if n != len(body) - 1 and any(t in inside for t in i.targets):
                return None                       # an inner branch that stays in the cycle
            f = _BRANCH_FLAG[i.opcode]
            if f and f not in flags:
                return None                       # tests a flag the previous lap left
            continue
        eff = _effects(i)
        if eff is None:
            return None
        r, w, f, rd = eff
        if rd is not None and rd.index and rd.index in written:
            return None                           # the index moved within the lap
        for reg in r:
            first.setdefault(reg, "r")
        for reg in w:
            first.setdefault(reg, "w")
        written |= set(w)
        flags |= set(f)
        if rd is not None:
            reads.append(rd)
    if any(first[reg] != "w" for reg in written):
        return None
    return tuple(reads)


def find_wait_loops(insns: Sequence[fb.Insn], facts: Facts) -> List[WaitLoop]:
    nodes = {i.key: i for i in insns}
    rows: Dict[Tuple[fb.IKey, fb.IKey], WaitLoop] = {}
    for b in insns:
        if b.opcode not in _BRANCH_FLAG:
            continue
        for t in b.targets:
            if t not in nodes:
                continue
            body, k = [], t
            while k in nodes and len(body) < MAX_INSNS:
                body.append(nodes[k])
                if k == b.key:
                    break
                k = nodes[k].fall
            if not body or body[-1].key != b.key:
                continue
            reads = _check(body, {i.key for i in body})
            if reads is None:
                continue
            rows[(t, b.key)] = WaitLoop(t, b.key, tuple(fb.shape_of(i, facts) for i in body), reads)
    return [rows[k] for k in sorted(rows, key=lambda k: (k[1], k[0]))]
