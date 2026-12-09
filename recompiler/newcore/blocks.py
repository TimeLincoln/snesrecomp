"""Block formation of the new front end (designs/frontend.md §1.3, §2, §3; spec 5.4).

Input: the instructions of the compiled code, one Insn per decode key (pc24, E, M, X), each with its fall-through successor and its other
in-code targets (however they were decoded: the instruction stream is the front end's walk or the analyzer's graph, frontend.md Q1).
Output: maximal straight-line blocks of QmBlockDef members {shape_id, pc, runtime-extras mask}, each with the reason it ended and the
behavior groups of its members. Nothing here holds a cycle length, clock or edge (I1): keys and masks come from the shape-table facts,
and the only count used is the number of bus cycles (accesses) for the bridge's composition caps.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from typing import Dict, List, NamedTuple, Optional, Sequence, Tuple

from newcore import block_table as bt
from newcore import ops65
from newcore.shape_facts import Facts

MAX_BLOCK_MEMBERS = 256      # core_bridge.h CORE_BRIDGE_MAX_MEMBERS: a block an interrupt must cut is re-composed from at most this many
MAX_BLOCK_CYCLES = 512       # shape65.c d_compose: bus cycles per composed block (its 2048-row cap cannot bind below this)
# Static stores that end a block (frontend.md §2, main Q2): NMITIMEN, the H/V timer, MDMAEN, HDMAEN, MEMSEL. A store whose address is not
# static never ends a block; the core handles those registers at the next member edge (frontend.md §2 core obligations).
EVENT_REGS = frozenset({0x4200, 0x4207, 0x4208, 0x4209, 0x420A, 0x420B, 0x420C, 0x420D})


class IKey(NamedTuple):
    pc24: int
    e: int
    m: int
    x: int
    ctx: Tuple[Tuple[int, int], ...] = ()    # the analyzer's PHP/PLP stack context of the decode key (keys differing only here are distinct)


@dataclass(frozen=True, order=True)
class Insn:
    key: IKey
    opcode: int
    operand: bytes
    fall: Optional[IKey] = None              # the fall-through successor (None: none, e.g. after RTS or JMP)
    targets: Tuple[IKey, ...] = ()            # other successors inside the compiled code (branch, jump, dispatch targets)
    db: Optional[int] = None                 # the data bank when statically known
    static_taken: Optional[bool] = None      # a conditional branch the compiler resolved (constant-Z fold)
    lle: Optional[str] = None                # interpreted, and why (frontend.md §1.2: counted per reason)
    image: Optional[int] = None              # RAM image index (None: ROM)
    brk_rti_vector: Optional[int] = None     # brk_rti site: the 24-bit address of the RTI the BRK round trip runs
    block_start: bool = False                # a block must start here (mod_hook site or target, entry_hook site)


@dataclass(frozen=True)
class BlockInfo:
    members: Tuple[bt.Member, ...]
    image: Optional[int]
    groups: Tuple[Tuple[int, ...], ...]      # per member: its behavior group per model (all zeros: one body)
    variant: bool                            # some member differs between behavior models
    end: str                                 # why the block ended
    insns: Tuple[IKey, ...]


def _mode(k: IKey) -> int:
    if k.e and not (k.m and k.x):
        raise ValueError(f"{k}: emulation mode with M or X = 0 is not a state")
    return bt.mode_of(e=bool(k.e), m=bool(k.m), x=bool(k.x))


def shape_of(i: Insn, facts: Facts) -> Tuple[int, int]:
    """(shape key, runtime-extras mask). Extras the compiler resolves are static in the key: TAKEN for BRA/BRL and folded branches, the
    E-mode page cross of a short branch (fixed target)."""
    mode = _mode(i.key)
    mask = facts.mask[(i.opcode, mode)]
    static = 0
    if i.opcode in ops65.ALWAYS:
        static |= mask & bt.X_TAKEN
        mask &= ~bt.X_TAKEN
    elif i.opcode in ops65.BRANCHES and i.static_taken is not None:
        static |= bt.X_TAKEN if i.static_taken else 0
        mask &= ~bt.X_TAKEN
    if mask & bt.X_CROSS and ops65.mode(i.opcode) == "rel":
        after = (i.key.pc24 + 2) & 0xFFFF
        rel = i.operand[0] - 256 if i.operand[0] >= 128 else i.operand[0]
        if ((after + rel) ^ after) & 0xFF00:
            static |= bt.X_CROSS
        mask &= ~bt.X_CROSS
    return bt.s65_key(i.opcode, mode, bt.CLS_INSN, static), mask


def static_store_hits_event_reg(i: Insn) -> bool:
    """A store whose address is static (long, or absolute with DB known) writing one of EVENT_REGS in an I/O bank."""
    flag = ops65.store_width_flag(i.opcode)
    if flag is None:
        return False
    md = ops65.mode(i.opcode)
    if md == "long":
        adr = i.operand[0] | i.operand[1] << 8 | i.operand[2] << 16
    elif md == "abs" and i.db is not None:
        adr = (i.db << 16) | i.operand[0] | i.operand[1] << 8
    else:
        return False
    k = i.key
    eight = k.e or (k.m if flag == "m" else k.x)
    bank = adr >> 16
    if not (bank <= 0x3F or 0x80 <= bank <= 0xBF):
        return False
    return any(((adr + n) & 0xFFFF) in EVENT_REGS for n in range(1 if eight else 2))


def _own_end(i: Insn) -> Optional[str]:
    """Why the block ends after `i` because of `i` itself."""
    if i.opcode in ops65.TRANSFERS and not (i.opcode == ops65.BRK and i.brk_rti_vector is not None):
        return "transfer"
    if i.opcode in ops65.WAITS:
        return "wait"
    if i.opcode in ops65.MOVES:
        return "move"
    if static_store_hits_event_reg(i):
        return "event_store"
    return None


def _members_of(i: Insn, facts: Facts) -> List[Tuple[bt.Member, int, Tuple[int, ...]]]:
    """(member, bus cycles, behavior groups) of one instruction: one member, two for a brk_rti round trip (BRK, then the RTI)."""
    out = []
    key, rt = shape_of(i, facts)
    mode = (key >> 8) & 7
    out.append((bt.Member(key, i.key.pc24, rt), facts.cycles[(i.opcode, mode)], facts.groups(key, rt)))
    if i.opcode == ops65.BRK and i.brk_rti_vector is not None:
        if i.key.e:
            raise ValueError(f"brk_rti at {i.key.pc24:06X} in emulation mode: the round trip is through the native vector only")
        rk = bt.s65_key(ops65.RTI, mode)
        rrt = facts.mask[(ops65.RTI, mode)]
        out.append((bt.Member(rk, i.brk_rti_vector, rrt), facts.cycles[(ops65.RTI, mode)], facts.groups(rk, rrt)))
    return out


def form_blocks(insns: Sequence[Insn], facts: Facts) -> List[BlockInfo]:
    nodes: Dict[IKey, Insn] = {}
    for i in insns:
        if i.key in nodes:
            raise ValueError(f"two instructions with the key {i.key}")
        nodes[i.key] = i
    targets = {t for i in insns for t in i.targets}
    fall_preds = Counter(i.fall for i in insns if i.fall is not None)
    pred_of = {i.fall: i for i in insns if i.fall is not None}

    def head_reason(k: IKey) -> Optional[str]:
        """Why a block must start at `k` (None: it continues its fall-through predecessor's block)."""
        n = nodes[k]
        if k in targets or fall_preds[k] != 1:
            return "join"
        if n.block_start:
            return "start"
        if n.opcode in ops65.MOVES:
            return "move"
        p = pred_of[k]
        if p.key not in nodes or p.lle is not None:
            return "interpreted"
        if p.image != n.image:
            return "image"
        if _own_end(p):
            return "after"
        return None

    blocks: List[BlockInfo] = []
    seen = set()
    for k in sorted(nodes):
        n = nodes[k]
        if n.lle is not None or k in seen or head_reason(k) is None:
            continue
        cur: Optional[Insn] = n
        while cur is not None:
            ms: List[Tuple[bt.Member, int, Tuple[int, ...]]] = []
            ks: List[IKey] = []
            cycles = 0
            end = "end"
            while True:
                part = _members_of(cur, facts)
                c = sum(p[1] for p in part)
                if ms and (len(ms) + len(part) > MAX_BLOCK_MEMBERS or cycles + c > MAX_BLOCK_CYCLES):
                    end = "cap"
                    break
                ms += part
                cycles += c
                ks.append(cur.key)
                seen.add(cur.key)
                own = _own_end(cur)
                nxt = nodes.get(cur.fall) if cur.fall is not None else None
                if own:
                    end, cur = own, None
                    break
                if nxt is None:
                    end, cur = "end", None
                    break
                r = "interpreted" if nxt.lle is not None else head_reason(nxt.key)
                if r is not None:
                    end, cur = r, None
                    break
                cur = nxt
            groups = tuple(p[2] for p in ms)
            blocks.append(BlockInfo(tuple(p[0] for p in ms), nodes[ks[0]].image, groups, any(any(g) for g in groups), end, tuple(ks)))
            if end == "cap":
                continue          # `cur` starts the next block
    return blocks


def reason_counts(insns: Sequence[Insn]) -> Dict[str, int]:
    """Interpreted instructions per reason (main, Q4: the cost of each reason is visible)."""
    return dict(sorted(Counter(i.lle for i in insns if i.lle is not None).items()))


def to_block_table(blocks: Sequence[BlockInfo], images: Sequence[Tuple[int, int, bytes]]) -> bt.BlockTable:
    """The block table: `images` = (space, base, bytes) indexed as BlockInfo.image."""
    t = bt.BlockTable()
    idx = [t.add_ram_image(s, b, d) for s, b, d in images]
    for b in blocks:
        if b.image is None:
            t.add_rom_block(b.members)
        else:
            t.add_ram_block(idx[b.image], b.members)
    return t
