"""snesrecomp.recompiler.v2.sa1_shapes

The bus cycles of every 65816 instruction, in the order interp816 performs them, as the SA-1 generator needs them to emit
inline timing (designs/sa1-compile.md). The source of truth is runner/src/snes/aot_cycle_shapes.c (built by probing the
interpreter); tools/sa1c/shapes_dump.c prints it and this module reads the text. Nothing is written by hand here, so the
generated timing cannot drift from the interpreter.
"""
import re
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

_TOKEN = re.compile(r"^(F|I|A(\d+)|([DS])([rw])(\d+)([lh]?))$")


@dataclass(frozen=True)
class Cycle:
    kind: str          # 'F' opcode fetch, 'A' operand fetch, 'D' data, 'S' stack, 'I' internal
    rw: str = ""       # 'r' / 'w' for D and S
    idx: int = 0       # operand offset (A) or access ordinal within its class (D, S)
    word: bool = False
    hi: bool = False   # the high byte of a word access

    @property
    def is_access(self) -> bool:
        return self.kind in ("D", "S")


def parse_token(tok: str) -> Cycle:
    m = _TOKEN.match(tok)
    if not m:
        raise ValueError(f"bad shape token {tok!r}")
    if tok == "F":
        return Cycle("F")
    if tok == "I":
        return Cycle("I")
    if tok[0] == "A":
        return Cycle("A", idx=int(m.group(2)))
    suffix = m.group(6)
    return Cycle(m.group(3), m.group(4), int(m.group(5)), word=bool(suffix), hi=suffix == "h")


class Shapes:
    """{(opcode, m, x, extras): [Cycle]} plus the mask of extras that matter per (opcode, m, x)."""

    def __init__(self) -> None:
        self.table: Dict[Tuple[int, int, int, int], List[Cycle]] = {}
        self.masks: Dict[Tuple[int, int, int], int] = {}

    @classmethod
    def parse(cls, text: str) -> "Shapes":
        s = cls()
        for raw in text.splitlines():
            raw = raw.strip()
            if not raw or raw.startswith("#"):
                continue
            head, _, rest = raw.partition(":")
            op, mode, mask, ex = head.split()
            mode = int(mode)
            m = 1 if mode in (1, 2) else 0
            x = 1 if mode in (1, 3) else 0
            s.table[(int(op, 16), m, x, int(ex))] = [parse_token(t) for t in rest.split()]
            s.masks[(int(op, 16), m, x)] = int(mask)
        return s

    def mask(self, opcode: int, m: int, x: int) -> int:
        return self.masks[(opcode, m & 1, x & 1)]

    def get(self, opcode: int, m: int, x: int, extras: int = 0) -> List[Cycle]:
        return self.table[(opcode, m & 1, x & 1, extras & self.mask(opcode, m, x))]

    def insertions(self, opcode: int, m: int, x: int) -> Dict[int, int]:
        """{extras bit: index in the extras=0 shape before which one internal cycle is added}. Raises ValueError when a bit
        does anything but add one internal cycle (the generator then leaves the instruction to the interpreter)."""
        base = self.get(opcode, m, x, 0)
        out: Dict[int, int] = {}
        mask = self.mask(opcode, m, x)
        for bit in (1, 2, 4):
            if not mask & bit:
                continue
            other = self.table[(opcode, m & 1, x & 1, bit)]
            if len(other) != len(base) + 1:
                raise ValueError(f"extras bit {bit} of opcode {opcode:02X} is not one added cycle")
            i = next((k for k in range(len(base)) if base[k] != other[k]), len(base))
            if other != base[:i] + [Cycle("I")] + base[i:]:
                raise ValueError(f"extras bit {bit} of opcode {opcode:02X} moves cycles")
            out[bit] = i
        return out


def groups(cycles: List[Cycle]) -> List[dict]:
    """The accesses of a shape in bus order: consecutive cycles of one (class, rw, idx) are one access (a word is two cycles).
    {cls, rw, idx, word, first, last, order}: `first`/`last` index the cycles, `order` is 'lh' or 'hl' for a word."""
    out: List[dict] = []
    for i, c in enumerate(cycles):
        if not c.is_access:
            continue
        if out and out[-1]["last"] == i - 1 and (out[-1]["cls"], out[-1]["rw"], out[-1]["idx"]) == (c.kind, c.rw, c.idx):
            out[-1]["last"] = i
            out[-1]["order"] += "h" if c.hi else "l"
            continue
        out.append({"cls": c.kind, "rw": c.rw, "idx": c.idx, "word": c.word, "first": i, "last": i,
                    "order": ("h" if c.hi else "l") if c.word else ""})
    return out
