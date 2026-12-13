"""RAM images of the new front end (designs/frontend.md §4; spec 8.1, 8.4; checklist B43-B47).

`ram_routine` lines (the cfg's own and recomp/ram_images.cfg) parsed with the analyzer's rules (recompiler-rs/src/cfg.rs), selected with
its rule (select_ram_images: in file order, an image whose range overlaps an accepted image of the same space is merged when base and
bytes are equal, else it is an overlay and stays interpreted). An image's key is (space, base, length, FNV-1a 64 of the bytes) =
QmRamImageKey. Order: WRAM, then SA-1 I-RAM, then BW-RAM, each in file order (B45). Only WRAM images are compiled (B47); the others are
listed for write tracking.

`exec=<bank>` (designs/core-capture.md G4): the image runs at its WRAM mirror in a system bank (the first 8 KiB of bank $7E appear at
$0000-$1FFF of banks $00-$3F/$80-$BF). Its entries are execution addresses in that bank; RamImage.addr (block table, tracked range, labels)
is the execution address; the identity used by the selection stays the WRAM base, with the bank: the same bytes at another bank are an
image of their own (one compiled copy per execution bank, the WRAM range tracked once per copy); other bytes over the range are an overlay.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from newcore import block_table as bt

_SPACES = {"wram": bt.SPACE_WRAM, "iram": bt.SPACE_SA1_IRAM, "bwram": bt.SPACE_SA1_BWRAM}
_SPACE_BYTES = {bt.SPACE_SA1_IRAM: 0x800, bt.SPACE_SA1_BWRAM: 0x20_0000}
_ORDER = (bt.SPACE_WRAM, bt.SPACE_SA1_IRAM, bt.SPACE_SA1_BWRAM)


@dataclass(frozen=True)
class RamRoutine:
    space: int
    base: int
    data: bytes
    hash64: int
    entries: Tuple[Tuple[int, int, int], ...]     # (pc24 or space offset, M, X)
    exec_bank: Optional[int] = None


@dataclass(frozen=True)
class RamImage:
    space: int
    base: int
    data: bytes
    hash64: int
    entries: Tuple[Tuple[int, int, int], ...]
    exec_bank: Optional[int] = None

    @property
    def addr(self) -> int:
        """The address the image's first byte runs at."""
        return self.base if self.exec_bank is None else (self.exec_bank << 16) | (self.base & 0xFFFF)

    @property
    def key(self) -> Tuple[int, int, int, int]:
        return (self.space, self.base, len(self.data), self.hash64)

    @property
    def compiled(self) -> bool:
        return self.space == bt.SPACE_WRAM


def _mx(tok: str) -> Tuple[int, int]:
    t = tok.lower()
    if len(t) != 4 or t[0] != "m" or t[2] != "x" or t[1] not in "01" or t[3] not in "01":
        raise ValueError(f"bad variant {tok!r} (want M0X0..M1X1)")
    return int(t[1]), int(t[3])


def _hex(tok: str) -> int:
    t = tok[2:] if tok[:2].lower() == "0x" else tok
    return int(t, 16)


def parse_line(line: str) -> RamRoutine:
    t = line.split("#", 1)[0].split()
    if not t or t[0] != "ram_routine":
        raise ValueError(f"not a ram_routine line: {line!r}")
    if len(t) >= 5:
        space_name, _, base_tok = t[1].partition(":")
        if space_name not in _SPACES or not base_tok or len(t) > 7:
            raise ValueError(f"ram_routine v2 needs wram|iram|bwram:<base> <MmXn> <hash16> <hexbytes> [entries=...] [exec=<bank>]: {line!r}")
        space, base = _SPACES[space_name], _hex(base_tok) & 0xFFFFFF
        m, x = _mx(t[2])
        if len(t[3]) != 16:
            raise ValueError(f"ram_routine v2 hash must be 16 hex digits: {line!r}")
        h, data = int(t[3], 16), bytes.fromhex(t[4])
        if h != bt.fnv1a64(data):
            raise ValueError(f"ram_routine {base:06X}: hash does not match its bytes")
        if not data or (space == bt.SPACE_WRAM and (base >> 16) not in (0x7E, 0x7F)):
            raise ValueError(f"ram_routine {base:06X} needs bytes and a $7E/$7F base")
        if space != bt.SPACE_WRAM and base + len(data) > _SPACE_BYTES[space]:
            raise ValueError(f"ram_routine {space_name}:{base:06X} runs past the end of {space_name}")
        elist, exec_bank = None, None
        for tok in t[5:]:
            if tok.startswith("entries=") and elist is None:
                elist = tok[len("entries="):]
            elif tok.startswith("exec=") and exec_bank is None:
                exec_bank = _hex(tok[len("exec="):])
                if exec_bank > 0xFF:
                    raise ValueError(f"ram_routine bad exec bank {tok!r}")
            else:
                raise ValueError(f"ram_routine v2 trailing token {tok!r}")
        if exec_bank is not None:
            system = exec_bank < 0x40 or 0x80 <= exec_bank < 0xC0
            low = base >> 16 == 0x7E and (base & 0xFFFF) + len(data) <= 0x2000
            if space != bt.SPACE_WRAM or not ((system and low) or exec_bank == base >> 16):
                raise ValueError(f"ram_routine {base:06X} exec={exec_bank:02X}: the image's bytes do not appear in that bank")
        ebank = base >> 16 if exec_bank is None else exec_bank
        start = (ebank << 16) | (base & 0xFFFF) if space == bt.SPACE_WRAM else base
        entries: List[Tuple[int, int, int]] = []
        for part in (elist.split(",") if elist is not None else ()):
            epc, _, emx = part.partition(":")
            e24 = _hex(epc) & 0xFFFFFF
            em, ex = _mx(emx)
            if not start <= e24 < start + len(data):
                raise ValueError(f"ram_routine entry {part!r} is outside its image")
            entries.append((e24, em, ex))
        return RamRoutine(space, base, data, h, tuple(entries) or ((start, m, x),), exec_bank)
    if len(t) != 4:
        raise ValueError(f"ram_routine needs <pc24> <MmXn> <hexbytes>: {line!r}")
    base = _hex(t[1]) & 0xFFFFFF
    m, x = _mx(t[2])
    data = bytes.fromhex(t[3])
    if not data or (base >> 16) not in (0x7E, 0x7F):
        raise ValueError(f"ram_routine {base:06X} needs bytes in WRAM bank $7E/$7F")
    return RamRoutine(bt.SPACE_WRAM, base, data, bt.fnv1a64(data), ((base, m, x),))


def parse_cfg(text: str) -> List[RamRoutine]:
    """The ram_routine lines of a cfg file, in order (other directives are the analyzer's)."""
    out = []
    for line in text.splitlines():
        body = line.split("#", 1)[0].split()
        if body and body[0] == "ram_routine":
            out.append(parse_line(line))
    return out


@dataclass
class Selection:
    images: List[RamImage] = field(default_factory=list)       # WRAM, I-RAM, BW-RAM
    overlays: List[RamRoutine] = field(default_factory=list)   # interpreted

    def add_to(self, table: bt.BlockTable) -> List[int]:
        """Add every image to the block table; returns the table index of each image (in self.images order)."""
        return [table.add_ram_image(i.space, i.addr, i.data) for i in self.images]

    def image_at(self, pc24: int, space: int = bt.SPACE_WRAM) -> Optional[int]:
        for n, i in enumerate(self.images):
            if i.space == space and i.addr <= pc24 < i.addr + len(i.data):
                return n
        return None


def select(routines: Sequence[RamRoutine]) -> Selection:
    accepted: List[RamRoutine] = []
    overlays: List[RamRoutine] = []
    for r in routines:
        lo, hi = r.base, r.base + len(r.data)
        over = [n for n, a in enumerate(accepted) if a.space == r.space and a.base < hi and lo < a.base + len(a.data)]
        same = [n for n in over if accepted[n].base == r.base and accepted[n].data == r.data]
        if len(same) != len(over):
            overlays.append(r)   # overlaps an image of other bytes or another base: an overlay
            continue
        twin = next((n for n in same if accepted[n].exec_bank == r.exec_bank), None)
        if twin is None:
            accepted.append(r)   # new, or the same bytes run at another bank (a mirror): its own image over the same WRAM range, compiled at its execution address
        else:
            a = accepted[twin]
            merged = list(a.entries) + [e for e in r.entries if e not in a.entries]
            accepted[twin] = RamRoutine(a.space, a.base, a.data, a.hash64, tuple(merged), a.exec_bank)
    imgs = [RamImage(a.space, a.base, a.data, a.hash64, a.entries, a.exec_bank) for sp in _ORDER for a in accepted if a.space == sp]
    return Selection(imgs, overlays)
