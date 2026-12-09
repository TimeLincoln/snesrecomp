"""The per-game block table of the compiled tier, generator side (spec 5.4, 8.1, 8.3; runtime: runner/src/core/core_block_table.h).

A block is a list of members {shape_id, pc, runtime-extras mask} plus its source: an AOT ROM block, or a block inside a RAM image keyed by
(space, base, FNV-1a 64 of the bytes). Offsets and edges are NOT part of the format: the runtime composes them from the device's shape table
of the active timing model (qm_block_compose_edges), so the same table serves every model and every behavior/timing pair. The writer emits C
(a QmBlockTable and its arrays) compiled with the game's generated code; the runtime validates it at load (core_block_table_validate_models).

Shape ids are 65816 keys (shape65.h S65_KEY): opcode | mode << 8 | class << 11 | static_extras << 16. A member's runtime extras are the
extras only known at execution (DL, CROSS, TAKEN); a branch the compiler resolved carries TAKEN in the key's static extras instead.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

VERSION = 1

# shape65.h
CLS_INSN, CLS_IRQ, CLS_NMI, CLS_WAI_IDLE, CLS_STP_IDLE = range(5)
X_DL, X_CROSS, X_TAKEN, X_IRQ = 1, 2, 4, 8
RUNTIME_EXTRAS = X_DL | X_CROSS | X_TAKEN
MODES = 5            # aot_shape_mode: 0 emulation, 1..4 native M/X

# core_block_table.h QmRamSpace
SPACE_WRAM, SPACE_SA1_IRAM, SPACE_SA1_BWRAM, SPACE_CART_RAM = range(4)
_SPACE_NAMES = ("QM_RAM_SPACE_WRAM", "QM_RAM_SPACE_SA1_IRAM", "QM_RAM_SPACE_SA1_BWRAM", "QM_RAM_SPACE_CART_RAM")

MAX_MEMBERS = 0xFFFF  # QmBlockDef.member_count is uint16


def s65_key(op: int, mode: int, cls: int = CLS_INSN, static_extras: int = 0) -> int:
    return (op & 0xFF) | (mode << 8) | (cls << 11) | (static_extras << 16)


def mode_of(*, e: bool, m: bool, x: bool) -> int:
    """aot_shape_mode (aot_cycle_shapes.h)."""
    return 0 if e else 1 + (0 if m else 2) + (0 if x else 1)


def fnv1a64(data: bytes) -> int:
    h = 0xCBF29CE484222325
    for b in data:
        h ^= b
        h = (h * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def check_key(key: int) -> None:
    op, mode, cls, xs = key & 0xFF, (key >> 8) & 7, (key >> 11) & 31, key >> 16
    if not (0 <= key <= 0xFFFFFFFF) or mode >= MODES or cls > CLS_STP_IDLE or xs & ~(RUNTIME_EXTRAS | X_IRQ):
        raise ValueError(f"not a 65816 shape key: 0x{key:X} (op {op:02X} mode {mode} class {cls} extras {xs:X})")


@dataclass(frozen=True)
class Member:
    shape_id: int
    pc: int
    rt_extras: int = 0


@dataclass(frozen=True)
class RamImage:
    space: int
    base: int
    length: int
    fnv1a64: int


@dataclass
class Block:
    members: Tuple[Member, ...]
    image: Optional[int] = None      # index into BlockTable.images; None: AOT ROM


@dataclass
class BlockTable:
    shape_table: str = "65816"
    blocks: List[Block] = field(default_factory=list)
    images: List[RamImage] = field(default_factory=list)
    _image_index: Dict[Tuple[int, int, int, int], int] = field(default_factory=dict)

    def add_ram_image(self, space: int, base: int, data: bytes) -> int:
        """The image's index; an equal key (space, base, length, hash) is the same image."""
        if space not in range(len(_SPACE_NAMES)) or not (0 <= base <= 0xFFFFFF) or not data or base + len(data) > 0x1000000:
            raise ValueError(f"bad RAM image: space {space} base 0x{base:X} length {len(data)}")
        img = RamImage(space, base, len(data), fnv1a64(data))
        k = (img.space, img.base, img.length, img.fnv1a64)
        if k not in self._image_index:
            self._image_index[k] = len(self.images)
            self.images.append(img)
        return self._image_index[k]

    def _check_members(self, members: Sequence[Member]) -> Tuple[Member, ...]:
        if not members:
            raise ValueError("a block has at least one member")
        if len(members) > MAX_MEMBERS:
            raise ValueError(f"{len(members)} members: over {MAX_MEMBERS}")
        for m in members:
            check_key(m.shape_id)
            if not (0 <= m.pc <= 0xFFFFFF):
                raise ValueError(f"pc 0x{m.pc:X} is not a 24-bit address")
            if m.rt_extras & ~RUNTIME_EXTRAS:
                raise ValueError(f"runtime extras 0x{m.rt_extras:X}: only DL, CROSS, TAKEN are known at execution")
        return tuple(members)

    def add_rom_block(self, members: Sequence[Member]) -> int:
        self.blocks.append(Block(self._check_members(members)))
        return len(self.blocks) - 1

    def add_ram_block(self, image: int, members: Sequence[Member]) -> int:
        if not (0 <= image < len(self.images)):
            raise ValueError(f"no RAM image {image}")
        ms = self._check_members(members)
        img = self.images[image]
        for m in ms:
            if not (img.base <= m.pc < img.base + img.length):
                raise ValueError(f"member pc 0x{m.pc:06X} outside its image 0x{img.base:06X}+{img.length}")
        self.blocks.append(Block(ms, image))
        return len(self.blocks) - 1


def write_c(table: BlockTable, symbol: str, *, check: bool = True) -> str:
    """The table as C: `const QmBlockTable <symbol>`. Deterministic (same table, same text). `check=False` skips the key check (tests that
    want the runtime validator to see a bad key)."""
    if check:
        for b in table.blocks:
            table._check_members(b.members)
    p = f"k_{symbol}"
    out = [f"/* generated by recompiler/newcore/block_table.py: the block table {symbol} (format version {VERSION}). Members only: the runtime",
           " * composes the rest from the active model's shape table. */",
           '#include "core_block_table.h"', ""]
    members: List[str] = []
    defs: List[str] = []
    imgs: List[str] = []
    first = 0
    for b in table.blocks:
        for m in b.members:
            members.append(f"  {{ 0x{m.shape_id:08X}u, 0x{m.pc:06X}u, {m.rt_extras}u }},")
        if b.image is None:
            defs.append(f"  {{ QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, &{p}_member[{first}], {len(b.members)} }},")
            imgs.append("QM_BT_NO_IMAGE")
        else:
            img = table.images[b.image]
            defs.append(f"  {{ QM_BLK_RAM_IMAGE, QM_BLKV_NO_WRITE_SEEN, {img.length}u, &{p}_member[{first}], {len(b.members)} }},")
            imgs.append(f"{b.image}u")
        first += len(b.members)
    out.append(f"static const QmBlockMember {p}_member[{max(1, len(members))}] = {{")
    out += members or ["  { 0, 0, 0 },"]
    out.append("};")
    out.append(f"static const QmBlockDef {p}_block[{max(1, len(defs))}] = {{")
    out += defs or ["  { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, 0, 0 },"]
    out.append("};")
    out.append(f"static const uint32_t {p}_block_image[{max(1, len(imgs))}] = {{ {', '.join(imgs) or 'QM_BT_NO_IMAGE'} }};")
    out.append(f"static const QmRamImageKey {p}_image[{max(1, len(table.images))}] = {{")
    out += [f"  {{ {_SPACE_NAMES[i.space]}, 0x{i.base:06X}u, {i.length}u, 0x{i.fnv1a64:016X}ull }}," for i in table.images] or ["  { 0, 0, 0, 0 },"]
    out.append("};")
    out.append(f"const QmBlockTable {symbol} = {{ {VERSION}u, \"{table.shape_table}\", {p}_block, {p}_block_image, {len(table.blocks)}u, "
               f"{p}_image, {len(table.images)}u, {p}_member, {len(members)}u }};")
    return "\n".join(out) + "\n"
