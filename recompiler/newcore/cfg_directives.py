"""The cfg directives the new front end reads (designs/frontend.md §6). The analyzer reads every directive that shapes the decode; the front
end reads only those the emitter needs:
- hle_func, hle_spc_upload, hle_dispatch: the function is interpreted in the new core until a helper time contract exists (main, Q3);
- mod_hook, mod_hook_target, entry_hook: a block starts at the site (B41);
- live_operand, mod_operand: the member's immediate is read at run time; the key stays the opcode's (B40);
- brk_rti: the BRK round trip (B30), two members, time from the table.
PCs are 16-bit in the cfg's bank (the analyzer's rule); each is kept with its execution mirror (bank ^ $80; none for WRAM).
Timing-carrying switches (SNESRECOMP_PUBLISH, SNESRECOMP_EMIT_IDLE_SKIP, the region-paced / aot-resume options) are not read.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, Set

from newcore.program import Vectors

_KINDS = {"hle_func": "hle_pcs", "hle_spc_upload": "hle_pcs", "hle_dispatch": "hle_pcs", "mod_hook": "hook_pcs",
          "entry_hook": "hook_pcs", "live_operand": "live_operand", "mod_operand": "mod_operand", "brk_rti": "brk_rti"}


@dataclass
class Directives:
    hle_pcs: Set[int] = field(default_factory=set)
    hook_pcs: Set[int] = field(default_factory=set)
    live_operand: Set[int] = field(default_factory=set)
    mod_operand: Set[int] = field(default_factory=set)
    brk_rti: Set[int] = field(default_factory=set)


def _with_mirror(bank: int, pc16: int) -> Set[int]:
    pc24 = (bank << 16) | pc16
    if bank in (0x7E, 0x7F, 0xFE, 0xFF):
        return {pc24}
    return {pc24, pc24 ^ 0x800000}


def _pc16(tok: str, what: str) -> int:
    t = tok[2:] if tok[:2].lower() == "0x" else tok
    v = int(t, 16)
    if v > 0xFFFF:
        raise ValueError(f"{what} needs a 16-bit PC in this cfg's bank, got {tok!r}")
    return v


def parse_bank_cfg(text: str, bank: int) -> Directives:
    d = Directives()
    for raw in text.splitlines():
        t = raw.split("#", 1)[0].split()
        if not t or t[0] not in _KINDS and t[0] != "mod_hook_target":
            continue
        if len(t) < 2:
            raise ValueError(f"{t[0]} needs a PC: {raw!r}")
        if t[0] == "mod_hook_target":
            if len(t) != 3:
                raise ValueError(f"mod_hook_target needs <hook_pc16> <target_pc16>: {raw!r}")
            d.hook_pcs |= _with_mirror(bank, _pc16(t[1], t[0])) | _with_mirror(bank, _pc16(t[2], t[0]))
            continue
        getattr(d, _KINDS[t[0]]).update(_with_mirror(bank, _pc16(t[1], t[0])))
    return d


def merge(ds: Iterable[Directives]) -> Directives:
    out = Directives()
    for d in ds:
        for f in ("hle_pcs", "hook_pcs", "live_operand", "mod_operand", "brk_rti"):
            getattr(out, f).update(getattr(d, f))
    return out


def vectors_from_rom(rom: bytes, table_offset: int) -> Vectors:
    """Vectors from the 32-byte table at `table_offset` (the analyzer's vector_table_offset for the image's mapping)."""
    w = lambda o: rom[table_offset + o] | rom[table_offset + o + 1] << 8
    return Vectors(reset=w(0x1C), nmi=w(0x0A), irq=w(0x0E), emu_nmi=w(0x1A), emu_irq=w(0x1E), brk=w(0x06))
