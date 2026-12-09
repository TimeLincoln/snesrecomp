"""The cfg directives the new front end reads (recompiler/newcore/cfg_directives.py; designs/frontend.md §6). Only the emitter-side ones:
hle_func / hle_spc_upload / hle_dispatch (interpreted until a helper time contract exists, main Q3), mod_hook / mod_hook_target /
entry_hook (block starts), live_operand / mod_operand (member flags), brk_rti (sites). Everything else is the analyzer's. Timing-carrying
switches are not read at all. Synthetic cfg text."""
import pytest

from newcore import cfg_directives as cd

CFG = """bank = 00
func Reset 8000
hle_func 9000 my_helper
hle_spc_upload 9100 live
hle_dispatch 9200 my_dispatch   # comment
mod_hook 8100 hook_fn
mod_hook_target 8100 8120
entry_hook 8200 observe_fn
live_operand 8300
mod_operand 8310
brk_rti 8400
"""


def test_reads_the_emitter_side_directives_with_mirrors():
    d = cd.parse_bank_cfg(CFG, bank=0x00)
    both = lambda pc: {pc, pc | 0x800000}
    assert d.hle_pcs == both(0x9000) | both(0x9100) | both(0x9200)
    assert d.hook_pcs == both(0x8100) | both(0x8120) | both(0x8200)
    assert d.live_operand == both(0x8300) and d.mod_operand == both(0x8310) and d.brk_rti == both(0x8400)


def test_wram_and_hirom_banks():
    d = cd.parse_bank_cfg("bank = 7E\nlive_operand 2000\n", bank=0x7E)
    assert d.live_operand == {0x7E2000}                          # WRAM has no mirror
    d = cd.parse_bank_cfg("bank = C0\nlive_operand 2000\n", bank=0xC0)
    assert d.live_operand == {0xC02000, 0x402000}


def test_merge_and_refusals():
    d = cd.merge([cd.parse_bank_cfg("hle_func 9000 f\n", bank=0), cd.parse_bank_cfg("hle_func 9000 g\n", bank=1)])
    assert d.hle_pcs == {0x009000, 0x809000, 0x019000, 0x819000}
    with pytest.raises(ValueError):
        cd.parse_bank_cfg("mod_hook 18100 f\n", bank=0)          # not a 16-bit pc in this bank
    with pytest.raises(ValueError):
        cd.parse_bank_cfg("live_operand\n", bank=0)


def test_vectors_from_the_table():
    tbl = bytearray(0x20)
    for off, v in ((0x06, 0x8123), (0x0A, 0x8040), (0x0E, 0x8050), (0x1A, 0x8060), (0x1C, 0x8000), (0x1E, 0x8070)):
        tbl[off], tbl[off + 1] = v & 0xFF, v >> 8
    rom = bytes(0x7FE0) + bytes(tbl)
    v = cd.vectors_from_rom(rom, 0x7FE0)
    assert (v.brk, v.nmi, v.irq, v.emu_nmi, v.reset, v.emu_irq) == (0x8123, 0x8040, 0x8050, 0x8060, 0x8000, 0x8070)
