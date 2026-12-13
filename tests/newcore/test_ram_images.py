"""RAM images of the new front end (recompiler/newcore/ram_images.py; designs/frontend.md §4, spec 8.1): `ram_routine` lines parsed with
the analyzer's rules, the analyzer's selection rule (first wins, same base and bytes merge, overlaps are overlays), keys (space, base,
length, FNV-1a 64), order WRAM, I-RAM, BW-RAM, only WRAM compiled. The analyzer is the oracle for parsing and selection."""
import pytest

from newcore import block_table as bt
from newcore import ram_images as ri

import synth

BYTES = "a901851060eaea"                       # LDA #$01; STA $10; RTS; NOP; NOP
H = "bdab16dd8ea128b2"                         # FNV-1a 64 of BYTES (the analyzer's own test vector)


def test_parse_v2_and_v1():
    r = ri.parse_line(f"ram_routine wram:7E2000 M1X1 {H} {BYTES} entries=7E2000:M1X1,7E2004:M1X0")
    assert (r.space, r.base, r.data, r.hash64) == (bt.SPACE_WRAM, 0x7E2000, bytes.fromhex(BYTES), int(H, 16))
    assert r.entries == ((0x7E2000, 1, 1), (0x7E2004, 1, 0))
    r = ri.parse_line(f"ram_routine iram:0000A4 M1X1 {H} {BYTES}")
    assert (r.space, r.base, r.entries) == (bt.SPACE_SA1_IRAM, 0xA4, ((0xA4, 1, 1),))
    r = ri.parse_line("ram_routine 7E3000 M0X1 a9018510")                       # v1: one entry, hash computed
    assert (r.base, r.entries, r.hash64) == (0x7E3000, ((0x7E3000, 0, 1),), bt.fnv1a64(bytes.fromhex("a9018510")))


def test_exec_bank():
    """exec=<bank> (designs/core-capture.md G4): the image runs at its WRAM mirror in that bank; entries are execution addresses there,
    the image's address (block table, tracked range) is the execution address, its identity stays the WRAM base."""
    r = ri.parse_line(f"ram_routine wram:7E0100 M1X1 {H} {BYTES} entries=000100:M1X1,000104:M1X0 exec=00")
    assert (r.base, r.exec_bank, r.entries) == (0x7E0100, 0x00, ((0x000100, 1, 1), (0x000104, 1, 0)))
    r2 = ri.parse_line(f"ram_routine wram:7E0100 M1X1 {H} {BYTES} exec=80")
    assert r2.entries == ((0x800100, 1, 1),)
    sel = ri.select([r])
    assert sel.images[0].addr == 0x000100 and sel.image_at(0x000104) == 0 and sel.image_at(0x7E0104) is None
    both = ri.select([r, r2])                                                    # the same WRAM bytes at another bank: an image of its own (one compiled copy per execution bank)
    assert both.overlays == [] and [i.addr for i in both.images] == [0x000100, 0x800100]
    assert both.image_at(0x000104) == 0 and both.image_at(0x800104) == 1
    assert len({i.key for i in both.images}) == 1                                # one identity (space, base, length, hash): the tracked WRAM range is the same
    r3 = ri.parse_line(f"ram_routine wram:7E0100 M1X1 {H} {BYTES} entries=000104:M1X0,000100:M1X1 exec=00")
    merged = ri.select([r, r2, r3])                                              # a third line at the first bank merges into the first image, not into the other
    assert len(merged.images) == 2 and merged.images[0].entries == r.entries and merged.overlays == []
    odd = r.data[:-1] + b"\xff"
    other = ri.RamRoutine(r.space, r.base, odd, ri.bt.fnv1a64(odd), ((0x000100, 1, 1),), 0x00)
    assert ri.select([r, r2, other]).overlays == [other]                          # other bytes over the range: still an overlay


@pytest.mark.parametrize("line", [
    f"ram_routine wram:7E3000 M1X1 {H} {BYTES} exec=00",                          # not in the low 8 KiB of bank $7E
    f"ram_routine wram:7F0100 M1X1 {H} {BYTES} exec=80",                          # bank $7F has no mirror
    f"ram_routine wram:7E0100 M1X1 {H} {BYTES} exec=40",                          # not a system bank
    f"ram_routine wram:7E0100 M1X1 {H} {BYTES} entries=7E0100:M1X1 exec=00",      # entry not at the execution bank
    f"ram_routine wram:7E0100 M1X1 {H} {BYTES} exec=00 exec=00",                  # twice
])
def test_exec_refusals(line):
    with pytest.raises(ValueError):
        ri.parse_line(line)


@pytest.mark.parametrize("line", [
    f"ram_routine wram:7E2000 M1X1 00112233445566ff {BYTES}",                     # hash does not match the bytes
    f"ram_routine wram:002000 M1X1 {H} {BYTES}",                                  # WRAM base not in $7E/$7F
    f"ram_routine iram:0007FC M1X1 {H} {BYTES}",                                  # runs past the end of I-RAM
    f"ram_routine wram:7E2000 M1X1 0011 {BYTES}",                                 # hash not 16 digits
    f"ram_routine wram:7E2000 M1X1 {H} {BYTES} entries=7E3000:M1X1",              # entry outside its image
    f"ram_routine wram:7E2000 M2X1 {H} {BYTES}",                                  # bad variant
    "ram_routine 002000 M1X1 a901",                                               # v1 outside WRAM
])
def test_refusals(line):
    with pytest.raises(ValueError):
        ri.parse_line(line)


def _set():
    other = bytes.fromhex("eaeaeaeaeaea60")
    return [ri.parse_line(f"ram_routine wram:7E2000 M1X1 {H} {BYTES} entries=7E2000:M1X1"),
            ri.parse_line(f"ram_routine bwram:000100 M1X1 {H} {BYTES}"),
            ri.parse_line(f"ram_routine wram:7E2000 M1X1 {H} {BYTES} entries=7E2004:M1X0"),                 # same image: entries merge
            ri.parse_line(f"ram_routine wram:7E2003 M1X1 {bt.fnv1a64(other):016x} {other.hex()}"),        # overlaps, other bytes: overlay
            ri.parse_line(f"ram_routine iram:000000 M1X1 {H} {BYTES}"),
            ri.parse_line(f"ram_routine wram:7F0000 M0X0 {H} {BYTES}")]


def test_selection_order_and_keys():
    sel = ri.select(_set())
    assert [(i.space, i.base) for i in sel.images] == [(bt.SPACE_WRAM, 0x7E2000), (bt.SPACE_WRAM, 0x7F0000),
                                                        (bt.SPACE_SA1_IRAM, 0), (bt.SPACE_SA1_BWRAM, 0x100)]
    assert sel.images[0].entries == ((0x7E2000, 1, 1), (0x7E2004, 1, 0))
    assert [(o.base, o.space) for o in sel.overlays] == [(0x7E2003, bt.SPACE_WRAM)]
    assert [i.compiled for i in sel.images] == [True, True, False, False]
    assert sel.images[0].key == (bt.SPACE_WRAM, 0x7E2000, 7, int(H, 16))
    t = bt.BlockTable()
    idx = sel.add_to(t)
    assert idx == [0, 1, 2, 3] and [i.fnv1a64 for i in t.images] == [int(H, 16)] * 4
    assert sel.image_at(0x7E2005) == 0 and sel.image_at(0x7E2007) is None and sel.image_at(0x7F0000) == 1


def test_parse_cfg_text_takes_only_ram_routine_lines():
    text = f"bank = 00\nfunc Reset 8000\n# comment\nram_routine wram:7E2000 M1X1 {H} {BYTES}  # trailing comment\n"
    assert [r.base for r in ri.parse_cfg(text)] == [0x7E2000]


@pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")
def test_selection_matches_the_analyzer(tmp_path):
    """The analyzer decodes exactly the selected WRAM images' entries: a node per entry of an accepted image, none for an overlay's."""
    rom = synth.lorom({0x8000: bytes([0x80, 0xFE])})                             # BRA self
    lines = [f"ram_routine wram:7E2000 M1X1 {H} {BYTES} entries=7E2000:M1X1",
             f"ram_routine wram:7E2000 M1X1 {H} {BYTES} entries=7E2004:M1X0",
             "ram_routine wram:7E2003 M1X1 %016x eaea60" % bt.fnv1a64(bytes.fromhex("eaea60"))]
    man = synth.analyze(tmp_path, rom, files={"ram_images.cfg": "\n".join(lines) + "\n"})
    ram_nodes = sorted(k for k in man["nodes"] if k.startswith("7E"))
    sel = ri.select([ri.parse_line(x) for x in lines])
    want = sorted(f"{pc:06X}:M{m}X{x}" for img in sel.images if img.compiled for pc, m, x in img.entries)
    assert ram_nodes == want and not any(k.startswith("7E2003") for k in man["nodes"])
