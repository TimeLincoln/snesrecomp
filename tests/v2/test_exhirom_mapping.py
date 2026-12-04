"""ExHiROM (map mode $x5) and ExLoROM detection and address mapping on synthetic images."""
import pytest

from snes65816 import (
    ROM_MAP_EXHIROM,
    ROM_MAP_EXLOROM,
    ROM_MAP_SDD1_EXLOROM,
    ROM_MAP_HIROM,
    ROM_MAP_LOROM,
    detect_rom_mapping,
    get_rom_mapping,
    is_rom_address,
    rom_bank_aliases,
    rom_bank_mirror,
    rom_offset,
    set_rom_mapping,
    vector_table_offset,
)
from v2.coverage_profile import canonical_pc


def _image(size, header_at, map_mode, chipset=0x02, rom=None):
    rom = bytearray([0xFF] * size) if rom is None else bytearray(rom)
    rom[header_at + 0x15] = map_mode
    rom[header_at + 0x16] = chipset
    rom[header_at + 0x1C:header_at + 0x20] = bytes([0xCB, 0xED, 0x34, 0x12])
    rom[header_at + 0x3C:header_at + 0x3E] = bytes([0x00, 0x80])
    return bytes(rom)


@pytest.fixture
def exhirom():
    previous = get_rom_mapping()
    set_rom_mapping(ROM_MAP_EXHIROM)
    yield
    set_rom_mapping(previous)


def test_header_at_third_location_selects_exhirom():
    for mode in (0x25, 0x35):
        rom = _image(0x600000, 0x40FFC0, mode)
        assert detect_rom_mapping(rom) == ROM_MAP_EXHIROM
        assert vector_table_offset(rom) == 0x40FFE0


def test_other_map_modes_and_short_images_are_not_exhirom():
    assert detect_rom_mapping(_image(0x600000, 0x40FFC0, 0x21)) != ROM_MAP_EXHIROM
    short = _image(0x410000, 0x40FFC0, 0x25)[:0x410000 - 0x10]
    assert detect_rom_mapping(short) != ROM_MAP_EXHIROM


def test_existing_layouts_keep_their_detection():
    assert detect_rom_mapping(_image(0x400000, 0xFFC0, 0x21)) == ROM_MAP_HIROM
    assert detect_rom_mapping(_image(0x100000, 0x7FC0, 0x20)) == ROM_MAP_LOROM


def test_offsets_follow_address_bit_23(exhirom):
    # Banks with CPU bit 23 set reach the first 4 MiB half.
    assert rom_offset(0xC0, 0x0000) == 0x000000
    assert rom_offset(0xC1, 0x1234) == 0x011234
    assert rom_offset(0x80, 0x8000) == 0x008000
    assert rom_offset(0xFF, 0xFFFF) == 0x3FFFFF
    # Banks with it clear reach the second half.
    assert rom_offset(0x40, 0x0000) == 0x400000
    assert rom_offset(0x7D, 0xFFFF) == 0x7DFFFF
    assert rom_offset(0x00, 0x8000) == 0x408000
    assert rom_offset(0x00, 0xFFC0) == 0x40FFC0
    assert rom_offset(0x3F, 0xFFFF) == 0x7FFFFF
    assert is_rom_address(0xC1, 0x1234)
    assert is_rom_address(0x40, 0x1234)
    assert not is_rom_address(0x01, 0x1234)
    assert not is_rom_address(0x7E, 0x8000)
    assert not is_rom_address(0x7F, 0xFFFF)


def test_aliases_stay_within_one_half(exhirom):
    assert set(rom_bank_aliases(0x00, 0x9000)) == {0x00, 0x40}
    assert set(rom_bank_aliases(0x80, 0x9000)) == {0x80, 0xC0}
    assert rom_bank_aliases(0xC0, 0x1000) == (0xC0,)
    assert rom_bank_aliases(0x00, 0x1000) == ()
    assert rom_bank_aliases(0x7E, 0x9000) == ()
    # XOR $80 reaches different bytes, so it is never an execution mirror.
    for bank in (0x00, 0x3F, 0x80, 0xC0, 0xFF):
        assert rom_bank_mirror(bank) is None


def test_coverage_key_keeps_the_half(exhirom):
    low = canonical_pc(0x009000, "exhirom")
    assert low == canonical_pc(0x409000, "exhirom") == 0x409000
    high = canonical_pc(0x809000, "exhirom")
    assert high == canonical_pc(0xC09000, "exhirom") == 0xC09000
    assert low != high


@pytest.fixture
def exlorom():
    previous = get_rom_mapping()
    set_rom_mapping(ROM_MAP_EXLOROM)
    yield
    set_rom_mapping(previous)


def test_second_half_lorom_header_selects_exlorom():
    for mode in (0x20, 0x30, 0x22):
        rom = _image(0x600000, 0x407FC0, mode)
        assert detect_rom_mapping(rom) == ROM_MAP_EXLOROM
        assert vector_table_offset(rom) == 0x407FE0
    # A normal-location header alongside it does not change the answer.
    both = _image(0x600000, 0x407FC0, 0x20, rom=_image(0x600000, 0x7FC0, 0x20))
    assert detect_rom_mapping(both) == ROM_MAP_EXLOROM


def test_exlorom_is_not_confused_with_sdd1_or_other_layouts():
    # S-DD1 board (map $22, coprocessor 4) keeps its own bank-switched map,
    # even with a clean LoROM-looking block at $407FC0.
    sdd1 = _image(0x600000, 0x7FC0, 0x22, chipset=0x45)
    assert detect_rom_mapping(sdd1) == ROM_MAP_SDD1_EXLOROM
    both = _image(0x600000, 0x407FC0, 0x20, rom=sdd1)
    assert detect_rom_mapping(both) == ROM_MAP_SDD1_EXLOROM
    # The S-DD1 signature at $407FC0 is not an ExLoROM header.
    other = _image(0x600000, 0x407FC0, 0x22, chipset=0x45,
                   rom=_image(0x600000, 0x7FC0, 0x20))
    assert detect_rom_mapping(other) != ROM_MAP_EXLOROM
    # HiROM-type map mode there, short images and <= 4 MiB are not ExLoROM.
    assert detect_rom_mapping(_image(0x600000, 0x407FC0, 0x21)) != ROM_MAP_EXLOROM
    short = _image(0x408000, 0x407FC0, 0x20)[:0x408000 - 0x10]
    assert detect_rom_mapping(short) != ROM_MAP_EXLOROM
    assert detect_rom_mapping(_image(0x400000, 0x7FC0, 0x20)) == ROM_MAP_LOROM
    # An ExHiROM image is not taken for ExLoROM.
    assert detect_rom_mapping(_image(0x600000, 0x40FFC0, 0x25)) == ROM_MAP_EXHIROM


def test_exlorom_offsets_follow_address_bit_23(exlorom):
    assert rom_offset(0x80, 0x8000) == 0x000000
    assert rom_offset(0x81, 0x8000) == 0x008000
    assert rom_offset(0xFF, 0xFFFF) == 0x3FFFFF
    assert rom_offset(0x00, 0x8000) == 0x400000
    assert rom_offset(0x01, 0x8000) == 0x408000
    assert rom_offset(0x00, 0xFFC0) == 0x407FC0
    assert rom_offset(0x7D, 0xFFFF) == 0x400000 + 0x7D * 0x8000 + 0x7FFF
    assert is_rom_address(0x00, 0x8000)
    assert is_rom_address(0x70, 0x8000)
    assert not is_rom_address(0x00, 0x7FFF)
    assert not is_rom_address(0x7E, 0x8000)
    assert not is_rom_address(0x7F, 0xFFFF)


def test_exlorom_banks_are_not_mirrors_or_aliases(exlorom):
    for bank in (0x00, 0x3F, 0x80, 0xBF, 0xC0, 0xFF):
        assert rom_bank_mirror(bank) is None
    assert rom_bank_aliases(0x00, 0x9000) == (0x00,)
    assert rom_bank_aliases(0x80, 0x9000) == (0x80,)
    assert canonical_pc(0x809000, "exlorom") == 0x809000
    assert canonical_pc(0x009000, "exlorom") == 0x009000
