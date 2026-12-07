"""The SA-1 compile target (designs/sa1-compile.md): memory map, Super MMC offsets, entry discovery, generated code, edge diff tool."""
import pathlib
import re
import sys

import _helpers  # noqa: F401  (puts recompiler/ on sys.path)

import snes65816 as d
from v2 import sa1_target as t

REPO = pathlib.Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(REPO / "tools"))

SA1_C = (REPO / "runner/src/snes/sa1.c").read_text()

FORBIDDEN = ("RecompStackPush", "_hrv", "cpu_region_speed", "interp_tier", "cpu_add_aot_master_cycles",
             "cpu_aot_", "cpu->cycles", "cpu->master_cycles", "WatchdogCheck")


def _rom(blobs, size=0x10000):
    rom = bytearray(size)
    for pc, blob in blobs.items():
        rom[pc - 0x8000:pc - 0x8000 + len(blob)] = blob
    return bytes(rom)


def _insn(hex_bytes, pc=0x8000, m=1, x=1):
    insn = d.decode_insn(bytes.fromhex(hex_bytes), 0, pc, 0, m, x)
    assert insn is not None, hex_bytes
    insn.m_flag, insn.x_flag = m, x
    return insn


def test_address_classes_use_the_masks_of_sa1_c():
    for expr in ("(address & 0x408000u) == 0x008000u", "(address & 0xc00000u) == 0xc00000u",
                 "(address & 0x40e000u) == 0x006000u", "(address & 0xe00000u) == 0x400000u",
                 "(address & 0xf00000u) == 0x600000u", "(address & 0x40f800u) == 0x000000u",
                 "(address & 0x40f800u) == 0x003000u"):
        assert expr in SA1_C, expr
    assert t.classify(0x008000) == "rom" and t.classify(0xC01234) == "rom"
    assert t.classify(0x006000) == "bwram" and t.classify(0x400000) == "bwram" and t.classify(0x600000) == "bwram"
    assert t.classify(0x000010) == "iram" and t.classify(0x003000) == "iram"
    assert t.classify(0x002200) == "reg" and t.classify(0x802300) == "reg"
    assert t.classify(0x7E0000) == "other"


def test_super_mmc_offsets():
    size = 0x400000
    assert t.rom_offset(0x00, 0x8000, size) == 0
    assert t.rom_offset(0x01, 0x8000, size) == 0x8000
    assert t.rom_offset(0x80, 0x8000, size) == 0x200000            # the $80+ half of the logical window
    assert t.rom_offset(0xC0, 0x1234, size) == 0x1234               # CXB = 0
    assert t.rom_offset(0xD0, 0x0000, size) == 0x100000             # DXB = 1 at reset
    assert t.rom_offset(0xD0, 0x0000, size, t.Sa1Mmc(bank_select=(0, 3, 2, 3))) == 0x300000
    # a switched low window: bank_mode[0] makes bank $00-$1F follow CXB
    assert t.rom_offset(0x00, 0x8000, size, t.Sa1Mmc(bank_select=(5, 1, 2, 3), bank_mode=(True, False, False, False))) == 0x500000
    assert t.rom_offset(0x00, 0x1000, size) is None                 # not ROM
    assert t.rom_offset(0xC0, 0x0000, 0x10000) == 0                 # mirrored into a small image


def test_discovery_follows_flags_calls_and_branches():
    rom = _rom({0x8000: bytes.fromhex("C230 A90100 201080 D002 EA 60 60".replace(" ", "")),
                0x8010: bytes.fromhex("E220 60")})
    found = t.discover(rom, [(0x008000, 1, 1)])
    keys = set(found)
    assert (0x008000, 1, 1) in keys                 # REP #$30
    assert (0x008002, 0, 0) in keys                 # LDA #$0001 is 3 bytes: the decoder knew M=0
    assert (0x008005, 0, 0) in keys and (0x008008, 0, 0) in keys
    assert (0x00800A, 0, 0) in keys and (0x00800B, 0, 0) in keys and (0x00800C, 0, 0) in keys   # fall-through, RTS, branch target
    assert (0x008010, 0, 0) in keys                 # the JSR target, entered with the caller's widths
    assert (0x008012, 1, 0) in keys                 # after SEP #$20: M=1, X=0
    assert all(k[0] != 0x00800D for k in keys)      # nothing past the returns


def test_discovery_continues_past_xce_but_does_not_compile_it():
    rom = _rom({0x8000: bytes.fromhex("78 18 FB C2 30 EA 60".replace(" ", ""))})
    found = t.discover(rom, [(0x008000, 1, 1)])
    assert (0x008002, 1, 1) not in found            # XCE itself is the interpreter's
    assert (0x008003, 1, 1) in found and any(k[0] == 0x008005 for k in found)


def test_vector_writes_are_found_in_scpu_code():
    seq = [_insn("A9 00 81", m=0), _insn("8D 03 22", m=0), _insn("A9 00 82", m=0), _insn("8D 05 22", m=0),
           _insn("A9 00 83", m=0), _insn("8D 07 22", m=0)]
    assert t.find_vector_writes(seq) == {"reset": 0x8100, "nmi": 0x8200, "irq": 0x8300}
    # 8-bit pairs, and a constant lost to an instruction that changes A
    eight = [_insn("A9 00", m=1), _insn("8D 03 22"), _insn("A9 81", m=1), _insn("8D 04 22")]
    assert t.find_vector_writes(eight) == {"reset": 0x8100}
    lost = [_insn("A9 00 81", m=0), _insn("1A", m=0), _insn("8D 03 22", m=0)]
    assert t.find_vector_writes(lost) == {}


def test_cfg_entries_and_vector_seeds():
    seeds = t.parse_sa1_entries(["# comment", "sa1_entry 00:8123 0 1", "other 1 2", "sa1_entry $018000"])
    assert seeds == [(0x008123, 0, 1), (0x018000, 1, 1)]
    vs = t.vector_seeds({"reset": 0x8000, "irq": 0x9000})
    assert (0x008000, 1, 1) in vs and len([s for s in vs if s[0] == 0x009000]) == 4


def _fn(source, name):
    m = re.search(r"static uint32_t " + name + r"\(Sa1C \*S\) \{.*?\n\}", source, re.S)
    assert m, name
    return m.group(0)


def test_generated_instructions():
    # LDA abs,X (8-bit): index page cross, a read, falls through
    lda = t.emit_instruction(_insn("BD 00 30"), 1, 1)
    assert "static uint32_t sa1c_i_008000_11(Sa1C *S)" in lda and "SA1C_X_CROSS" in lda
    assert "cpu_read8(" in lda and "return 0x008003u;" in lda
    # STA dp: direct-page penalty, a write
    sta = t.emit_instruction(_insn("85 10"), 1, 1)
    assert "SA1C_X_DL" in sta and "cpu_write8(" in sta and "return 0x008002u;" in sta
    # INC dp,X: read-modify-write
    inc = t.emit_instruction(_insn("F6 10"), 1, 1)
    assert "cpu_read8(" in inc and "cpu_write8(" in inc and "SA1C_X_DL" in inc
    # BNE: taken extra and both targets (target = pc + 2 + 2)
    bne = t.emit_instruction(_insn("D0 02"), 1, 1)
    assert "SA1C_X_TAKEN" in bne and "return 0x008004u;" in bne and "return 0x008002u;" in bne
    # BRA: always taken
    bra = t.emit_instruction(_insn("80 10"), 1, 1)
    assert "SA1C_X_TAKEN" in bra and "return 0x008012u;" in bra
    # JSR abs: pushes the address of its last byte (pc + 2), goes to the target
    jsr = t.emit_instruction(_insn("20 10 80"), 1, 1)
    assert "cpu_write16(" in jsr and "0x8002u" in jsr and "return 0x008010u;" in jsr
    # JSL: bank byte, then the address; the target is the long operand
    jsl = t.emit_instruction(_insn("22 34 92 05"), 1, 1)
    assert "cpu_write8(" in jsl and "cpu_write16(" in jsl and "0x8003u" in jsl and "return 0x059234u;" in jsl
    # RTS: pull, +1, same bank
    rts = t.emit_instruction(_insn("60"), 1, 1)
    assert "cpu_read16(" in rts and "+ 1)" in rts
    # RTI pulls P, then PC, then the bank
    rti = t.emit_instruction(_insn("40"), 1, 1)
    assert rti.count("cpu_read8(") == 2 and "cpu_read16(" in rti and "cpu_p_to_mirrors" in rti
    # JMP (abs,X) reads its pointer in the program bank; JMP (abs) in bank 0
    assert "cpu_read16(cpu, cpu->PB," in t.emit_instruction(_insn("7C 00 90"), 1, 1)
    assert "cpu_read16(cpu, 0x00," in t.emit_instruction(_insn("6C 00 90"), 1, 1)
    # PHA, PLP, PHK
    assert "cpu_write8(" in t.emit_instruction(_insn("48"), 1, 1)
    assert "cpu_read8(" in t.emit_instruction(_insn("28"), 1, 1)
    assert "cpu_write8(" in t.emit_instruction(_insn("4B"), 1, 1)


def test_wait_loop_instructions():
    # LDA $2301 / BEQ back: a register read and a branch
    rom = _rom({0x8000: bytes.fromhex("AD0123 F0FB 60".replace(" ", ""))})
    found = t.discover(rom, [(0x008000, 1, 1)])
    assert (0x008000, 1, 1) in found and (0x008003, 1, 1) in found and (0x008005, 1, 1) in found
    src = t.emit_instruction(found[(0x008000, 1, 1)], 1, 1)
    assert "0x2301" in src


def test_no_scpu_runtime_names_in_output():
    rom = _rom({0x8000: bytes.fromhex("C230 A90100 201080 D002 EA 60 60 60".replace(" ", "")),
                0x8010: bytes.fromhex("E220 BD0030 9510 F610 48 68 60".replace(" ", ""))})
    files = t.generate(rom, [(0x008000, 1, 1)])
    assert "sa1c_gen_table.c" in files and "sa1c_gen_000.c" in files
    for name, text in files.items():
        for bad in FORBIDDEN:
            assert bad not in text, (name, bad)
        assert "sa1c_target.h" in text


def test_output_is_deterministic_and_table_sorted():
    rom = _rom({0x8000: bytes.fromhex("C230 A90100 201080 D002 EA 60 60".replace(" ", "")), 0x8010: bytes.fromhex("E220 60")})
    a = t.generate(rom, [(0x008000, 1, 1)])
    b = t.generate(rom, [(0x008000, 1, 1)])
    assert a == b
    rows = re.findall(r"\{0x([0-9A-F]{6})u, 0x[0-9A-F]{6}u, (\d), (\d), 0x", a["sa1c_gen_table.c"])
    keys = [(int(pc, 16), int(m), int(x)) for pc, m, x in rows]
    assert keys == sorted(keys) and len(keys) == len(set(keys)) and keys
    assert "Sa1cTable s_table = {1u," in a["sa1c_gen_table.c"]


def test_entry_records_the_rom_offset_of_its_bytes():
    rom = _rom({0x8000: bytes.fromhex("EA 60")})
    files = t.generate(rom, [(0x008000, 1, 1)])
    assert "{0x008000u, 0x000000u, 1, 1, 0xEA, 1," in files["sa1c_gen_table.c"]


def test_edge_diff_tool(tmp_path):
    import sa1_edge_diff as ed
    a, b = tmp_path / "a", tmp_path / "b"
    line = "1 008000 100 0001 0000 0000 01FF 0000 00 34 0 0 0123456789abcdef 0"
    a.write_text(line + "\n2 008001 104 0001 0000 0000 01FF 0000 00 34 0 0 0123456789abcdef 0\n")
    b.write_text(line + "\n2 008001 106 0001 0000 0000 01FF 0000 00 34 0 0 0123456789abcdef 0\n")
    status, text = ed.compare(str(a), str(b))
    assert status == 1 and "clock" in text and "line 2" in text
    b.write_text(a.read_text())
    assert ed.compare(str(a), str(b))[0] == 0
    b.write_text(line + "\n")
    assert ed.compare(str(a), str(b))[0] == 2
