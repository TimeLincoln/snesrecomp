"""The SA-1 compile target (designs/sa1-compile.md): memory map, Super MMC offsets, entry discovery, generated code, edge diff tool."""
import pathlib
import re
import sys

import _helpers  # noqa: F401  (puts recompiler/ on sys.path)

import snes65816 as d
from v2 import sa1_shapes, sa1_target as t

REPO = pathlib.Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(REPO / "tools"))

SA1_C = (REPO / "runner/src/snes/sa1.c").read_text()

FORBIDDEN = ("RecompStackPush", "_hrv", "cpu_region_speed", "interp_tier", "cpu_add_aot_master_cycles",
             "cpu_aot_", "cpu->cycles", "cpu->master_cycles", "WatchdogCheck", "cpu_read8_paced", "cpu_write8_paced")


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
    assert t.rom_offset(0x00, 0x8000, size, t.Sa1Mmc(bank_select=(3, 1, 2, 3), bank_mode=(True, False, False, False))) == 0x300000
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



# A hand-made shape table (the generator reads the interpreter's own through tools/sa1c/shapes_dump.c): `OP MODES MASK EXTRAS : cycles`,
# MODES lists the M/X modes (1 M1X1, 2 M1X0, 3 M0X1, 4 M0X0) the line holds for.
_SHAPE_LINES = """
EA 1234 0 0 : F I
E8 1234 0 0 : F I
AA 1234 0 0 : F I
18 1234 0 0 : F I
C8 1234 0 0 : F I
1A 1234 0 0 : F I
3A 1234 0 0 : F I
58 1234 0 0 : F I
78 1234 0 0 : F I
28 1234 0 0 : F I I Sr0
C2 1234 0 0 : F A1 I
E2 1234 0 0 : F A1 I
A9 12 0 0 : F A1
A9 34 0 0 : F A1 A2
AD 12 0 0 : F A1 A2 Dr0
AD 34 0 0 : F A1 A2 Dr0l Dr0h
BD 13 2 0 : F A1 A2 Dr0
BD 13 2 2 : F A1 A2 I Dr0
8D 1234 0 0 : F A1 A2 Dw0
9D 1234 0 0 : F A1 A2 I Dw0
85 1234 1 0 : F A1 Dw0
85 1234 1 1 : F A1 I Dw0
E6 13 1 0 : F A1 Dr0 I Dw0
E6 13 1 1 : F A1 I Dr0 I Dw0
D0 1234 4 0 : F A1
D0 1234 4 4 : F A1 I
80 1234 0 0 : F A1 I
4C 1234 0 0 : F A1 A2
20 1234 0 0 : F A1 Sw0h Sw0l A2
60 1234 0 0 : F I I Sr0l Sr0h I
40 1234 0 0 : F I I Sr0 Sr1l Sr1h Sr2
48 13 0 0 : F I Sw0
"""


def _shapes():
    lines = []
    for raw in _SHAPE_LINES.strip().splitlines():
        head, _, rest = raw.partition(":")
        op, modes, mask, ex = head.split()
        for mode in modes:
            lines.append(f"{op} {mode} {mask} {ex} :{rest}")
    return sa1_shapes.Shapes.parse("\n".join(lines))


def _core(hex_bytes, pc=0x8000, m=1, x=1):
    insn = _insn(hex_bytes, pc, m, x)
    return insn, t.emit_core(insn, m, x, _shapes(), bytes.fromhex(hex_bytes))


def _index(lines, needle, start=0):
    for i in range(start, len(lines)):
        if needle in lines[i]:
            return i
    raise AssertionError(f"{needle!r} not in {lines}")


def test_shape_table_parse_and_insertions():
    sh = _shapes()
    assert [c.kind for c in sh.get(0xBD, 1, 1, 2)] == ["F", "A", "A", "I", "D"]
    assert sh.insertions(0xBD, 1, 1) == {2: 3}
    assert sh.insertions(0xE6, 1, 1) == {1: 2}
    g = sa1_shapes.groups(sh.get(0x60, 1, 1))
    assert len(g) == 1 and g[0]["word"] and g[0]["order"] == "lh"
    assert sa1_shapes.groups(sh.get(0x20, 1, 1))[0]["order"] == "hl"


def test_generated_instructions_carry_their_timing_inline():
    # LDA abs,X: three fetches in order, the page-cross cycle only when the index crosses, then the timed read
    insn, c = _core("BD 00 30")
    f0, f1, f2 = (_index(c.lines, f"SA1C_F(0x00800{n}u") for n in range(3))
    cross = _index(c.lines, "if (_x2) SA1C_I();")
    read = _index(c.lines, "cpu_read8(")
    assert f0 < f1 < f2 < cross < read and any("const int _x2" in ln for ln in c.lines)
    assert c.xfer == ("fall", (0x008003, 1, 1)) and not c.save
    # STA dp: the D.l cycle sits after the operand fetch, before the write
    insn, c = _core("85 10")
    assert _index(c.lines, "SA1C_F(0x008001u") < _index(c.lines, "if (_x1) SA1C_I();") < _index(c.lines, "cpu_write8(")
    # INC dp (read-modify-write: F A [dl] Dr I Dw): the internal cycle between the read and the write, state saved for a stop
    insn, c = _core("E6 10")
    r, w = _index(c.lines, "cpu_read8("), _index(c.lines, "cpu_write8(")
    assert any(ln == "SA1C_I();" for ln in c.lines[r:w]) and c.save
    # INC with a 16-bit memory operand writes the high byte first
    # (a word write whose shape order is hl is rewritten to the reversed accessor)
    # PHA (8-bit): fetch, internal, stack write
    insn, c = _core("48")
    assert _index(c.lines, "SA1C_F(") < _index(c.lines, "SA1C_I();") < _index(c.lines, "cpu_write8(") and c.save


def test_no_register_effect_before_the_instruction_is_timed():
    # a fetch that fails its compare stops the instruction (goto ab): nothing of it may have happened (INX would be made twice)
    for hexb in ("E8", "AA", "18", "C8", "1A", "3A"):
        insn, c = _core(hexb)
        eff = next(i for i, ln in enumerate(c.lines) if "cpu->" in ln and "cpu->x_flag" not in ln and "cpu->m_flag" not in ln and not ln.lstrip().startswith("if"))
        assert _index(c.lines, "SA1C_F(") < eff, hexb
    # an instruction with an access: its fetches before the lines that precede the access call too
    insn, c = _core("BD 00 30")
    assert _index(c.lines, "SA1C_F(0x008000u") < _index(c.lines, "cpu_read8(")
    assert sum(ln == "if (_x2) SA1C_I();" for ln in c.lines) == 1   # the page-cross cycle is timed once


def test_flow_instructions_time_everything_before_their_effects():
    insn, c = _core("20 10 80")
    first_effect = _index(c.lines, "sa1c_wr(")
    assert sum("SA1C_T(" in ln for ln in c.lines[:first_effect]) == 2      # both pushes are timed before either is stored
    assert _index(c.lines, "SA1C_F(0x008002u") > _index(c.lines, "SA1C_T(")     # the last operand byte follows the pushes
    assert c.xfer[0] == "call" and c.xfer[1] == 0x008010
    insn, c = _core("60")
    assert sum("SA1C_T(" in ln for ln in c.lines) == 2 and c.xfer == ("dyn",)
    insn, c = _core("40")
    assert any("S->rti_seen = 1;" in ln for ln in c.lines) and any("cpu_p_to_mirrors" in ln for ln in c.lines)


def test_branches():
    insn, c = _core("D0 02")
    assert c.xfer[0] == "cond" and c.xfer[2] == 0x008004 and c.xfer[4] == (0x008002, 1, 1)
    owner = {(0x008004, 1, 1): (0x008000, 1, 1)}
    text = "\n".join(t._transfer((0x008000, 1, 1), insn, c, owner, (0x008000, 1, 1)))
    assert "sa1c_taken(S, S->clk);" in text and "SA1C_I();" in text and "goto L_008004_11;" in text and "return 0x008002u;" in text
    insn, c = _core("80 10")
    assert "sa1c_taken(S, S->clk);" in "\n".join(c.lines) and c.xfer[0] == "jump" and c.xfer[1] == 0x008012


def test_interpreted_instructions():
    for hexs in ("FB", "00 00", "54 00 00", "42 00", "CB"):
        insn = _insn(hexs)
        assert not t.is_compiled(insn), hexs
    for hexs in ("78", "58", "28", "C2 04", "E2 04", "C2 30"):
        assert t.is_compiled(_insn(hexs)), hexs
    try:
        t.emit_core(_insn("A5 10"), 1, 1, _shapes())    # no shape in the fixture: the interpreter makes it
    except t.Unsupported as e:
        assert "shape" in str(e)
    else:
        raise AssertionError("expected Unsupported")


def test_i_bit_changes_are_edge_events():
    # CLI, SEI, PLP and REP/SEP of I save I as it was, and call sa1c_iedge at their edge (after the instruction's effects)
    for hexs in ("58", "78", "28", "C2 04", "E2 04"):
        insn, c = _core(hexs)
        assert t.changes_i(insn) and c.iedge is not None and c.lines[0] == "const uint8_t _ib = cpu->_flag_I;", hexs
        text = "\n".join(t._transfer((0x008000, 1, 1), insn, c, {}, (0x008000, 1, 1)))
        assert "sa1c_iedge(S, _ib, 0x%06Xu," % (0x008000 + insn.length) in text, hexs
        assert text.index("SA1C_EDGE(") < text.index("sa1c_iedge(")          # the edge is made first
        assert "if (_q != SA1C_CONT) return _q;" in text
    # REP/SEP that leave I alone are plain instructions; PLP checks that M/X are still the variant's
    for hexs in ("C2 30", "E2 20", "EA"):
        insn, c = _core(hexs)
        assert not t.changes_i(insn) and c.iedge is None, hexs
    assert "cpu->m_flag == 1 && cpu->x_flag == 1" in _core("28")[1].iedge[1]
    assert _core("58")[1].iedge[1] == "1"


def test_wait_loop_heads_are_marked_when_the_loop_only_reads():
    # 8000: LDA $3000 ; 8003: BNE $8000        (reads only: marked)
    # 8010: STA $3000 ; 8013: BNE $8010        (stores: not marked)
    rom = _rom({0x8000: bytes.fromhex("AD0030 D0FB".replace(" ", "")), 0x8010: bytes.fromhex("8D0030 D0FB".replace(" ", ""))})
    found = t.discover(rom, [(0x008000, 1, 1), (0x008010, 1, 1)])
    cores = {k: t.emit_core(found[k], k[1], k[2], _shapes()) for k in found}
    loops = t.wait_loop_branches(found, cores)
    assert (0x008003, 1, 1) in loops and (0x008013, 1, 1) not in loops
    files, _ = t.generate(rom, [(0x008000, 1, 1)], _shapes())
    src = files["sa1c_gen_000.c"]
    assert "SA1C_LOOPBACK(0x008003u, 0x008000u);" in src
    # the check is on the taken path only, after the edge, before the goto
    i = src.index("SA1C_LOOPBACK(")
    assert src.rindex("SA1C_EDGE(0x008003u);", 0, i) < i < src.index("goto L_008000_11;", i)
    assert src.count("SA1C_LOOPBACK(") == 1


def test_functions_blocks_and_table():
    rom = _rom({0x8000: bytes.fromhex("C230 A90100 201080 D0F8 EA 60".replace(" ", "")),
                0x8010: bytes.fromhex("E220 60")})
    files, skipped = t.generate(rom, [(0x008000, 1, 1)], _shapes())
    src = files["sa1c_gen_000.c"]
    assert "uint32_t sa1c_f_008000_11(Sa1C *S, uint32_t key) {" in src and "switch (key) {" in src
    # the JSR target is a function of its own, called natively with the return address compared at the call site
    assert "uint32_t sa1c_f_008010_00(Sa1C *S, uint32_t key) {" in src
    assert "_c = sa1c_f_008010_00(S," in src and "if (_c != 0x008008u) return _c;" in src
    # one head compare at the function entry and at the loop target, none in straight-line code
    assert "SA1C_HEAD(0x008000u);" in src and "SA1C_HEAD(0x008002u);" in src
    assert src.count("SA1C_HEAD(") == 3 or src.count("SA1C_HEAD(") == 4
    # every compiled instruction has a resume label and a stop path that undoes the clock
    assert "L_008002_00:" in src and "ab_008002_00:" in src and "sa1c_undo(S);" in src and "| SA1C_STOP;" in src
    rows = re.findall(r"\{0x([0-9A-F]{6})u, 0x[0-9A-F]{6}u, (\d), (\d), 0x", files["sa1c_gen_table.c"])
    keys = [(int(pc, 16), int(m), int(x)) for pc, m, x in rows]
    assert keys == sorted(keys) and len(keys) == len(set(keys)) and (0x008002, 0, 0) in keys
    assert "Sa1cTable s_table = {3u," in files["sa1c_gen_table.c"]
    assert "uint32_t sa1c_f_008000_11(Sa1C *S, uint32_t key);" in files["sa1c_gen.h"]
    for name, text in files.items():
        for bad in FORBIDDEN:
            assert bad not in text, (name, bad)


def test_unsupported_instructions_end_a_function_and_are_reported():
    rom = _rom({0x8000: bytes.fromhex("EA A510 EA 60".replace(" ", ""))})    # A5 has no shape in the fixture
    files, skipped = t.generate(rom, [(0x008000, 1, 1)], _shapes())
    assert (0x008001, 1, 1) in skipped and "shape" in skipped[(0x008001, 1, 1)]
    src = files["sa1c_gen_000.c"]
    assert "return 0x008001u;" in src                  # the NOP hands the pc to the run loop, which finds no entry
    assert "sa1c_f_008003_11" in src                   # the code after it is a function of its own


def test_output_is_deterministic():
    rom = _rom({0x8000: bytes.fromhex("C230 A90100 201080 D002 EA 60 60".replace(" ", "")), 0x8010: bytes.fromhex("E220 60")})
    assert t.generate(rom, [(0x008000, 1, 1)], _shapes()) == t.generate(rom, [(0x008000, 1, 1)], _shapes())


def test_entry_records_the_rom_offset_of_its_bytes():
    rom = _rom({0x8000: bytes.fromhex("EA 60")})
    files, _ = t.generate(rom, [(0x008000, 1, 1)], _shapes())
    assert "{0x008000u, 0x000000u, 1, 1, 0xEA, 1," in files["sa1c_gen_table.c"]


def test_vector_pattern_scan():
    import sa1c_generate as g
    rom = bytes.fromhex("A90081 8D0322 A91000 8D0722 A9 20 8D0522 A9 82 8D0622".replace(" ", ""))
    v = g.scan_vector_writes(rom)
    assert v["reset"] == [0x8100] and v["irq"] == [0x0010] and v["nmi"] == [0x8220]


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
