"""The generator side of the per-game block table (recompiler/newcore/block_table.py, spec 5.4 and 8.1): members are {shape_id, pc,
runtime-extras mask}; offsets and edges are never stored; a block's source is an AOT ROM block or a RAM image keyed by (space, base,
FNV-1a 64). The written C is compiled with the runtime's loader/validator (runner/src/core/core_block_table.c) and checked against every
registered model's 65816 table. Synthetic blocks only."""
import os
import shutil
import subprocess

import pytest

from newcore import block_table as bt

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def _table():
    t = bt.BlockTable()
    t.add_rom_block([bt.Member(bt.s65_key(0xEA, 4), 0x008000), bt.Member(bt.s65_key(0xA9, 4), 0x008001),
                     bt.Member(bt.s65_key(0x8D, 4), 0x008004)])
    img = t.add_ram_image(bt.SPACE_WRAM, 0x7E2000, bytes(range(32)))
    t.add_ram_block(img, [bt.Member(bt.s65_key(0xEE, 0), 0x7E2000), bt.Member(bt.s65_key(0xAD, 0), 0x7E2003, bt.X_CROSS)])
    return t


def test_key_layout_matches_shape65():
    # shape65.h S65_KEY: opcode | mode << 8 | class << 11 | static_extras << 16
    assert bt.s65_key(0xEA, 4) == 0x04EA
    assert bt.s65_key(0x80, 0, bt.CLS_INSN, bt.X_TAKEN) == 0x40080
    assert bt.s65_key(0, 2, bt.CLS_NMI) == (2 << 11) | (2 << 8)
    assert bt.mode_of(e=False, m=False, x=True) == 3 and bt.mode_of(e=True, m=True, x=True) == 0


def test_fnv1a64_of_image_bytes():
    assert bt.fnv1a64(b"") == 0xCBF29CE484222325
    assert bt.fnv1a64(b"a") == 0xAF63DC4C8601EC8C   # the published FNV-1a 64 test vector


def test_member_has_no_timing_fields():
    # offsets and edges are composed at run time: the member record has exactly the three fields of QmBlockMember
    assert [f for f in bt.Member.__dataclass_fields__] == ["shape_id", "pc", "rt_extras"]
    src = bt.write_c(_table(), "g_test_blocks")
    for word in ("offset", "edge", "cycles", "clock"):
        assert word not in src.lower().replace("composed", ""), word


def test_refusals():
    t = bt.BlockTable()
    with pytest.raises(ValueError):
        t.add_rom_block([])                                           # empty
    with pytest.raises(ValueError):
        t.add_rom_block([bt.Member(bt.s65_key(0xEA, 5), 0x008000)])   # mode 5: no such mode
    with pytest.raises(ValueError):
        t.add_rom_block([bt.Member(bt.s65_key(0xEA, 4), 0x1000000)])  # pc beyond 24 bits
    with pytest.raises(ValueError):
        t.add_rom_block([bt.Member(bt.s65_key(0xEA, 4), 0x008000, 0x10)])   # not a runtime extra
    img = t.add_ram_image(bt.SPACE_WRAM, 0x7E2000, bytes(4))
    with pytest.raises(ValueError):
        t.add_ram_block(img, [bt.Member(bt.s65_key(0xEA, 4), 0x7E2004)])    # outside the image
    with pytest.raises(ValueError):
        t.add_ram_block(img + 1, [bt.Member(bt.s65_key(0xEA, 4), 0x7E2000)])  # no such image
    with pytest.raises(ValueError):
        t.add_rom_block([bt.Member(bt.s65_key(0xEA, 4), 0x008000)] * 0x10000)  # over the uint16 member count


def test_written_c_is_deterministic_and_shares_images():
    t = _table()
    assert t.add_ram_image(bt.SPACE_WRAM, 0x7E2000, bytes(range(32))) == 0   # the same key is the same image
    assert bt.write_c(t, "g_x") == bt.write_c(_table(), "g_x")
    src = bt.write_c(t, "g_x")
    assert "QM_BLK_RAM_IMAGE" in src and "QM_BLKV_NO_WRITE_SEEN" in src and "QM_BT_NO_IMAGE" in src
    assert f"0x{bt.fnv1a64(bytes(range(32))):016X}ull" in src


@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_written_table_loads_and_validates_under_every_model(tmp_path):
    good = bt.write_c(_table(), "g_test_blocks")
    bad_t = _table()
    # appended past the writer's own check, so the runtime validator sees a key no model has
    bad_t.blocks.append(bt.Block((bt.Member(bt.s65_key(0xEA, 4), 0x008010), bt.Member(bt.s65_key(0x42, 4, bt.CLS_STP_IDLE + 1), 0x008011))))
    bad = bt.write_c(bad_t, "g_bad_blocks", check=False)
    (tmp_path / "good.c").write_text(good)
    (tmp_path / "bad.c").write_text(bad)
    (tmp_path / "main.c").write_text(
        '#include <stdio.h>\n#include "core_block_table.h"\n#include "shape_model.h"\n'
        "extern const QmBlockTable g_test_blocks, g_bad_blocks;\n"
        "int interp816_opcode_hook(uint32_t a) { (void)a; return 0; }\n"
        "int main(void) { shape_models_register_builtins(); QmBlockTableCheck g, b;\n"
        "  const int okg = core_block_table_validate_models(&g_test_blocks, &g), okb = core_block_table_validate_models(&g_bad_blocks, &b);\n"
        '  printf("good %d %u %u %u bad %d %u %d %u %u\\n", okg, g.blocks, g.members, g.models, okb, b.issues, b.first[0].code, b.first[0].block, b.first[0].member);\n'
        "  return 0; }\n")
    src = os.path.join(ROOT, "runner/src")
    inc = ["-I", src, "-I", f"{src}/snes", "-I", f"{src}/snes/queue", "-I", f"{src}/core"]
    exe = tmp_path / "bt"
    subprocess.run(["gcc", "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-DSNESRECOMP_NEW_CORE", *inc,
                    str(tmp_path / "main.c"), str(tmp_path / "good.c"), str(tmp_path / "bad.c"),
                    f"{src}/core/core_block_table.c", f"{src}/snes/shape65.c", f"{src}/snes/shape_model.c", f"{src}/snes/shape_models_builtin.c",
                    f"{src}/snes/aot_cycle_shapes.c", f"{src}/snes/interp816.c", f"{src}/snes/queue/qm_base.c", f"{src}/snes/announce.c",
                    "-o", str(exe), "-lm"], check=True)
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout.split()
    assert out[:5] == ["good", "1", "2", "5", "3"], out
    # the bad table: the class-5 key is unknown to every model (3 issues), reported at block 2, member 1
    assert out[5:] == ["bad", "0", "3", "6", "2", "1"], out   # 6 = QM_BT_E_SHAPE
