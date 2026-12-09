"""Block formation of the new front end (recompiler/newcore/blocks.py; designs/frontend.md §1.3, §2, §3): instruction -> shape key and
runtime-extras mask from the shape-table facts, maximal straight-line QmBlockDef members, the block ends and caps, behavior-variant flags,
interpreter reasons counted. Synthetic instruction streams only."""
import shutil

import pytest

from newcore import block_table as bt
from newcore import blocks as fb
from newcore import shape_facts as sf

pytestmark = pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc (shape facts)")


@pytest.fixture(scope="module")
def facts(tmp_path_factory):
    return sf.build(out_dir=str(tmp_path_factory.mktemp("facts")))


def chain(pc, items, e=0, m=1, x=1, **kw):
    """A straight run: items = (opcode, operand bytes) or (opcode, operand bytes, {field: value}); each falls into the next."""
    out = []
    keys = []
    p = pc
    for it in items:
        keys.append(fb.IKey(p, e, m, x))
        p = (p & 0xFF0000) | ((p + 1 + len(it[1])) & 0xFFFF)
    for i, it in enumerate(items):
        extra = dict(kw)
        if len(it) > 2:
            extra.update(it[2])
        fall = keys[i + 1] if i + 1 < len(items) else None
        out.append(fb.Insn(keys[i], it[0], bytes(it[1]), fall=extra.pop("fall", fall), **extra))
    return out


NOP, RTS = (0xEA, b""), (0x60, b"")


def members(b):
    return [(m.pc, m.shape_id & 0xFF) for m in b.members]


def test_shape_key_and_runtime_extras(facts):
    lda_dp = fb.Insn(fb.IKey(0x8000, 0, 1, 1), 0xA5, b"\x10")
    assert fb.shape_of(lda_dp, facts) == (bt.s65_key(0xA5, 1), bt.X_DL)
    inc_e = fb.Insn(fb.IKey(0x8000, 1, 1, 1), 0xEE, b"\x00\x20")
    assert fb.shape_of(inc_e, facts)[0] == bt.s65_key(0xEE, 0)
    lda16 = fb.Insn(fb.IKey(0x8000, 0, 0, 0), 0xBD, b"\x00\x20")
    assert fb.shape_of(lda16, facts) == (bt.s65_key(0xBD, 4), facts.mask[(0xBD, 4)])
    # a branch the compiler resolved: TAKEN is static (or statically absent), never a runtime extra
    bne = fb.Insn(fb.IKey(0x8000, 0, 1, 1), 0xD0, b"\x02", static_taken=True)
    k, rt = fb.shape_of(bne, facts)
    assert k == bt.s65_key(0xD0, 1, bt.CLS_INSN, bt.X_TAKEN) and not rt & bt.X_TAKEN
    k, rt = fb.shape_of(fb.Insn(fb.IKey(0x8000, 0, 1, 1), 0xD0, b"\x02", static_taken=False), facts)
    assert k == bt.s65_key(0xD0, 1) and not rt & bt.X_TAKEN
    k, rt = fb.shape_of(fb.Insn(fb.IKey(0x8000, 0, 1, 1), 0xD0, b"\x02"), facts)
    assert k == bt.s65_key(0xD0, 1) and rt & bt.X_TAKEN
    k, rt = fb.shape_of(fb.Insn(fb.IKey(0x8000, 0, 1, 1), 0x80, b"\x02"), facts)       # BRA: always taken
    assert not rt & bt.X_TAKEN and (k >> 16) & bt.X_TAKEN == facts.mask[(0x80, 1)] & bt.X_TAKEN
    with pytest.raises(ValueError):
        fb.shape_of(fb.Insn(fb.IKey(0x8000, 1, 0, 1), 0xEA, b""), facts)                 # E=1 with M=0 is not a state
    # E mode: the page cross of a taken short branch is CROSS; the target is fixed, so the compiler resolves it statically
    k, rt = fb.shape_of(fb.Insn(fb.IKey(0x80F0, 1, 1, 1), 0xD0, b"\x20"), facts)     # $80F2 -> $8112: crosses
    assert (k >> 16) == bt.X_CROSS and rt == bt.X_TAKEN
    k, rt = fb.shape_of(fb.Insn(fb.IKey(0x8000, 1, 1, 1), 0xD0, b"\x02"), facts)     # same page
    assert (k >> 16) == 0 and rt == bt.X_TAKEN
    k, rt = fb.shape_of(fb.Insn(fb.IKey(0x80F0, 1, 1, 1), 0xD0, b"\xF0"), facts)     # backwards, $80F2 -> $80E2: same page
    assert (k >> 16) == 0


def test_straight_line_is_one_block_ending_at_the_transfer(facts):
    ins = chain(0x008000, [NOP, (0xA5, b"\x10"), (0x8D, b"\x00\x21"), RTS])
    bl = fb.form_blocks(ins, facts)
    assert len(bl) == 1 and members(bl[0]) == [(0x8000, 0xEA), (0x8001, 0xA5), (0x8003, 0x8D), (0x8006, 0x60)]
    assert bl[0].members[1].rt_extras == bt.X_DL and bl[0].end == "transfer"


def test_join_points_and_branches_split(facts):
    ins = chain(0x008000, [NOP, (0xD0, b"\x01"), NOP, NOP, RTS])
    ins[1] = fb.Insn(ins[1].key, 0xD0, b"\x01", fall=ins[2].key, targets=(ins[3].key,))
    bl = fb.form_blocks(ins, facts)
    assert [members(b) for b in bl] == [[(0x8000, 0xEA), (0x8001, 0xD0)], [(0x8003, 0xEA)], [(0x8004, 0xEA), (0x8005, 0x60)]]
    assert [b.end for b in bl] == ["transfer", "join", "transfer"]


def test_static_event_register_stores_end_the_block(facts):
    def ends_after_store(op, operand, m=1, db=None):
        ins = chain(0x008000, [(op, operand, {"db": db}), NOP, RTS], m=m)
        return len(fb.form_blocks(ins, facts)) == 2
    assert ends_after_store(0x8F, b"\x00\x42\x00")              # STA $004200 (long): NMITIMEN
    assert ends_after_store(0x8F, b"\x0D\x42\x80")              # STA $80420D: MEMSEL in a mirror bank
    assert not ends_after_store(0x8F, b"\x00\x42\x7E")          # WRAM, not I/O
    assert ends_after_store(0x8D, b"\x0B\x42", db=0x00)         # STA $420B with DB known: MDMAEN
    assert ends_after_store(0x9C, b"\x0C\x42", db=0x80)         # STZ $420C: HDMAEN
    assert ends_after_store(0x8E, b"\x07\x42", db=0x00)         # STX $4207: H timer
    assert not ends_after_store(0x8D, b"\x00\x42", db=None)     # DB unknown: not static (main Q2 (i): the core's obligation)
    assert not ends_after_store(0x8D, b"\x00\x42", db=0x7E)
    assert not ends_after_store(0x9D, b"\x00\x42", db=0x00)     # STA abs,X: address not static
    assert not ends_after_store(0x8D, b"\x01\x42", db=0x00)     # $4201: not an event register
    assert ends_after_store(0x8D, b"\x06\x42", m=0, db=0x00)    # 16-bit STA $4206 writes $4207 too
    assert not ends_after_store(0x8D, b"\x06\x42", m=1, db=0x00)
    assert not ends_after_store(0xAD, b"\x00\x42", db=0x00)     # a read
    assert ends_after_store(0xEE, b"\x00\x42", db=0x00)         # INC $4200: a read-modify-write writes


def test_waits_and_block_moves(facts):
    bl = fb.form_blocks(chain(0x008000, [NOP, (0xCB, b""), NOP, (0x54, b"\x7E\x7F"), NOP, RTS]), facts)
    assert [members(b) for b in bl] == [[(0x8000, 0xEA), (0x8001, 0xCB)], [(0x8002, 0xEA)], [(0x8003, 0x54)], [(0x8006, 0xEA), (0x8007, 0x60)]]
    assert [b.end for b in bl] == ["wait", "move", "move", "transfer"]


def test_caps_members_and_bus_cycles(facts):
    bl = fb.form_blocks(chain(0x008000, [NOP] * 300 + [RTS]), facts)
    assert [len(b.members) for b in bl] == [256, 45] and bl[0].end == "cap"
    lda = (0xBF, b"\x00\x00\x7E")                                 # LDA long,X, 16-bit A: the most cycles of the plain loads
    bl = fb.form_blocks(chain(0x008000, [lda] * 120 + [RTS], m=0, x=0), facts)
    c = facts.cycles[(0xBF, 4)]
    assert all(sum(facts.cycles[(m.shape_id & 0xFF, (m.shape_id >> 8) & 7)] for m in b.members) <= fb.MAX_BLOCK_CYCLES for b in bl)
    assert len(bl[0].members) == fb.MAX_BLOCK_CYCLES // c


def test_interpreted_instructions_are_not_members_and_are_counted(facts):
    ins = chain(0x008000, [NOP, NOP, NOP, RTS])
    ins[1] = fb.Insn(ins[1].key, 0xEA, b"", fall=ins[2].key, lle="e_unknown")
    ins[2] = fb.Insn(ins[2].key, 0xEA, b"", fall=ins[3].key, lle="e_unknown")
    bl = fb.form_blocks(ins, facts)
    assert [members(b) for b in bl] == [[(0x8000, 0xEA)], [(0x8003, 0x60)]]
    assert bl[0].end == "interpreted"
    assert fb.reason_counts(ins) == {"e_unknown": 2}


def test_images_and_hooks_split(facts):
    ins = chain(0x7E2000, [NOP, NOP, NOP, RTS], image=0)
    ins[2] = fb.Insn(ins[2].key, 0xEA, b"", fall=ins[3].key, image=0, block_start=True)   # a mod_hook site
    assert [len(b.members) for b in fb.form_blocks(ins, facts)] == [2, 2]
    ins = chain(0x7E2000, [NOP, NOP, RTS], image=0)
    ins[1] = fb.Insn(ins[1].key, 0xEA, b"", fall=ins[2].key, image=1)
    bl = fb.form_blocks(ins, facts)
    assert [(len(b.members), b.image) for b in bl] == [(1, 0), (1, 1), (1, 0)]


def test_behavior_variant_flags(facts):
    bl = fb.form_blocks(chain(0x008000, [(0xEE, b"\x00\x20"), RTS], e=1), facts)
    assert bl[0].variant and bl[0].groups[0] != (0,) * len(facts.models) and bl[0].groups[1] == (0,) * len(facts.models)
    names = [m.name for m in facts.models]
    g = bl[0].groups[0]
    assert g[names.index("bsnes")] == g[names.index("fpga")] != g[names.index("mesence")]
    bl = fb.form_blocks(chain(0x008000, [(0xEE, b"\x00\x20"), RTS]), facts)       # native: no difference
    assert not bl[0].variant


def test_brk_rti_round_trip_is_two_members(facts):
    ins = chain(0x008000, [(0x00, b"\x00", {"brk_rti_vector": 0x00FF80}), NOP, RTS])
    bl = fb.form_blocks(ins, facts)
    assert [members(b) for b in bl] == [[(0x8000, 0x00), (0xFF80, 0x40), (0x8002, 0xEA), (0x8003, 0x60)]]


def test_block_table_from_blocks_is_written(facts):
    rom = fb.form_blocks(chain(0x008000, [NOP, RTS]), facts)
    ram = fb.form_blocks(chain(0x7E2000, [NOP, RTS], image=0), facts)
    t = fb.to_block_table(rom + ram, [(bt.SPACE_WRAM, 0x7E2000, bytes([0xEA, 0x60]))])
    assert len(t.blocks) == 2 and t.blocks[0].image is None and t.blocks[1].image == 0
    assert t.images[0].fnv1a64 == bt.fnv1a64(bytes([0xEA, 0x60]))
    assert "QM_BLK_RAM_IMAGE" in bt.write_c(t, "g_fe")


def test_front_end_keys_validate_under_every_model(facts, tmp_path):
    """The keys the front end makes (static TAKEN and E-mode static CROSS, a brk_rti pair, E-mode RMW) are entries of every registered
    model's table: the written block table passes the runtime validator (core_block_table_validate_models)."""
    import os
    import subprocess
    br = chain(0x0080F0, [(0xD0, b"\x20"), NOP, RTS], e=1)
    bl = fb.form_blocks(br, facts)
    bl += fb.form_blocks(chain(0x008000, [(0x80, b"\x02"), (0x00, b"\x00", {"brk_rti_vector": 0x00FF80}), (0xEE, b"\x00\x20"), RTS]), facts)
    bl += fb.form_blocks(chain(0x009000, [(0xEE, b"\x00\x20"), (0xD0, b"\x02", {"static_taken": True})], e=1), facts)
    assert any((m.shape_id >> 16) & bt.X_CROSS for b in bl for m in b.members)
    (tmp_path / "t.c").write_text(bt.write_c(fb.to_block_table(bl, []), "g_fe_blocks"))
    (tmp_path / "main.c").write_text(
        '#include <stdio.h>\n#include "core_block_table.h"\n#include "shape_model.h"\nextern const QmBlockTable g_fe_blocks;\n'
        "int interp816_opcode_hook(uint32_t a) { (void)a; return 0; }\n"
        "int main(void) { shape_models_register_builtins(); QmBlockTableCheck c;\n"
        '  const int ok = core_block_table_validate_models(&g_fe_blocks, &c); printf("%d %u %u\\n", ok, c.issues, c.models); return 0; }\n')
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    src = os.path.join(root, "runner/src")
    inc = ["-I", src, "-I", f"{src}/snes", "-I", f"{src}/snes/queue", "-I", f"{src}/core"]
    exe = tmp_path / "v"
    subprocess.run(["gcc", "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-DSNESRECOMP_NEW_CORE", *inc,
                    str(tmp_path / "main.c"), str(tmp_path / "t.c"), f"{src}/core/core_block_table.c", f"{src}/snes/shape65.c",
                    f"{src}/snes/shape_model.c", f"{src}/snes/shape_models_builtin.c", f"{src}/snes/aot_cycle_shapes.c", f"{src}/snes/interp816.c",
                    f"{src}/snes/queue/qm_base.c", f"{src}/snes/announce.c", "-o", str(exe), "-lm"], check=True)
    ok, issues, models = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout.split()
    assert (ok, issues) == ("1", "0") and int(models) == len(facts.models)
