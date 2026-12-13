"""The front end's program pass (recompiler/newcore/program.py; designs/frontend.md §1-2): the analyzer's manifest and decode graph
(--decode-graph) turned into compiled variants keyed (pc24, M, X, E) with E derived from XCE and the carry, per-instruction facts (DB,
static TAKEN, RAM image, interpreter reasons), and blocks. Oracle: every variant's instruction stream is exactly the analyzer's decode of
its node (frontend.md §8). Synthetic programs only; the real analyzer runs on them."""
import shutil

import pytest

from newcore import block_table as bt
from newcore import program as fp
from newcore import ram_images as ri
from newcore import shape_facts as sf

import synth

pytestmark = [pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary"),
              pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc (shape facts)")]

CLC_XCE = bytes([0x18, 0xFB])
STP, NOP, RTS, RTI = 0xDB, 0xEA, 0x60, 0x40


@pytest.fixture(scope="module")
def facts(tmp_path_factory):
    return sf.build(out_dir=str(tmp_path_factory.mktemp("facts")))


def run(tmp, facts, code, vec=None, roots=(), files=None, **kw):
    vec = vec or {}
    rom = synth.lorom(code, **vec)
    man, graph = synth.analyze_with_graph(tmp, rom, roots=roots, files=files)
    vectors = fp.Vectors(reset=vec.get("reset", 0x8000), nmi=vec.get("nmi", 0), irq=vec.get("irq", 0),
                         emu_nmi=vec.get("emu_nmi", 0), emu_irq=vec.get("emu_irq", 0))
    return man, graph, fp.build_program(man, graph, facts, vectors=vectors, **kw)


def insn_at(prog, vkey, pc, m=None):
    return [i for i in prog.variants[vkey].insns if i.key.pc24 == pc and (m is None or i.key.m == m)]


def test_instruction_streams_are_the_analyzers_decode(tmp_path, facts):
    code = {0x8000: CLC_XCE + bytes([0xC2, 0x30, 0xA9, 0x34, 0x12, 0x20, 0x20, 0x80, 0x08, 0xE2, 0x30, 0x28, STP]),
            0x8020: bytes([0xE2, 0x20, 0xA5, 0x10, 0xD0, 0x02, 0x85, 0x12, 0xC2, 0x20, RTS]),
            0x8040: bytes([RTI])}
    man, graph, prog = run(tmp_path, facts, code, vec={"nmi": 0x8040})
    assert len(man["nodes"]) >= 6
    seen = set()
    for vk, v in prog.variants.items():
        node = f"{vk.pc24:06X}:M{vk.m}X{vk.x}"
        seen.add(node)
        want = sorted((i["pc24"], i["m"], i["x"], tuple(map(tuple, i["p_stack"])), i["opcode"], i["length"]) for i in graph["nodes"][node]["insns"])
        got = sorted((i.key.pc24, i.key.m, i.key.x, i.key.ctx, i.opcode, 1 + len(i.operand)) for i in v.insns)
        assert got == want, node
        assert len(v.insns) == man["nodes"][node]["instruction_count"]
    assert seen == set(man["nodes"])                        # every manifest node has at least one E copy


def test_e_from_reset_and_xce(tmp_path, facts):
    code = {0x8000: bytes([0x78]) + CLC_XCE + bytes([0xC2, 0x30, 0xA9, 0x34, 0x12, 0x20, 0x20, 0x80, STP]),
            0x8020: bytes([NOP, RTS])}
    _, _, prog = run(tmp_path, facts, code)
    root = fp.VKey(0x8000, 1, 1, 1)
    assert [(i.key.pc24, i.key.e) for i in sorted(prog.variants[root].insns)] == [
        (0x8000, 1), (0x8001, 1), (0x8002, 1), (0x8003, 0), (0x8005, 0), (0x8008, 0), (0x800B, 0)]
    assert all(i.lle is None for i in prog.variants[root].insns)
    assert prog.blocks_of(root)[0].members[0].shape_id == bt.s65_key(0x78, 0)       # SEI in emulation mode
    assert set(prog.variants) >= {root, fp.VKey(0x8020, 0, 0, 0)} and fp.VKey(0x8020, 0, 0, 1) not in prog.variants


def test_xce_with_unknown_carry_and_impossible_widths(tmp_path, facts):
    _, _, prog = run(tmp_path, facts, {0x8000: bytes([0x78, 0xFB, NOP, STP])})          # SEI; XCE (carry unknown at reset)
    v = prog.variants[fp.VKey(0x8000, 1, 1, 1)]
    assert [i.lle for i in sorted(v.insns)] == [None, None, "e_unknown", "e_unknown"]
    assert prog.reasons == {"e_unknown": 2}
    _, _, prog = run(tmp_path / "w", facts, {0x8000: bytes([0xC2, 0x30, 0xA9, 0x34, 0x12, STP])})   # REP #$30 in E mode
    v = prog.variants[fp.VKey(0x8000, 1, 1, 1)]
    assert [i.lle for i in sorted(v.insns)] == [None, "e_mode_width", "e_mode_width"]


def test_callees_get_the_callers_e(tmp_path, facts):
    code = {0x8000: bytes([0x20, 0x20, 0x80]) + CLC_XCE + bytes([0x20, 0x20, 0x80, STP]), 0x8020: bytes([NOP, RTS])}
    _, _, prog = run(tmp_path, facts, code)
    assert fp.VKey(0x8020, 1, 1, 1) in prog.variants and fp.VKey(0x8020, 1, 1, 0) in prog.variants
    assert prog.blocks_of(fp.VKey(0x8020, 1, 1, 1))[0].members[0].shape_id == bt.s65_key(NOP, 0)


def test_the_continuation_of_a_call_has_the_sites_e(tmp_path, facts):
    # the callee returns with E = 1 (SEC; XCE; RTS), the site's E is 0: the continuation is compiled for E = 0 and entered through the return's
    # lookup, which checks E at run time (a mismatch is a NO_ENTRY hand-back)
    code = {0x8000: CLC_XCE + bytes([0x20, 0x30, 0x80, NOP, STP]), 0x8030: bytes([0x38, 0xFB, RTS])}
    _, _, prog = run(tmp_path, facts, code)
    v = prog.variants[fp.VKey(0x8000, 1, 1, 1)]
    assert [(i.key.e, i.lle) for i in sorted(v.insns)][-2:] == [(0, None), (0, None)]
    cal = prog.variants[fp.VKey(0x8030, 1, 1, 0)]
    assert [i.key.e for i in sorted(cal.insns)] == [0, 0, 1]                              # SEC; XCE; RTS in emulation mode


def test_vector_roots(tmp_path, facts):
    code = {0x8000: CLC_XCE + bytes([STP]), 0x8040: bytes([RTI]), 0x8050: bytes([NOP, RTI])}
    _, _, prog = run(tmp_path, facts, code, vec={"nmi": 0x8040, "emu_irq": 0x8050}, roots=["008050:1:1"])
    assert {fp.VKey(0x8040, m, x, 0) for m in (0, 1) for x in (0, 1)} <= set(prog.variants)
    assert fp.VKey(0x8050, 1, 1, 1) in prog.variants and fp.VKey(0x8050, 1, 1, 0) not in prog.variants


def test_folded_branch_is_static(tmp_path, facts):
    code = {0x8000: CLC_XCE + bytes([0xC2, 0x20, 0xA9, 0x34, 0x12, 0xD0, 0x01, NOP, STP])}
    _, _, prog = run(tmp_path, facts, code)
    ms = [m for b in prog.blocks_of(fp.VKey(0x8000, 1, 1, 1)) for m in b.members]
    bne = [m for m in ms if m.pc == 0x8007]
    assert bne and bne[0].shape_id == bt.s65_key(0xD0, 3, bt.CLS_INSN, bt.X_TAKEN) and not bne[0].rt_extras & bt.X_TAKEN
    assert not [m for m in ms if m.pc == 0x8009]                                          # the dead NOP is not decoded


def test_data_bank_from_phk_plb_decides_event_stores(tmp_path, facts):
    code = {0x8000: CLC_XCE + bytes([0x4B, 0xAB, 0x8D, 0x00, 0x42, NOP, STP])}           # PHK; PLB; STA $4200
    _, _, prog = run(tmp_path, facts, code)
    bl = prog.blocks_of(fp.VKey(0x8000, 1, 1, 1))
    assert [b.end for b in bl] == ["event_store", "wait"]
    code = {0x8000: CLC_XCE + bytes([0xAB, 0x8D, 0x00, 0x42, NOP, STP])}                 # PLB of an unknown byte
    _, _, prog = run(tmp_path / "u", facts, code)
    assert [b.end for b in prog.blocks_of(fp.VKey(0x8000, 1, 1, 1))] == ["wait"]


def test_ram_image_blocks(tmp_path, facts):
    data = bytes([NOP, 0x6B])                                                             # NOP; RTL
    line = f"ram_routine wram:7E2000 M1X1 {bt.fnv1a64(data):016x} {data.hex()}"
    sel = ri.select([ri.parse_line(line)])
    code = {0x8000: CLC_XCE + bytes([0x22, 0x00, 0x20, 0x7E, STP])}
    _, _, prog = run(tmp_path, facts, code, files={"ram_images.cfg": line + "\n"}, ram=sel)
    v = prog.variants[fp.VKey(0x7E2000, 1, 1, 0)]
    assert all(i.image == 0 for i in v.insns)
    t = prog.table()
    assert [b.image for b in t.blocks if b.image is not None] == [0] and t.images[0].base == 0x7E2000
    assert "QM_BLK_RAM_IMAGE" in bt.write_c(t, "g_p")


def test_interpreted_nodes_and_hle(tmp_path, facts):
    code = {0x8000: CLC_XCE + bytes([0x20, 0x30, 0x80, 0x20, 0x20, 0x80, STP]), 0x8020: bytes([0x00, 0x00, RTS]),   # hle call first: the
            # call after the poisoned callee is never decoded (its exit is unknown)
            0x8030: bytes([NOP, RTS])}
    man, _, prog = run(tmp_path, facts, code, hle_pcs={0x8030})
    assert man["nodes"]["008020:M1X1"]["disposition"] == "lle_only"
    assert all(i.lle == "lle_only" for i in prog.variants[fp.VKey(0x8020, 1, 1, 0)].insns)
    assert all(i.lle == "hle_no_time_model" for i in prog.variants[fp.VKey(0x8030, 1, 1, 0)].insns)
    assert prog.reasons["hle_no_time_model"] == 2 and prog.reasons["lle_only"] >= 1
    # the caller is lle_only too (the analyzer: its continuation after the poisoned callee is truncated)
    assert prog.variant_reasons == {"hle_no_time_model": 1, "lle_only": 2}


def test_deterministic(tmp_path, facts):
    code = {0x8000: CLC_XCE + bytes([0x20, 0x20, 0x80, STP]), 0x8020: bytes([NOP, RTS])}
    _, _, a = run(tmp_path / "a", facts, code)
    _, _, b = run(tmp_path / "b", facts, code)
    assert bt.write_c(a.table(), "g") == bt.write_c(b.table(), "g")


def test_wait_loop_rows(tmp_path, facts):
    # CLC; XCE; loop: LDA $4212; BPL loop; STP
    code = {0x8000: CLC_XCE + bytes([0xAD, 0x12, 0x42, 0x10, 0xFB, STP])}
    _, _, prog = run(tmp_path, facts, code)
    rows = prog.wait_loops[fp.VKey(0x8000, 1, 1, 1)]
    assert [(r.head.pc24, r.close.pc24, [rd.address for rd in r.reads]) for r in rows] == [(0x8002, 0x8005, [0x4212])]


def test_declared_e_of_a_root_outside_bank_0(tmp_path, facts):
    # a root outside bank 0 is native only unless its E is declared (root_e): the harness's programs run at $80:8000 in emulation mode
    code = {0x8000: bytes([NOP, 0x80, 0xFD])}
    _, _, prog = run(tmp_path, facts, code, roots=["808000:1:1"])
    assert fp.VKey(0x808000, 1, 1, 0) in prog.variants and fp.VKey(0x808000, 1, 1, 1) not in prog.variants
    _, _, prog = run(tmp_path / "e", facts, code, roots=["808000:1:1"], root_e={0x808000: [1]})
    assert fp.VKey(0x808000, 1, 1, 1) in prog.variants and fp.VKey(0x808000, 1, 1, 0) not in prog.variants
