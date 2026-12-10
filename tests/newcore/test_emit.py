"""The new emitter (recompiler/newcore/emit.py; designs/new-emitter.md). Structure only: the behavior proof is the interp harness's tier test
(tests/interp/interp_harness_tier_test.c), which compiles programs with this emitter and compares them with the interpreter entry by entry.
Here: the mirrored interp816 tables equal the C source, a module names no timing number and none of the old runtime, it is deterministic,
every member is a label with an entry row, and the behavior traits cover the facts' models. Synthetic programs only."""
import os
import re
import shutil

import pytest

from newcore import emit
from newcore import program as fp
from newcore import shape_facts as sf

import synth

ROOT = synth.ROOT


def test_emitter_keeps_no_rule_copies():
    """T4 (designs/insn-behavior.md section 4): emit.py contains no opcode table of idle cycles, no engine name and no per-engine trait: instruction
    behavior reaches the generated code from the facts dump (the execution model's rows) only."""
    src = open(os.path.join(ROOT, "recompiler", "newcore", "emit.py")).read()
    code = "\n".join(l.split("#")[0] for l in src.splitlines())
    for needle in ("BEHAVIOR_TRAITS", "IDLE_AFTER_OPCODE", "IDLE_IRQ", "IDLE_AT_END", "_rel_traits", '"mesence"', '"bsnes"', '"fpga"', "rmw_e_write", "idx_e"):
        assert needle not in code, f"emit.py keeps a rule copy: {needle}"
    assert not re.search(r"0x[0-9a-fA-F]{2}: \d", code.split("class _Gen")[0]), "emit.py keeps an opcode -> idle-cycles table"
    # R2: no address formula and no addressing-mode table either: the generated code calls ir_addr / ir_cond / ir_cross with the mode program's rule and condition names (insn_rules.h)
    for pat, what in ((r"0x[fF]{4}(?:[fF]{2})?u", "a C address wrap mask"), (r"\+ cpu->", "an index or register sum"),
                      (r"<< 16\) \| cpu->[xy]", "a bank:index composition"), (r"\bDP_MODES\b", "an addressing-mode table"),
                      (r"\bwrite=", "a per-opcode write flag (the mode is the _W form)")):
        m = re.search(pat, code)
        assert not m, f"emit.py forms an address ({what}): {code[max(0, m.start() - 60):m.end() + 40]!r}"


def _regroup(text: str, edit) -> sf.Facts:
    return sf.parse("\n".join(edit(l) for l in text.splitlines()) + "\n")


@pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")
@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_generated_behavior_follows_the_dump(tmp_path, facts):
    """T3/T4 (insn-behavior.md section 4): the code is generated from the dump's rows only. Change a row in a copy of the dump (a mutation: no tool is rebuilt) and the module follows:
    every body group is explained by the switch values of the dump, and no hidden copy keeps the old behavior."""
    f2 = sf.build(out_dir=str(tmp_path / "f"))
    text = open(os.path.join(str(tmp_path / "f"), "shape65_facts.txt")).read()
    names = [m.name for m in f2.models]
    code = {0x8000: bytes([0xEE, 0x00, 0x02, 0xA1, 0x10, 0x80, 0xFE])}        # reset is emulation mode: INC $0200; LDA ($10,X); BRA *

    def build(tag, facts_):
        man, graph = synth.analyze_with_graph(tmp_path / tag, synth.lorom(code))
        prog = fp.build_program(man, graph, facts_, vectors=fp.Vectors(reset=0x8000))
        return emit.emit_module(prog, facts_, emit.EmitOptions(name="ce_t"))

    # (1) the unmodified dump: the E-mode RMW and (dp,X) members have one body per distinct switch value, models with equal values share one
    mod = build("a", f2)
    assert mod.flagged >= 2 and len({f2.rules[m].sw["rmw_e_internal"] for m in names}) >= 2
    # (2) mutate: every model takes the first model's switches: the groups collapse, nothing is left over from the other values
    base = f2.rules[names[0]].sw

    def same(l):
        w = l.split()
        if w[:1] == ["SW"] and w[2] in ("rmw_e_internal", "dpx_e_ptr"):
            return f"SW {w[1]} {w[2]} {base[w[2]]}"
        return l
    mod3 = build("b", _regroup(text, same))
    assert mod3.flagged == 0, "equal switch values must not leave a body per model"
    # (3) mutate the other way: set the first model's rmw_e_internal to the value another model has: the module's RMW call carries it as a constant
    other = next(f2.rules[m].sw["rmw_e_internal"] for m in names if f2.rules[m].sw["rmw_e_internal"] != base["rmw_e_internal"])
    def flip(l):
        w = l.split()
        if w[:3] == ["SW", names[0], "rmw_e_internal"]:
            return f"SW {w[1]} {w[2]} {other}"
        return l
    f4 = _regroup(text, flip)
    mod4 = build("c", f4)
    assert mod4.c != mod.c and f"ir_rmw_dummy_write_rule({other}u, 1)" in mod4.c


@pytest.fixture(scope="module")
def facts(tmp_path_factory):
    return sf.build(out_dir=str(tmp_path_factory.mktemp("facts")))


CODE = {0x8000: bytes([0x78, 0x18, 0xFB, 0xC2, 0x30, 0xA9, 0x34, 0x12, 0x20, 0x20, 0x80, 0xE2, 0x20, 0xEE, 0x00, 0x02, 0xB1, 0x10, 0x91, 0x12,
                       0xA1, 0x05, 0x06, 0x30, 0xD0, 0xEB, 0xDB]),
        0x8020: bytes([0xE2, 0x20, 0xA5, 0x10, 0xD0, 0x02, 0x85, 0x12, 0x06, 0x30, 0xC2, 0x20, 0x60])}


def _module(tmp, facts, name="ce_t"):
    man, graph = synth.analyze_with_graph(tmp, synth.lorom(CODE))
    prog = fp.build_program(man, graph, facts, vectors=fp.Vectors(reset=0x8000))
    return prog, emit.emit_module(prog, facts, emit.EmitOptions(name=name))


@pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")
@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_module_structure(tmp_path, facts):
    prog, mod = _module(tmp_path / "a", facts)
    members = sum(len(b.members) for v in prog.blocks.values() for b in v)
    assert mod.labels == members and mod.entries > 0 and mod.blocks == sum(len(v) for v in prog.blocks.values())
    c = mod.c
    for n in range(mod.labels):
        assert f"\nL{n}: " in c
    # I1: no timing number, no clock arithmetic, no old runtime
    for banned in ("shape_bus_clocks", "internal_clocks", "cpu_region_speed", "g_cycles", "master_clock", "ADD_CYCLES", "cpu_state", "g_cpu",
                   "RtlRead", "RtlWrite", "WramPtr", "snes_cycles"):
        assert banned not in c, banned
    assert "CE_EDGE(x" in c and "ce_end(x)" in c and "core_bridge" not in c.split("const CeModule")[0].split("_run(")[1]
    # the edge compare is the only clock read in the bodies (I8)
    body = c[c.index("_run(CeCtx"):]
    assert body.count("ce_clock") == 0 and body.count("CE_EDGE(") == mod.labels


@pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")
@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_deterministic_and_compiles(tmp_path, facts):
    _, a = _module(tmp_path / "a", facts)
    _, b = _module(tmp_path / "b", facts)
    assert a.c == b.c
    src = tmp_path / "m.c"
    src.write_text(a.c)
    inc = [f"-I{os.path.join(ROOT, 'runner', 'src', d)}" for d in ("snes", "snes/queue", "core")]
    import subprocess
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-Wno-unused-label", "-DSNESRECOMP_NEW_CORE", *inc,
                    "-c", str(src), "-o", str(tmp_path / "m.o")], check=True)


@pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")
@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_module_records_its_pairs_and_table_hashes(tmp_path, facts):
    # spec 6.9, 6.14 (fix/module-pair-bind): the module records every (behavior, timing) pair it was compiled for and the hash of that pair's
    # 65816 table (the facts' PAIR rows), so the runner can refuse it under another pair or under tables that changed since
    _, mod = _module(tmp_path / "a", facts)
    tab = re.search(r"static const CePair ce_t_pairs\[(\d+)\] = \{(.*?)\n\};", mod.c, re.S)
    assert tab, "no pair table in the module"
    rows = re.findall(r'\{ "(\w+)", "(\w+)", 0x([0-9a-f]{16})ull \}', tab.group(2))
    assert [(b, t, int(h, 16)) for b, t, h in rows] == [(p.behavior, p.timing, p.table_hash) for p in facts.pairs]
    assert int(tab.group(1)) == len(facts.pairs) == len(facts.models) ** 2
    init = mod.c[mod.c.index("const CeModule ce_t = {"):]
    assert f"ce_t_pairs, {len(facts.pairs)}u, ce_t_rules }};" in init.split("\n")[0]


def test_unknown_behavior_model_is_an_error():
    class F:
        models = [type("M", (), {"name": "nosuch"})()]
    with pytest.raises(ValueError):
        emit.emit_module(fp.Program(), F())


@pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")
@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_live_operand_sites(tmp_path, facts):
    # C42: a live operand is an immediate read at run time; its bytes are masked out of the tracked range. A site without an immediate is an error.
    code = bytes([0x18, 0xFB, 0xC2, 0x30, 0xA9, 0x34, 0x12, 0x80, 0xFE])                  # CLC; XCE; REP #$30; LDA #$1234; BRA *
    man, graph = synth.analyze_with_graph(tmp_path, synth.lorom({0x8000: code}))
    prog = fp.build_program(man, graph, facts, vectors=fp.Vectors(reset=0x8000))
    rom = [(0x008000, code)]
    mod = emit.emit_module(prog, facts, emit.EmitOptions(name="ce_l", rom_ranges=rom, live_pcs=frozenset({0x8004})))
    assert "ce_l_live0[" in mod.c
    live = mod.c[mod.c.index("ce_l_live0["):].split("{")[1].split("}")[0].split(",")
    assert [i for i, v in enumerate(live) if v.strip() == "1"] == [5, 6]
    with pytest.raises(ValueError):
        emit.emit_module(prog, facts, emit.EmitOptions(name="ce_l", rom_ranges=rom, live_pcs=frozenset({0x8000})))         # CLC


def _functions(c: str) -> dict:
    """The module's code functions (name -> text up to the next one): the parts and the router."""
    starts = [(m.start(), m.group(1)) for m in re.finditer(r"^int (\w+)\(CeCtx \*x, uint32_t label\) \{$", c, re.M)]
    return {name: c[s:(starts[i + 1][0] if i + 1 < len(starts) else len(c))] for i, (s, name) in enumerate(starts)}


def _split_module(tmp, facts, **opts):
    man, graph = synth.analyze_with_graph(tmp, synth.lorom(CODE))
    prog = fp.build_program(man, graph, facts, vectors=fp.Vectors(reset=0x8000))
    return prog, emit.emit_module(prog, facts, emit.EmitOptions(name="ce_s", **opts))


@pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")
@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_split_into_functions_gotos_stay_local(tmp_path, facts):
    """A module is many C functions (parts of whole blocks, at most part_labels labels unless one variant is larger); every goto names a label of
    its own function; a transfer to another part is a tail call; every label is in exactly one part and the router knows its part."""
    prog, one = _split_module(tmp_path / "a", facts, part_labels=0)
    _, tiny = _split_module(tmp_path / "b", facts, part_labels=1)
    assert one.parts == 1 and tiny.parts == tiny.blocks and tiny.blocks > 1
    for mod in (one, tiny):
        fns = _functions(mod.c)
        parts = {k: v for k, v in fns.items() if re.match(r"ce_s_p\d+$", k)}
        assert len(parts) == mod.parts and "ce_s_run" in fns
        seen = set()
        for name, text in parts.items():
            defined = set(int(n) for n in re.findall(r"^L(\d+): ", text, re.M))
            assert defined and not defined & seen
            seen |= defined
            for t in re.findall(r"goto L(\d+);", text):
                assert int(t) in defined, f"{name}: goto L{t} leaves the function"
        assert seen == set(range(mod.labels))
    assert tiny.cross > 0 and one.cross == 0 and "CE_TAIL(ce_s_p" in tiny.c
    assert tiny.c.count("CE_EDGE(") == one.c.count("CE_EDGE(") == one.labels


@pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")
@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_shards_compile_and_link(tmp_path, facts):
    """shards=N: the same module as N+1 translation units (the tables and the router, then the parts), compiled apart and linked as one shared
    object exporting the module; the single text (Module.c) is their concatenation's equivalent."""
    import subprocess
    _, mod = _split_module(tmp_path / "a", facts, part_labels=1, shards=3)
    assert len(mod.files) == 4 and mod.files[0][0] == "ce_s.c" and all(n.startswith("ce_s_part") for n, _ in mod.files[1:])
    inc = [f"-I{os.path.join(ROOT, 'runner', 'src', d)}" for d in ("snes", "snes/queue", "core")]
    objs = []
    for name, text in mod.files:
        (tmp_path / name).write_text(text)
        o = str(tmp_path / (name + ".o"))
        subprocess.run(["gcc", "-std=c11", "-fPIC", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-Wno-unused-label", "-DSNESRECOMP_NEW_CORE",
                        *inc, "-c", str(tmp_path / name), "-o", o], check=True)
        objs.append(o)
    so = str(tmp_path / "m.so")
    subprocess.run(["gcc", "-shared", *objs, "-o", so], check=True)
    syms = subprocess.run(["nm", "-D", "--defined-only", so], capture_output=True, text=True, check=True).stdout.split()
    assert "ce_s" in syms
    _, again = _split_module(tmp_path / "b", facts, part_labels=1, shards=3)
    assert again.files == mod.files
