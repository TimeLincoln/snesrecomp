"""The front end's shape-table facts (designs/frontend.md §0): the game-independent facts the front end takes from the 65816 shape
tables instead of computing them: per (opcode, mode) the runtime-extras mask (OR over every registered model) and the most bus cycles
of any entry (for the block caps), and the behavior-variant key list (shape65_variant_keys; spec 6.2g). Built from runner/src by a small
C tool; the front end never derives these from an addressing-mode rule."""
import shutil

import pytest

from newcore import shape_facts as sf

pytestmark = pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")

DL, CROSS, TAKEN = sf.X_DL, sf.X_CROSS, sf.X_TAKEN


@pytest.fixture(scope="module")
def facts(tmp_path_factory):
    return sf.build(out_dir=str(tmp_path_factory.mktemp("facts")))


def test_models_and_every_opcode_mode(facts):
    assert [m.name for m in facts.models][:3] == ["bsnes", "fpga", "mesence"]
    assert len(facts.mask) == 256 * 5 and len(facts.cycles) == 256 * 5


def test_extras_masks_come_from_the_table(facts):
    assert facts.mask[(0xEA, 4)] == 0                    # NOP: nothing at run time
    assert facts.mask[(0xA5, 4)] == DL                   # LDA dp: D.l != 0
    assert facts.mask[(0xBD, 1)] & CROSS                 # LDA abs,X, 8-bit index: page cross
    assert not facts.mask[(0xBD, 2)] & CROSS             # 16-bit index: always the extra cycle, no bit
    assert facts.mask[(0xD0, 4)] & TAKEN                 # BNE: taken
    assert not facts.mask[(0xD0, 4)] & CROSS             # native: a taken branch across a page is not a bit
    assert facts.mask[(0xD0, 0)] == TAKEN | CROSS        # emulation: it is (spec 5.2, shape65.h)
    for (op, mode), m in facts.mask.items():
        assert m & ~(DL | CROSS | TAKEN) == 0, (op, mode, m)


def test_cycle_counts_are_bus_cycle_counts(facts):
    assert facts.cycles[(0xEA, 4)] == 2                  # NOP: opcode fetch + internal
    assert facts.cycles[(0xAD, 4)] == 5                  # LDA abs, 16-bit A: F O O R R
    assert facts.cycles[(0xAD, 1)] == 4                  # 8-bit A


def test_behavior_variant_keys(facts):
    # 314 today: every one is bsnes/fpga vs mesence; bsnes and fpga are in the same group (spec 6.2g, emitter-inventory piece 3) except WAI,
    # fpga's own behavior override (FPGA_WAI_THREE_INTERNALS, FIII; user decision 2026-12-09): WAI's keys were already variants (mesence F),
    # now with three groups (bsnes FII, fpga FIII, mesence F), so the count stays
    assert len(facts.variants) == 314
    i_b, i_f = [m.name for m in facts.models].index("bsnes"), [m.name for m in facts.models].index("fpga")
    for (key, extras), groups in facts.variants.items():
        if key & 0xFF == 0xCB and (key >> 11) & 7 == 0:
            assert len(set(groups)) == 3 and groups[i_b] == 0
        else:
            assert groups[i_b] == groups[i_f] == 0 and max(groups) >= 1
    # the E-mode RMW8 dummy write: INC abs (EE) in emulation mode, every extras combination
    for x in range(8):
        assert (sf.s65_key(0xEE, 0), x) in facts.variants
    assert (sf.s65_key(0xEE, 1), 0) not in facts.variants   # native: no difference
    assert (sf.s65_key(0xCB, 4), 0) in facts.variants        # WAI, every mode


def test_is_variant_resolves_runtime_extras(facts):
    k = sf.s65_key(0xEE, 0)
    assert facts.is_variant(k, facts.mask[(0xEE, 0)])
    assert not facts.is_variant(sf.s65_key(0xEA, 4), 0)
    # a flagged key is flagged whatever the run time resolves: every extras combination inside the mask is looked at
    assert facts.is_variant(sf.s65_key(0x06, 0), facts.mask[(0x06, 0)])    # ASL dp, E mode, DL at run time


def test_pairs_name_every_behavior_timing_pair_with_its_table_hash(facts):
    # spec 6.9, 6.14 (fix/module-pair-bind): the facts list every (behavior, timing) pair of the registered models with the hash of the pair's
    # 65816 table; the emitter writes them into the module and the runner binds it only under a listed pair with the same hash
    names = [m.name for m in facts.models]
    assert [(p.behavior, p.timing) for p in facts.pairs] == [(b, t) for b in names for t in names]
    for m in facts.models:
        assert facts.pair_hash(m.name, m.name) == m.table_hash          # a pure pair's table is the model's
    # bsnes and fpga run the same interpreter variant but are not the same execution model (fpga's WAI): their pairs are told apart
    assert facts.pair_hash("fpga", "fpga") != facts.pair_hash("bsnes", "fpga")
    assert facts.pair_hash("nosuch", "bsnes") is None


def test_parse_is_deterministic_and_rejects_garbage():
    text = ("MODEL bsnes 1\nMODEL mesence 2\nPAIR bsnes bsnes 1\nPAIR bsnes mesence 3\nPAIR mesence bsnes 4\nPAIR mesence mesence 2\n"
            "RULES bsnes bsnes 00000000000000a1\nIDLE bsnes after 24:1 96:2\nIDLE bsnes irq 24:1\nIDLE bsnes end\nSW bsnes dpx_e_ptr 0\nSW bsnes rmw_e_internal 0\nINTP bsnes irq 239 0\n"
            "RULES mesence mesence 00000000000000b2\nSW mesence dpx_e_ptr 1\nSW mesence rmw_e_internal 1\nREF 1 dpx_e_ptr\n"
            "OP 0 0 0 7\nVAR 000000EE 0 2 0 1\nEND 1\n")
    f = sf.parse(text)
    assert f.rules["bsnes"].idle_after(96) == 2 and f.rules["bsnes"].idle_irq(24) and f.rules["bsnes"].int_p["irq"] == (239, 0)
    assert f.rules["mesence"].engine == "mesence" and f.rules["mesence"].hash == 0xb2 and f.rules["mesence"].sw["dpx_e_ptr"] == 1 and f.refs[1] == ("dpx_e_ptr",)
    assert f.mask[(0, 0)] == 0 and f.cycles[(0, 0)] == 7 and f.variants[(0xEE, 0)] == (0, 1)
    with pytest.raises(ValueError):
        sf.parse(text.replace("END 1", "END 2"))      # the variant count must match
    with pytest.raises(ValueError):
        sf.parse(text.replace("RULES mesence mesence 00000000000000b2\n", ""))      # a model without instruction-behavior rows (an older tool's text)
    with pytest.raises(ValueError):
        sf.parse("MODEL bsnes 1\nPAIR bsnes bsnes 1\nOP 0 0 9 2\nEND 0\n")  # an extras bit outside DL|CROSS|TAKEN
    with pytest.raises(ValueError):
        sf.parse("MODEL bsnes 1\nMODEL mesence 2\nOP 0 0 0 7\nVAR 000000EE 0 2 0 1\nEND 1\n")   # facts without the pairs (an older tool's text)
    with pytest.raises(ValueError):
        sf.parse(text.replace("PAIR mesence mesence 2", "PAIR mesence mesence 5"))   # a pure pair's hash is its MODEL hash
