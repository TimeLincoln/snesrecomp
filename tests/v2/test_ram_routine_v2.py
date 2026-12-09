"""`ram_routine` v2 lines (tools/compile_list/ram_seed.py output): image identity and every entry; v1 lines keep working."""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
import pytest  # noqa: E402
from recompiler.v2 import cfg_loader  # noqa: E402


def load(tmp_path, body):
    p = tmp_path / "bank00.cfg"
    p.write_text("bank = 00\n" + body)
    return cfg_loader.load_bank_cfg(p)


def test_v1_line_is_unchanged(tmp_path):
    cfg = load(tmp_path, "ram_routine 7F8000 M1X1 A9F08D01026B\n")
    r = cfg.ram_routines[0]
    assert (r.pc24, r.entry_m, r.entry_x, r.data, r.image_hash) == (0x7F8000, 1, 1, bytes.fromhex("A9F08D01026B"), 0)
    assert r.entry_variants() == ((0x7F8000, 1, 1),)


def test_v2_line_carries_hash_and_entries(tmp_path):
    cfg = load(tmp_path, "ram_routine wram:7E2000 M1X1 bdab16dd8ea128b2 a901851060eaea entries=7E2000:M1X1,7E2004:M1X0\n")
    r = cfg.ram_routines[0]
    assert (r.space, r.pc24, r.image_hash) == ("wram", 0x7E2000, 0xBDAB16DD8EA128B2)
    assert r.data == bytes.fromhex("a901851060eaea")
    assert r.entry_variants() == ((0x7E2000, 1, 1), (0x7E2004, 1, 0))


@pytest.mark.parametrize("line", [
    "ram_routine iram:0007FC M1X1 bdab16dd8ea128b2 a901851060eaea\n",          # runs past the end of I-RAM
    "ram_routine sram:000100 M1X1 bdab16dd8ea128b2 a901851060eaea\n",          # not a RAM space of the generator
    "ram_routine wram:7E2000 M1X1 0011 a901851060eaea\n",                      # short hash
    "ram_routine wram:7E2000 M1X1 bdab16dd8ea128b2 a901851060eaea entries=7E3000:M1X1\n",   # entry outside the image
    "ram_routine wram:7E2000 M1X1 bdab16dd8ea128b2 a9018 entries=7E2000:M1X1\n",           # odd hex
    "ram_routine wram:008000 M1X1 bdab16dd8ea128b2 a901851060eaea\n",          # not a WRAM base
])
def test_bad_v2_lines_are_refused(tmp_path, line):
    with pytest.raises(ValueError):
        load(tmp_path, line)


def test_sa1_spaces_take_offsets_not_banks(tmp_path):
    cfg = load(tmp_path, "ram_routine iram:0000A4 M1X1 bdab16dd8ea128b2 a901851060eaea entries=0000A4:M1X1\n"
                         "ram_routine bwram:012000 M1X1 bdab16dd8ea128b2 a901851060eaea\n")
    a, b = cfg.ram_routines
    assert (a.space, a.pc24, a.entry_variants()) == ("iram", 0xA4, ((0xA4, 1, 1),))
    assert (b.space, b.pc24) == ("bwram", 0x12000)
