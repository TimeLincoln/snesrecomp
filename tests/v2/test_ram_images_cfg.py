"""Step 3: the generator reads recomp/ram_images.cfg, compiles each image once, tells overlays apart, and emits g_ram_images[]."""
import os
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))
import pytest  # noqa: E402
from recompiler.v2 import cfg_loader  # noqa: E402
from recompiler.v2.cfg_loader import RamRoutine, fnv1a64, select_ram_images  # noqa: E402

A = bytes.fromhex("a901851060")            # LDA #1 ; STA $10 ; RTS
B = bytes.fromhex("a902851060")            # same shape, other byte
C = bytes.fromhex("ea60")


def line(base, data, entries=None, hash_=None, space="wram"):
    h = f"{fnv1a64(data) if hash_ is None else hash_:016x}"
    tail = f" entries={entries}" if entries else ""
    return f"ram_routine {space}:{base:06X} M1X1 {h} {data.hex()}{tail}\n"


def rr(base, data, entries=()):
    return RamRoutine(pc24=base, entry_m=1, entry_x=1, data=data, space="wram", image_hash=fnv1a64(data), entries=tuple(entries))


def test_select_dedups_merges_entries_and_flags_overlays():
    a = rr(0x7E2000, A, [(0x7E2000, 1, 1)])
    a2 = rr(0x7E2000, A, [(0x7E2002, 1, 0)])
    overlay = rr(0x7E2000, B)
    partial = rr(0x7E2003, C)
    other = rr(0x7E3000, C)
    acc, ov = select_ram_images([a, a2, overlay, partial, other])
    assert [x.pc24 for x in acc] == [0x7E2000, 0x7E3000]
    assert acc[0].entry_variants() == ((0x7E2000, 1, 1), (0x7E2002, 1, 0))
    assert ov == [overlay, partial]


def test_images_file_has_no_bank_header_and_refuses_other_directives(tmp_path):
    f = tmp_path / "ram_images.cfg"
    f.write_text("# generated\n" + line(0x7E2000, A))
    (got,) = cfg_loader.load_ram_images_cfg(str(f))
    assert (got.pc24, got.data) == (0x7E2000, A)
    f.write_text("func Foo 8000\n" + line(0x7E2000, A))
    with pytest.raises(ValueError):
        cfg_loader.load_ram_images_cfg(str(f))


def test_hash_must_match_the_bytes(tmp_path):
    f = tmp_path / "ram_images.cfg"
    f.write_text(line(0x7E2000, A, hash_=1))
    with pytest.raises(ValueError):
        cfg_loader.load_ram_images_cfg(str(f))


def fixture(tmp_path, images):
    rom = bytearray([0xFF] * 0x8000)
    rom[0:4] = bytes([0x20, 0x00, 0x20, 0x60])        # JSR $2000 ; RTS (the RAM target is dispatched at run time)
    rom[0x7FFC:0x7FFE] = bytes([0x00, 0x80])
    rom[0x7FEA:0x7FEC] = bytes([0xFF, 0xFF])
    rom[0x7FEE:0x7FF0] = bytes([0xFF, 0xFF])
    (tmp_path / "game.sfc").write_bytes(rom)
    cfg = tmp_path / "recomp"
    cfg.mkdir()
    (cfg / "bank00.cfg").write_text("bank = 00\nfunc I_RESET 8000 end:8004 entry_mx:1,1\n")
    (cfg / "ram_images.cfg").write_text("".join(images))
    return cfg


def emit(tmp_path, cfg, out="gen", flags=("--instruction-blocks", "--region-paced"), env=None):
    r = subprocess.run([sys.executable, str(ROOT / "tools" / "v2_emit.py"), "--rom", str(tmp_path / "game.sfc"), "--cfg-dir", str(cfg),
                        "--out-dir", str(tmp_path / out), "--no-host-root-scan", *flags], text=True, capture_output=True,
                       env=None if env is None else {**os.environ, **env})
    assert r.returncode == 0, r.stdout + r.stderr
    return (tmp_path / out / "dispatch_v2.c").read_text(), "".join(p.read_text() for p in (tmp_path / out).glob("*_v2.c"))


def test_emit_compiles_images_and_tables_overlays(tmp_path):
    cfg = fixture(tmp_path, [line(0x7E2000, A, "7E2000:M1X1"), line(0x7E2000, B, "7E2000:M1X1"), line(0x7F8000, C, "7F8000:M1X1")])
    table, everything = emit(tmp_path, cfg)
    # both compiled images have a body and a dispatch row; the overlay (same address, other bytes) has none and says so
    assert "bank_7E_2000_M1X1(CpuState *cpu) {" in everything
    assert "bank_7F_8000_M1X1(CpuState *cpu) {" in everything
    rows = re.findall(r"^    \{ 0, 0x([0-9A-F]{5})u, (\d+)u, 0x([0-9A-F]{16})ull, \w+, (\w+), (\d+)u \},  /\* ([^*]*) \*/", table, re.M)
    assert [(r[0], r[1], r[5]) for r in rows] == [("02000", "5", "wram $7E2000"), ("18000", "2", "wram $7F8000"),
                                                    ("02000", "5", "overlay, interpreted $7E2000")]
    assert rows[0][2] == f"{fnv1a64(A):016X}" and rows[2][2] == f"{fnv1a64(B):016X}"
    assert rows[0][4] == "1" and rows[2][4] == "0" and rows[2][3] == "NULL"
    assert "const unsigned g_ram_image_count = 3u;" in table
    assert "{ 0x7E2000u, { NULL, NULL, NULL, bank_7E_2000_M1X1 } }" in table
    assert "{ 0x7E2000u, 5u, " in table      # the v1 guard row of the compiled body is unchanged


def test_changing_the_images_file_regenerates(tmp_path):
    cfg = fixture(tmp_path, [line(0x7E2000, A, "7E2000:M1X1")])
    t1, _ = emit(tmp_path, cfg)
    (cfg / "ram_images.cfg").write_text(line(0x7E2000, B, "7E2000:M1X1"))
    t2, _ = emit(tmp_path, cfg)
    assert f"{fnv1a64(A):016X}" in t1 and f"{fnv1a64(B):016X}" in t2 and f"{fnv1a64(A):016X}" not in t2


def test_no_images_file_emits_an_empty_table(tmp_path):
    cfg = fixture(tmp_path, [])
    (cfg / "ram_images.cfg").unlink()
    table, _ = emit(tmp_path, cfg)
    assert "const unsigned g_ram_image_count = 0u;" in table


def test_images_need_region_paced_emission(tmp_path):
    """Compiled RAM code leaves for the interpreter at the instruction edge after a store hit it; only region-paced code has one after
    every instruction, so a build without it compiles no image (the table is empty, the bodies are absent)."""
    cfg = fixture(tmp_path, [line(0x7E2000, A, "7E2000:M1X1")])
    table, everything = emit(tmp_path, cfg, flags=())
    assert "const unsigned g_ram_image_count = 0u;" in table
    assert "bank_7E_2000" not in everything


def test_environment_names_the_images_file(tmp_path):
    """SNESRECOMP_RAM_IMAGES_CFG points both generators at an image set that lives outside the project (gate and measurement runs)."""
    cfg = fixture(tmp_path, [])
    (cfg / "ram_images.cfg").unlink()
    other = tmp_path / "elsewhere.cfg"
    other.write_text(line(0x7E2000, A, "7E2000:M1X1"))
    table, everything = emit(tmp_path, cfg, env={"SNESRECOMP_RAM_IMAGES_CFG": str(other)})
    assert "const unsigned g_ram_image_count = 1u;" in table and "bank_7E_2000_M1X1(CpuState *cpu) {" in everything


def test_sa1_images_are_tracked_never_decoded(tmp_path):
    """I-RAM / BW-RAM images (the SA-1's own RAM) get table rows so their bytes are tracked and verified, but no body: the SA-1 chip compiles
    ROM code only. The same offsets in other spaces are other images, not overlays of the WRAM one."""
    cfg = fixture(tmp_path, [line(0x7E2000, A, "7E2000:M1X1"), line(0x0100, A, "000100:M1X1", space="iram"),
                             line(0x2000, B, None, space="bwram")])
    table, everything = emit(tmp_path, cfg)
    rows = re.findall(r"^    \{ (\d), 0x([0-9A-F]{5})u, (\d+)u, 0x[0-9A-F]{16}ull, \w+, (\w+), (\d+)u \},", table, re.M)
    assert [(r[0], r[1], r[4]) for r in rows] == [("0", "02000", "1"), ("1", "00100", "0"), ("2", "02000", "0")]
    assert everything.count("RecompReturn bank_7E_2000_M1X1(CpuState *cpu) {") == 1


def test_branch_or_fall_through_out_of_an_image_continues_in_the_interpreter(tmp_path):
    """An image holds only the bytes a capture saw. A branch to bytes outside it (or running off its end) must hand the pc to the
    interpreter, never abandon the call (that skips the rest of the routine's effects)."""
    code = bytes.fromhex("a510d00ca511")      # LDA $10 ; BNE +12 (target past the image) ; LDA $11 (falls off the end)
    cfg = fixture(tmp_path, [line(0x7E2000, code, "7E2000:M1X1")])
    _, everything = emit(tmp_path, cfg)
    body = everything.split("bank_7E_2000_M1X1(CpuState *cpu) {", 1)[1].split("\nRecompReturn ", 1)[0]
    assert "cpu_unresolved_abandon_balanced" not in body, body
    assert body.count("interp_tier_dispatch_tail") >= 2, body
