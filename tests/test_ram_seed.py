"""tools/compile_list/ram_seed.py: capture records -> ram_routine image lines (synthetic ROM and captures only)."""
import json
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
TOOL = ROOT / "tools" / "compile_list" / "ram_seed.py"
sys.path.insert(0, str(ROOT / "tools" / "compile_list"))
import ram_seed  # noqa: E402


def rec(space="wram", off=0x2000, data=b"\xA9\x01\x85\x10\x60\xEA\xEA", entries=((0x7E2000, 1, 1, 0),), modified=False, versions=1):
    return {"space": space, "off": off, "len": len(data), "hash": f"{ram_seed.fnv64(data):016x}", "versions": versions,
            "modified": modified, "execs": 10, "cycles": 40, "bytes": data.hex().upper(),
            "entries": [{"pc": f"0x{pc:06X}", "m": m, "x": x, "e": e, "count": 1} for pc, m, x, e in entries]}


def write_capture(tmp, records, name="CAPTURE.json"):
    p = tmp / name
    p.write_text(json.dumps({"ram_code": records}))
    return str(p)


def project(tmp):
    (tmp / "proj" / "recomp").mkdir(parents=True)
    return tmp / "proj"


def test_stable_range_becomes_a_line_with_captured_bytes(tmp_path):
    rom = bytes(range(256)) * 4
    cap = write_capture(tmp_path, [rec()])
    lines, report = ram_seed.build(ram_seed.load_records([cap]), rom)
    h = f"{ram_seed.fnv64(bytes.fromhex('A90185106 0EAEA'.replace(' ', ''))):016x}"
    assert lines == [f"ram_routine wram:7E2000 M1X1 {h} a901851060eaea entries=7E2000:M1X1"]
    assert "rom_src=none" in report[0]


def test_rom_bytes_win_when_the_image_is_in_the_rom(tmp_path):
    data = bytes([0xA9, 0x01, 0x85, 0x10, 0x60, 0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0xEA, 0x60])
    rom = b"\xFF" * 100 + data + b"\xFF" * 50
    lines, report = ram_seed.build(ram_seed.load_records([write_capture(tmp_path, [rec(data=data)])]), rom)
    assert len(lines) == 1 and "content@0x64" in report[0]


def test_refuses_a_range_the_rom_holds_only_in_part(tmp_path):
    data = bytes(range(0x10, 0x30))
    changed = bytearray(data)
    changed[20] ^= 0xFF                          # same first 16 bytes, different later byte
    rom = b"\x00" * 64 + bytes(data) + b"\x00" * 64
    lines, report = ram_seed.build(ram_seed.load_records([write_capture(tmp_path, [rec(data=bytes(changed))])]), rom)
    assert lines == [] and report[0].startswith("refuse")


def test_modified_short_and_entryless_records_are_not_images(tmp_path):
    rom = b"\x00" * 64
    recs = [rec(off=0x100, modified=True, versions=3), rec(off=0x200, data=b"\xA9\x01\x60"), rec(off=0x300, entries=())]
    lines, report = ram_seed.build(ram_seed.load_records([write_capture(tmp_path, recs)]), rom)
    assert lines == []
    assert any("modified" in r for r in report) and any("3 bytes" in r for r in report) and any("no entry" in r for r in report)


def test_overlays_and_mirror_entries_and_capture_merge(tmp_path):
    a = b"\xA9\x01\x85\x10\x60\xEA\xEA"
    b = b"\xA9\x02\x85\x10\x60\xEA\xEA"
    # two different images at one address (overlays); a mirror entry ($00:2000) folds into $7E:2000; two captures merge entries
    c1 = write_capture(tmp_path, [rec(data=a, entries=((0x002000, 1, 1, 0),)), rec(data=b)], "a.json")
    c2 = write_capture(tmp_path, [rec(data=a, entries=((0x7E2004, 1, 0, 0),))], "b.json")
    lines, _ = ram_seed.build(ram_seed.load_records([c1, c2]), b"\x00" * 32)
    assert len(lines) == 2
    la = [l for l in lines if "a90185" in l][0]
    assert la.endswith("entries=7E2000:M1X1,7E2004:M1X0")
    assert [l for l in lines if "a90285" in l]


def test_sa1_spaces_need_the_flag_and_only_the_project_is_written(tmp_path):
    cap = write_capture(tmp_path, [rec(space="iram", off=0x100, entries=((0x000100, 1, 1, 0),))])
    assert ram_seed.build(ram_seed.load_records([cap]), b"")[0] == []
    assert len(ram_seed.build(ram_seed.load_records([cap]), b"", sa1=True)[0]) == 1
    proj = project(tmp_path)
    romp = tmp_path / "rom.sfc"
    romp.write_bytes(b"\x00" * 64)
    cap = write_capture(tmp_path, [rec()])
    r = subprocess.run([sys.executable, "-I", str(TOOL), str(proj), str(romp), cap], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    out = (proj / "recomp" / "ram_images.cfg").read_text()
    assert out.count("ram_routine wram:7E2000") == 1
    assert not any(p.name == "ram_images.cfg" for p in tmp_path.iterdir())
    r = subprocess.run([sys.executable, "-I", str(TOOL), str(tmp_path), str(romp), cap], capture_output=True, text=True)
    assert r.returncode == 1                       # not a generated project: no recomp/
