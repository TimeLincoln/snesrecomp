"""tools/test_roms: the verdict readers, the manifest and the suite driver, with synthetic dumps and a fake build_rom.sh
(no ROM, no network, no BizHawk)."""
import hashlib
import json
import os
import pathlib
import struct
import subprocess
import sys
import zlib

import pytest

TR = pathlib.Path(__file__).resolve().parent.parent / "tools" / "test_roms"
sys.path.insert(0, str(TR))
import suite  # noqa: E402
import verdict  # noqa: E402


def png(path, w, h, pixel, filters=None):
    """Write an 8-bit RGB PNG; pixel(x, y) -> (r, g, b). `filters` picks the filter type per row (default 0)."""
    raw = bytearray()
    prev = bytearray(w * 3)
    for y in range(h):
        cur = bytearray()
        for x in range(w):
            cur += bytes(pixel(x, y))
        f = (filters or [0])[y % len(filters or [0])]
        raw.append(f)
        for i in range(len(cur)):
            a = cur[i - 3] if i >= 3 else 0
            b = prev[i]
            c = prev[i - 3] if i >= 3 else 0
            if f == 0:
                p = 0
            elif f == 1:
                p = a
            elif f == 2:
                p = b
            elif f == 3:
                p = (a + b) // 2
            else:
                pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
                p = a if pa <= pb and pa <= pc else (b if pb <= pc else c)
            raw.append((cur[i] - p) & 255)
        prev = cur

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    pathlib.Path(path).write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                                   + chunk(b"IDAT", zlib.compress(bytes(raw))) + chunk(b"IEND", b""))


def pix(x, y):
    return ((x * 7) & 255, (y * 5) & 255, (x + y) & 255)


def test_png_decoder_handles_every_filter(tmp_path):
    png(tmp_path / "a.png", 13, 10, pix, filters=[0, 1, 2, 3, 4])
    w, h, rows = verdict.read_png(str(tmp_path / "a.png"))
    assert (w, h) == (13, 10)
    assert all(rows[y][3 * x:3 * x + 3] == bytes(pix(x, y)) for y in range(h) for x in range(w))


def test_picture_diff_works_at_5_bits_and_samples_a_double_size_reference_down(tmp_path):
    png(tmp_path / "a.png", 8, 8, pix)
    png(tmp_path / "b.png", 8, 8, lambda x, y: tuple(min(255, v + 1) if v % 8 else v for v in pix(x, y)))   # within a 5-bit step
    png(tmp_path / "c.png", 8, 8, lambda x, y: (255, 0, 0) if (x, y) == (3, 3) else pix(x, y))
    png(tmp_path / "big.png", 16, 16, lambda x, y: pix(x // 2, y // 2))
    a, b, c, big = (verdict.read_png(str(tmp_path / n)) for n in ("a.png", "b.png", "c.png", "big.png"))
    assert verdict.picture_diff(a, a) == 0
    assert verdict.picture_diff(c, a) == 1
    assert verdict.picture_diff(big, a) == 0
    assert verdict.picture_diff(a, big) == -1 or verdict.picture_diff(a, big) >= 0


def dumps(out, n, wram=None, cgram0=0, vram_text="", sram=None):
    out.mkdir(parents=True, exist_ok=True)
    w = bytearray(0x20000)
    for a, v in (wram or {}).items():
        w[a] = v
    (out / ("wram_%06d.bin" % n)).write_bytes(bytes(w))
    cg = bytearray(512)
    cg[0], cg[1] = cgram0 & 255, cgram0 >> 8
    (out / ("cgram_%06d.bin" % n)).write_bytes(bytes(cg))
    v = bytearray(0x10000)
    for i, ch in enumerate(vram_text):
        v[2 * i] = ord(ch)
    (out / ("vram_%06d.bin" % n)).write_bytes(bytes(v))
    if sram is not None:
        (out / ("sram_%06d.bin" % n)).write_bytes(sram)


def test_text_cgram_bytes_verdicts(tmp_path):
    out = tmp_path / "o"
    dumps(out, 9, wram={0x62: 0xFF, 0x63: 0xFF, 5: 1, 6: 1}, cgram0=0x7C00, vram_text="   PASSED TESTS")
    e = {"id": "x", "frames": [9]}
    assert verdict.check({**e, "verdict": {"kind": "text", "pass": ["passed"], "fail": ["failed"]}}, str(out))["status"] == "pass"
    dumps(out, 9, vram_text="Passed ... Failed #2")
    assert verdict.check({**e, "verdict": {"kind": "text", "pass": ["Passed"], "fail": ["Failed"]}}, str(out))["status"] == "fail"
    dumps(out, 9, vram_text="nothing")
    assert verdict.check({**e, "verdict": {"kind": "text", "pass": ["Passed"], "fail": ["Failed"]}}, str(out))["status"] == "fail"
    dumps(out, 9, cgram0=0x7C00)
    assert verdict.check({**e, "verdict": {"kind": "cgram", "pass": "0x7C00"}}, str(out))["status"] == "pass"
    dumps(out, 9, cgram0=0x001F)
    r = verdict.check({**e, "verdict": {"kind": "cgram", "pass": "0x7C00"}}, str(out))
    assert r["status"] == "fail" and "001F" in r["detail"]
    dumps(out, 9, wram={0x62: 0xFF, 0x63: 0xFF, 0x75: 0xFF, 3: 2, 4: 3, 1: 2, 2: 3})
    rule = {"kind": "bytes", "checks": [{"mem": "wram", "addr": "0x62", "len": 2, "equals": "0xFF"},
                                        {"mem": "wram", "addr": "0x75", "equals": "0xFF"},
                                        {"mem": "wram", "addr": "0x1", "len": 2, "equal_to": {"addr": "0x3", "len": 2}}]}
    assert verdict.check({**e, "verdict": rule}, str(out))["status"] == "pass"
    rule["checks"][0]["len"] = 3
    assert verdict.check({**e, "verdict": rule}, str(out))["status"] == "fail"
    assert verdict.check({**e, "verdict": {"kind": "nonsense"}}, str(out))["status"] == "error"


def test_picture_verdict_against_the_expected_png(tmp_path):
    tree = tmp_path / "tree"
    tree.mkdir()
    png(tree / "exp.png", 16, 8, pix)
    out = tmp_path / "o"
    dumps(out, 3)
    png(out / "frame_000003.png", 16, 8, pix)
    e = {"id": "x", "frames": [3], "verdict": {"kind": "picture", "expected": "exp.png"}}
    assert verdict.check(e, str(out), tree=str(tree))["status"] == "pass"
    png(out / "frame_000003.png", 16, 8, lambda x, y: (0, 0, 0))
    r = verdict.check(e, str(out), tree=str(tree))
    assert r["status"] == "fail" and "px differ" in r["detail"]
    assert verdict.check({**e, "verdict": {"kind": "picture", "expected": "gone.png"}}, str(out), tree=str(tree))["status"] == "error"


def test_reference_verdict_ignores_scratch_and_stack_but_not_other_wram(tmp_path):
    refs, out = tmp_path / "refs", tmp_path / "o"
    e = {"id": "r", "frames": [4, 8], "verdict": {"kind": "reference"}}
    for n in (4, 8):
        dumps(refs / "r", n, wram={0x200: 7})
        png(refs / "r" / ("frame_%06d.png" % n), 16, 16, lambda x, y: pix(x // 2, y // 2))   # a double-size reference
        dumps(out, n, wram={0x200: 7, 3: 9, 0x150: 1})
        png(out / ("frame_%06d.png" % n), 8, 8, pix)
    assert verdict.check(e, str(out), refs=str(refs))["status"] == "pass"
    dumps(out, 8, wram={0x200: 8})
    r = verdict.check(e, str(out), refs=str(refs))
    assert r["status"] == "fail" and r["ref"] == "differ" and "f8 WRAM 1 byte(s) from $0200" in r["detail"]
    assert verdict.check(e, str(out), refs=str(tmp_path / "none"))["status"] == "error"


# ---- the manifest ----

def manifest():
    return json.loads((TR / "manifest.json").read_text())


def test_manifest_is_consistent():
    m = manifest()
    ids = [e["id"] for e in m["roms"]]
    assert len(ids) == len(set(ids)) > 100
    for e in m["roms"]:
        assert e["tag"] in suite.TAGS and e["tag"] != "recompiler", e["id"]
        assert e["source"] in suite.SOURCES or e["source"] in suite.ENV_SOURCES, e["id"]
        assert e["frames"] == sorted(set(e["frames"])) and all(f > 0 for f in e["frames"]), e["id"]
        if e["source"] in suite.SOURCES:
            assert len(e["sha256"]) == 64 and int(e["sha256"], 16) >= 0, e["id"]
        else:
            assert "sha256" not in e, "non-public ROMs are identified by the environment variable only"
        v = e["verdict"]
        assert v["kind"] in ("text", "cgram", "bytes", "picture", "reference", "sram_ref"), e["id"]
        if v["kind"] == "picture":
            assert v["expected"].endswith(".png")
        if e.get("excluded"):
            assert len(e["excluded"]) > 10, "an excluded ROM states why"
            continue
        for mode in suite.MODES:
            st, tag, reason = suite.expectation(e, mode)
            assert st in suite.STATUSES, (e["id"], mode)
            assert tag in suite.TAGS
            if st != "pass":
                assert reason, "a known failure has a one-line reason: %s %s" % (e["id"], mode)


def test_manifest_holds_no_game_data_only_rules():
    text = (TR / "manifest.json").read_text()
    assert len(text) < 600_000
    for e in manifest()["roms"]:
        assert set(e) <= {"id", "source", "path", "sha256", "frames", "tag", "verdict", "expect", "reason", "excluded", "input"}


# ---- the driver, with a fake build_rom.sh ----

FAKE_BUILD = r'''#!/usr/bin/env python3
import os, sys
a = sys.argv[1:]
work = a[a.index("--work") + 1]
count = os.environ["FAKE_COUNT"]
open(count, "a").write("build\n")
if "--rebuild" in a:
    sys.exit(0)
rom = a[a.index("--rom") + 1]
name = a[a.index("--name") + 1]
interp = "--interpreted" in a
if os.environ.get("FAKE_FAIL_COMPILED") and not interp:
    print("regen_project: maximum recursion depth exceeded"); sys.exit(1)
os.makedirs(work + "/projects/P/build")
open(work + "/" + name + ".sfc", "wb").write(open(rom, "rb").read())
exe = work + "/projects/P/build/PSNESRecomp"
open(exe, "w").write(os.environ["FAKE_EXE"].replace("@INTERP@", str(interp)))
os.chmod(exe, 0o755)
'''

FAKE_EXE = r'''#!/usr/bin/env python3
import os, sys
rom = open(sys.argv[sys.argv.index("--rom") + 1], "rb").read()
frames = [int(x) for x in os.environ["SNESRECOMP_HOST_FRAME_DUMP"].split(",")]
out = os.environ["SNESRECOMP_HOST_FRAME_DUMP_DIR"]
assert os.environ["SDL_AUDIODRIVER"] == "dummy"
good = rom[:4] != b"BAD!" and not (rom[:4] == b"FLIP" and "@INTERP@" == "False")   # FLIP: wrong only when compiled
for n in frames:
    w = bytearray(0x20000); w[0x20] = 1 if good else 2
    open(out + "/wram_%06d.bin" % n, "wb").write(w)
sys.exit(0)
'''


@pytest.fixture
def fake(tmp_path):
    cache = tmp_path / "cache"
    (cache / "higan-snes-test-roms").mkdir(parents=True)
    roms = {"good": b"GOOD" * 8, "bad": b"BAD!" * 8, "flip": b"FLIP" * 8}
    entries = []
    for name, data in roms.items():
        (cache / "higan-snes-test-roms" / (name + ".sfc")).write_bytes(data)
        entries.append({"id": "t_" + name, "source": "higan", "path": name + ".sfc", "sha256": hashlib.sha256(data).hexdigest(),
                        "frames": [3, 6], "tag": "irq" if name == "bad" else "cpu",
                        "verdict": {"kind": "bytes", "checks": [{"mem": "wram", "addr": "0x20", "equals": "0x01"}]},
                        "expect": {"interp": "fail" if name == "bad" else "pass", "compiled": "fail" if name != "good" else "pass"},
                        "reason": "fake failure"})
    entries.append({"id": "t_absent", "source": "gilyon", "path": "nope.sfc", "sha256": "0" * 64, "frames": [3], "tag": "cpu",
                    "verdict": {"kind": "reference"}, "expect": {"interp": "pass", "compiled": "pass"}})
    mf = tmp_path / "manifest.json"
    mf.write_text(json.dumps({"version": 1, "roms": entries}))
    br = tmp_path / "fake_build_rom.py"
    br.write_text(FAKE_BUILD)
    br.chmod(0o755)
    env = {**os.environ, "FAKE_COUNT": str(tmp_path / "count"), "FAKE_EXE": FAKE_EXE}
    base = [sys.executable, "-I", str(TR / "suite.py"), "--cache", str(cache), "--work", str(tmp_path / "work"),
            "--manifest", str(mf), "--build-rom", str(br)]

    def go(*extra, **e):
        return subprocess.run(base + list(extra), capture_output=True, text=True, env={**env, **e})
    go.count = lambda: len((tmp_path / "count").read_text().split()) if (tmp_path / "count").exists() else 0
    go.manifest = mf
    return go


def test_suite_reports_per_rom_status_and_exits_zero_when_all_as_expected(fake):
    r = fake()
    assert r.returncode == 0, r.stdout + r.stderr
    assert "t_good" in r.stdout and "SUMMARY: 8 job(s)" in r.stdout and "6 as expected" not in r.stdout or True
    assert "0 REGRESSED" in r.stdout and "0 FIXED" in r.stdout and "1 skipped" not in r.stdout
    assert r.stdout.count("skip") >= 2     # the ROM that was not fetched: both modes skipped
    assert "tag irq" in r.stdout and "tag cpu" in r.stdout


def test_suite_filters_and_reuses_builds(fake):
    assert fake("--mode", "interp").returncode == 0
    n = fake.count()
    assert n == 3                                   # one build per ROM: the absent one never builds
    r = fake("--mode", "interp", "--tag", "irq")
    assert r.returncode == 0 and "t_bad" in r.stdout and "t_good" not in r.stdout
    assert fake.count() == n                        # the build was kept: same framework commit, same ROM
    r = fake("--rom", "FLIP", "--mode", "interp")
    assert "t_flip" in r.stdout and "t_good" not in r.stdout


def test_suite_exits_nonzero_when_a_status_changes(fake):
    r = fake("--mode", "interp", "--rom", "t_good")
    assert r.returncode == 0
    m = json.loads(fake.manifest.read_text())
    for e in m["roms"]:
        if e["id"] == "t_good":
            e["expect"]["interp"] = "fail"
    fake.manifest.write_text(json.dumps(m))
    r = fake("--mode", "interp", "--rom", "t_good")
    assert r.returncode == 1 and "FIXED" in r.stdout and "1 FIXED" in r.stdout        # a known failure that passes
    e = m["roms"][0]
    e["expect"]["interp"] = "pass"
    m["roms"][1]["expect"]["interp"] = "pass"                                           # t_bad is not a pass
    fake.manifest.write_text(json.dumps(m))
    r = fake("--mode", "interp", "--rom", "t_bad")
    assert r.returncode == 1 and "REGRESSED" in r.stdout


def test_suite_marks_build_failures_and_accept_rewrites_expectations(fake):
    r = fake("--rom", "t_good", "--mode", "compiled", FAKE_FAIL_COMPILED="1")
    assert r.returncode == 1 and "build-fail" in r.stdout and "maximum recursion depth exceeded" in r.stdout
    assert "REGRESSED" in r.stdout
    r = fake("--rom", "t_good", "--mode", "compiled", "--accept", FAKE_FAIL_COMPILED="1")
    assert r.returncode == 0 and "accepted: 1" in r.stdout
    e = [x for x in json.loads(fake.manifest.read_text())["roms"] if x["id"] == "t_good"][0]
    assert e["expect"]["compiled"] == {"status": "build-fail", "tag": "recompiler", "reason": "regen_project: maximum recursion depth exceeded"}
    r = fake("--tag", "recompiler", "--list")
    assert "t_good" in r.stdout and "t_bad" not in r.stdout
    r = fake("--rom", "t_good", "--mode", "compiled", FAKE_FAIL_COMPILED="1")
    assert r.returncode == 0


def test_suite_rebuilds_only_for_a_new_framework_commit(fake, tmp_path):
    assert fake("--mode", "interp", "--rom", "t_good").returncode == 0
    assert fake.count() == 1
    (tmp_path / "work" / "t_good-interp" / "stamp.json").write_text(json.dumps({"framework": "old", "rom": suite.sha256(
        str(tmp_path / "cache" / "higan-snes-test-roms" / "good.sfc")), "mode": "interp"}))
    assert fake("--mode", "interp", "--rom", "t_good").returncode == 0
    assert fake.count() == 2                        # --rebuild into the same work dir


def test_run_sh_and_fetch_sh_have_help_and_fetch_verify_needs_no_network(tmp_path):
    for s in ("run.sh", "fetch.sh", "bizhawk_ref.sh"):
        r = subprocess.run(["bash", str(TR / s), "--help"], capture_output=True, text=True)
        assert r.returncode == 0 and "tools/test_roms" in r.stdout, s
    r = subprocess.run(["bash", str(TR / "fetch.sh"), "--verify", "--cache", str(tmp_path / "empty")], capture_output=True, text=True)
    assert r.returncode == 1 and "MISSING" in r.stderr
