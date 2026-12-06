"""tools/trace_compare.py: lockstep diff of two SNESRECOMP_BEAM_TRACE logs (interpreted ` I` marker stripped)."""
import pathlib
import subprocess
import sys
import tempfile

REPO = pathlib.Path(__file__).resolve().parent.parent.parent
TOOL = REPO / "tools" / "trace_compare.py"

LINES = [
    "frame 1 1",
    "00/8000 A:0000 X:0000 Y:0000 S:01FF D:0000 B:00 P:34 M:100 V:  0 H:  0",
    "00/8003 A:0001 X:0000 Y:0000 S:01FF D:0000 B:00 P:34 M:112 V:  0 H:  5",
    "00/8005 A:0002 X:0000 Y:0000 S:01FF D:0000 B:00 P:34 M:120 V:  0 H:  9",
]


def _run(ref, got, *extra):
    return subprocess.run([sys.executable, "-I", str(TOOL), *extra, str(ref), str(got)],
                          capture_output=True, text=True)


def _tmp():
    return pathlib.Path(tempfile.mkdtemp(prefix="trace_compare_"))


def _write(path, lines):
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def test_identical_ignores_interpreted_marker():
    _T = _tmp()
    ref = _write(_T / "ref.trace", LINES)
    marked = list(LINES)
    marked[2] += " I"   # the interpreted build marks the instruction it ran itself
    got = _write(_T / "got.trace", marked)
    r = _run(ref, got)
    assert r.returncode == 0, r.stdout + r.stderr
    assert r.stdout.startswith("identical: 4 lines")


def test_first_divergence_reported_with_context():
    _T = _tmp()
    ref = _write(_T / "ref.trace", LINES)
    bad = list(LINES)
    bad[3] = bad[3].replace("A:0002", "A:0003")
    got = _write(_T / "got.trace", bad)
    r = _run(ref, got, "--context", "2")
    assert r.returncode == 1
    assert "first divergence at line 4" in r.stdout
    assert "A:0002" in r.stdout and "A:0003" in r.stdout
    assert "00/8003" in r.stdout          # two lines of context before the divergence


def test_prefix_reports_end_of_file():
    _T = _tmp()
    ref = _write(_T / "ref.trace", LINES)
    got = _write(_T / "got.trace", LINES[:2])
    r = _run(ref, got)
    assert r.returncode == 1
    assert "first divergence at line 3" in r.stdout
    assert "<end of file after 2 lines>" in r.stdout


def test_usage_error_on_missing_file():
    _T = _tmp()
    ref = _write(_T / "ref.trace", LINES)
    r = _run(ref, _T / "missing.trace")
    assert r.returncode == 2


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"{t.__name__}: ok")
