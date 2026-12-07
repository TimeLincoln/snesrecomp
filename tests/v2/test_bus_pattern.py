"""The addresses compiled code publishes at an instruction's start (v2/bus_pattern.py) against interp816_decodeStart, on random
registers, for every opcode in every M/X width: tests/interp816/pub_stmt_test.c runs the emitted C."""
import os
import random
import shutil
import subprocess

import pytest

from v2 import bus_pattern

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def _cases():
    rnd = random.Random(7)
    out = ["static void (*const _unused)(void) = 0;"]
    rows = []
    for op in range(256):
        for m, x in ((1, 1), (1, 0), (0, 1), (0, 0)):
            b = bytes(rnd.randrange(256) for _ in range(3))
            pc24 = (0x80 << 16) | rnd.choice([0xC000 + rnd.randrange(0x100), 0xFFF0 + rnd.randrange(16)])
            stmt = bus_pattern.pub_stmt(op, b, m, x, pc24)
            name = f"c_{op:02x}_{m}{x}"
            out.append(f"static void {name}(const CpuState *cpu) {{ (void)cpu; {stmt or ''} }}")
            rows.append(f"    {{ 0x{op:02X}, {m}, {x}, 0x{pc24:06X}u, {{ 0x{op:02X}, {b[0]}, {b[1]}, {b[2]} }}, {name} }},")
    out.append("static const Case cases[] = {\n" + "\n".join(rows) + "\n};")
    return "\n".join(out)


@pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc")
def test_emitted_addresses_equal_decode_start(tmp_path):
    (tmp_path / "cases.inc").write_text(_cases())
    exe = tmp_path / "pub_stmt_test"
    subprocess.run(["gcc", "-std=gnu11", "-O1", "-Wall", "-Wno-unused-function", "-I", str(tmp_path),
                    "-I", os.path.join(ROOT, "runner/src"), "-I", os.path.join(ROOT, "runner/src/snes"),
                    os.path.join(ROOT, "tests/interp816/pub_stmt_test.c"),
                    os.path.join(ROOT, "runner/src/snes/aot_cycle_shapes.c"), os.path.join(ROOT, "runner/src/snes/interp816.c"),
                    "-o", str(exe)], check=True)
    r = subprocess.run([str(exe)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
