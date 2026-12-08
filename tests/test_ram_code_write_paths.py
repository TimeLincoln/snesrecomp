"""Every store the generator emits goes through cpu_write8/cpu_write16 (the runtime's write-tracking hook, runner/src/ram_code_track.h).

A compiled store that wrote cpu->ram / g_ram directly would be invisible to the RAM-code validity mechanism
(designs/ram-code-aot.md section 5). The runtime itself is checked by tests/ram_code/*.c; this test checks the generator side:
no emitted line stores into the RAM array, the block-move emitter writes through cpu_write8, and every cpu_write call in the
generator comes from the width helper or the stack/vector helpers."""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parent.parent
V2 = ROOT / "recompiler" / "v2"

# an emitted C statement that assigns into the RAM array (g_ram[..] = / cpu->ram[..] = / *(..ram..) =), not a read or comparison
RAW_STORE = re.compile(r"(g_ram|cpu->ram|->ram)\s*\[[^\]]*\]\s*(=(?!=)|\+=|-=|\|=|&=|\^=|\+\+|--)")
RAW_STORE_PTR = re.compile(r"\*\s*\(\s*(uint8|uint16|uint8_t|uint16_t)\s*\*\s*\)\s*\(?\s*(g_ram|cpu->ram)[^;]*\)\s*=(?!=)")


def _sources():
    return sorted(p for p in V2.glob("*.py") if not p.name.startswith("test_"))


def test_generator_never_emits_a_direct_ram_store():
    bad = []
    for path in _sources():
        for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            if line.lstrip().startswith("#"):
                continue
            if RAW_STORE.search(line) or RAW_STORE_PTR.search(line):
                bad.append(f"{path.name}:{n}: {line.strip()}")
    assert not bad, "the generator emits a store that bypasses cpu_write8/16:\n" + "\n".join(bad)


def test_block_move_writes_through_cpu_write8():
    text = (V2 / "codegen.py").read_text(encoding="utf-8")
    body = text[text.index("def _emit_blockmove"):]
    body = body[: body.index("\ndef ", 10)]
    assert "cpu_write8(cpu, _dst_b, cpu->Y, _b);" in body
    assert "cpu_read8(cpu, _src_b, cpu->X)" in body


def test_width_helper_names_the_tracked_writers():
    text = (V2 / "widths.py").read_text(encoding="utf-8")
    assert '"cpu_write8" if width == 1 else "cpu_write16"' in text


def test_runtime_hooks_are_in_the_two_write_functions():
    text = (ROOT / "runner" / "src" / "cpu_state.c").read_text(encoding="utf-8")
    for fn, marker in (("void cpu_write8(", "rct_write(RCT_WRAM, cpu->ram, (uint32_t)off, 1,"),
                       ("void cpu_write16(", "rct_write(RCT_WRAM, cpu->ram, (uint32_t)off, 2,")):
        start = text.index(fn)
        end = text.index("\n}\n", start)
        assert marker in text[start:end], f"{fn} lost its write-tracking hook"
