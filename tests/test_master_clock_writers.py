"""The S-CPU's master clock has no writer outside the clock calls (designs/log-entry.md, writer inventory).

cpu_clock_charge / cpu_clock_set (runner/src/cpu_state.h) are the only places that assign or add to CpuState::master_cycles; the
emitters write calls to them, never `cpu->master_cycles +=`. Reads are free. Fixtures in tests/ build their own CpuState and
are not part of the runtime."""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
WRITE = re.compile(r"(?<![\w>.])(?:g_cpu\.|\w+->)master_cycles\s*(?:\+=|-=|\*=|\|=|=(?!=))")
SKIP_LINE = re.compile(r"static inline void cpu_clock_(?:charge|set|restart)\(")
# CosimState / InterpExecutionShare copies hold the value for reports; they are not the clock.
COPIES = re.compile(r"\bout->master_cycles\b")


def _writers(paths):
    found = []
    for path in paths:
        for number, line in enumerate(path.read_text(errors="replace").splitlines(), 1):
            if WRITE.search(line) and not SKIP_LINE.search(line) and not COPIES.search(line):
                found.append(f"{path.relative_to(ROOT)}:{number}: {line.strip()}")
    return found


def test_no_writer_of_master_cycles_outside_the_clock_calls():
    sources = [p for d in ("runner/src", "runner/include", "recompiler", "tools") if (ROOT / d).is_dir()
               for ext in ("*.c", "*.h", "*.cpp", "*.py") for p in (ROOT / d).rglob(ext)]
    assert not _writers(sources), "\n".join(_writers(sources))


def test_the_clock_calls_are_defined_once_and_write_the_clock():
    text = (ROOT / "runner/src/cpu_state.h").read_text()
    assert len(re.findall(r"static inline void cpu_clock_charge\(", text)) == 1
    assert len(re.findall(r"static inline void cpu_clock_set\(", text)) == 1
    assert len(re.findall(r"static inline void cpu_clock_restart\(", text)) == 1
    assert "cpu->master_cycles += clocks;" in text and "cpu->master_cycles = clock;" in text


def test_emitters_charge_through_the_call():
    for name in ("codegen.py", "emit_function.py", "region_pacing.py", "region_pointers.py"):
        text = (ROOT / "recompiler/v2" / name).read_text()
        assert "cpu->master_cycles +=" not in text.replace("cpu->master_cycles +=\\s", ""), name
