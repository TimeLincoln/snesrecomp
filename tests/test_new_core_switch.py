"""The new timing core is behind SNESRECOMP_NEW_CORE: the CMake option defaults OFF, its sources are only appended under it, and
without the define every core translation unit is empty (the default build is the old core, unchanged)."""
import pathlib
import re
import shutil
import subprocess
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CMAKE = (ROOT / 'runner' / 'runner.cmake').read_text(encoding='utf-8', errors='replace')


def test_option_defaults_off_and_guards_the_sources():
    m = re.search(r'option\(SNESRECOMP_NEW_CORE\s+"[^"]*"\s+(\w+)\)', CMAKE)
    assert m, 'runner.cmake has no SNESRECOMP_NEW_CORE option'
    assert m.group(1) == 'OFF'
    block = re.search(r'if\(SNESRECOMP_NEW_CORE\)(.*?)endif\(\)', CMAKE, re.S)
    assert block, 'no if(SNESRECOMP_NEW_CORE) block'
    assert 'src/core/core_sched.c' in block.group(1) and 'add_compile_definitions(SNESRECOMP_NEW_CORE=1)' in block.group(1)
    # nothing of the core outside the guarded block
    outside = CMAKE.replace(block.group(0), '')
    assert 'src/core/' not in outside


def test_core_units_are_empty_without_the_switch(tmp_path):
    cc = shutil.which('gcc') or shutil.which('cc')
    if cc is None or shutil.which('nm') is None:
        pytest.skip('C toolchain unavailable')
    srcs = sorted((ROOT / 'runner' / 'src' / 'core').glob('*.c'))
    assert srcs
    for src in srcs:
        obj = tmp_path / (src.stem + '.o')
        subprocess.run([cc, '-std=c11', '-Wall', '-Wextra', '-Werror', '-c', '-Irunner/src/snes', '-Irunner/src/snes/queue',
                        '-Irunner/src/core', str(src), '-o', str(obj)], cwd=ROOT, check=True)
        out = subprocess.run(['nm', '--defined-only', str(obj)], capture_output=True, text=True, check=True).stdout
        assert out.strip() == '', f'{src.name} defines symbols without SNESRECOMP_NEW_CORE: {out}'


def test_desktop_host_exports_the_compiled_glue_under_the_switch():
    """`<title> --new-core-run --module PATH ROM` (the session, host_main.c) loads a compiled module that resolves the glue (ce_*) in the
    executable, as tools/newcore_build.py's core_run_cli exports it: the desktop host's link exports it when the core is built in (ELF)."""
    fn = re.search(r'function\(snesrecomp_target_desktop_host target\)(.*?)\nendfunction\(\)', CMAKE, re.S)
    assert fn, 'no snesrecomp_target_desktop_host'
    m = re.search(r'if\(SNESRECOMP_NEW_CORE\b[^)]*\)(.*?)endif\(\)', fn.group(1), re.S)
    assert m, 'the desktop host has no SNESRECOMP_NEW_CORE link step'
    assert '--export-dynamic-symbol=ce_*' in m.group(1)
