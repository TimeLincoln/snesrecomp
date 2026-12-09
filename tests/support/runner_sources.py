#!/usr/bin/env python3
"""runner_sources.py ROOT base|core: the C sources of the runner, one per line, taken from runner/runner.cmake (the list the real build uses).
base = SNESRECOMP_RUNNER_SOURCES without the SNESRECOMP_NEW_CORE block; core = base plus that block.
Left out: C++ files (the mod runtime, text xlate), and the options that are off in a default build (SNES_COSIM)."""
import re, sys
root, cfg = sys.argv[1], sys.argv[2]
t = re.sub(r"#[^\n]*", "", open(root + "/runner/runner.cmake", encoding="utf-8", errors="replace").read())
nc = re.search(r"if\(SNESRECOMP_NEW_CORE\)(.*?)\nendif\(\)", t, re.S)
core = set(re.findall(r"\$\{SNESRECOMP_RUNNER_ROOT\}/(src/[\w/]+\.c)\b", nc.group(1))) if nc else set()
out = []
for m in re.finditer(r"(?:set|list)\(\s*(?:APPEND\s+)?SNESRECOMP_RUNNER_SOURCES\b(.*?)\n?\s*\)", t, re.S):
    for f in re.findall(r"\$\{SNESRECOMP_RUNNER_ROOT\}/(src/[\w/]+\.c)\b", m.group(1)):
        if f not in out and "cosim" not in f: out.append(f)
if cfg == "base": out = [f for f in out if f not in core]
print("\n".join(out))
