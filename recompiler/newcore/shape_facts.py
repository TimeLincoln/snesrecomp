"""The 65816 shape-table facts of the new compiler's front end (designs/frontend.md §0; spec 5.2, 6.2g).

The front end takes from the shape tables, never from its own rules: the runtime-extras mask of every (opcode, mode) (which of DL, CROSS,
TAKEN change the entry under any registered model), the most bus cycles of any entry (an access count, for the block caps), and the
behavior-variant keys (keys whose access sequence differs between behavior models; timing ignored), and every (behavior, timing) pair with
the hash of its 65816 table (the module records them; the runner binds a module only under a pair it lists, spec 6.9, 6.14). `build` compiles
recompiler/newcore/shape65_facts.c with the runner's shape sources and parses its output; `parse` reads that text.
"""
from __future__ import annotations

import os
import shutil
import subprocess
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from newcore.block_table import MODES, X_CROSS, X_DL, X_IRQ, X_TAKEN, s65_key  # noqa: F401  (re-exported for callers)

RUNTIME_EXTRAS = X_DL | X_CROSS | X_TAKEN
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


@dataclass(frozen=True)
class Model:
    name: str
    table_hash: int


@dataclass(frozen=True)
class Pair:
    behavior: str
    timing: str
    table_hash: int     # the pair's 65816 table (shape65_for_pair); a pure pair's is its model's table_hash


@dataclass
class ModelRules:
    """One model's instruction-behavior rows as the S-CPU unit gives them (runner/src/snes/insn_rules.h; the dump's RULES / IDLE / SW / INTP rows)."""
    hash: int = 0                                                      # ir_hash of the rows: the compiled module records it and binds only under the same
    engine: str = ""                                                   # the interpreter variant that runs these rows
    idle: Dict[str, Dict[int, int]] = field(default_factory=lambda: {"after": {}, "irq": {}, "end": {}})   # R1: opcode -> value (nonzero only)
    sw: Dict[str, int] = field(default_factory=dict)                   # R3 switches
    int_p: Dict[str, Tuple[int, int]] = field(default_factory=dict)    # kind -> (and, or)
    op_mode: List[str] = field(default_factory=list)                   # R2: the mode name of each opcode
    prog: Dict[str, Tuple[Tuple[str, str, str, int], ...]] = field(default_factory=dict)   # R2: mode name -> its steps (kind, cond, rule, arg), names as the dump gives them

    def program(self, op: int) -> Tuple[Tuple[str, str, str, int], ...]:
        """The step program of the opcode's mode (empty: no operand-derived accesses)."""
        if len(self.op_mode) != 256:
            raise ValueError("the facts carry no mode rows (OPMODE): they come from an older tool")
        return self.prog.get(self.op_mode[op], ())

    def idle_after(self, op: int) -> int:
        return self.idle["after"].get(op, 0)

    def idle_irq(self, op: int) -> bool:
        return self.idle["irq"].get(op, 0) != 0

    def idle_end(self, op: int) -> int:
        return self.idle["end"].get(op, 0)


@dataclass
class Facts:
    models: List[Model] = field(default_factory=list)
    pairs: List[Pair] = field(default_factory=list)                         # every (behavior, timing) pair, behavior-major in model order
    mask: Dict[Tuple[int, int], int] = field(default_factory=dict)          # (opcode, mode) -> runtime extras that matter
    cycles: Dict[Tuple[int, int], int] = field(default_factory=dict)        # (opcode, mode) -> most bus cycles of any entry
    variants: Dict[Tuple[int, int], Tuple[int, ...]] = field(default_factory=dict)   # (key, extras) -> group per model
    rules: Dict[str, ModelRules] = field(default_factory=dict)                       # model -> its instruction-behavior rows
    refs: Dict[int, Tuple[str, ...]] = field(default_factory=dict)                   # opcode -> the R3 switches it reads (emulation mode)

    def pair_hash(self, behavior: str, timing: str) -> Optional[int]:
        for p in self.pairs:
            if p.behavior == behavior and p.timing == timing:
                return p.table_hash
        return None

    def variant_entries(self, key: int, rt_mask: int) -> List[Tuple[int, int]]:
        """The variant-list entries an instruction with shape `key` and runtime extras `rt_mask` can resolve to at execution: every
        extras combination inside the mask (OR-ed with the key's static extras), and its idleIRQ entry (decided by the event)."""
        base, static = key & 0xFFFF, (key >> 16) & RUNTIME_EXTRAS
        out = []
        sub = rt_mask & RUNTIME_EXTRAS
        s = sub
        while True:
            e = (base, static | s)
            if e in self.variants:
                out.append(e)
            if s == 0:
                break
            s = (s - 1) & sub
        irq = (base | (X_IRQ << 16), 0)
        if irq in self.variants:
            out.append(irq)
        return sorted(out)

    def is_variant(self, key: int, rt_mask: int) -> bool:
        return bool(self.variant_entries(key, rt_mask))

    def groups(self, key: int, rt_mask: int) -> Tuple[int, ...]:
        """The member's behavior groups: models in the same group run the same body. One group per model that differs anywhere among the
        member's entries (refined over all of them, numbered by first appearance, model 0 is group 0); all zeros when not a variant."""
        sig = [tuple(self.variants[e][i] for e in self.variant_entries(key, rt_mask)) for i in range(len(self.models))]
        first: Dict[Tuple[int, ...], int] = {}
        return tuple(first.setdefault(s, len(first)) for s in sig)


def parse(text: str) -> Facts:
    f = Facts()
    end: Optional[int] = None
    for n, line in enumerate(text.splitlines(), 1):
        w = line.split()
        if not w:
            continue
        if w[0] == "MODEL" and len(w) == 3:
            f.models.append(Model(w[1], int(w[2], 16)))
        elif w[0] == "PAIR" and len(w) == 4:
            f.pairs.append(Pair(w[1], w[2], int(w[3], 16)))
        elif w[0] == "OP" and len(w) == 5:
            op, mode, mask, cyc = (int(v) for v in w[1:])
            if not (0 <= op < 256 and 0 <= mode < MODES) or mask & ~RUNTIME_EXTRAS:
                raise ValueError(f"line {n}: bad OP row {line!r}")
            f.mask[(op, mode)] = mask
            f.cycles[(op, mode)] = cyc
        elif w[0] == "VAR" and len(w) == 4 + len(f.models):
            f.variants[(int(w[1], 16), int(w[2]))] = tuple(int(v) for v in w[4:])
        elif w[0] == "RULES" and len(w) == 4:
            r = f.rules.setdefault(w[1], ModelRules())
            r.engine, r.hash = w[2], int(w[3], 16)
        elif w[0] == "IDLE" and len(w) >= 3 and w[2] in ("after", "irq", "end"):
            f.rules.setdefault(w[1], ModelRules()).idle[w[2]] = {int(a): int(b) for a, b in (t.split(":") for t in w[3:])}
        elif w[0] == "SW" and len(w) == 4:
            f.rules.setdefault(w[1], ModelRules()).sw[w[2]] = int(w[3])
        elif w[0] == "INTP" and len(w) == 5:
            f.rules.setdefault(w[1], ModelRules()).int_p[w[2]] = (int(w[3]), int(w[4]))
        elif w[0] == "OPMODE" and len(w) == 258:
            f.rules.setdefault(w[1], ModelRules()).op_mode = list(w[2:])
        elif w[0] == "PROG" and len(w) >= 4:
            steps = []
            for t in w[3:]:
                k, c, r, a = t.split(":")
                steps.append((k, c, r, int(a)))
            f.rules.setdefault(w[1], ModelRules()).prog[w[2]] = tuple(steps)
        elif w[0] == "REF" and len(w) >= 3:
            f.refs[int(w[1])] = tuple(w[2:])
        elif w[0] == "END" and len(w) == 2:
            end = int(w[1])
        else:
            raise ValueError(f"line {n}: not a facts row {line!r}")
    if end is None or end != len(f.variants):
        raise ValueError(f"variant count {len(f.variants)} != END {end}")
    names = [m.name for m in f.models]
    if [(p.behavior, p.timing) for p in f.pairs] != [(b, t) for b in names for t in names]:
        raise ValueError("the PAIR rows are not every (behavior, timing) pair of the MODEL rows (facts from an older tool?)")
    for m in f.models:
        if m.name not in f.rules or not f.rules[m.name].engine or not {"dpx_e_ptr", "rmw_e_internal"} <= set(f.rules[m.name].sw):
            raise ValueError(f"the facts have no instruction-behavior rows for model {m.name} (facts from an older tool?)")
        if f.pair_hash(m.name, m.name) != m.table_hash:
            raise ValueError(f"the pure pair of {m.name} has another hash than its MODEL row")
    return f


_SOURCES = ("snes/shape65_variants.c", "snes/shape65.c", "snes/shape_model.c", "snes/shape_models_builtin.c", "snes/aot_cycle_shapes.c",
            "snes/interp816.c", "snes/queue/qm_base.c", "snes/announce.c")


def build(out_dir: str, root: str = ROOT, cc: Optional[str] = None) -> Facts:
    """Compile and run the facts tool from `root`'s runner sources; the text is kept as <out_dir>/shape65_facts.txt."""
    cc = cc or os.environ.get("CC") or shutil.which("gcc") or "gcc"
    src = os.path.join(root, "runner", "src")
    os.makedirs(out_dir, exist_ok=True)
    stub = os.path.join(out_dir, "facts_stub.c")
    with open(stub, "w") as fh:
        fh.write("#include <stdint.h>\nint interp816_opcode_hook(uint32_t a) { (void)a; return 0; }\n")
    exe = os.path.join(out_dir, "shape65_facts")
    inc = ["-I", src, "-I", f"{src}/snes", "-I", f"{src}/snes/queue", "-I", f"{src}/core"]
    subprocess.run([cc, "-std=gnu11", "-O1", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", *inc,
                    os.path.join(root, "recompiler", "newcore", "shape65_facts.c"), stub, *(os.path.join(src, s) for s in _SOURCES),
                    "-o", exe, "-lm"], check=True)
    text = subprocess.run([exe], capture_output=True, text=True, check=True).stdout
    with open(os.path.join(out_dir, "shape65_facts.txt"), "w") as fh:
        fh.write(text)
    return parse(text)
