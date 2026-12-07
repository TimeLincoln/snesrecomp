"""snesrecomp.recompiler.v2.target

A compile target of the 65816 generator: which CPU the generated code stands for, what its symbols are called, how addresses
map to memory, and where its entry points come from (designs/sa1-compile.md, section 2).

The S-CPU generator (emit_function, emit_bank, program_emit) predates this module and does not read it: `SCPU` documents what
it does today so the two targets are described in one vocabulary, and a later step can parameterize the S-CPU emit path with
it. The SA-1 target (v2/sa1_target.py) is the first consumer.
"""
from dataclasses import dataclass
from typing import Callable, Optional, Tuple


@dataclass(frozen=True)
class Target:
    name: str                      # "scpu", "sa1"
    prefix: str                    # symbol prefix of generated functions and tables ("" for the S-CPU's historical names)
    state_type: str                # C type of the register state the semantic body works on
    header: str                    # the one header every generated unit includes first
    # Memory: classify a 24-bit CPU address as 'rom', 'bwram', 'iram', 'reg' or 'other' (a generator-time view; runtime
    # access timing and priority waits are the runtime's, never baked into generated code).
    classify: Optional[Callable[[int], str]] = None
    # ROM file offset of (bank, addr) under the target's reset mapping, or None when the address is not ROM.
    rom_offset: Optional[Callable[[int, int], Optional[int]]] = None
    # Where the target's entry points come from: a short description (the code lives in the target module).
    entry_sources: Tuple[str, ...] = ()
    # One C function per instruction (True) or per routine (False).
    per_instruction: bool = False


SCPU = Target(
    name="scpu",
    prefix="",
    state_type="CpuState",
    header="cpu_state.h",
    entry_sources=("cfg func/name directives", "interrupt vectors", "static discovery", "persistent capture list"),
    per_instruction=False,
)
