"""snesrecomp.recompiler.v2.bus_pattern

The bus pattern of a compiled instruction, as C emitted at its start: its opcode and widths, the dynamic extras that pick its shape
(aot_cycle_shape) and the addresses of its data and stack accesses as expressions on the registers it starts with. The runtime
(cpu_aot_pub, interp_bridge.c) turns them into the instruction's cycles with the shape table and publishes them as one entry.
The address rules are interp816's (interp816_decodeStart, runner/src/snes/interp816.c); tests/v2/test_bus_pattern.py runs every
opcode's emitted expressions against decodeStart on random state, so the two cannot drift. An instruction whose addresses need a
read (a pointer) or whose count depends on E at run time asks the runtime to decode it (cpu_aot_pub_decode); BRK, COP, WAI and
STP publish nothing here.
"""
from typing import List, Optional

# The decoder's class of each opcode, in opcode order: the unit's op_mode row (runner/src/snes/insn_rules_data.h IR_OP_MODE; the test compares the emitted expressions with interp816_decodeStart).
CLASS = (
    "DECLINE", "IDX", "DECLINE", "SR", "DP", "DP", "DP", "IDL",
    "PUSH1", "NONE", "NONE", "PUSHN2", "ABS", "ABS", "ABS", "ABL",
    "R", "IDY", "IDP", "ISY", "DP", "DPX", "DPX", "ILY",
    "NONE", "ABY", "NONE", "NONE", "ABS", "ABX", "ABX", "ALX",
    "JSR", "IDX", "JSL", "SR", "DP", "DP", "DP", "IDL",
    "PULL1", "NONE", "NONE", "PULLN2", "ABS", "ABS", "ABS", "ABL",
    "R", "IDY", "IDP", "ISY", "DPX", "DPX", "DPX", "ILY",
    "NONE", "ABY", "NONE", "NONE", "ABX", "ABX", "ABX", "ALX",
    "RTI", "IDX", "NONE", "SR", "MV", "DP", "DP", "IDL",
    "PHM", "NONE", "NONE", "PUSH1", "NONE", "ABS", "ABS", "ABL",
    "R", "IDY", "IDP", "ISY", "MV", "DPX", "DPX", "ILY",
    "NONE", "ABY", "PHX", "NONE", "NONE", "ABX", "ABX", "ALX",
    "PULL2", "IDX", "PUSHN2", "SR", "DP", "DP", "DP", "IDL",
    "PLM", "NONE", "NONE", "RTL", "IND", "ABS", "ABS", "ABL",
    "R", "IDY", "IDP", "ISY", "DPX", "DPX", "DPX", "ILY",
    "NONE", "ABY", "PLX", "NONE", "IAX", "ABX", "ABX", "ALX",
    "R", "IDX", "NONE", "SR", "DP", "DP", "DP", "IDL",
    "NONE", "NONE", "NONE", "PUSH1", "ABS", "ABS", "ABS", "ABL",
    "R", "IDY", "IDP", "ISY", "DPX", "DPX", "DPY", "ILY",
    "NONE", "ABY", "NONE", "NONE", "ABS", "ABX", "ABX", "ALX",
    "NONE", "IDX", "NONE", "SR", "DP", "DP", "DP", "IDL",
    "NONE", "NONE", "NONE", "PULLN1", "ABS", "ABS", "ABS", "ABL",
    "R", "IDY", "IDP", "ISY", "DPX", "DPX", "DPY", "ILY",
    "NONE", "ABY", "NONE", "NONE", "ABX", "ABX", "ABY", "ALX",
    "NONE", "IDX", "NONE", "SR", "DP", "DP", "DP", "IDL",
    "NONE", "NONE", "NONE", "DECLINE", "ABS", "ABS", "ABS", "ABL",
    "R", "IDY", "IDP", "ISY", "PEI", "DPX", "DPX", "ILY",
    "NONE", "ABY", "PHX", "DECLINE", "IAL", "ABX", "ABX", "ALX",
    "NONE", "IDX", "NONE", "SR", "DP", "DP", "DP", "IDL",
    "NONE", "NONE", "NONE", "NONE", "ABS", "ABS", "ABS", "ABL",
    "R", "IDY", "IDP", "ISY", "PUSHN2", "DPX", "DPX", "ILY",
    "NONE", "ABY", "PLX", "NONE", "JSRIAX", "ABX", "ABX", "ALX",
)

# THE one definition of publish granularity (designs/architecture.md, Rule 7). "insn": every compiled instruction publishes its own entry
# at its start (what this module emits); "block": one entry per block. Nothing else in the emitter decides it. Set by the regen option
# SNESRECOMP_PUBLISH (insn | block) and recorded in the generated project (gen_publish_granularity.h, see publish_header()). Only the
# per-instruction form exists so far: "block" is accepted and emits the same per-instruction publishes until block patterns are built.
import os as _os
PUBLISH_GRANULARITY = _os.environ.get("SNESRECOMP_PUBLISH", "insn")
if PUBLISH_GRANULARITY not in ("insn", "block"):
    raise SystemExit("SNESRECOMP_PUBLISH must be insn or block")


def publish_header() -> str:
    return f"/* generated: publish granularity of the compiled code */\n#define SNESRECOMP_GEN_PUBLISH_{PUBLISH_GRANULARITY.upper()} 1\n"


_PLAIN_HEADER = {"lorom": 0x7FD6, "exlorom": 0x7FD6, "hirom": 0xFFD6, "exhirom": 0x40FFD6}


def board_has_consumer(rom, mapping) -> bool:
    """False only for a board known to have no consumer of the S-CPU's cycles (a plain ROM [+RAM] cart: mapping LoROM/HiROM/ExLoROM/ExHiROM and
    the header's chipset byte 0-2); the runtime publishes nothing there either (Cart::logPublishes), so no publish statement is emitted.
    Any doubt (a coprocessor or unknown board, a header out of reach) keeps them. SNESRECOMP_PUBLISH_ALWAYS=1 keeps them everywhere."""
    if _os.environ.get("SNESRECOMP_PUBLISH_ALWAYS") == "1":
        return True
    off = _PLAIN_HEADER.get(mapping)
    if off is None or off >= len(rom):
        return True
    return rom[off] > 2


POINTER = {"IDP", "IDX", "IDY", "IDL", "ILY", "ISY"}
RUNTIME = POINTER | {"RTI"}
# (pull mask, native mask, count) of the stack accesses, program order; the PHM/PHX/PLM/PLX forms depend on the widths.
_STACK = {
    "PUSH1": (1, 0, 0, 0), "PUSHN2": (2, 0, 0b11, 0), "PULL1": (1, 1, 0, 0), "PULLN1": (1, 1, 1, 0), "PULLN2": (2, 0b11, 0b11, 0),
    "PULL2": (2, 0b11, 0, 0), "JSR": (2, 0, 0, 0), "JSL": (3, 0, 0b111, 0), "JSRIAX": (2, 0, 0b11, 0), "PEI": (2, 0, 0b11, 0),
    "RTL": (3, 0b111, 0b111, 0),
}
_BRANCH = {0x10: "!cpu->_flag_N", 0x30: "cpu->_flag_N", 0x50: "!cpu->_flag_V", 0x70: "cpu->_flag_V", 0x90: "!cpu->_flag_C",
           0xB0: "cpu->_flag_C", 0xD0: "!cpu->_flag_Z", 0xF0: "cpu->_flag_Z", 0x80: "1"}
DATA_N = 4


def _stack(cls: str, m: int, x: int):
    if cls in _STACK:
        n, pull, native, _ = _STACK[cls]
        return n, pull, native
    wide = {"PHM": (1 - m, 0), "PHX": (1 - x, 0), "PLM": (1 - m, 1), "PLX": (1 - x, 1)}.get(cls)
    if wide is None:
        return 0, 0, 0
    n = 1 + wide[0]
    return n, ((1 << n) - 1) if wide[1] else 0, 0


def pub_stmt(opcode: int, b: bytes, m: int, x: int, pc24: int) -> Optional[str]:
    """The C statement that publishes the instruction at pc24 (b: its operand bytes), or None for one that publishes nothing here."""
    cls = CLASS[opcode]
    if cls == "DECLINE":
        return None
    if cls in RUNTIME:
        return f"cpu_aot_pub_decode(cpu, 0x{pc24:06X}u);"
    b0, b1, b2 = (list(b) + [0, 0, 0])[:3]
    db = "((uint32_t)cpu->DB << 16)"
    dl = "((cpu->D & 0xffu) != 0 ? 1u : 0u)"
    extras = "0u"
    data: List[str] = ["0u"] * (2 * DATA_N)

    def put(i, lo, hi=None):
        data[2 * i] = lo
        if hi is not None:
            data[2 * i + 1] = hi

    pre: List[str] = []

    def target(lo, hi):
        pre.append(f"const uint32_t _l = {lo}, _h = {hi};")
        for i in range(DATA_N):
            put(i, "_l", "_h")

    if cls == "R":
        extras = f"(({_BRANCH[opcode]}) ? 4u : 0u)"
    elif cls == "MV":
        put(0, f"(0x{b1:02X}u << 16) | cpu->X"); put(1, f"(0x{b0:02X}u << 16) | cpu->Y")
        data[1] = data[3] = "0u"
    elif cls == "DP" or cls == "PEI":
        extras = dl
        target(f"((cpu->D + {b0}u) & 0xffffu)", f"((cpu->D + {b0 + 1}u) & 0xffffu)")
    elif cls in ("DPX", "DPY"):
        r = "cpu->X" if cls == "DPX" else "cpu->Y"
        extras = dl
        target(f"cpu_aot_dpadr(cpu, {b0}u + {r})", f"cpu_aot_dpadr(cpu, {b0 + 1}u + {r})")
    elif cls == "SR":
        target(f"((cpu->S + {b0}u) & 0xffffu)", f"((cpu->S + {b0 + 1}u) & 0xffffu)")
    elif cls in ("ABS", "ABX", "ABY"):
        a = b0 | (b1 << 8)
        idx = "cpu->X" if cls == "ABX" else "cpu->Y" if cls == "ABY" else "0u"
        if cls != "ABS":
            extras = f"((0x{a:04X}u >> 8) != ((0x{a:04X}u + {idx}) >> 8) ? 2u : 0u)"
        target(f"(({db} + 0x{a:04X}u + {idx}) & 0xffffffu)", f"(({db} + 0x{a:04X}u + {idx} + 1u) & 0xffffffu)")
    elif cls in ("ABL", "ALX"):
        a = b0 | (b1 << 8) | (b2 << 16)
        idx = "cpu->X" if cls == "ALX" else "0u"
        target(f"((0x{a:06X}u + {idx}) & 0xffffffu)", f"((0x{a:06X}u + {idx} + 1u) & 0xffffffu)")
    elif cls in ("IND", "IAL"):
        a = b0 | (b1 << 8)
        put(0, f"0x{a:04X}u", f"0x{(a + 1) & 0xffff:04X}u")
        if cls == "IAL":
            put(1, f"0x{(a + 2) & 0xffff:04X}u")
    elif cls in ("IAX", "JSRIAX"):
        a = b0 | (b1 << 8)
        pb = "((uint32_t)cpu->PB << 16)"
        put(0, f"({pb} | ((0x{a:04X}u + cpu->X) & 0xffffu))", f"({pb} | ((0x{a:04X}u + cpu->X + 1u) & 0xffffu))")
    n, pull, native = _stack(cls, m, x)
    stk = f"uint32_t _ps[8] = {{0}}; " + (f"cpu_aot_stack(cpu, {n}, {pull}u, {native}u, _ps); " if n else "")
    return (f"{{ {' '.join(pre)} const uint32_t _pd[{2 * DATA_N}] = {{ {', '.join(data)} }}; {stk}"
            f"cpu_aot_pub(cpu, 0x{pc24:06X}u, 0x{opcode:02X}u, {(m << 1) | x}u, {extras}, _pd, _ps, {n}); }}")
