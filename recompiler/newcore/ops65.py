"""The 65816 opcode table of the new front end: mnemonic, addressing mode and operand length per (opcode, M, X, E), and the instruction
classes block formation needs (designs/frontend.md §1-2). Behavior facts only: no cycle counts (those are the shape tables').

Mnemonics follow the analyzer (JMP long and JMP [abs] are "JMP", as in insn.rs); mode names follow the analyzer's (recompiler-rs/src/insn.rs Mode::as_str), so the two tables can be compared entry by entry
(tests/newcore/test_ops65.py)."""
from __future__ import annotations

from typing import Dict, Optional, Tuple

# The eight "group 1" opcodes share one column layout (low 5 bits -> mode).
_G1 = {0x00: "ORA", 0x20: "AND", 0x40: "EOR", 0x60: "ADC", 0x80: "STA", 0xA0: "LDA", 0xC0: "CMP", 0xE0: "SBC"}
_G1_COLS = {0x01: "(dp,x)", 0x03: "stk", 0x05: "dp", 0x07: "[dp]", 0x09: "imm", 0x0D: "abs", 0x0F: "long",
            0x11: "(dp),y", 0x12: "(dp)", 0x13: "(stk,S),Y", 0x15: "dp,x", 0x17: "[dp],y", 0x19: "abs,y", 0x1D: "abs,x", 0x1F: "long,x"}

_OTHER = {
    0x00: ("BRK", "imm8"), 0x02: ("COP", "imm8"), 0x42: ("WDM", "imm8"), 0xC2: ("REP", "imm8"), 0xE2: ("SEP", "imm8"),
    0x04: ("TSB", "dp"), 0x0C: ("TSB", "abs"), 0x14: ("TRB", "dp"), 0x1C: ("TRB", "abs"),
    0x06: ("ASL", "dp"), 0x0E: ("ASL", "abs"), 0x16: ("ASL", "dp,x"), 0x1E: ("ASL", "abs,x"), 0x0A: ("ASL", "acc"),
    0x26: ("ROL", "dp"), 0x2E: ("ROL", "abs"), 0x36: ("ROL", "dp,x"), 0x3E: ("ROL", "abs,x"), 0x2A: ("ROL", "acc"),
    0x46: ("LSR", "dp"), 0x4E: ("LSR", "abs"), 0x56: ("LSR", "dp,x"), 0x5E: ("LSR", "abs,x"), 0x4A: ("LSR", "acc"),
    0x66: ("ROR", "dp"), 0x6E: ("ROR", "abs"), 0x76: ("ROR", "dp,x"), 0x7E: ("ROR", "abs,x"), 0x6A: ("ROR", "acc"),
    0xC6: ("DEC", "dp"), 0xCE: ("DEC", "abs"), 0xD6: ("DEC", "dp,x"), 0xDE: ("DEC", "abs,x"), 0x3A: ("DEC", "acc"),
    0xE6: ("INC", "dp"), 0xEE: ("INC", "abs"), 0xF6: ("INC", "dp,x"), 0xFE: ("INC", "abs,x"), 0x1A: ("INC", "acc"),
    0x24: ("BIT", "dp"), 0x2C: ("BIT", "abs"), 0x34: ("BIT", "dp,x"), 0x3C: ("BIT", "abs,x"), 0x89: ("BIT", "imm"),
    0x64: ("STZ", "dp"), 0x74: ("STZ", "dp,x"), 0x9C: ("STZ", "abs"), 0x9E: ("STZ", "abs,x"),
    0x84: ("STY", "dp"), 0x94: ("STY", "dp,x"), 0x8C: ("STY", "abs"),
    0x86: ("STX", "dp"), 0x96: ("STX", "dp,y"), 0x8E: ("STX", "abs"),
    0xA0: ("LDY", "immx"), 0xA4: ("LDY", "dp"), 0xB4: ("LDY", "dp,x"), 0xAC: ("LDY", "abs"), 0xBC: ("LDY", "abs,x"),
    0xA2: ("LDX", "immx"), 0xA6: ("LDX", "dp"), 0xB6: ("LDX", "dp,y"), 0xAE: ("LDX", "abs"), 0xBE: ("LDX", "abs,y"),
    0xC0: ("CPY", "immx"), 0xC4: ("CPY", "dp"), 0xCC: ("CPY", "abs"),
    0xE0: ("CPX", "immx"), 0xE4: ("CPX", "dp"), 0xEC: ("CPX", "abs"),
    0x10: ("BPL", "rel"), 0x30: ("BMI", "rel"), 0x50: ("BVC", "rel"), 0x70: ("BVS", "rel"),
    0x90: ("BCC", "rel"), 0xB0: ("BCS", "rel"), 0xD0: ("BNE", "rel"), 0xF0: ("BEQ", "rel"), 0x80: ("BRA", "rel"), 0x82: ("BRL", "rel16"),
    0x4C: ("JMP", "abs"), 0x6C: ("JMP", "(abs)"), 0x7C: ("JMP", "(abs,x)"), 0x5C: ("JMP", "long"), 0xDC: ("JMP", "[abs]"),
    0x20: ("JSR", "abs"), 0xFC: ("JSR", "(abs,x)"), 0x22: ("JSL", "long"),
    0x60: ("RTS", "imp"), 0x6B: ("RTL", "imp"), 0x40: ("RTI", "imp"),
    0x44: ("MVP", "move"), 0x54: ("MVN", "move"),
    0xF4: ("PEA", "abs"), 0xD4: ("PEI", "dp"), 0x62: ("PER", "rel16"),
}
_IMPLIED = {
    0xAA: "TAX", 0x8A: "TXA", 0xA8: "TAY", 0x98: "TYA", 0x9B: "TXY", 0xBB: "TYX", 0xBA: "TSX", 0x9A: "TXS", 0x5B: "TCD", 0x7B: "TDC",
    0x1B: "TCS", 0x3B: "TSC", 0xDA: "PHX", 0xFA: "PLX", 0x5A: "PHY", 0x7A: "PLY", 0x48: "PHA", 0x68: "PLA", 0x08: "PHP", 0x28: "PLP",
    0x8B: "PHB", 0xAB: "PLB", 0x0B: "PHD", 0x2B: "PLD", 0x4B: "PHK", 0xE8: "INX", 0xC8: "INY", 0xCA: "DEX", 0x88: "DEY",
    0x18: "CLC", 0x38: "SEC", 0x58: "CLI", 0x78: "SEI", 0xD8: "CLD", 0xF8: "SED", 0xB8: "CLV", 0xFB: "XCE", 0xEB: "XBA",
    0xEA: "NOP", 0xDB: "STP", 0xCB: "WAI",
}

_FIXED_LEN = {"imp": 0, "acc": 0, "imm8": 1, "dp": 1, "dp,x": 1, "dp,y": 1, "(dp)": 1, "(dp,x)": 1, "(dp),y": 1, "[dp]": 1, "[dp],y": 1,
              "stk": 1, "(stk,S),Y": 1, "rel": 1, "abs": 2, "abs,x": 2, "abs,y": 2, "(abs)": 2, "(abs,x)": 2, "[abs]": 2, "rel16": 2,
              "move": 2, "long": 3, "long,x": 3}


def _build() -> Dict[int, Tuple[str, str]]:
    t: Dict[int, Tuple[str, str]] = {}
    for base, mn in _G1.items():
        for col, mode in _G1_COLS.items():
            t[base | col] = (mn, mode)
    del t[0x89]                                   # STA # does not exist: $89 is BIT #
    t.update(_OTHER)
    t.update({op: (mn, "imp") for op, mn in _IMPLIED.items()})
    assert len(t) == 256, len(t)
    return t


OPS: Dict[int, Tuple[str, str]] = _build()

BRANCHES = frozenset({0x10, 0x30, 0x50, 0x70, 0x90, 0xB0, 0xD0, 0xF0})      # conditional
ALWAYS = frozenset({0x80, 0x82})                                              # BRA, BRL
JUMPS = frozenset({0x4C, 0x6C, 0x7C, 0x5C, 0xDC})
CALLS = frozenset({0x20, 0xFC, 0x22})
RETURNS = frozenset({0x60, 0x6B, 0x40})
INTERRUPTS = frozenset({0x00, 0x02})                                          # BRK, COP
WAITS = frozenset({0xCB, 0xDB})                                               # WAI, STP
MOVES = frozenset({0x44, 0x54})                                               # MVP, MVN
XCE, CLC, SEC, BRK, RTI = 0xFB, 0x18, 0x38, 0x00, 0x40
# Ends a block (the instruction is its block's last member): every transfer of control, the waits, and the block moves.
TRANSFERS = BRANCHES | ALWAYS | JUMPS | CALLS | RETURNS | INTERRUPTS

_RMW = {"ASL", "LSR", "ROL", "ROR", "INC", "DEC", "TSB", "TRB"}
# Instructions that do not write the carry (for the E-mode carry walk into XCE, frontend.md §1.2).
_C_WRITERS = {"ADC", "SBC", "CMP", "CPX", "CPY", "ASL", "LSR", "ROL", "ROR", "CLC", "SEC", "PLP", "REP", "SEP", "XCE", "RTI"}


def mnem(op: int) -> str:
    return OPS[op][0]


def mode(op: int) -> str:
    return OPS[op][1]


def length(op: int, m: int, x: int, e: int = 0) -> int:
    """Bytes of the instruction (opcode included). In emulation mode M = X = 1."""
    mn, md = OPS[op]
    if e:
        m = x = 1
    if md == "imm":
        return 2 if m else 3
    if md == "immx":
        return 2 if x else 3
    return 1 + _FIXED_LEN[md]


def writes_carry(op: int) -> bool:
    return mnem(op) in _C_WRITERS


def store_width_flag(op: int) -> Optional[str]:
    """For an instruction that writes memory through its operand: 'm' or 'x' (whose width it writes), else None."""
    mn, md = OPS[op]
    if mn in ("STA", "STZ") or (mn in _RMW and md != "acc"):
        return "m"
    if mn in ("STX", "STY"):
        return "x"
    return None
