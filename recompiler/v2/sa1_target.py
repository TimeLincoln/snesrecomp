"""snesrecomp.recompiler.v2.sa1_target

The SA-1 coprocessor as a second compile target of the 65816 generator (designs/sa1-compile.md).

What is reused: the 65816 decoder (`snes65816.decode_insn`), the IR lowering (`v2.lowering`) and the semantic op emitters
(`v2.codegen.emit_op`: flags, widths, stack, ALU), which write `cpu->A`, `cpu_read16(cpu, bank, addr)`, ... The SA-1's generated C
maps those names onto its own accessors with macros (runner/src/snes/sa1c_target.h), so no S-CPU emit code is forked.

What is new here: the SA-1's memory map and Super MMC ROM offsets, entry discovery (vector writes in S-CPU code, `sa1_entry`
cfg lines, recursive descent over ROM), and a control-flow emitter that turns jumps, calls and returns into "next pc24" because
the SA-1 runs by table dispatch (no host call frames). Timing is NOT emitted: a compiled instruction only computes values and
records its bus accesses; the runtime times it with the SA-1's event machinery (designs/sa1-compile.md, section 1).

Output per entry (pc24, m, x), one function:
    static uint32_t sa1c_i_<pc24>_<m><x>(Sa1C *S)   -> next pc24
and a sorted table `sa1c_generated_table()`.
"""
import itertools
import pathlib
import sys
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Set, Tuple

_THIS_DIR = pathlib.Path(__file__).resolve().parent
_RECOMPILER_DIR = _THIS_DIR.parent
for _p in (str(_THIS_DIR), str(_RECOMPILER_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import snes65816 as d  # noqa: E402
from v2 import codegen, emitter_helpers, lowering  # noqa: E402
from v2.ir import CondBranch, Goto, IndirectGoto, Call, Return, PullReg, Reg, Value  # noqa: E402
from v2.target import Target  # noqa: E402

SA1_MASTER_CLOCKS_PER_CPU_CYCLE = 2
ABI_VERSION = 1

# What the compiled tier never makes: software interrupts, halts, block moves (one byte per step, interrupt points inside) and
# XCE (changes the variant's E assumption). They are interpreted, one instruction at a time.
NOT_COMPILED = frozenset({"BRK", "COP", "STP", "WAI", "MVN", "MVP", "XCE"})
# Opcodes whose successor is not known statically.
_STOP_AFTER = frozenset({0x60, 0x6B, 0x40, 0x6C, 0x7C, 0xDC})   # RTS RTL RTI JMP (a) JMP (a,X) JML [a]
_COND_BRANCH = frozenset({0x10, 0x30, 0x50, 0x70, 0x90, 0xB0, 0xD0, 0xF0})
_DL_MODES = frozenset({d.DP, d.DP_X, d.DP_Y, d.INDIR_Y, d.INDIR_LY, d.INDIR_L, d.INDIR_DPX, d.DP_INDIR})


# ── Memory map (mirror of runner/src/snes/sa1.c; tests compare the expressions as text) ──────────────────────────────────

def is_rom(a: int) -> bool:
    return (a & 0x408000) == 0x008000 or (a & 0xC00000) == 0xC00000


def is_bwram(a: int) -> bool:
    return (a & 0x40E000) == 0x006000 or (a & 0xE00000) == 0x400000 or (a & 0xF00000) == 0x600000


def is_iram(a: int) -> bool:
    return (a & 0x40F800) == 0x000000 or (a & 0x40F800) == 0x003000


def is_register(a: int) -> bool:
    return (a >> 16) & 0x7F < 0x40 and 0x2200 <= (a & 0xFFFF) < 0x2400


def classify(a: int) -> str:
    a &= 0xFFFFFF
    if is_register(a):
        return "reg"
    if is_iram(a):
        return "iram"
    if is_rom(a):
        return "rom"
    if is_bwram(a):
        return "bwram"
    return "other"


@dataclass(frozen=True)
class Sa1Mmc:
    """The Super MMC state a compile list is made under (reset: CXB..FXB = 0..3, windows below $40 not switched)."""
    bank_select: Tuple[int, int, int, int] = (0, 1, 2, 3)
    bank_mode: Tuple[bool, bool, bool, bool] = (False, False, False, False)


def _mirror(address: int, size: int) -> int:
    if not size:
        return 0
    if size & (size - 1) == 0:
        return address & (size - 1)
    return address % size


def rom_logical(bank: int, addr: int) -> Optional[Tuple[int, bool]]:
    """sa1.c rom_logical_offset: the logical 0-4 MiB offset and whether the low (LoROM-like) window was used."""
    canonical = bank & 0x7F
    if addr >= 0x8000 and canonical < 0x40:
        return ((0x200000 if bank & 0x80 else 0) | (canonical << 15) | (addr & 0x7FFF)), True
    if bank >= 0xC0:
        return (((bank - 0xC0) << 16) | addr), False
    return None


def rom_offset(bank: int, addr: int, rom_size: int, mmc: Sa1Mmc = Sa1Mmc()) -> Optional[int]:
    """File offset the SA-1 reads at bank:addr under `mmc` (sa1.c rom_mmc_offset), or None when it is not ROM."""
    r = rom_logical(bank & 0xFF, addr & 0xFFFF)
    if r is None or not rom_size:
        return None
    logical, low = r
    segment = (logical >> 20) & 3
    if low and not mmc.bank_mode[segment]:
        return _mirror(logical, rom_size)
    selected = (mmc.bank_select[segment] & 7) << 20
    return _mirror(selected | (logical & 0x0FFFFF), rom_size)


def _classify_or_other(a: int) -> str:
    return classify(a)


SA1 = Target(
    name="sa1",
    prefix="sa1c_",
    state_type="CpuState",
    header="sa1c_target.h",
    classify=_classify_or_other,
    rom_offset=None,    # needs the ROM size: use rom_offset(bank, addr, size, mmc)
    entry_sources=("CRV/CNV/CIV writes found in S-CPU code ($2203-$2208)", "sa1_entry cfg lines", "static discovery from each seed"),
    per_instruction=True,
)


# ── Entry discovery ───────────────────────────────────────────────────────────────────────────────────────────────────────

_VECTOR_REGS = {0x2203: ("reset", 0), 0x2204: ("reset", 1), 0x2205: ("nmi", 0), 0x2206: ("nmi", 1),
                0x2207: ("irq", 0), 0x2208: ("irq", 1)}
_WRITES_A = frozenset({"LDA", "TXA", "TYA", "PLA", "TDC", "TSC", "XBA", "ADC", "SBC", "AND", "ORA", "EOR", "INC", "DEC",
                       "ASL", "LSR", "ROL", "ROR"})


def find_vector_writes(insns: Iterable) -> Dict[str, int]:
    """Scan decoded S-CPU instructions (linear order) for `LDA #imm ; STA $2203..$2208` (8- or 16-bit stores, absolute or long
    to a bank without ROM at $2200) and return {'reset': pc16, 'nmi': pc16, 'irq': pc16} for the vectors fully written.
    Anything that changes A between the load and the store forgets the constant; control transfers forget it too."""
    known: Dict[int, int] = {}
    acc: Optional[Tuple[int, int]] = None   # (value, width in bytes)
    for insn in insns:
        mnem = insn.mnem
        if mnem == "LDA" and insn.mode == d.IMM:
            acc = (insn.operand, 1 if insn.m_flag else 2)
            continue
        if mnem == "STA" and insn.mode in (d.ABS, d.LONG) and acc is not None:
            address = insn.operand & 0xFFFF
            bank = (insn.operand >> 16) & 0xFF if insn.mode == d.LONG else None
            if bank is not None and (bank & 0x7F) >= 0x40:
                continue
            value, width = acc
            if width == 2 and not insn.m_flag:
                for i in range(2):
                    if address + i in _VECTOR_REGS:
                        known[address + i] = (value >> (8 * i)) & 0xFF
            elif address in _VECTOR_REGS:
                known[address] = value & 0xFF
            continue
        if mnem in _WRITES_A or mnem in ("JSR", "JSL", "JMP", "RTS", "RTL", "RTI", "BRA", "BRL") or insn.mode == d.REL:
            acc = None
    out: Dict[str, int] = {}
    for kind in ("reset", "nmi", "irq"):
        regs = [a for a, (k, _i) in _VECTOR_REGS.items() if k == kind]
        if all(r in known for r in regs):
            lo, hi = sorted(regs)
            out[kind] = known[lo] | (known[hi] << 8)
    return out


def parse_sa1_entries(lines: Iterable[str]) -> List[Tuple[int, int, int]]:
    """cfg lines `sa1_entry <pc24> [m x]` (hex pc24, m/x 0 or 1; both default to 1) -> [(pc24, m, x)]."""
    seeds: List[Tuple[int, int, int]] = []
    for raw in lines:
        parts = raw.split("#", 1)[0].split()
        if len(parts) < 2 or parts[0] != "sa1_entry":
            continue
        pc24 = int(parts[1].replace("$", "").replace(":", ""), 16) & 0xFFFFFF
        m = int(parts[2]) if len(parts) > 2 else 1
        x = int(parts[3]) if len(parts) > 3 else 1
        seeds.append((pc24, m & 1, x & 1))
    return seeds


def vector_seeds(vectors: Dict[str, int], bank: int = 0) -> List[Tuple[int, int, int]]:
    """Reset in emulation-like flags (1,1); interrupts in every width combination (the handler's REP/SEP decide)."""
    seeds: List[Tuple[int, int, int]] = []
    if "reset" in vectors:
        seeds.append(((bank << 16) | vectors["reset"], 1, 1))
    for kind in ("nmi", "irq"):
        if kind in vectors:
            for m in (0, 1):
                for x in (0, 1):
                    seeds.append(((bank << 16) | vectors[kind], m, x))
    return seeds


def _fetch(rom: bytes, bank: int, pc: int, mmc: Sa1Mmc) -> Optional[bytes]:
    out = bytearray()
    for i in range(4):
        off = rom_offset(bank, (pc + i) & 0xFFFF, len(rom), mmc)
        if off is None:
            break
        out.append(rom[off])
    return bytes(out) if out else None


def decode_at(rom: bytes, pc24: int, m: int, x: int, mmc: Sa1Mmc = Sa1Mmc()):
    bank, pc = (pc24 >> 16) & 0xFF, pc24 & 0xFFFF
    data = _fetch(rom, bank, pc, mmc)
    if data is None:
        return None
    insn = d.decode_insn(data, 0, pc, bank, m, x)
    if insn is None:
        return None
    insn.m_flag, insn.x_flag = m, x
    return insn


def discover(rom: bytes, seeds: Iterable[Tuple[int, int, int]], mmc: Sa1Mmc = Sa1Mmc(),
             limit: int = 400000) -> Dict[Tuple[int, int, int], object]:
    """Recursive descent from the seeds. Returns {(pc24, m, x): Insn} for every instruction the compiled tier can make.
    M/X follow REP/SEP and a bounded PHP/PLP stack along a path; a path ends at returns, indirect jumps, BRK/COP/STP/WAI/MVN/MVP
    and at addresses that are not ROM. XCE is not compiled but the path continues (typical `CLC ; XCE` after reset)."""
    found: Dict[Tuple[int, int, int], object] = {}
    seen: Set[Tuple[int, int, int, Tuple]] = set()
    work: List[Tuple[int, int, int, Tuple]] = [(pc24 & 0xFFFFFF, m & 1, x & 1, ()) for pc24, m, x in seeds]
    while work and len(seen) < limit:
        pc24, m, x, pstack = work.pop()
        key = (pc24, m, x, pstack)
        if key in seen:
            continue
        seen.add(key)
        insn = decode_at(rom, pc24, m, x, mmc)
        if insn is None:
            continue
        bank, pc = pc24 >> 16, pc24 & 0xFFFF
        fall = (bank << 16) | ((pc + insn.length) & 0xFFFF)
        if insn.mnem not in NOT_COMPILED:
            found.setdefault((pc24, m, x), insn)
        op = insn.opcode
        nm, nx, npst = m, x, pstack
        if insn.mnem == "REP":
            nm, nx = m & ~((insn.operand >> 5) & 1), x & ~((insn.operand >> 4) & 1)
        elif insn.mnem == "SEP":
            nm, nx = m | ((insn.operand >> 5) & 1), x | ((insn.operand >> 4) & 1)
        elif insn.mnem == "PHP":
            npst = (pstack + ((m, x),))[-8:]
        elif insn.mnem == "PLP":
            if not pstack:
                continue                       # restored flags unknown: the path ends (the interpreter or another entry covers it)
            (nm, nx), npst = pstack[-1], pstack[:-1]
        if insn.mnem in ("BRK", "COP", "STP", "WAI", "MVN", "MVP"):
            continue
        if op in _STOP_AFTER:
            continue
        if op in _COND_BRANCH:
            work.append((((bank << 16) | insn.operand), nm, nx, npst))
            work.append((fall, nm, nx, npst))
        elif op in (0x80, 0x82):               # BRA, BRL
            work.append((((bank << 16) | insn.operand), nm, nx, npst))
        elif op == 0x4C:                       # JMP abs
            work.append((((bank << 16) | (insn.operand & 0xFFFF)), nm, nx, npst))
        elif op == 0x5C:                       # JML long
            work.append((insn.operand & 0xFFFFFF, nm, nx, npst))
        elif op == 0x20:                       # JSR abs
            work.append((((bank << 16) | (insn.operand & 0xFFFF)), nm, nx, ()))
            work.append((fall, nm, nx, npst))
        elif op == 0x22:                       # JSL
            work.append((insn.operand & 0xFFFFFF, nm, nx, ()))
            work.append((fall, nm, nx, npst))
        else:                                  # sequential (JSR (a,X) and PEA-style pushes included)
            work.append((fall, nm, nx, npst))
    return found


# ── Emission ──────────────────────────────────────────────────────────────────────────────────────────────────────────────

def func_name(pc24: int, m: int, x: int) -> str:
    return f"sa1c_i_{pc24 & 0xFFFFFF:06X}_{m & 1}{x & 1}"


def _extras_lines(insn) -> List[str]:
    """The dynamic extras the shape table wants (AOT_X_DL, AOT_X_CROSS), computed from the registers BEFORE the instruction. The
    shape ignores the bits that do not matter to the opcode, so every applicable one is set."""
    lines: List[str] = []
    if insn.mode in _DL_MODES or insn.mnem == "PEI":
        lines.append("if (cpu->D & 0xFFu) S->extras |= SA1C_X_DL;")
    if insn.mode in (d.ABS_X, d.ABS_Y):
        idx = "cpu->X" if insn.mode == d.ABS_X else "cpu->Y"
        base = insn.operand & 0xFFFF
        lines.append(f"{{ uint16 _b = 0x{base:04X}u; if ((uint16)((uint16)(_b + {idx}) ^ _b) & 0xFF00u) S->extras |= SA1C_X_CROSS; }}")
    elif insn.mode == d.INDIR_Y:
        lines.append(f"{{ uint16 _b = sa1c_peek16(S, 0x00, (uint16)(cpu->D + 0x{insn.operand & 0xFF:02X}u)); "
                     "if ((uint16)((uint16)(_b + cpu->Y) ^ _b) & 0xFF00u) S->extras |= SA1C_X_CROSS; }")
    return lines


def _indent(lines: List[str], n: int = 2) -> List[str]:
    pad = " " * n
    return [pad + ln for ln in lines]


def _emit_call(insn, op: Call) -> List[str]:
    bank, pc = (insn.addr >> 16) & 0xFF, insn.addr & 0xFFFF
    if insn.opcode == 0x22:                    # JSL: push PBR, then the return address - 1
        ret = (pc + 3) & 0xFFFF
        return (emitter_helpers.push_byte("(uint8)cpu->PB") + emitter_helpers.push_word(f"0x{ret:04X}u")
                + [f"return 0x{insn.operand & 0xFFFFFF:06X}u;"])
    ret = (pc + 2) & 0xFFFF
    if insn.opcode == 0xFC:                    # JSR (abs,X): push, then read the pointer from PB:(abs + X)
        return (emitter_helpers.push_word(f"0x{ret:04X}u")
                + [f"{{ uint16 _t = cpu_read16(cpu, cpu->PB, (uint16)(0x{insn.operand & 0xFFFF:04X}u + cpu->X));",
                   "  return ((uint32)cpu->PB << 16) | _t; }"])
    return (emitter_helpers.push_word(f"0x{ret:04X}u")
            + [f"return 0x{((bank << 16) | (insn.operand & 0xFFFF)):06X}u;"])


def _emit_return(insn, op: Return) -> List[str]:
    if op.interrupt:                           # RTI (native): P, then PC, then PBR
        return (codegen.emit_op(PullReg(reg=Reg.P))
                + ["{ uint16 _w;"] + _indent(emitter_helpers.pop_word_assign("_w"))
                + _indent(emitter_helpers.pop_byte_assign("uint8 _b"))
                + ["  return ((uint32)_b << 16) | _w; }"])
    if op.long:                                # RTL
        return (["{ uint16 _w; uint8 _b;"] + _indent(emitter_helpers.pop_word_assign("_w"))
                + _indent(emitter_helpers.pop_byte_assign("_b"))
                + ["  return ((uint32)_b << 16) | (uint16)(_w + 1); }"])
    return (["{ uint16 _w;"] + _indent(emitter_helpers.pop_word_assign("_w"))
            + ["  return ((uint32)cpu->PB << 16) | (uint16)(_w + 1); }"])


def _emit_indirect(insn, op: IndirectGoto) -> List[str]:
    off = insn.operand & 0xFFFF
    if insn.opcode == 0x6C:                    # JMP (abs): pointer in bank 0
        return [f"{{ uint16 _t = cpu_read16(cpu, 0x00, 0x{off:04X}u);", "  return ((uint32)cpu->PB << 16) | _t; }"]
    if insn.opcode == 0x7C:                    # JMP (abs,X): pointer in PBR
        return [f"{{ uint16 _t = cpu_read16(cpu, cpu->PB, (uint16)(0x{off:04X}u + cpu->X));",
                "  return ((uint32)cpu->PB << 16) | _t; }"]
    return [f"{{ uint16 _t = cpu_read16(cpu, 0x00, 0x{off:04X}u);",       # JML [abs]
            f"  uint8 _b = cpu_read8(cpu, 0x00, (uint16)(0x{off:04X}u + 2u));",
            "  return ((uint32)_b << 16) | _t; }"]


def emit_instruction(insn, m: int, x: int) -> str:
    """The C function of one compiled instruction (see the module docstring)."""
    insn.m_flag, insn.x_flag = m, x
    counter = itertools.count()
    ops = lowering.lower(insn, value_factory=lambda: Value(next(counter)))
    bank, pc = (insn.addr >> 16) & 0xFF, insn.addr & 0xFFFF
    fall = (bank << 16) | ((pc + insn.length) & 0xFFFF)
    taken = (bank << 16) | (insn.operand & 0xFFFF)
    name = func_name(insn.addr, m, x)
    body: List[str] = _extras_lines(insn)
    ended = False
    for op in ops:
        if isinstance(op, CondBranch):
            cond = f"{codegen._reg(op.flag)} == {op.take_if}"
            body += [f"if ({cond}) {{ S->extras |= SA1C_X_TAKEN; return 0x{taken:06X}u; }}"]
        elif isinstance(op, Goto):
            if insn.opcode in (0x80, 0x82):
                body += ["S->extras |= SA1C_X_TAKEN;", f"return 0x{taken:06X}u;"]
            elif insn.opcode == 0x4C:
                body += [f"return 0x{taken:06X}u;"]
            elif insn.opcode == 0x5C:
                body += [f"return 0x{insn.operand & 0xFFFFFF:06X}u;"]
            ended = True
        elif isinstance(op, IndirectGoto):
            body += _emit_indirect(insn, op)
            ended = True
        elif isinstance(op, Call):
            body += _emit_call(insn, op)
            ended = True
        elif isinstance(op, Return):
            body += _emit_return(insn, op)
            ended = True
        else:
            body += codegen.emit_op(op, source_pc24=insn.addr)
    if not ended:
        body.append(f"return 0x{fall:06X}u;")
    text = [f"/* {insn.addr & 0xFFFFFF:06X} {insn.mnem} {d.MODE_STR.get(insn.mode, '?')} operand ${insn.operand:X}  m={m} x={x} */",
            f"static uint32_t {name}(Sa1C *S) {{",
            "  CpuState *cpu = &S->w;"]
    text += _indent(body)
    text.append("}")
    return "\n".join(text)


def emit_units(rom: bytes, found: Dict[Tuple[int, int, int], object], mmc: Sa1Mmc = Sa1Mmc(),
               per_file: int = 400) -> Dict[str, str]:
    """{file name: C text}: `sa1c_gen_NNN.c` function files and `sa1c_gen_table.c` (sorted table, `sa1c_generated_table`)."""
    keys = sorted(found)
    files: Dict[str, str] = {}
    entries: List[str] = []
    chunks = [keys[i:i + per_file] for i in range(0, len(keys), per_file)] or [[]]
    for n, chunk in enumerate(chunks):
        out = ["/* Generated by recompiler/v2/sa1_target.py (designs/sa1-compile.md): do not edit. */",
               '#include "sa1c_target.h"', ""]
        for pc24, m, x in chunk:
            out.append(emit_instruction(found[(pc24, m, x)], m, x))
            out.append("")
        files[f"sa1c_gen_{n:03d}.c"] = "\n".join(out)
    tab = ["/* Generated by recompiler/v2/sa1_target.py: the SA-1 dispatch table, sorted by (pc24, m, x). */",
           '#include "sa1c_target.h"', ""]
    for n, chunk in enumerate(chunks):
        for pc24, m, x in chunk:
            tab.append(f"uint32_t {func_name(pc24, m, x)}_ext(Sa1C *S);")
    tab.append("")
    # The function files make their functions non-static through a thin exported wrapper so the table file can name them.
    for n, chunk in enumerate(chunks):
        wrap = ["", "/* exported entry points for sa1c_gen_table.c */"]
        for pc24, m, x in chunk:
            nm = func_name(pc24, m, x)
            wrap.append(f"uint32_t {nm}_ext(Sa1C *S) {{ return {nm}(S); }}")
        files[f"sa1c_gen_{n:03d}.c"] += "\n".join(wrap) + "\n"
    for pc24, m, x in keys:
        insn = found[(pc24, m, x)]
        off = rom_offset((pc24 >> 16) & 0xFF, pc24 & 0xFFFF, len(rom), mmc)
        entries.append(f"  {{0x{pc24:06X}u, 0x{(off or 0):06X}u, {m}, {x}, 0x{insn.opcode:02X}, {insn.length}, {func_name(pc24, m, x)}_ext}},")
    tab.append("static const Sa1cEntry s_entries[] = {")
    tab += entries or ["  {0, 0, 0, 0, 0, 0, 0}"]
    tab.append("};")
    tab.append(f"static const Sa1cTable s_table = {{{ABI_VERSION}u, {len(entries)}u, s_entries}};")
    tab.append("const Sa1cTable *sa1c_generated_table(void) { return &s_table; }")
    files["sa1c_gen_table.c"] = "\n".join(tab) + "\n"
    return files


def generate(rom: bytes, seeds: Iterable[Tuple[int, int, int]], mmc: Sa1Mmc = Sa1Mmc()) -> Dict[str, str]:
    """Discovery plus emission: the whole SA-1 target for one ROM and its entry seeds."""
    return emit_units(rom, discover(rom, seeds, mmc), mmc)


def write_units(files: Dict[str, str], out_dir) -> None:
    out = pathlib.Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    for name, text in files.items():
        path = out / name
        if not path.exists() or path.read_text() != text:   # unchanged files keep their mtime (incremental builds)
            path.write_text(text)
