"""snesrecomp.recompiler.v2.sa1_target

The SA-1 coprocessor as a second compile target of the 65816 generator (designs/sa1-compile.md).

What is reused: the 65816 decoder (`snes65816.decode_insn`), the IR lowering (`v2.lowering`) and the semantic op emitters
(`v2.codegen.emit_op`: flags, widths, stack, ALU). The SA-1's generated C maps their memory-access names onto inline timed
accessors (runner/src/snes/sa1c_target.h), so no S-CPU emit code is forked.

What is new here: the SA-1's memory map and Super MMC ROM offsets, entry discovery (vector writes, `sa1_entry` cfg lines,
recursive descent over ROM), the partition of the instructions into functions (one per entry point, basic blocks inside,
one variant per M/X) and the emitter that puts each instruction's bus cycles inline, in the order interp816 performs them
(`v2.sa1_shapes`, read from the interpreter's own shape table): fetches, internal cycles, and the accesses, each timed by one
compare against the grant limit with an out-of-line slow path (sa1_compiled.h).

Output: `sa1c_gen_NNN.c` (functions), `sa1c_gen.h` (prototypes) and `sa1c_gen_table.c` (every instruction edge -> its function,
sorted by (pc24, m, x): the SA-1's resume table).
"""
import itertools
import re
import pathlib
import sys
from dataclasses import dataclass
from typing import Dict, FrozenSet, Iterable, List, Optional, Set, Tuple

_THIS_DIR = pathlib.Path(__file__).resolve().parent
_RECOMPILER_DIR = _THIS_DIR.parent
for _p in (str(_THIS_DIR), str(_RECOMPILER_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import snes65816 as d  # noqa: E402
from v2 import codegen, emitter_helpers, lowering  # noqa: E402
from v2.ir import CondBranch, Goto, IndirectGoto, Call, Return, PullReg, Reg, Value  # noqa: E402
from v2 import sa1_shapes  # noqa: E402
from v2.target import Target  # noqa: E402

SA1_MASTER_CLOCKS_PER_CPU_CYCLE = 2
ABI_VERSION = 3

# What the compiled tier never makes: software interrupts, halts, block moves (one byte per step, interrupt points inside) and
# XCE (changes the variant's E assumption). They are interpreted, one instruction at a time.
# CLI, SEI, PLP and REP/SEP of the I bit are compiled and are the change points of the interrupt state: the interpreter polls at the
# start of an instruction's last cycle with I as it was THEN (sa1_step_end: `i_before` for these), so what the instruction after
# them does is decided by `sa1c_iedge` at their edge (an interrupt polled before the change is taken at once, in place; one that
# only the new I allows is taken after the FOLLOWING instruction, which the interpreter makes).
NOT_COMPILED = frozenset({"BRK", "COP", "STP", "WAI", "MVN", "MVP", "XCE", "WDM"})
I_CHANGERS = frozenset({"CLI", "SEI", "PLP"})


def changes_i(insn) -> bool:
    return insn.mnem in I_CHANGERS or (insn.mnem in ("REP", "SEP") and bool(insn.operand & 0x04))


def is_compiled(insn) -> bool:
    return insn.mnem not in NOT_COMPILED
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


RAW: Dict[Tuple[int, int, int], bytes] = {}   # the instruction bytes by key (Insn has __slots__)


def decode_at(rom: bytes, pc24: int, m: int, x: int, mmc: Sa1Mmc = Sa1Mmc()):
    bank, pc = (pc24 >> 16) & 0xFF, pc24 & 0xFFFF
    data = _fetch(rom, bank, pc, mmc)
    if data is None:
        return None
    insn = d.decode_insn(data, 0, pc, bank, m, x)
    if insn is None:
        return None
    insn.m_flag, insn.x_flag = m, x
    RAW[(pc24 & 0xFFFFFF, m & 1, x & 1)] = bytes(data[:insn.length])
    return insn


def discover(rom: bytes, seeds: Iterable[Tuple[int, int, int]], mmc: Sa1Mmc = Sa1Mmc(),
             limit: int = 400000, calls: Optional[Set[Tuple[int, int, int]]] = None) -> Dict[Tuple[int, int, int], object]:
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
        if is_compiled(insn):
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
            if calls is not None:
                calls.add((((bank << 16) | (insn.operand & 0xFFFF)), nm, nx))
        elif op == 0x22:                       # JSL
            work.append((insn.operand & 0xFFFFFF, nm, nx, ()))
            work.append((fall, nm, nx, npst))
            if calls is not None:
                calls.add((insn.operand & 0xFFFFFF, nm, nx))
        else:                                  # sequential (JSR (a,X) and PEA-style pushes included)
            work.append((fall, nm, nx, npst))
    return found


# ── Emission ──────────────────────────────────────────────────────────────────────────────────────────────────────────────

class Unsupported(Exception):
    """An instruction the emitter does not make (the interpreter does): the reason is reported by `generate`."""


_BRANCHES = frozenset(_COND_BRANCH | {0x80, 0x82})
_STATIC_JUMPS = frozenset({0x4C, 0x5C})
_CALLS = frozenset({0x20, 0x22})
_DYNAMIC = frozenset({0x60, 0x6B, 0x40, 0x6C, 0x7C, 0xDC, 0xFC})
_CUSTOM = _BRANCHES | _STATIC_JUMPS | _CALLS | _DYNAMIC
_RMW_NAMES = frozenset({"ASL", "LSR", "ROL", "ROR", "INC", "DEC", "TSB", "TRB"})
_CALL_RE = re.compile(r"\bcpu_(read|write)(8|16)\(")

Key = Tuple[int, int, int]


def label(key: Key) -> str:
    return f"L_{key[0] & 0xFFFFFF:06X}_{key[1] & 1}{key[2] & 1}"


def func_name(key: Key) -> str:
    return f"sa1c_f_{key[0] & 0xFFFFFF:06X}_{key[1] & 1}{key[2] & 1}"


def _key_const(key: Key) -> str:
    return f"0x{(key[0] & 0xFFFFFF) | ((key[1] & 1) << 24) | ((key[2] & 1) << 25):08X}u"


def _a16(expr: str) -> str:
    return f"((uint32_t)(uint16_t)({expr}))"


@dataclass
class Core:
    lines: List[str]            # everything of the instruction before its control transfer (timing and effects)
    xfer: tuple                 # ('fall', key) ('jump', pc24, key) ('cond', cond, taken_pc24, taken_key, fall_key)
                                # ('call', pc24, key, fall_key, want) ('dyn',)
    save: bool = False
    iedge: Optional[tuple] = None   # (next pc24, mode-ok C expression): an I-bit change point, sa1c_iedge runs at its edge


def _fetch_stmt(insn, raw: Optional[bytes], cyc) -> str:
    bank, pc = (insn.addr >> 16) & 0xFF, insn.addr & 0xFFFF
    idx = 0 if cyc.kind == "F" else cyc.idx
    addr = (bank << 16) | ((pc + idx) & 0xFFFF)
    byte = raw[idx] if raw and idx < len(raw) else 0
    return f"SA1C_F(0x{addr:06X}u, 0x{byte:02X}u);"


def _extras_lines(insn, mask: int) -> List[str]:
    """Locals _x1 (D.l != 0) and _x2 (page crossed), computed from the registers BEFORE the instruction."""
    lines: List[str] = []
    if mask & 1:
        lines.append("const int _x1 = (cpu->D & 0xFFu) != 0;")
    if mask & 2:
        if insn.mode in (d.ABS_X, d.ABS_Y):
            idx = "cpu->X" if insn.mode == d.ABS_X else "cpu->Y"
            lines.append(f"const int _x2 = (((uint16_t)((uint16_t)(0x{insn.operand & 0xFFFF:04X}u + {idx}) ^ 0x{insn.operand & 0xFFFF:04X}u)) & 0xFF00u) != 0;")
        elif insn.mode == d.INDIR_Y:
            lines.append(f"const int _x2 = ({{ const uint16_t _b = sa1c_peek16(S, 0x00, (uint16_t)(cpu->D + 0x{insn.operand & 0xFF:02X}u)); "
                         "(((uint16_t)((uint16_t)(_b + cpu->Y) ^ _b)) & 0xFF00u) != 0; });")
        else:
            raise Unsupported(f"page-cross extra in mode {insn.mode}")
    return lines


def _generic_core(insn, m: int, x: int, shapes, raw: Optional[bytes]) -> Core:
    counter = itertools.count()
    ops = lowering.lower(insn, value_factory=lambda: Value(next(counter)))
    body: List[str] = []
    for op in ops:
        if isinstance(op, (CondBranch, Goto, IndirectGoto, Call, Return)):
            raise Unsupported("control flow in a plain instruction")
        body += codegen.emit_op(op, source_pc24=insn.addr)
    try:
        base = shapes.get(insn.opcode, m, x, 0)
        ins = shapes.insertions(insn.opcode, m, x)
        mask = shapes.mask(insn.opcode, m, x)
    except (KeyError, ValueError) as e:
        raise Unsupported(f"shape: {e}")
    grp = sa1_shapes.groups(base)
    calls = [(li, mo) for li, ln in enumerate(body) for mo in _CALL_RE.finditer(ln)]
    if len(calls) != len(grp):
        raise Unsupported(f"{len(calls)} accessor calls for {len(grp)} bus accesses (op {insn.opcode:02X})")
    for (li, mo), g in zip(calls, grp):
        want_rw = "r" if mo.group(1) == "read" else "w"
        if want_rw != g["rw"] or (mo.group(2) == "16") != g["word"]:
            raise Unsupported(f"accessor does not match the shape's access (op {insn.opcode:02X})")
        if g["word"] and g["order"] == "hl" and want_rw == "r":
            raise Unsupported(f"word read high byte first (op {insn.opcode:02X})")
    for bit, pos in ins.items():
        for g in grp:
            if g["first"] < pos <= g["last"]:
                raise Unsupported("extra cycle inside an access")
    pre = _extras_lines(insn, mask)
    cond_of = {1: "_x1", 2: "_x2"}

    def seg(a: int, b: int) -> List[str]:
        out: List[str] = []
        for i in range(a, b + 1):
            for bit, pos in sorted(ins.items()):
                if pos == i:
                    out.append(f"if ({cond_of[bit]}) SA1C_I();")
            if i == b or i >= len(base):
                continue
            c = base[i]
            if c.kind in ("F", "A"):
                out.append(_fetch_stmt(insn, raw, c))
            elif c.kind == "I":
                out.append("SA1C_I();")
        return out

    out: List[str] = []
    prev_end = 0
    # Every cycle up to the first accessor call is timed BEFORE any body line: a fetch that fails the compare stops the instruction
    # (goto ab), and nothing of it may have happened by then (a body line that sets a register before its fetches would be made
    # twice, once here and once by the interpreter). An instruction with no accessor call (INX, TAX, flags...) is timed whole first.
    first_end = grp[0]["first"] if calls else len(base)
    out += seg(0, first_end)
    prev_end = first_end
    per_line: Dict[int, List[int]] = {}
    for k, (li, mo) in enumerate(calls):
        per_line.setdefault(li, []).append(k)
    for li, ln in enumerate(body):
        ks = per_line.get(li, [])
        text = ln
        for n, k in enumerate(ks):
            g = grp[k]
            s = [] if k == 0 else seg(prev_end, g["first"])   # the first group's lead-in was timed above
            if s and n > 0:
                raise Unsupported("timed cycles between two accessor calls of one line")
            out_pre = s
            if n == 0:
                out += out_pre
            prev_end = g["last"] + 1
        for k in reversed(ks):
            g = grp[k]
            mo = calls[k][1]
            if g["word"] and g["rw"] == "w" and g["order"] == "hl":
                text = text[:mo.start()] + "SA1C_WR16R(" + re.sub(r"^\s*cpu\s*,\s*", "", text[mo.end():], count=1)
        out.append(text)
    out += seg(prev_end, len(base))
    save = (insn.mnem in _RMW_NAMES and insn.mode != d.ACC) or any(re.search(r"cpu->S\s*=", ln) for ln in body)
    return Core(pre + out, ("fall", None), save)


def _walk(insn, raw: Optional[bytes], cycles, addrs: Dict[Tuple[str, int], Tuple[str, Optional[str]]], taken_last: bool = False) -> List[str]:
    """All bus cycles of a flow instruction, timing only, in shape order. `addrs[(class, idx)]` = (low address, high address)."""
    out: List[str] = []
    for i, c in enumerate(cycles):
        if c.kind in ("F", "A"):
            out.append(_fetch_stmt(insn, raw, c))
        elif c.kind == "I":
            if taken_last and i == len(cycles) - 1:
                out.append("sa1c_taken(S, S->clk);")
            out.append("SA1C_I();")
        else:
            if (c.kind, c.idx) not in addrs:
                raise Unsupported(f"access {c.kind}{c.idx} of opcode {insn.opcode:02X} has no address rule")
            lo, hi = addrs[(c.kind, c.idx)]
            out.append(f"SA1C_T({hi if c.hi else lo});")
    return out


def _flow_core(insn, m: int, x: int, shapes, raw: Optional[bytes]) -> Core:
    op = insn.opcode
    bank, pc = (insn.addr >> 16) & 0xFF, insn.addr & 0xFFFF
    fall_pc = (bank << 16) | ((pc + insn.length) & 0xFFFF)
    fall = (fall_pc, m, x)
    try:
        base = shapes.get(op, m, x, 0)
        ins = shapes.insertions(op, m, x)
    except (KeyError, ValueError) as e:
        raise Unsupported(f"shape: {e}")
    if op in _COND_BRANCH:
        if ins != {4: len(base)}:
            raise Unsupported("branch shape")
        taken = (bank << 16) | (insn.operand & 0xFFFF)
        lines = lowering.lower(insn, value_factory=lambda: Value(0))
        cond = next(f"{codegen._reg(o.flag)} == {o.take_if}" for o in lines if isinstance(o, CondBranch))
        return Core(_walk(insn, raw, base, {}), ("cond", cond, taken, (taken, m, x), fall))
    if op in (0x80, 0x82):
        taken = (bank << 16) | (insn.operand & 0xFFFF)
        return Core(_walk(insn, raw, base, {}, taken_last=True), ("jump", taken, (taken, m, x)))
    if op == 0x4C:
        t = (bank << 16) | (insn.operand & 0xFFFF)
        return Core(_walk(insn, raw, base, {}) + ["sa1c_flow(S);"], ("jump", t, (t, m, x)))
    if op == 0x5C:
        t = insn.operand & 0xFFFFFF
        return Core(_walk(insn, raw, base, {}) + ["sa1c_flow(S);"], ("jump", t, (t, m, x)))
    if ins:
        raise Unsupported("flow instruction with extras")
    a = insn.operand & 0xFFFF
    ret = (pc + (3 if op == 0x22 else 2)) & 0xFFFF
    s = "_s"
    L = ["const uint16_t _s = cpu->S;"]
    if op == 0x20:
        addrs = {("S", 0): (_a16("_s"), None), ("S", 1): (_a16("_s - 1u"), None)}   # PCH at s, PCL at s-1 (one byte per cycle, shape Sw0 Sw1)
        L += _walk(insn, raw, base, addrs)
        L += [f"sa1c_wr(S, {_a16('_s')}, 0x{ret >> 8:02X}u);", f"sa1c_wr(S, {_a16('_s - 1u')}, 0x{ret & 0xFF:02X}u);",
              "cpu->S = (uint16_t)(_s - 2u);", "sa1c_flow(S);"]
        t = (bank << 16) | a
        return Core(L, ("call", t, (t, m, x), fall, fall_pc))
    if op == 0x22:
        addrs = {("S", 0): (_a16("_s"), None), ("S", 1): (_a16("_s - 1u"), None), ("S", 2): (_a16("_s - 2u"), None)}   # PB at s, PCH s-1, PCL s-2
        L += _walk(insn, raw, base, addrs)
        L += [f"sa1c_wr(S, {_a16('_s')}, cpu->PB);", f"sa1c_wr(S, {_a16('_s - 1u')}, 0x{ret >> 8:02X}u);",
              f"sa1c_wr(S, {_a16('_s - 2u')}, 0x{ret & 0xFF:02X}u);", "cpu->S = (uint16_t)(_s - 3u);", "sa1c_flow(S);"]
        t = insn.operand & 0xFFFFFF
        return Core(L, ("call", t, (t, m, x), fall, fall_pc))
    if op == 0x60:
        addrs = {("S", 0): (_a16("_s + 1u"), None), ("S", 1): (_a16("_s + 2u"), None)}
        L += _walk(insn, raw, base, addrs)
        L += [f"const uint16_t _w = (uint16_t)(sa1c_rd(S, {_a16('_s + 1u')}) | ((uint16_t)sa1c_rd(S, {_a16('_s + 2u')}) << 8));",
              "cpu->S = (uint16_t)(_s + 2u);", "const uint32_t _r = ((uint32_t)cpu->PB << 16) | (uint16_t)(_w + 1u);", "sa1c_flow(S);"]
        return Core(L, ("dyn",))
    if op == 0x6B:
        addrs = {("S", 0): (_a16("_s + 1u"), None), ("S", 1): (_a16("_s + 2u"), None), ("S", 2): (_a16("_s + 3u"), None)}
        L += _walk(insn, raw, base, addrs)
        L += [f"const uint16_t _w = (uint16_t)(sa1c_rd(S, {_a16('_s + 1u')}) | ((uint16_t)sa1c_rd(S, {_a16('_s + 2u')}) << 8));",
              f"const uint8_t _b = sa1c_rd(S, {_a16('_s + 3u')});", "cpu->S = (uint16_t)(_s + 3u);", "cpu->PB = _b;",
              "const uint32_t _r = ((uint32_t)_b << 16) | (uint16_t)(_w + 1u);", "sa1c_flow(S);"]
        return Core(L, ("dyn",))
    if op == 0x40:
        addrs = {("S", 0): (_a16("_s + 1u"), None), ("S", 1): (_a16("_s + 2u"), None), ("S", 2): (_a16("_s + 3u"), None), ("S", 3): (_a16("_s + 4u"), None)}   # the interpreter pulls RTI byte by byte (Sr0..Sr3)
        L += _walk(insn, raw, base, addrs)
        L += [f"const uint8_t _p = sa1c_rd(S, {_a16('_s + 1u')});",
              f"const uint16_t _w = (uint16_t)(sa1c_rd(S, {_a16('_s + 2u')}) | ((uint16_t)sa1c_rd(S, {_a16('_s + 3u')}) << 8));",
              f"const uint8_t _b = sa1c_rd(S, {_a16('_s + 4u')});", "cpu->P = _p; cpu_p_to_mirrors(cpu);", "cpu->S = (uint16_t)(_s + 4u);",
              "cpu->PB = _b;", "const uint32_t _r = ((uint32_t)_b << 16) | _w;", "S->rti_seen = 1;", "sa1c_flow(S);"]
        return Core(L, ("dyn",))
    # indirect jumps and JSR (a,X): the pointer is a data access
    if op == 0x6C:
        L += ["const uint32_t _d = SA1C_ADDR(0x00, 0x%04Xu);" % a]
        addrs = {("D", 0): ("_d", "SA1C_HI(_d)")}
        L += _walk(insn, raw, base, addrs)
        L += ["const uint16_t _w = (uint16_t)(sa1c_rd(S, _d) | ((uint16_t)sa1c_rd(S, SA1C_HI(_d)) << 8));",
              "const uint32_t _r = ((uint32_t)cpu->PB << 16) | _w;", "sa1c_flow(S);"]
        return Core(L, ("dyn",))
    if op in (0x7C, 0xFC):
        ptr = "const uint32_t _d = SA1C_ADDR(cpu->PB, (uint16_t)(0x%04Xu + cpu->X));" % a
        if op == 0xFC:
            ret = (pc + 2) & 0xFFFF
            L += [ptr]
            addrs = {("S", 0): (_a16("_s - 1u"), _a16("_s")), ("D", 0): ("_d", "SA1C_HI(_d)")}
            L += _walk(insn, raw, base, addrs)
            L += [f"sa1c_wr(S, {_a16('_s')}, 0x{ret >> 8:02X}u);", f"sa1c_wr(S, {_a16('_s - 1u')}, 0x{ret & 0xFF:02X}u);",
                  "cpu->S = (uint16_t)(_s - 2u);"]
        else:
            L += [ptr]
            L += _walk(insn, raw, base, {("D", 0): ("_d", "SA1C_HI(_d)")})
        L += ["const uint16_t _w = (uint16_t)(sa1c_rd(S, _d) | ((uint16_t)sa1c_rd(S, SA1C_HI(_d)) << 8));",
              "const uint32_t _r = ((uint32_t)cpu->PB << 16) | _w;", "sa1c_flow(S);"]
        return Core(L, ("dyn",))
    if op == 0xDC:
        L += ["const uint32_t _d = SA1C_ADDR(0x00, 0x%04Xu);" % a, "const uint32_t _e = SA1C_ADDR(0x00, (uint16_t)(0x%04Xu + 2u));" % a]
        L += _walk(insn, raw, base, {("D", 0): ("_d", "SA1C_HI(_d)"), ("D", 1): ("_e", None)})
        L += ["const uint16_t _w = (uint16_t)(sa1c_rd(S, _d) | ((uint16_t)sa1c_rd(S, SA1C_HI(_d)) << 8));",
              "const uint8_t _b = sa1c_rd(S, _e);", "cpu->PB = _b;", "const uint32_t _r = ((uint32_t)_b << 16) | _w;", "sa1c_flow(S);"]
        return Core(L, ("dyn",))
    raise Unsupported(f"flow opcode {op:02X}")


def emit_core(insn, m: int, x: int, shapes, raw: Optional[bytes] = None) -> Core:
    """The timing and effects of one instruction in shape order, or Unsupported (the interpreter makes it)."""
    insn.m_flag, insn.x_flag = m, x
    if not is_compiled(insn):
        raise Unsupported(f"{insn.mnem} is interpreted")
    if insn.opcode in _CUSTOM:
        core = _flow_core(insn, m, x, shapes, raw)
    else:
        core = _generic_core(insn, m, x, shapes, raw)
        bank, pc = (insn.addr >> 16) & 0xFF, insn.addr & 0xFFFF
        nm, nx = m, x
        if insn.mnem == "REP":
            nm, nx = m & ~((insn.operand >> 5) & 1), x & ~((insn.operand >> 4) & 1)
        elif insn.mnem == "SEP":
            nm, nx = m | ((insn.operand >> 5) & 1), x | ((insn.operand >> 4) & 1)
        core.xfer = ("fall", ((bank << 16) | ((pc + insn.length) & 0xFFFF), nm & 1, nx & 1))
    if changes_i(insn):
        nxt = (((insn.addr >> 16) & 0xFF) << 16) | ((insn.addr + insn.length) & 0xFFFF)
        core.lines = ["const uint8_t _ib = cpu->_flag_I;"] + core.lines
        core.iedge = (nxt, "(cpu->m_flag == %d && cpu->x_flag == %d)" % (m & 1, x & 1) if insn.mnem == "PLP" else "1")
    return core


def _successors(core: Core) -> List[Key]:
    t = core.xfer
    if t[0] == "fall":
        return [t[1]]
    if t[0] == "jump":
        return [t[2]]
    if t[0] == "cond":
        return [t[3], t[4]]
    if t[0] == "call":
        return [t[3]]
    return []


def _bank_set(insn, target_pc24: int) -> List[str]:
    return [f"cpu->PB = 0x{(target_pc24 >> 16) & 0xFF:02X}u;"] if ((insn.addr ^ target_pc24) >> 16) & 0xFF else []


def _transfer(key: Key, insn, core: Core, owner: Dict[Key, Key], fn: Key, loopback: bool = False) -> List[str]:
    pc24 = key[0]
    t = core.xfer

    def go(tkey: Key, tpc: int, back: bool = False) -> List[str]:
        if tkey in owner and owner[tkey] == fn:
            lb = [f"SA1C_LOOPBACK(0x{pc24:06X}u, 0x{tpc & 0xFFFFFF:06X}u);"] if back and loopback else []
            return _bank_set(insn, tpc) + lb + [f"goto {label(tkey)};"]
        return _bank_set(insn, tpc) + [f"return 0x{tpc & 0xFFFFFF:06X}u;"]

    done = ["S->nins++;", f"SA1C_EDGE(0x{pc24:06X}u);"]
    if core.iedge:
        done += [f"{{ const uint32_t _q = sa1c_iedge(S, _ib, 0x{core.iedge[0]:06X}u, {core.iedge[1]}); if (_q != SA1C_CONT) return _q; }}"]
    if t[0] == "fall":
        return done + go(t[1], t[1][0])
    if t[0] == "jump":
        return done + go(t[2], t[1], True)
    if t[0] == "cond":
        taken = ["sa1c_taken(S, S->clk);", "SA1C_I();", "S->nins++;", f"SA1C_EDGE(0x{pc24:06X}u);"] + go(t[3], t[2], True)
        return [f"if ({t[1]}) {{"] + ["  " + s for s in taken] + ["}"] + done + go(t[4], t[4][0])
    if t[0] == "call":
        target, tkey, fall_key, want = t[1], t[2], t[3], t[4]
        out = done + _bank_set(insn, target)
        if tkey in owner:
            out += [f"{{ const uint32_t _c = {func_name(owner[tkey])}(S, {_key_const(tkey)});",
                    f"  if (_c != 0x{want:06X}u) return _c; }}"]
            out += go(fall_key, fall_key[0])
        else:
            out += [f"return 0x{target & 0xFFFFFF:06X}u;"]
        return out
    return done + ["return _r;"]


def _emit_instruction(key: Key, insn, core: Core, owner: Dict[Key, Key], fn: Key, head: bool, loopback: bool = False) -> List[str]:
    pc24 = key[0]
    ab = f"ab_{pc24:06X}_{key[1]}{key[2]}"
    mn = d.MODE_STR.get(insn.mode, "?")
    out = [f"{label(key)}:  /* {pc24:06X} {insn.mnem} {mn} m={key[1]} x={key[2]} */"]
    if head:
        out.append(f"  SA1C_HEAD(0x{pc24:06X}u);")
    out += ["  {", "#undef SA1C_AB", f"#define SA1C_AB {ab}", "    SA1C_BEGIN();"]
    if core.save:
        out.append("    const uint64_t _sv = SA1C_SAVE(cpu);")
    out += ["    " + ln for ln in core.lines]
    out += ["    " + ln for ln in _transfer(key, insn, core, owner, fn, loopback)]
    out.append(f"  {ab}:")
    if core.save:
        out.append("    SA1C_RESTORE(cpu, _sv);")
    out += ["    sa1c_undo(S);", f"    return 0x{pc24:06X}u | SA1C_STOP;", "  }"]
    return out


def partition(cores: Dict[Key, Core], entries: Iterable[Key]) -> Tuple[Dict[Key, Key], List[Key]]:
    """{instruction -> the entry of the function that owns it} and the function entries in order. An instruction belongs to the
    first function (in entry order) that reaches it through branches, jumps, fall-through and the continuation after a call."""
    owner: Dict[Key, Key] = {}
    order: List[Key] = []

    def claim(entry: Key) -> None:
        if entry in owner or entry not in cores:
            return
        order.append(entry)
        work = [entry]
        while work:
            k = work.pop()
            if k in owner or k not in cores:
                continue
            owner[k] = entry
            work.extend(_successors(cores[k]))

    for e in sorted(set(entries)):
        claim(e)
    for k in sorted(cores):
        claim(k)
    return owner, order


# Instructions that write memory or registers, push, call, or leave the straight line: a loop with none of them only reads, so it can be
# a wait loop (the loop engine decides; `wait_loop_branches` only says where handing it the loop is worth a stop).
_WRITERS = frozenset({"STA", "STX", "STY", "STZ", "TSB", "TRB", "PHA", "PHX", "PHY", "PHP", "PHD", "PHB", "PHK", "PEA", "PEI", "PER",
                      "JSR", "JSL", "JMP", "JML", "RTS", "RTL", "RTI", "MVN", "MVP", "BRK", "COP", "WAI", "STP", "XCE"})


def _writes(insn) -> bool:
    if insn.mnem in _WRITERS:
        return True
    return insn.mnem in _RMW_NAMES and insn.mode != d.ACC


def wait_loop_branches(found, cores: Dict[Key, Core]) -> FrozenSet[Key]:
    """The branches and jumps of `cores` that flow backward (same bank, target <= the instruction) over a range of instructions that
    contains no store, push, call, return or indirect jump: the candidates for the loop engine's hand-off (SA1C_LOOPBACK)."""
    by_bank: Dict[int, List[Tuple[int, object]]] = {}
    for k in sorted(found):
        by_bank.setdefault(k[0] >> 16, []).append((k[0] & 0xFFFF, found[k]))
    out = set()
    for k, core in cores.items():
        t = core.xfer
        if t[0] == "jump":
            target = t[1]
        elif t[0] == "cond":
            target = t[2]
        else:
            continue
        if (target >> 16) != (k[0] >> 16) or (target & 0xFFFF) > (k[0] & 0xFFFF):
            continue
        lo, hi = target & 0xFFFF, k[0] & 0xFFFF
        if hi - lo > 0x100:
            continue
        if any(lo <= pc <= hi and _writes(insn) for pc, insn in by_bank.get(k[0] >> 16, [])):
            continue
        out.add(k)
    return frozenset(out)


def emit_function(entry: Key, members: List[Key], found, cores: Dict[Key, Core], owner: Dict[Key, Key],
                  loops: FrozenSet[Key] = frozenset()) -> str:
    heads = {entry}
    for k in members:
        t = cores[k].xfer
        if t[0] == "jump":
            heads.add(t[2])
        elif t[0] == "cond":
            heads.add(t[3])
    out = [f"uint32_t {func_name(entry)}(Sa1C *S, uint32_t key) {{", "  CpuState *cpu = &S->w;", "  switch (key) {"]
    out += [f"  case {_key_const(k)}: goto {label(k)};" for k in members]
    out += ["  default: return (key & 0xFFFFFFu) | SA1C_STOP;", "  }"]
    for k in members:
        out += _emit_instruction(k, found[k], cores[k], owner, entry, k in heads, k in loops)
    out.append("}")
    return "\n".join(out)


def emit_units(rom: bytes, found: Dict[Key, object], entries: Iterable[Key], shapes, mmc: Sa1Mmc = Sa1Mmc(),
               per_file: int = 300) -> Tuple[Dict[str, str], Dict[Key, str]]:
    """({file name: C text}, {instruction: why it is interpreted})."""
    cores: Dict[Key, Core] = {}
    skipped: Dict[Key, str] = {}
    for k in sorted(found):
        try:
            cores[k] = emit_core(found[k], k[1], k[2], shapes, RAW.get((k[0], k[1], k[2])))
        except Unsupported as e:
            skipped[k] = str(e)
    owner, order = partition(cores, entries)
    loops = wait_loop_branches(found, cores)
    members: Dict[Key, List[Key]] = {e: [] for e in order}
    for k in sorted(owner):
        members[owner[k]].append(k)
    files: Dict[str, str] = {}
    hdr = ["/* Generated by recompiler/v2/sa1_target.py (designs/sa1-compile.md): do not edit. */",
           '#include "sa1c_target.h"', ""]
    hdr += [f"uint32_t {func_name(e)}(Sa1C *S, uint32_t key);" for e in order]
    files["sa1c_gen.h"] = "\n".join(hdr) + "\n"
    chunks = [order[i:i + per_file] for i in range(0, len(order), per_file)] or [[]]
    for n, chunk in enumerate(chunks):
        out = ["/* Generated by recompiler/v2/sa1_target.py (designs/sa1-compile.md): do not edit. */", '#include "sa1c_gen.h"', ""]
        for e in chunk:
            out.append(emit_function(e, members[e], found, cores, owner, loops))
            out.append("")
        files[f"sa1c_gen_{n:03d}.c"] = "\n".join(out)
    tab = ["/* Generated by recompiler/v2/sa1_target.py: the SA-1 resume table (every compiled instruction edge), sorted by (pc24, m, x). */",
           '#include "sa1c_gen.h"', "", "static const Sa1cEntry s_entries[] = {"]
    rows = []
    for k in sorted(owner):
        off = rom_offset((k[0] >> 16) & 0xFF, k[0] & 0xFFFF, len(rom), mmc)
        insn = found[k]
        rows.append(f"  {{0x{k[0]:06X}u, 0x{(off or 0):06X}u, {k[1]}, {k[2]}, 0x{insn.opcode:02X}, {insn.length}, {func_name(owner[k])}}},")
    tab += rows or ["  {0, 0, 0, 0, 0, 0, 0}"]
    tab += ["};", f"static const Sa1cTable s_table = {{{ABI_VERSION}u, {len(rows)}u, s_entries}};",
            "const Sa1cTable *sa1c_generated_table(void) { return &s_table; }"]
    files["sa1c_gen_table.c"] = "\n".join(tab) + "\n"
    return files, skipped


def generate(rom: bytes, seeds: Iterable[Tuple[int, int, int]], shapes, mmc: Sa1Mmc = Sa1Mmc()) -> Tuple[Dict[str, str], Dict[Key, str]]:
    """Discovery plus emission: the whole SA-1 target for one ROM, its entry seeds and the interpreter's shape table."""
    seeds = list(seeds)
    calls: Set[Key] = set()
    found = discover(rom, seeds, mmc, calls=calls)
    return emit_units(rom, found, set(calls) | {(p, m, x) for p, m, x in seeds}, shapes, mmc)


def write_units(files: Dict[str, str], out_dir) -> None:
    out = pathlib.Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    for stale in out.glob("sa1c_gen_*.c"):   # a smaller unit count than the last run must not leave old units behind (duplicate symbols)
        if stale.name not in files:
            stale.unlink()
    for name, text in files.items():
        path = out / name
        if not path.exists() or path.read_text() != text:   # unchanged files keep their mtime (incremental builds)
            path.write_text(text)
