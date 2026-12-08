"""Opt-in instruction timing against interp816's counted-bus model.

Fetch bytes are charged without reading the ROM twice. Architectural data
accesses use the runtime paced helpers; remaining CPU cycles are internal/6.
Unsupported instructions tier to the interpreter before any charge. In
particular, indirect pointers/dispatches are not re-read to estimate timing.
This is instruction-boundary clock parity, not a bus-phase scheduler.
"""
import re

import snes65816 as d

_M = {"LDA", "STA", "ORA", "AND", "EOR", "ADC", "SBC", "CMP", "BIT", "STZ"}
_X = {"LDX", "LDY", "STX", "STY", "CPX", "CPY"}
_RMW = {"ASL", "LSR", "ROL", "ROR", "INC", "DEC", "TSB", "TRB"}
_DIRECT = {d.DP, d.DP_X, d.DP_Y, d.ABS, d.ABS_X, d.ABS_Y, d.LONG, d.LONG_X, d.STK}
_SPECIAL = {"COP", "BRK", "RTI", "MVN", "MVP", "WAI", "STP", "PEI", "XCE"}
_BUS_CALL = re.compile(r"\bcpu_(?:read|write)(8|16)\(")


def data_bytes(insn):
    """Known architectural data bytes, or None for conservative fallback."""
    name, mode = insn.mnem, insn.mode
    if name in _SPECIAL or getattr(insn, "dispatch_entries", None):
        return None
    if name in {"JSR", "JMP"} and mode not in {d.ABS, d.LONG}:
        return None
    m = 1 if insn.m_flag else 2
    x = 1 if insn.x_flag else 2
    if name in {"PHA", "PLA"}: return m
    if name in {"PHX", "PLX", "PHY", "PLY"}: return x
    if name in {"PHP", "PLP", "PHB", "PLB", "PHK"}: return 1
    if name in {"PHD", "PLD", "PEA", "PER", "JSR", "RTS"}: return 2
    if name in {"JSL", "RTL"}: return 3
    if mode in {d.IMP, d.ACC, d.IMM, d.REL, d.REL16}:
        return 0
    if name == "JMP" and mode in {d.ABS, d.LONG}:
        return 0
    if mode not in _DIRECT:
        return None
    if name in _M: return m
    if name in _X: return x
    if name in _RMW: return m * 2
    return None


def plan(insn, lines, cpu_cycles, *, live_operand=False):
    """Return fetch/internal precharge and paced body, or None.

    Checking the emitted byte-access count prevents an optimization or new
    lowering from silently invalidating a previously supported bus recipe.
    The supported bodies have one straight-line data-access sequence; complex
    dispatch/pointer/control helpers deliberately remain authoritative LLE.
    """
    from v2.region_pointers import MODES, plan as pointer_plan
    if insn.mode in MODES and not live_operand:
        return pointer_plan(insn, lines, cpu_cycles)
    count = data_bytes(insn)
    if count is None or live_operand:
        return None
    text = "\n".join(lines)
    actual = sum(int(bits) // 8 for bits in _BUS_CALL.findall(text))
    internal = cpu_cycles - insn.length - count
    if actual != count or internal < 0:
        return None
    # Opcode/operand fetch wraps within the live program bank. Do not call a
    # read accessor: materialized immediate bytes already supplied their value.
    pc = insn.addr & 0xFFFF
    costs = [f"cpu_region_speed(((uint32)cpu->PB << 16) | 0x{(pc + n) & 0xFFFF:04X}u)"
             for n in range(insn.length)]
    if internal:
        costs.append(str(internal * 6))
    paced = re.sub(r"\bcpu_(read|write)(8|16)\(", r"cpu_\1\2_paced(", text)
    # Dynamic DP/page/branch additions are native instruction time too. Credit
    # at its origin, never infer elapsed time around nested mixed-tier calls.
    paced = re.sub(r"cpu_clock_charge\(cpu,\s*(.+?)\);",
                   r"cpu_add_aot_master_cycles(cpu, \1);", paced).split("\n")
    return " + ".join(costs), paced, []


_STACK = {"PHA", "PLA", "PHX", "PLX", "PHY", "PLY", "PHP", "PLP", "PHB", "PLB",
          "PHK", "PHD", "PLD", "PEA", "PER", "JSR", "JSL", "RTS", "RTL"}
_WRITES = {"STA", "STX", "STY", "STZ"}


def _effective_address(insn):
    """(ea expression, bank expression the emitted body uses) of a direct-mode data instruction, else None."""
    mode, value = insn.mode, insn.operand
    idx = " + cpu->X" if mode in {d.DP_X, d.ABS_X, d.LONG_X} else " + cpu->Y" if mode in {d.DP_Y, d.ABS_Y} else ""
    if mode in {d.DP, d.DP_X, d.DP_Y}:
        return f"(uint16)(cpu->D + 0x{value & 0xFF:02X}u{idx})", "0x00"
    if mode == d.STK:
        return f"(uint16)(cpu->S + 0x{value & 0xFF:02X}u)", "0x00"
    if mode in {d.ABS, d.ABS_X, d.ABS_Y}:
        return f"((((uint32)cpu->DB << 16) + 0x{value & 0xFFFF:04X}u{idx}) & 0xFFFFFFu)", "cpu->DB"
    if mode in {d.LONG, d.LONG_X}:
        return f"((0x{value & 0xFFFFFF:06X}u{idx}) & 0xFFFFFFu)", f"0x{(value >> 16) & 0xFF:02X}"
    return None


def io_access(insn):
    """What the compiled-I/O predicate (interp_bridge_io_ok) needs: (ea, bank expression, width, kind) with kind 0 read,
    1 write, 2 read-modify-write; None when the instruction is not a plain load/store/ALU/RMW on a data address."""
    count = data_bytes(insn)
    if not count or insn.mnem in _STACK or insn.mnem not in (_M | _X | _RMW):
        return None
    ea = _effective_address(insn)
    if ea is None:
        return None
    rmw = insn.mnem in _RMW
    return ea[0], ea[1], (count // 2 if rmw else count), 2 if rmw else 1 if insn.mnem in _WRITES else 0


def io_body(lines, rmw):
    """The paced body's lines with each access made through the interpreter's bus at the access's own time (Rule 3):
    the dynamic extras are collected, not charged, and the one charge is paid by interp_bridge_io_end before the
    closing transfer. Only called for a body whose single control transfer is its last line."""
    out = []
    for ln in lines:
        ln = ln.replace("cpu_read8_paced(", "interp_bridge_io_read8(").replace("cpu_read16_paced(", "interp_bridge_io_read16(")
        ln = ln.replace("cpu_write8_paced(", "interp_bridge_io_write8(")
        if "cpu_write16_paced(" in ln:
            ln = re.sub(r"cpu_write16_paced\((.*)\);", lambda m: f"interp_bridge_io_write16({m.group(1)}, {1 if rmw else 0});", ln)
        ln = ln.replace("cpu_add_aot_master_cycles(", "interp_bridge_io_extra(")
        out.append(ln)
    last = max(i for i, l in enumerate(out) if l.strip())
    out.insert(last, "interp_bridge_io_end(cpu);")
    return out


def mmio_guard(insn):
    """Pure address predicates only; never perform a data/pointer read."""
    count = data_bytes(insn)
    if not count:
        return None
    mode, name, value = insn.mode, insn.mnem, insn.operand
    if name in _STACK:
        # Conservative window also covers every preincrement/decrement byte.
        return "cpu->S >= 0x1FFBu && cpu->S < 0x6005u"
    got = _effective_address(insn)
    if got is None:
        return None
    ea = got[0]
    # RMW count includes both directions, but maximum accessed width is half.
    width = count // 2 if name in _RMW else count
    terms = [f"(({ea}) & 0xFFFFu) == 0xFFFFu"] if width > 1 else []
    for n in range(width):
        adr = f"(({ea}) + {n}u)"
        terms.append(f"((({adr} >> 16) & 0x7Fu) < 0x40u && ({adr} & 0xFFFFu) >= 0x2000u && ({adr} & 0xFFFFu) < 0x6000u)")
    return " || ".join(terms)


# Chip-visible accesses (consumer boards): an S-CPU access the coprocessor can observe is any access outside work RAM. Invisible:
# banks $00-$3F/$80-$BF below $2000 (low RAM, direct page, stack) and banks $7E/$7F. Everything else (PPU/APU/CPU registers,
# DMA starts, the chip window and registers, cart ROM and SRAM) is judged visible, so it keeps its own log entry at its own cycle.
CHIP_STACK_LO, CHIP_STACK_HI = 0x0080, 0x1F80   # a run of up to 24 members pushes or pulls at most 72 bytes from the head's S


def _chip_invisible_term(adr):
    return f"((((({adr}) >> 16) & 0x7Fu) < 0x40u && (({adr}) & 0xFFFFu) < 0x2000u) || ((({adr}) >> 16) & 0xFEu) == 0x7Eu)"


def chip_extras(insn):
    """True when the instruction's body may charge a dynamic extra clock the published pattern does not hold (page cross of an indexed read);
    a direct-page extra is guarded out at run time (chip_guard)."""
    if insn.mode in {d.ABS_X, d.ABS_Y}:
        return insn.mnem not in _WRITES and insn.mnem not in _RMW
    return False


def chip_static_visible(insn):
    """True when the instruction's operand address is visible to the chip whatever the registers hold (a long address outside work RAM)."""
    if not data_bytes(insn) or insn.mnem in _STACK:
        return False
    if insn.mode in {d.LONG, d.LONG_X}:
        a = insn.operand & 0xFFFFFF
        return not (((a >> 16) & 0x7F) < 0x40 and (a & 0xFFFF) < 0x2000 or (a >> 16) in (0x7E, 0x7F)) and insn.mode == d.LONG
    return False


def chip_guard(insn):
    """The run-time guard for a member of a chip board's merged block: nonzero when an access may be seen by the chip, or when the
    instruction would charge a dynamic extra (a nonzero direct-page low byte). Pure register arithmetic; None when the instruction
    is not a plain load/store/ALU/RMW or stack operation whose address is known from the registers."""
    count = data_bytes(insn)
    if not count:
        return None
    if insn.mnem in _STACK:
        if insn.mnem in {"JSR", "JSL", "RTS", "RTL", "PEA", "PER", "PEI"}:
            return None
        return f"cpu->S < 0x{CHIP_STACK_LO:04X}u || cpu->S >= 0x{CHIP_STACK_HI:04X}u"
    if insn.mnem not in (_M | _X | _RMW):
        return None
    got = _effective_address(insn)
    if got is None:
        return None
    ea = got[0]
    width = count // 2 if insn.mnem in _RMW else count
    terms = []
    if insn.mode in {d.DP, d.DP_X, d.DP_Y}:
        terms.append("(cpu->D & 0xFFu) != 0u")
    if width > 1:
        terms.append(f"(({ea}) & 0xFFFFu) == 0xFFFFu")
    for n in range(width):
        terms.append("!" + _chip_invisible_term(f"(({ea}) + {n}u)"))
    return " || ".join(terms)


def inplace_ok(insn):
    """A plain load/store/ALU/RMW on a data address: no flow change, no M/X/E
    change, no stack traffic, so the interpreter can run just this instruction
    inside the compiled frame (interp_bridge_step_in_place)."""
    return bool(mmio_guard(insn)) and insn.mnem in (_M | _X | _RMW)


RUN_CAP = 255
_BRANCH_COND = {"BPL", "BMI", "BVC", "BVS", "BCC", "BCS", "BNE", "BEQ"}
_JUMPS = {"BRA", "BRL", "JMP"}
_RETURNS = {"RTS", "RTL"}
_CALLS = {"JSR", "JSL"}


def static_mmio(insn):
    """True when the instruction's absolute/long operand lies in the register
    window $2000-$5FFF of a system bank ($00-$3F/$80-$BF; an absolute operand
    takes its bank from DB, so only the offset is tested). Direct-page and
    stack accesses are not static MMIO here."""
    if insn.mnem in _CALLS or insn.mnem in _JUMPS or insn.mnem in {"PEA", "PER", "PEI"}:
        return False
    if not data_bytes(insn):
        return False
    if insn.mode in {d.ABS, d.ABS_X, d.ABS_Y}:
        return 0x2000 <= (insn.operand & 0xFFFF) < 0x6000
    if insn.mode in {d.LONG, d.LONG_X}:
        return ((insn.operand >> 16) & 0x7F) < 0x40 and 0x2000 <= (insn.operand & 0xFFFF) < 0x6000
    return False


def static_run_lengths(cfg, keys, insn_of, lines_of, plan_ok):
    """Straight-line run length of every instruction-block key: how many
    instructions compiled code executes from that instruction, following
    fall-through (a conditional branch continues on its not-taken side, BRA/JMP
    to a block of this function continue there), before one that leaves
    compiled code. Those are: an instruction the region-paced emitter hands
    back (`plan_ok(key)` false), a static MMIO access, a JSR/JSL whose callee
    has no body for the live M/X (its lowering falls to the interpreter), and
    a JMP/BRA/fall-through to code outside this function. RTS/RTL count one and
    end the run. A call with a body counts one (the callee's own run is not
    added: a lower bound). Loops with no such instruction give RUN_CAP, as does
    any run longer than it. An instruction that itself leaves is 0.
    insn_of(key) -> insn or None (not a one-instruction block);
    lines_of(key) -> its lowered C lines."""
    memo = {}
    keyset = set(keys)

    def step(key):
        insn = insn_of(key)
        if insn is None or not plan_ok(key) or static_mmio(insn):
            return 0, None
        if insn.mnem in _CALLS and f"exact M{key.m}X{key.x} -> authoritative LLE" in "\n".join(lines_of(key)):
            return 0, None
        if insn.mnem in _RETURNS:
            return 1, None
        succ = [k for k in cfg.blocks[key].successors if k in keyset]
        if insn.mnem in _BRANCH_COND:
            fall = (insn.addr + insn.length) & 0xFFFF
            succ = [k for k in succ if k.pc & 0xFFFF == fall][:1]
        return 1, (succ[0] if len(succ) == 1 or (succ and insn.mnem in _BRANCH_COND) else None)

    for start in keys:
        if start in memo:
            continue
        path, seen, k, tail = [], {}, start, 0
        while True:
            if k in memo:
                tail = memo[k]
                break
            if k in seen:                     # a loop with no leaving instruction
                tail = RUN_CAP
                path = path[:]                # every member of the cycle is capped
                break
            seen[k] = len(path)
            n, nxt = step(k)
            path.append((k, n))
            if nxt is None:
                break
            k = nxt
        for k, n in reversed(path):
            tail = min(RUN_CAP, tail + n) if n else 0
            memo[k] = tail
    return {k: memo[k] for k in keys}
