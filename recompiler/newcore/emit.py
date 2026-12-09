"""The emitter of the new compiler (designs/new-emitter.md; spec 1.4, I1, I6, I8, 5.4, 6.2g-i, 7.5, 8).

Input: the front end's Program (variants of (pc24, M, X, E), instructions, blocks of QmBlockDef members, behavior groups) and the shape-table
facts. Output: one C translation unit, a module for runner/src/core/core_compiled.h:

    int <name>_run(CeCtx *x, uint32_t label)   the router: a label to the C function (part) holding it
    int <name>_p<q>(CeCtx *x, uint32_t label)  the parts: whole blocks, at most EmitOptions.part_labels labels (a variant kept whole when it
                                               fits); every compiled member is a label; static successors in the part are gotos, in another
                                               part a tail call (CE_TAIL: musttail where the compiler has it); dynamic transfers go through the
                                               entry table (ce_dyn) and the part's `dispatch` (another part's label: the router). With
                                               EmitOptions.shards > 1 the parts are spread over that many translation units (Module.files).
    entry table   (pc24, E, M, X) -> label for every member edge (resume rows), sorted
    block table   block_table.write_c (QmBlockDefs), with per block its first label and member count, per label its pc and tracked range
    model list    the facts' behavior models; a member whose behavior differs between models has one body per group and a switch on x->bm
    pair list     every (behavior, timing) pair of the facts with its 65816 table hash: the runner binds the module only under one of them

What a member does: CE_EDGE (the one compare), ce_begin (key + runtime extras), the accesses in interp816's order through ce_fetch / ce_rd /
ce_wr / ce_idle, the register effects, ce_end (publication through the bridge), then its successor. The bodies mirror interp816 (the I6
referee): each opcode's access order and effects are the interpreter's, written here once per addressing mode and operation. No cycle
count, clock, speed or edge is ever written (I1): the extras are named, the shape key is named, the tables do the rest at run time.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from newcore import block_table as bt
from newcore import ops65
from newcore.blocks import IKey, Insn, BlockInfo

# The behavior traits of each model's interpreter variant (runner/src/snes/interp816_behavior_<model>.inc): what the generated body does where
# the models differ. bsnes is the base; a model without an include of its own (fpga) has the base traits. A model of the facts that is not
# listed here is an error (a behavior the emitter cannot write).
#   rmw_e_write  the internal cycle of an 8-bit read-modify-write in emulation mode is a write of the old value (rmwInternal)
#   idx_e        the (dp,X) pointer address in emulation mode with D.l != 0 (adrIdx): "bsnes" (page wrap of the high byte, sum not cut to
#                16 bits) or "mesence" (16-bit sums, a page-straddling high byte read from the previous page)
#   interp       the interpreter variant the model runs (interp816's Interp816Ops name): the bind matches the S-CPU's by it
BEHAVIOR_TRAITS: Dict[str, Dict[str, object]] = {
    "bsnes": {"rmw_e_write": False, "idx_e": "bsnes", "interp": "bsnes"},
    "fpga": {"rmw_e_write": False, "idx_e": "bsnes", "interp": "bsnes"},
    "mesence": {"rmw_e_write": True, "idx_e": "mesence", "interp": "mesence"},
}

# interp816.c's tables of where its internal cycles fall (behavior: the access order), mirrored; tests/newcore/test_emit.py checks them against
# the C source. kIdleAfterOpcode: internal cycles right after the opcode fetch; kIdleIrq: those become a read of PC while a request is up;
# kIdleAtEnd: internal cycles after the operation.
IDLE_AFTER_OPCODE = {0x08: 1, 0x0A: 1, 0x0B: 1, 0x18: 1, 0x1A: 1, 0x1B: 1, 0x28: 2, 0x2A: 1, 0x2B: 2, 0x38: 1, 0x3A: 1, 0x3B: 1, 0x40: 2,
                     0x48: 1, 0x4A: 1, 0x4B: 1, 0x58: 1, 0x5A: 1, 0x5B: 1, 0x60: 2, 0x68: 2, 0x6A: 1, 0x6B: 2, 0x78: 1, 0x7A: 2, 0x7B: 1,
                     0x88: 1, 0x8A: 1, 0x8B: 1, 0x98: 1, 0x9A: 1, 0x9B: 1, 0xA8: 1, 0xAA: 1, 0xAB: 2, 0xB8: 1, 0xBA: 1, 0xBB: 1, 0xC8: 1,
                     0xCA: 1, 0xCB: 2, 0xD8: 1, 0xDA: 1, 0xDB: 2, 0xE8: 1, 0xEA: 1, 0xEB: 2, 0xF8: 1, 0xFA: 2, 0xFB: 1}
IDLE_IRQ = frozenset({0x18, 0x38, 0x58, 0x78, 0xB8, 0xD8, 0xF8, 0xAA, 0xA8, 0x8A, 0x9B, 0x98, 0xBB, 0x5B, 0x1B, 0x7B, 0x3B, 0xBA, 0x9A,
                      0x1A, 0x3A, 0xE8, 0xC8, 0xCA, 0x88, 0x0A, 0x4A, 0x2A, 0x6A, 0xEA, 0xFB})
IDLE_AT_END = {0x44: 2, 0x54: 2, 0x60: 1, 0x80: 1, 0x82: 1, 0xC2: 1, 0xE2: 1}

DP_MODES = frozenset({"dp", "dp,x", "dp,y", "(dp)", "(dp,x)", "(dp),y", "[dp]", "[dp],y"})
RMW = {"ASL": "CE_ASL", "LSR": "CE_LSR", "ROL": "CE_ROL", "ROR": "CE_ROR", "INC": "CE_INC", "DEC": "CE_DEC", "TSB": "CE_TSB", "TRB": "CE_TRB"}
READ_OPS = {"LDA": ("ce_lda", "m"), "ORA": ("ce_ora", "m"), "AND": ("ce_and", "m"), "EOR": ("ce_eor", "m"), "ADC": ("ce_adc", "m"),
            "SBC": ("ce_sbc", "m"), "BIT": ("ce_bit", "m"), "LDX": ("ce_ldx", "x"), "LDY": ("ce_ldy", "x"), "CMP": ("cmp:a", "m"),
            "CPX": ("cmp:x", "x"), "CPY": ("cmp:y", "x")}
STORES = {"STA": ("cpu->a", "m"), "STX": ("cpu->x", "x"), "STY": ("cpu->y", "x"), "STZ": ("0", "m")}
BRANCH_COND = {0x10: "!cpu->n", 0x30: "cpu->n", 0x50: "!cpu->v", 0x70: "cpu->v", 0x90: "!cpu->c", 0xB0: "cpu->c", 0xD0: "!cpu->z",
               0xF0: "cpu->z"}
GUARDED = frozenset({0xC2, 0xE2, 0x28, 0xFB})      # REP SEP PLP XCE: the successor's static E/M/X is checked before it runs
DYNAMIC = frozenset({0x60, 0x6B, 0x40, 0x6C, 0x7C, 0xDC, 0xFC})   # RTS RTL RTI JMP (abs) JMP (abs,X) JML [abs] JSR (abs,X)
NOT_COMPILED = frozenset({0xCB, 0xDB, 0x02})       # WAI STP COP: handed back before (the interpreter runs them); BRK only as brk_rti


@dataclass
class EmitOptions:
    name: str = "ce_mod"
    rom_ranges: Sequence[Tuple[int, bytes]] = ()     # tracked code ranges for ROM blocks (tests: synthetic memory that can be written)
    live_pcs: frozenset = frozenset()                 # cfg live_operand: the operand is the byte fetched at run time (C42)
    part_labels: int = 2048                           # labels per C function (whole blocks; a variant is kept whole when it fits); 0: one function
    shards: int = 1                                   # translation units for the parts (Module.files); 1: one


@dataclass
class Module:
    c: str
    labels: int
    entries: int
    blocks: int
    flagged: int                                      # members with more than one body
    trait_only: int                                   # of those, members the facts' variant list does not flag (address-only differences)
    parts: int = 1                                    # C functions holding the members
    cross: int = 0                                    # static transfers between two of them (tail calls)
    files: Tuple[Tuple[str, str], ...] = ()           # (file name, text): the module as translation units (the tables and router first)


def _hex(v: int, w: int = 6) -> str:
    return f"0x{v:0{w}X}u"


class _Gen:
    def __init__(self, ins: Insn, traits: Dict[str, object], live: bool):
        self.i, self.t, self.live = ins, traits, live
        k = ins.key
        self.e, self.m8, self.x8 = k.e, 1 if (k.e or k.m) else 0, 1 if (k.e or k.x) else 0
        self.pc24, self.bank, self.pc = k.pc24, k.pc24 & 0xFF0000, k.pc24 & 0xFFFF
        self.op = ins.opcode
        self.mn, self.md = ops65.OPS[self.op]
        self.b = bytes(ins.operand) + b"\0\0\0"
        self.len = ops65.length(self.op, self.m8, self.x8, self.e)
        self.L: List[str] = []

    def fa(self, i: int) -> int:
        return self.bank | ((self.pc + i) & 0xFFFF)

    def w(self, s: str) -> None:
        self.L.append(s)

    def fetch(self, i: int, var: Optional[str] = None) -> None:
        self.w(f"{'const uint8_t ' + var + ' = ' if var else ''}ce_fetch(x, {_hex(self.fa(i))});")

    def operand16(self) -> int:
        return self.b[0] | self.b[1] << 8

    # ---- addressing (interp816_adr*): leaves lo, hi ----
    def adr(self, write: bool) -> None:
        md, b0, e = self.md, self.b[0], self.e
        if md in ("dp", "(dp)", "(dp),y", "(dp,x)", "dp,x", "dp,y", "[dp]", "[dp],y"):
            self.fetch(1)
            self.w("ce_dl_idle(x);")
        if md == "dp":
            self.w(f"const uint32_t lo = (cpu->dp + {b0}u) & 0xffffu, hi = (cpu->dp + {b0 + 1}u) & 0xffffu;")
        elif md in ("dp,x", "dp,y"):
            r = "cpu->x" if md == "dp,x" else "cpu->y"
            self.w("ce_idle(x);")
            self.w(f"const uint32_t lo = ce_dpadr(cpu, {e}, {b0}u + {r}), hi = ce_dpadr(cpu, {e}, {b0}u + {r} + 1u);")
        elif md == "(dp)":
            self.w(f"const uint16_t p = ce_rdw(x, ce_dpadr(cpu, {e}, {b0}u), ce_dpadr(cpu, {e}, {b0 + 1}u));")
            self.w("const uint32_t lo = ((uint32_t)cpu->db << 16) + p, hi = (((uint32_t)cpu->db << 16) + p + 1u) & 0xffffffu;")
        elif md == "(dp,x)":
            self.w("ce_idle(x);")
            self.w(f"uint32_t pl = ce_dpadr(cpu, {e}, {b0}u + cpu->x), ph = ce_dpadr(cpu, {e}, {b0}u + cpu->x + 1u);")
            if e:
                if self.t["idx_e"] == "bsnes":
                    self.w(f"if (cpu->dp & 0xff) {{ const uint32_t s = (uint32_t)cpu->dp + {b0}u + cpu->x; pl = s & 0xffffffu; ph = (s & 0xffff00u) | ((s + 1u) & 0xffu); }}")
                else:
                    self.w(f"if (cpu->dp & 0xff) {{ pl = (uint16_t)(cpu->dp + {b0}u + cpu->x); ph = (uint16_t)(cpu->dp + {b0}u + cpu->x + 1u); "
                           "if ((ph & 0xff) == 0) ph = (uint16_t)(ph - 0x100); }")
            self.w("const uint16_t p = ce_rdw(x, pl, ph);")
            self.w("const uint32_t lo = ((uint32_t)cpu->db << 16) + p, hi = (((uint32_t)cpu->db << 16) + p + 1u) & 0xffffffu;")
        elif md == "(dp),y":
            self.w(f"const uint16_t p = ce_rdw(x, ce_dpadr(cpu, {e}, {b0}u), ce_dpadr(cpu, {e}, {b0 + 1}u));")
            self.w("const int crossed = (p >> 8) != ((uint32_t)(p + cpu->y) >> 8);")
            self.w(f"if (crossed) ce_extras_or(x, {bt.X_CROSS}u);")
            if write:
                self.w("ce_idle(x);")
            elif self.x8:
                self.w("if (crossed) ce_idle(x);")
            else:
                self.w("ce_idle(x);")
            self.w("const uint32_t lo = (((uint32_t)cpu->db << 16) + p + cpu->y) & 0xffffffu, hi = (((uint32_t)cpu->db << 16) + p + cpu->y + 1u) & 0xffffffu;")
        elif md in ("[dp]", "[dp],y"):
            self.w(f"uint32_t p = ce_rdw(x, (cpu->dp + {b0}u) & 0xffffu, (cpu->dp + {b0 + 1}u) & 0xffffu);")
            self.w(f"p |= (uint32_t)ce_rd(x, (cpu->dp + {b0 + 2}u) & 0xffffu) << 16;")
            y = " + cpu->y" if md == "[dp],y" else ""
            self.w(f"const uint32_t lo = (p{y}) & 0xffffffu, hi = (p{y} + 1u) & 0xffffffu;")
        elif md == "stk":
            self.fetch(1)
            self.w("ce_idle(x);")
            self.w(f"const uint32_t lo = (cpu->sp + {b0}u) & 0xffffu, hi = (cpu->sp + {b0 + 1}u) & 0xffffu;")
        elif md == "(stk,S),Y":
            self.fetch(1)
            self.w("ce_idle(x);")
            self.w(f"const uint16_t p = ce_rdw(x, (cpu->sp + {b0}u) & 0xffffu, (cpu->sp + {b0 + 1}u) & 0xffffu);")
            self.w("ce_idle(x);")
            self.w("const uint32_t lo = (((uint32_t)cpu->db << 16) + p + cpu->y) & 0xffffffu, hi = (((uint32_t)cpu->db << 16) + p + cpu->y + 1u) & 0xffffffu;")
        elif md == "abs":
            self.fetch(1)
            self.fetch(2)
            a = self.operand16()
            self.w(f"const uint32_t lo = ((uint32_t)cpu->db << 16) + {_hex(a, 4)}, hi = (((uint32_t)cpu->db << 16) + {_hex(a + 1, 4)}) & 0xffffffu;")
        elif md in ("abs,x", "abs,y"):
            self.fetch(1)
            self.fetch(2)
            a, r = self.operand16(), ("cpu->x" if md == "abs,x" else "cpu->y")
            if write or not self.x8:
                self.w("ce_idle(x);")
            else:
                self.w(f"if (({a}u >> 8) != (({a}u + {r}) >> 8)) ce_idle(x);")
            self.w(f"const uint32_t lo = (((uint32_t)cpu->db << 16) + {_hex(a, 4)} + {r}) & 0xffffffu, hi = (((uint32_t)cpu->db << 16) + {_hex(a, 4)} + {r} + 1u) & 0xffffffu;")
        elif md in ("long", "long,x"):
            self.fetch(1)
            self.fetch(2)
            self.fetch(3)
            a = self.b[0] | self.b[1] << 8 | self.b[2] << 16
            r = " + cpu->x" if md == "long,x" else ""
            self.w(f"const uint32_t lo = ({_hex(a)}{r}) & 0xffffffu, hi = ({_hex(a)}{r} + 1u) & 0xffffffu;")
        else:
            raise ValueError(f"no addressing for {self.mn} {md}")
        self.w("(void)lo; (void)hi;")

    def imm_value(self, w8: int) -> str:
        """The immediate's value: fetched (the fetch is the operand's read cycle)."""
        if w8:
            return f"ce_fetch(x, {_hex(self.fa(1))})"
        return f"ce_fetchw(x, {_hex(self.fa(1))}, {_hex(self.fa(2))})"

    # ---- the opcode body (interp816 doOpcode), after the opcode fetch and its internal cycles ----
    def body(self) -> None:
        op, mn, md, e = self.op, self.mn, self.md, self.e
        b0 = self.b[0]
        nxt = (self.pc + self.len) & 0xFFFF
        if mn in READ_OPS and md in ("imm", "immx"):
            fn, wf = READ_OPS[mn]
            w8 = self.m8 if wf == "m" else self.x8
            if op == 0x89:
                self.w(f"ce_bit_imm(cpu, {self.imm_value(w8)}, {w8});")
                return
            self._read_op(fn, self.imm_value(w8), w8)
            return
        if mn in READ_OPS:
            fn, wf = READ_OPS[mn]
            w8 = self.m8 if wf == "m" else self.x8
            self.adr(False)
            self._read_op(fn, "ce_rd(x, lo)" if w8 else "ce_rdw(x, lo, hi)", w8)
            return
        if mn in STORES:
            reg, wf = STORES[mn]
            w8 = self.m8 if wf == "m" else self.x8
            self.adr(write=md in ("abs,x", "abs,y", "(dp),y"))
            if w8:
                self.w(f"ce_wr(x, lo, (uint8_t)({reg}));")
            else:
                self.w(f"ce_wrw(x, lo, hi, (uint16_t)({reg}), 0);")
            return
        if mn in RMW and md != "acc":
            self.adr(write=True)
            ew = 1 if (e and self.t["rmw_e_write"]) else 0
            self.w(f"ce_rmw(x, {RMW[mn]}, lo, hi, {self.m8}, {ew});")
            return
        if mn in RMW and md == "acc":
            self.w(f"ce_rmw_a(cpu, {RMW[mn]}, {self.m8});")
            return
        m8, x8 = self.m8, self.x8
        sp = {
            0x18: ["cpu->c = false;"], 0x38: ["cpu->c = true;"], 0xD8: ["cpu->d = false;"], 0xF8: ["cpu->d = true;"], 0xB8: ["cpu->v = false;"],
            0x58: [f"ce_sample_irq(cpu, {_hex(self.fa(1))});", "cpu->i = false;"],
            0x78: [f"ce_sample_irq(cpu, {_hex(self.fa(1))});", "cpu->i = true;"],
            0xEA: [],
            0xAA: [f"cpu->x = {'cpu->a & 0xff' if x8 else 'cpu->a'}; ce_zn(cpu, cpu->x, {x8});"],
            0xA8: [f"cpu->y = {'cpu->a & 0xff' if x8 else 'cpu->a'}; ce_zn(cpu, cpu->y, {x8});"],
            0x8A: [f"cpu->a = {'(uint16_t)((cpu->a & 0xff00) | (cpu->x & 0xff))' if m8 else 'cpu->x'}; ce_zn(cpu, cpu->a, {m8});"],
            0x98: [f"cpu->a = {'(uint16_t)((cpu->a & 0xff00) | (cpu->y & 0xff))' if m8 else 'cpu->y'}; ce_zn(cpu, cpu->a, {m8});"],
            0x9B: [f"cpu->y = {'cpu->x & 0xff' if x8 else 'cpu->x'}; ce_zn(cpu, cpu->y, {x8});"],
            0xBB: [f"cpu->x = {'cpu->y & 0xff' if x8 else 'cpu->y'}; ce_zn(cpu, cpu->x, {x8});"],
            0xBA: [f"cpu->x = {'cpu->sp & 0xff' if x8 else 'cpu->sp'}; ce_zn(cpu, cpu->x, {x8});"],
            0x9A: ["cpu->sp = cpu->x;", f"ce_fixe(x, {e});"],
            0x1B: ["cpu->sp = cpu->a;", f"ce_fixe(x, {e});"],
            0x3B: ["cpu->a = cpu->sp; ce_zn(cpu, cpu->a, 0);"],
            0x5B: ["cpu->dp = cpu->a; ce_zn(cpu, cpu->dp, 0);"],
            0x7B: ["cpu->a = cpu->dp; ce_zn(cpu, cpu->a, 0);"],
            0xE8: [f"cpu->x = (uint16_t)({'(cpu->x + 1) & 0xff' if x8 else 'cpu->x + 1'}); ce_zn(cpu, cpu->x, {x8});"],
            0xC8: [f"cpu->y = (uint16_t)({'(cpu->y + 1) & 0xff' if x8 else 'cpu->y + 1'}); ce_zn(cpu, cpu->y, {x8});"],
            0xCA: [f"cpu->x = (uint16_t)({'(cpu->x - 1) & 0xff' if x8 else 'cpu->x - 1'}); ce_zn(cpu, cpu->x, {x8});"],
            0x88: [f"cpu->y = (uint16_t)({'(cpu->y - 1) & 0xff' if x8 else 'cpu->y - 1'}); ce_zn(cpu, cpu->y, {x8});"],
            0xEB: ["{ const uint8_t l = (uint8_t)cpu->a, h = (uint8_t)(cpu->a >> 8); cpu->a = (uint16_t)((l << 8) | h); ce_zn(cpu, h, 1); }"],
            0xFB: ["{ const bool t = cpu->c; cpu->c = cpu->e; cpu->e = t; ce_setp(cpu, ce_getp(cpu)); }"],
            0x08: [f"ce_push(x, {e}, ce_getp(cpu));"],
            0x28: [f"{{ const uint8_t p = ce_pull(x, {e}); ce_sample_irq(cpu, {_hex(self.fa(1))}); ce_setp(cpu, p); }}"],
            0x48: [f"ce_push(x, {e}, (uint8_t)cpu->a);"] if m8 else [f"ce_pushw(x, {e}, cpu->a);"],
            0xDA: [f"ce_push(x, {e}, (uint8_t)cpu->x);"] if x8 else [f"ce_pushw(x, {e}, cpu->x);"],
            0x5A: [f"ce_push(x, {e}, (uint8_t)cpu->y);"] if x8 else [f"ce_pushw(x, {e}, cpu->y);"],
            0x68: [f"cpu->a = {f'(uint16_t)((cpu->a & 0xff00) | ce_pull(x, {e}))' if m8 else f'ce_pullw(x, {e})'}; ce_zn(cpu, cpu->a, {m8});"],
            0xFA: [f"cpu->x = {f'ce_pull(x, {e})' if x8 else f'ce_pullw(x, {e})'}; ce_zn(cpu, cpu->x, {x8});"],
            0x7A: [f"cpu->y = {f'ce_pull(x, {e})' if x8 else f'ce_pullw(x, {e})'}; ce_zn(cpu, cpu->y, {x8});"],
            0x8B: [f"ce_push(x, {e}, cpu->db);"],
            0xAB: ["cpu->db = ce_pulln(x);", f"ce_fixe(x, {e});", "ce_zn(cpu, cpu->db, 1);"],
            0x0B: ["ce_pushnw(x, cpu->dp);", f"ce_fixe(x, {e});"],
            0x2B: ["cpu->dp = ce_pullnw(x);", f"ce_fixe(x, {e});", "ce_zn(cpu, cpu->dp, 0);"],
            0x4B: [f"ce_push(x, {e}, cpu->k);"],
            0x42: [f"(void)ce_fetch(x, {_hex(self.fa(1))});"],
        }
        if op in sp:
            for s in sp[op]:
                self.w(s)
            return
        if op in (0xC2, 0xE2):
            self.w(f"{{ const uint8_t mk = ce_fetch(x, {_hex(self.fa(1))}); ce_sample_irq(cpu, {_hex(self.fa(2))}); "
                   f"ce_setp(cpu, (uint8_t)({'ce_getp(cpu) & ~mk' if op == 0xC2 else 'ce_getp(cpu) | mk'})); }}")
            return
        if op in BRANCH_COND or op == 0x80:
            self.fetch(1)
            cross = e and ((self.pc + 2) & 0xFF00) != ((self.pc + 2 + (b0 - 256 if b0 >= 128 else b0)) & 0xFF00)
            taken = ["ce_idle(x);"] * (2 if cross else 1) if op != 0x80 else (["ce_idle(x);"] if cross else [])
            if op == 0x80:
                for s in taken:
                    self.w(s)
            else:
                self.w("if (t) { " + " ".join(taken) + " }")
            return
        if op == 0x82:
            self.fetch(1)
            self.fetch(2)
            return
        if op == 0x4C:
            self.fetch(1)
            self.fetch(2)
            return
        if op == 0x5C:
            self.fetch(1)
            self.fetch(2)
            self.fetch(3)
            return
        if op == 0x6C:
            self.fetch(1)
            self.fetch(2)
            a = self.operand16()
            self.w(f"cpu->pc = ce_rdw(x, {_hex(a, 4)}, {_hex((a + 1) & 0xFFFF, 4)});")
            return
        if op == 0x7C:
            self.fetch(1)
            self.fetch(2)
            a = self.operand16()
            self.w("ce_idle(x);")
            self.w(f"cpu->pc = ce_rdw(x, {_hex(self.bank)} | (({a}u + cpu->x) & 0xffffu), {_hex(self.bank)} | (({a}u + cpu->x + 1u) & 0xffffu));")
            return
        if op == 0xDC:
            self.fetch(1)
            self.fetch(2)
            a = self.operand16()
            self.w(f"cpu->pc = ce_rdw(x, {_hex(a, 4)}, {_hex((a + 1) & 0xFFFF, 4)});")
            self.w(f"cpu->k = ce_rd(x, {_hex((a + 2) & 0xFFFF, 4)});")
            return
        if op == 0x20:
            self.fetch(1)
            self.fetch(2)
            self.w("ce_idle(x);")
            self.w(f"ce_pushw(x, {e}, {_hex((self.pc + 2) & 0xFFFF, 4)});")
            return
        if op == 0x22:
            self.fetch(1)
            self.fetch(2)
            self.w("ce_pushn(x, cpu->k);")
            self.w("ce_idle(x);")
            self.fetch(3)
            self.w(f"ce_pushnw(x, {_hex((self.pc + 3) & 0xFFFF, 4)});")
            self.w(f"ce_fixe(x, {e});")
            return
        if op == 0xFC:
            self.fetch(1)
            self.w(f"ce_pushnw(x, {_hex((self.pc + 2) & 0xFFFF, 4)});")
            self.w(f"ce_fixe(x, {e});")
            self.fetch(2)
            a = self.operand16()
            self.w("ce_idle(x);")
            self.w(f"cpu->pc = ce_rdw(x, {_hex(self.bank)} | (({a}u + cpu->x) & 0xffffu), {_hex(self.bank)} | (({a}u + cpu->x + 1u) & 0xffffu));")
            return
        if op == 0x60:
            self.w(f"cpu->pc = (uint16_t)(ce_pullw(x, {e}) + 1);")
            return
        if op == 0x6B:
            self.w("cpu->pc = (uint16_t)(ce_pullnw(x) + 1);")
            self.w("cpu->k = ce_pulln(x);")
            self.w(f"ce_fixe(x, {e});")
            return
        if op == 0x40:
            self.w(f"ce_setp(cpu, ce_pull(x, {e}));")
            self.w(f"cpu->pc = ce_pullw(x, {e});")
            if not e:
                self.w(f"cpu->k = ce_pull(x, {e});")
            return
        if op == 0xF4:
            self.fetch(1)
            self.fetch(2)
            self.w(f"ce_pushnw(x, {_hex(self.operand16(), 4)});")
            self.w(f"ce_fixe(x, {e});")
            return
        if op == 0xD4:
            self.adr(False)
            self.w("ce_pushnw(x, ce_rdw(x, lo, hi));")
            self.w(f"ce_fixe(x, {e});")
            return
        if op == 0x62:
            self.fetch(1)
            self.fetch(2)
            self.w("ce_idle(x);")
            self.w(f"ce_pushnw(x, (uint16_t)({_hex(nxt, 4)} + (int16_t){_hex(self.operand16(), 4)}));")
            self.w(f"ce_fixe(x, {e});")
            return
        if op in (0x44, 0x54):
            self.w(f"const uint8_t dst = ce_fetch(x, {_hex(self.fa(1))}), src = ce_fetch(x, {_hex(self.fa(2))});")
            self.w("cpu->db = dst;")
            self.w("ce_wr(x, ((uint32_t)dst << 16) | cpu->y, ce_rd(x, ((uint32_t)src << 16) | cpu->x));")
            d = "--" if op == 0x44 else "++"
            self.w(f"cpu->a--; cpu->x{d}; cpu->y{d};")
            if x8:
                self.w("cpu->x &= 0xff; cpu->y &= 0xff;")
            return
        if op == 0x00:   # brk_rti only (native)
            self.fetch(1)
            self.w("ce_push(x, 0, cpu->k);")
            self.w(f"ce_pushw(x, 0, {_hex((self.pc + 2) & 0xFFFF, 4)});")
            self.w("ce_push(x, 0, ce_getp(cpu));")
            self.w("cpu->i = true; cpu->d = false; cpu->k = 0;")
            self.w("cpu->pc = ce_rdw(x, 0xffe6u, 0xffe7u);")
            return
        raise ValueError(f"no body for {op:02X} {mn} {md}")

    def _read_op(self, fn: str, val: str, w8: int) -> None:
        if fn.startswith("cmp:"):
            self.w(f"ce_cmpr(cpu, cpu->{fn[4:]}, {val}, {w8});")
        else:
            self.w(f"{fn}(cpu, {val}, {w8});")

    def whole(self) -> List[str]:
        """The accesses and effects of the member, interp816 runOpcode order: opcode fetch, internal cycles after it, the operation, the
        internal cycles at its end."""
        self.w(f"(void)ce_fetch(x, {_hex(self.pc24)});")
        for _ in range(IDLE_AFTER_OPCODE.get(self.op, 0)):
            if self.op in IDLE_IRQ:
                self.w(f"ce_idle_irq(x, {_hex(self.fa(1))});")
            else:
                self.w("ce_idle(x);")
        self.body()
        for _ in range(IDLE_AT_END.get(self.op, 0)):
            self.w("ce_idle(x);")
        return self.L


def extras_expr(ins: Insn) -> str:
    """The runtime extras the member resolves at its start, by interp816_decodeStart's rules (DL, the index page cross, a taken branch and its
    emulation-mode page cross); the (dp),Y page cross is added after its pointer read. Names only, no counts."""
    op = ins.opcode
    mn, md = ops65.OPS[op]
    e = ins.key.e
    pc = ins.key.pc24 & 0xFFFF
    if op in BRANCH_COND or op == 0x80:
        b0 = ins.operand[0]
        rel = b0 - 256 if b0 >= 128 else b0
        cross = e and ((pc + 2) & 0xFF00) != ((pc + 2 + rel) & 0xFF00)
        x = bt.X_TAKEN | (bt.X_CROSS if cross else 0)
        return f"(t ? {x}u : 0u)"
    if md in DP_MODES or op == 0xD4:
        return f"((cpu->dp & 0xff) ? {bt.X_DL}u : 0u)"
    if md in ("abs,x", "abs,y") and op not in (0x7C, 0xFC):
        a = ins.operand[0] | ins.operand[1] << 8
        r = "cpu->x" if md == "abs,x" else "cpu->y"
        return f"((({a}u >> 8) != (({a}u + {r}) >> 8)) ? {bt.X_CROSS}u : 0u)"
    return "0u"


def _rel_traits(ins: Insn) -> Tuple[str, ...]:
    mn, md = ops65.OPS[ins.opcode]
    out = []
    if ins.key.e and mn in RMW and md != "acc":
        out.append("rmw_e_write")
    if ins.key.e and md == "(dp,x)":
        out.append("idx_e")
    return tuple(out)


def body_groups(ins: Insn, models: Sequence[str]) -> Tuple[Tuple[int, ...], List[Dict[str, object]]]:
    """Per model its body group (models with the same relevant traits share a body), and per group the traits."""
    rel = _rel_traits(ins)
    for m in models:
        if m not in BEHAVIOR_TRAITS:
            raise ValueError(f"behavior model {m!r} has no traits in the emitter: its code cannot be written")
    sigs: Dict[Tuple, int] = {}
    groups, reps = [], []
    for m in models:
        s = tuple(BEHAVIOR_TRAITS[m][t] for t in rel)
        if s not in sigs:
            sigs[s] = len(sigs)
            reps.append(BEHAVIOR_TRAITS[m])
        groups.append(sigs[s])
    return tuple(groups), (reps or [BEHAVIOR_TRAITS["bsnes"]])


def emit_module(prog, facts, opts: Optional[EmitOptions] = None) -> Module:
    """The module of a front-end Program (newcore.program.Program) under the shape-table facts (newcore.shape_facts.Facts)."""
    opts = opts or EmitOptions()
    name = opts.name
    models = [m.name for m in facts.models] or ["bsnes"]
    for m in models:
        if m not in BEHAVIOR_TRAITS:
            raise ValueError(f"behavior model {m!r} has no traits in the emitter: its code cannot be written")
    # blocks in the table's order (Program.table)
    order: List[Tuple[object, BlockInfo]] = [(vk, b) for vk in sorted(prog.blocks) for b in prog.blocks[vk]]
    nodes = {vk: {i.key: i for i in v.insns} for vk, v in prog.variants.items()}
    # tracked ranges: the ROM ranges of the options, then the compiled RAM images
    ranges: List[Tuple[int, bytes]] = [(b, bytes(d)) for b, d in opts.rom_ranges]
    img_range: Dict[int, int] = {}
    if prog.ram is not None:
        for n, im in enumerate(prog.ram.images):
            if im.compiled:
                img_range[n] = len(ranges)
                ranges.append((im.addr, bytes(im.data)))

    def range_of(pc24: int, image: Optional[int]) -> int:
        if image is not None:
            return img_range.get(image, -1)
        for n, (b, d) in enumerate(ranges[:len(opts.rom_ranges)]):
            if b <= pc24 < b + len(d):
                return n
        return -1

    # labels: one per member (a brk_rti round trip has two: the BRK and the RTI at the vector)
    labels: List[Tuple[object, IKey, int, int, int, int]] = []    # (vk, key, pc24, range, block, member index)
    lab: Dict[Tuple[object, IKey, int], int] = {}                 # (vk, key, member-of-insn) -> label
    blocks_c: List[Tuple[int, int, int]] = []                     # per block: first label, members, range
    for bi, (vk, b) in enumerate(order):
        first = len(labels)
        r = range_of(b.insns[0].pc24, b.image)
        mi = 0
        for k in b.insns:
            ins = nodes[vk][k]
            lab[(vk, k, 0)] = len(labels)
            labels.append((vk, k, k.pc24, r, bi, mi))
            mi += 1
            if ins.opcode == 0x00:
                lab[(vk, k, 1)] = len(labels)
                labels.append((vk, k, ins.brk_rti_vector, r, bi, mi))
                mi += 1
        if mi != len(b.members):
            raise ValueError(f"block {bi}: {len(b.members)} members but {mi} labels")
        blocks_c.append((first, mi, r))
    # the C functions (parts): whole blocks in table order; a variant's blocks stay together when they fit in part_labels, else they are packed
    # block by block. Static transfers inside a part are gotos, between parts tail calls (CE_TAIL); dynamic ones go through the entry table.
    cap = opts.part_labels
    part_of_block: List[int] = []
    units: List[List[int]] = []
    if cap > 0:
        i = 0
        while i < len(order):
            j = i
            while j < len(order) and order[j][0] == order[i][0]:
                j += 1
            if sum(blocks_c[b][1] for b in range(i, j)) <= cap:
                units.append(list(range(i, j)))
            else:
                units += [[b] for b in range(i, j)]
            i = j
    else:
        units = [list(range(len(order)))] if order else []
    cur, size = 0, 0
    part_of_block = [0] * len(order)
    for u in units:
        un = sum(blocks_c[b][1] for b in u)
        if cap > 0 and size and size + un > cap:
            cur, size = cur + 1, 0
        for b in u:
            part_of_block[b] = cur
        size += un
    nparts = cur + 1 if order else 0
    part_of_label = [part_of_block[bi] for (vk, k, pc24, r, bi, mi) in labels]
    cross = 0

    def jump(src: int, tgt: int) -> str:
        nonlocal cross
        if part_of_label[src] == part_of_label[tgt]:
            return f"goto L{tgt};"
        cross += 1
        return f"CE_TAIL({name}_p{part_of_label[tgt]}(x, {tgt}u));"

    # live operands (C42): immediates only (the key stays the immediate opcode's, frontend.md); their bytes are masked out of the tracked ranges
    live_bytes: Dict[int, set] = {}
    for (vk, k, pc24, r, bi, mi) in labels:
        if pc24 not in opts.live_pcs or mi and nodes[vk][k].opcode == 0x00:
            continue
        ins = nodes[vk][k]
        if ops65.OPS[ins.opcode][1] not in ("imm", "immx", "imm8"):
            raise ValueError(f"live operand at {pc24:06X}: {ops65.OPS[ins.opcode][0]} {ops65.OPS[ins.opcode][1]} has no immediate")
        if r >= 0:
            for i in range(1, ops65.length(ins.opcode, k.m, k.x, k.e)):
                live_bytes.setdefault(r, set()).add((pc24 & 0xFF0000) | ((pc24 + i) & 0xFFFF))
    entries: Dict[int, int] = {}
    for n, (vk, k, pc24, r, bi, mi) in enumerate(labels):
        ek = (pc24 << 3) | (k.e << 2) | ((1 if (k.e or k.m) else 0) << 1) | (1 if (k.e or k.x) else 0)
        entries.setdefault(ek, n)
    by_mode: Dict[Tuple[int, int, int, int], int] = {}
    for n, (vk, k, pc24, r, bi, mi) in enumerate(labels):
        by_mode.setdefault((pc24, k.e, 1 if (k.e or k.m) else 0, 1 if (k.e or k.x) else 0), n)

    out: List[str] = []
    w = out.append
    w(f"/* generated by recompiler/newcore/emit.py: the compiled module {name}. Shape keys and extras by name, publication through the")
    w(" * tier bridge; no timing number (spec I1). */")
    w('#include "core_compiled_ops.h"')
    w("")
    w(f"#define {name.upper()}_BT {name}_block_table")
    tbl = prog.table()
    w(bt.write_c(tbl, f"{name}_block_table"))
    w(f"static const char *const {name}_models[{len(models)}] = {{ {', '.join(chr(34) + m + chr(34) for m in models)} }};")
    w(f"static const char *const {name}_variants[{len(models)}] = {{ {', '.join(chr(34) + str(BEHAVIOR_TRAITS[m]['interp']) + chr(34) for m in models)} }};")
    # the (behavior, timing) pairs the module was compiled for, each with the hash of its 65816 table (spec 6.9, 6.14): the runner binds the module
    # only under a listed pair whose table has that hash; anything else runs interpreted (core_compiled.h ce_module_match)
    pairs = [(p.behavior, p.timing, p.table_hash) for p in getattr(facts, "pairs", ()) if p.behavior in models]
    if not pairs:
        raise ValueError("the facts list no (behavior, timing) pair for the module's models: the module could not be bound")
    w(f"static const CePair {name}_pairs[{len(pairs)}] = {{")
    out.extend(f'  {{ "{b}", "{t}", 0x{h:016x}ull }},' for b, t, h in pairs)
    w("};")
    flagged = trait_only = 0
    part_groups: List[List[str]] = [[] for _ in range(nparts)]
    part_body: List[List[str]] = [[] for _ in range(nparts)]

    def succ_static(vk, k: IKey, target_pc24: int, guard_from: Optional[IKey]) -> List[str]:
        """Go to the member at `target_pc24` in this variant (or the module's entry for it, or hand back)."""
        cand = [t for t in (nodes[vk][k].targets + ((nodes[vk][k].fall,) if nodes[vk][k].fall else ())) if t is not None and t.pc24 == target_pc24]
        s = []
        tk = cand[0] if cand else None
        if tk is not None and (vk, tk, 0) in lab and labels[lab[(vk, tk, 0)]][3] == labels[lab[(vk, k, 0)]][3]:
            if guard_from is not None:
                s.append(f"if (cpu->e != {tk.e} || cpu->mf != {1 if (tk.e or tk.m) else 0} || cpu->xf != {1 if (tk.e or tk.x) else 0}) "
                         f"return ce_exit(x, CE_EXIT_MODE, {_hex(target_pc24)});")
            s.append(jump(lab[(vk, k, 0)], lab[(vk, tk, 0)]))
            return s
        if tk is not None and tk in nodes[vk] and nodes[vk][tk].lle is not None:
            return [f"return ce_exit(x, CE_EXIT_INTERP, {_hex(target_pc24)});"]
        return ["{ const int l_ = ce_dyn(x); if (l_ < 0) return -l_; label = (uint32_t)l_; goto dispatch; }"]

    for n, (vk, k, pc24, r, bi, mi) in enumerate(labels):
        ins = nodes[vk][k]
        B = part_body[part_of_label[n]].append
        first_of_block = blocks_c[bi][0] == n
        if mi == 1 and ins.opcode == 0x00:      # the RTI member of a brk_rti round trip
            rins = Insn(IKey(pc24, k.e, k.m, k.x), 0x40, b"")
            mode = bt.mode_of(e=bool(k.e), m=bool(k.e or k.m), x=bool(k.e or k.x))
            key = bt.s65_key(0x40, mode)
            B(f"L{n}: /* {pc24:06X} RTI (the brk_rti round trip) E{k.e} M{k.m} X{k.x} */")
            B(f"  CE_EDGE(x, {_hex(pc24)}, r);")
            B(f"  ce_begin(x, {_hex(key, 8)}, 0u, {_hex(pc24)});")
            B("  {")
            for s in _Gen(rins, BEHAVIOR_TRAITS[models[0]], False).whole():
                B("    " + s)
            B("  }")
            B("  ce_end(x);")
            B("  { const int l_ = ce_dyn(x); if (l_ < 0) return -l_; label = (uint32_t)l_; goto dispatch; }")
            continue
        if ins.lle is not None or (opts.rom_ranges and r < 0) or ins.opcode in NOT_COMPILED or (ins.opcode == 0x00 and ins.brk_rti_vector is None):
            # handed back at its edge: the interpreter runs it (WAI, STP, COP, BRK outside a brk_rti round trip, interpreter reasons; with
            # tracked ROM ranges, code outside them: its bytes at run time are not the ones compiled)
            B(f"L{n}: /* {pc24:06X} {ins.opcode:02X} {ops65.OPS[ins.opcode][0]}: the interpreter's */")
            B(f"  CE_EDGE(x, {_hex(pc24)}, r);")
            B(f"  return ce_exit(x, CE_EXIT_INTERP, {_hex(pc24)});")
            continue
        mode = bt.mode_of(e=bool(k.e), m=bool(k.e or k.m), x=bool(k.e or k.x))
        key = bt.s65_key(ins.opcode, mode)       # the interpreter's key: static extras 0, every extra resolved at run time (as it publishes)
        mn, md = ops65.OPS[ins.opcode]
        B(f"L{n}: /* {pc24:06X} {ins.opcode:02X} {ins.operand.hex()} {mn} {md} E{k.e} M{k.m} X{k.x} */")
        B(f"  CE_EDGE(x, {_hex(pc24)}, r);")
        if first_of_block:
            B(f"  ce_block_try(x, {bi}u);")
        B("  {")
        if ins.opcode in BRANCH_COND:
            B(f"    const int t = {BRANCH_COND[ins.opcode]};")
        elif ins.opcode == 0x80:
            B("    const int t = 1;")
        B(f"    ce_begin(x, {_hex(key, 8)}, {extras_expr(ins)}, {_hex(pc24)});")
        groups, reps = body_groups(ins, models)
        fgroups = facts.groups(bt.s65_key(ins.opcode, mode), facts.mask.get((ins.opcode, mode), 0)) if facts.models else (0,)
        if len(reps) > 1:
            flagged += 1
            trait_only += 0 if any(fgroups) else 1
            g = f"{name}_g{n}"
            part_groups[part_of_label[n]].append(f"static const uint8_t {g}[{len(models)}] = {{ {', '.join(str(v) for v in groups)} }};")
            B(f"    switch ({g}[CE_BM]) {{")
            for gi, tr in enumerate(reps):
                B(f"    case {gi}: {{" if gi < len(reps) - 1 else "    default: {")
                for s in _Gen(ins, tr, k.pc24 in opts.live_pcs).whole():
                    B("      " + s)
                B("      break; }")
            B("    }")
        else:
            for s in _Gen(ins, reps[0], k.pc24 in opts.live_pcs).whole():
                B("    " + s)
        # the successor: PB:PC first (the member's end is an instruction edge: the state there is the next instruction's), then ce_end, then
        # where to go
        op = ins.opcode
        pc = pc24 & 0xFFFF
        bank = pc24 & 0xFF0000
        length = ops65.length(op, k.m, k.x, k.e)
        fall_pc24 = bank | ((pc + length) & 0xFFFF)
        END = "    ce_end(x);"
        if op in BRANCH_COND or op == 0x80:
            b0 = ins.operand[0]
            tgt = bank | ((pc + 2 + (b0 - 256 if b0 >= 128 else b0)) & 0xFFFF)
            B(f"    cpu->pc = t ? {_hex(tgt & 0xFFFF, 4)} : {_hex(fall_pc24 & 0xFFFF, 4)};")
            B(END)
            B("    if (t) {")
            for s in succ_static(vk, k, tgt, None):
                B("      " + s)
            B("    }")
            if op != 0x80:
                for s in succ_static(vk, k, fall_pc24, None):
                    B("    " + s)
        elif op == 0x82:
            off = ins.operand[0] | ins.operand[1] << 8
            tgt = bank | ((pc + 3 + (off - 0x10000 if off >= 0x8000 else off)) & 0xFFFF)
            B(f"    cpu->pc = {_hex(tgt & 0xFFFF, 4)};")
            B(END)
            for s in succ_static(vk, k, tgt, None):
                B("    " + s)
        elif op in (0x4C, 0x20):
            tgt = bank | (ins.operand[0] | ins.operand[1] << 8)
            B(f"    cpu->pc = {_hex(tgt & 0xFFFF, 4)};")
            B(END)
            B(_far(by_mode, tgt, k, labels, r, lambda t: jump(n, t)))
        elif op in (0x5C, 0x22):
            tgt = ins.operand[0] | ins.operand[1] << 8 | ins.operand[2] << 16
            B(f"    cpu->k = {_hex(tgt >> 16, 2)}; cpu->pc = {_hex(tgt & 0xFFFF, 4)};")
            B(END)
            B(_far(by_mode, tgt, k, labels, r, lambda t: jump(n, t)))
        elif op in DYNAMIC:
            B(END)
            B("    { const int l_ = ce_dyn(x); if (l_ < 0) return -l_; label = (uint32_t)l_; goto dispatch; }")
        elif op in (0x44, 0x54):
            B(f"    cpu->pc = cpu->a != 0xffff ? {_hex(pc, 4)} : {_hex(fall_pc24 & 0xFFFF, 4)};")
            B(END)
            B(f"    if (cpu->a != 0xffff) goto L{n};")
            for s in succ_static(vk, k, fall_pc24, None):
                B("    " + s)
        elif op == 0x00:
            nl = lab.get((vk, k, 1))
            vec = ins.brk_rti_vector
            B(END)
            B(f"    if ((((uint32_t)cpu->k << 16) | cpu->pc) != {_hex(vec)}) return ce_exit(x, CE_EXIT_NO_ENTRY, ((uint32_t)cpu->k << 16) | cpu->pc);")
            B(f"    {jump(n, nl)}")
        else:
            B(f"    cpu->pc = {_hex(fall_pc24 & 0xFFFF, 4)};")
            B(END)
            if ins.fall is None:
                B(f"    return ce_exit(x, CE_EXIT_NO_ENTRY, {_hex(fall_pc24)});")
            else:
                for s in succ_static(vk, k, fall_pc24, k if op in GUARDED else None):
                    B("    " + s)
        B("  }")

    head = list(out)                                   # the comment, include, block table, models: the main unit's start
    pre = [f"/* generated by recompiler/newcore/emit.py: the compiled module {name}. */", '#include "core_compiled_ops.h"',
           "#ifdef CE_PIN_BEHAVIOR", "#define CE_BM CE_PIN_BEHAVIOR", "#else", "#define CE_BM (x->bm)", "#endif",
           "/* a transfer to a member of another part: a tail call (guaranteed where the compiler has musttail, so loops across parts keep the C stack flat) */",
           "#if defined(__has_attribute)", "#if __has_attribute(musttail)", "#define CE_TAIL(call) __attribute__((musttail)) return call", "#endif", "#endif",
           "#ifndef CE_TAIL", "#define CE_TAIL(call) return call", "#endif"]
    protos = [f"int {name}_run(CeCtx *x, uint32_t label);"] + [f"int {name}_p{q}(CeCtx *x, uint32_t label);" for q in range(nparts)]
    part_text: List[List[str]] = []
    for q in range(nparts):
        t = list(part_groups[q])
        t.append(f"int {name}_p{q}(CeCtx *x, uint32_t label) {{")
        t.append("  Interp816 *const cpu = x->cpu;")
        t.append("  (void)cpu;")
        t.append("dispatch:")
        t.append("  switch (label) {")
        t += [f"  case {n}: goto L{n};" for n in range(len(labels)) if part_of_label[n] == q]
        t.append(f"  default: CE_TAIL({name}_run(x, label));")
        t.append("  }")
        t += part_body[q]
        t.append("}")
        part_text.append(t)
    tbl_out: List[str] = []
    w = tbl_out.append
    w(f"static const CeEntry {name}_entry[{max(1, len(entries))}] = {{")
    tbl_out += [f"  {{ 0x{ek:08X}u, {lb}u }}," for ek, lb in sorted(entries.items())] or ["  { 0, 0 },"]
    w("};")
    w(f"static const CeLabel {name}_label[{max(1, len(labels))}] = {{")
    tbl_out += [f"  {{ {_hex(pc24)}, {r}, {mi} }}," for (vk, k, pc24, r, bi, mi) in labels] or ["  { 0, -1, 0 },"]
    w("};")
    w(f"static const CeBlock {name}_block[{max(1, len(blocks_c))}] = {{")
    tbl_out += [f"  {{ {f}u, {mc}u, {r} }}," for (f, mc, r) in blocks_c] or ["  { 0, 0, -1 },"]
    w("};")
    for n, (b, d) in enumerate(ranges):
        w(f"static const uint8_t {name}_range{n}[{max(1, len(d))}] = {{ {', '.join(str(v) for v in d) or '0'} }};")
        if n in live_bytes:
            mask = [1 if (b + i) in live_bytes[n] else 0 for i in range(len(d))]
            w(f"static const uint8_t {name}_live{n}[{max(1, len(d))}] = {{ {', '.join(str(v) for v in mask)} }};")
    w(f"static const CeRange {name}_range[{max(1, len(ranges))}] = {{")
    tbl_out += [f"  {{ {_hex(b)}, {len(d)}u, {name}_range{n}, {name + '_live' + str(n) if n in live_bytes else '0'} }}," for n, (b, d) in enumerate(ranges)] or ["  { 0, 0, 0, 0 },"]
    w("};")
    w(f"static const uint32_t {name}_part_of[{max(1, len(labels))}] = {{ {', '.join(str(v) for v in part_of_label) or '0'} }};")
    w("/* the router: a label to its part */")
    w(f"int {name}_run(CeCtx *x, uint32_t label) {{")
    if labels:
        w(f"  if (label >= {len(labels)}u) return ce_exit(x, CE_EXIT_NO_ENTRY, ((uint32_t)x->cpu->k << 16) | x->cpu->pc);")
    else:                                              # no member: every label is a miss (no comparison that is always true)
        w("  (void)label; (void)" + name + "_part_of;")
        w("  return ce_exit(x, CE_EXIT_NO_ENTRY, ((uint32_t)x->cpu->k << 16) | x->cpu->pc);")
    w(f"  switch ({name}_part_of[label]) {{")
    tbl_out.extend(f"  case {q}: CE_TAIL({name}_p{q}(x, label));" for q in range(nparts))
    w("  default: return ce_exit(x, CE_EXIT_NO_ENTRY, ((uint32_t)x->cpu->k << 16) | x->cpu->pc);")
    w("  }")
    w("}")
    w("#ifdef CE_PIN_BEHAVIOR")
    w("#define CE_PIN_VALUE CE_PIN_BEHAVIOR")
    w("#else")
    w("#define CE_PIN_VALUE (-1)")
    w("#endif")
    w(f"const CeModule {name} = {{ CE_ABI, \"{name}\", {name}_run, {name}_entry, {len(entries)}u, {name}_label, {len(labels)}u, &{name}_block_table, "
      f"{name}_block, {name}_range, {len(ranges)}u, {name}_models, {name}_variants, {len(models)}u, CE_PIN_VALUE, {name}_pairs, {len(pairs)}u }};")
    single = "\n".join(pre + head[2:] + protos + [ln for t in part_text for ln in t] + tbl_out) + "\n"
    files: List[Tuple[str, str]] = []
    ns = min(max(1, opts.shards), max(1, nparts))
    if opts.shards > 1 and nparts:
        files.append((f"{name}.c", "\n".join(pre + head[2:] + protos + tbl_out) + "\n"))
        for k_ in range(ns):
            mine = [q for q in range(nparts) if q * ns // nparts == k_]
            files.append((f"{name}_part{k_}.c", "\n".join(pre + protos + [ln for q in mine for ln in part_text[q]]) + "\n"))
    else:
        files.append((f"{name}.c", single))
    return Module(single, len(labels), len(entries), len(blocks_c), flagged, trait_only, nparts, cross, tuple(files))



def _far(by_mode: Dict[Tuple[int, int, int, int], int], tgt: int, k: IKey, labels: Sequence, src_range: int, jump) -> str:
    """A static transfer outside the variant (a call, a long jump): the module's member at the target in the same E/M/X, else the lookup. A goto
    only inside the same tracked range (or between untracked code): entering another range goes through the lookup, which checks that range's
    generation (spec 8.2: a RAM image rewritten since it was compiled is interpreted)."""
    lb = by_mode.get((tgt, k.e, 1 if (k.e or k.m) else 0, 1 if (k.e or k.x) else 0))
    if lb is not None and labels[lb][3] == src_range:
        return f"    {jump(lb)}"
    return "    { const int l_ = ce_dyn(x); if (l_ < 0) return -l_; label = (uint32_t)l_; goto dispatch; }"
