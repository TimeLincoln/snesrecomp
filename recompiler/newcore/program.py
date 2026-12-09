"""The program pass of the new front end (designs/frontend.md §1-2): the analyzer's manifest (format 3) and its decode graph
(--decode-graph, the one decoder) -> compiled variants keyed (pc24, M, X, E) -> per-instruction facts -> blocks.

What this pass adds to the analyzer's decode, and nothing else:
- E (the analyzer decodes in native mode): per variant copy, a forward pass over the decode graph tracks E and the carry from the entry
  E: XCE swaps them, CLC/SEC/REP/SEP set the carry, every other carry writer makes it unknown. Entry E: 1 at the RESET and emulation
  vector roots, 0 at every other root; a call passes the caller's E at the site; a node no compiled site reaches gets an E=0 copy (the
  compiled entry checks E as it checks M/X). After a call, E is the site's when the callee (transitively) has no XCE, else unknown.
- the data bank where it is statically known (PHK; PLB, LDA #imm; PHA; PLB, MVN/MVP), for the static event-register stores;
- static TAKEN of a constant-Z folded branch; the RAM image of RAM-resident code; brk_rti sites (the BRK the analyzer falls through);
- the interpreter reasons, counted (main, Q4): lle_only (the manifest's disposition), hle_no_time_model (cfg hle_* functions, main Q3),
  e_unknown, e_mode_width (E=1 code the analyzer decoded with M or X = 0), brk_cop.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, NamedTuple, Optional, Set, Tuple

from newcore import block_table as bt
from newcore import blocks as fb
from newcore import ops65
from newcore import wait_loops as wl
from newcore.ram_images import Selection
from newcore.shape_facts import Facts

UNK = None   # an unknown E, carry or data bank


class VKey(NamedTuple):
    pc24: int
    m: int
    x: int
    e: int


@dataclass(frozen=True)
class Vectors:
    """Bank-$00 vector targets read from the ROM header by the caller (0: none)."""
    reset: int = 0
    nmi: int = 0
    irq: int = 0
    emu_nmi: int = 0
    emu_irq: int = 0
    brk: int = 0            # native BRK: the RTI a brk_rti round trip runs


@dataclass
class Variant:
    key: VKey
    insns: List[fb.Insn]
    reason: Optional[str] = None        # the whole variant is interpreted, and why


@dataclass
class Program:
    variants: Dict[VKey, Variant] = field(default_factory=dict)
    blocks: Dict[VKey, List[fb.BlockInfo]] = field(default_factory=dict)
    reasons: Dict[str, int] = field(default_factory=dict)            # interpreted instructions per reason
    variant_reasons: Dict[str, int] = field(default_factory=dict)    # wholly interpreted variants per reason
    wait_loops: Dict[VKey, List[wl.WaitLoop]] = field(default_factory=dict)   # spec 7.4 rows per variant (frontend.md §5)
    ram: Optional[Selection] = None

    def blocks_of(self, vk: VKey) -> List[fb.BlockInfo]:
        return self.blocks[vk]

    def table(self) -> bt.BlockTable:
        images = [(i.space, i.addr, i.data) for i in self.ram.images] if self.ram else []
        return fb.to_block_table([b for vk in sorted(self.blocks) for b in self.blocks[vk]], images)


def _node_name(pc24: int, m: int, x: int) -> str:
    return f"{pc24:06X}:M{m}X{x}"


def _dkey(d: dict) -> Tuple[int, int, int, Tuple[Tuple[int, int], ...]]:
    return (d["pc24"], d["m"], d["x"], tuple(tuple(p) for p in d["p_stack"]))


def _call_targets(node: dict) -> Dict[int, List[Tuple[int, int, int]]]:
    """Per call site: the manifest's demanded callee keys (direct calls and static dispatch)."""
    out: Dict[int, List[Tuple[int, int, int]]] = {}
    for d in node.get("demands", ()):
        t = d.get("target")
        if t and d["kind"] in ("direct_call", "static_dispatch"):
            out.setdefault(d["site_pc24"], []).append((t["pc24"], t["m"], t["x"]))
    return out


def _changes_e(manifest: dict, graph: dict) -> Set[str]:
    """Nodes that may return with another E: an XCE inside, or a call to such a node (fixed point)."""
    out = {k for k, n in graph["nodes"].items() if any(i["opcode"] == ops65.XCE for i in n["insns"])}
    calls = {k: {_node_name(*t) for ts in _call_targets(n).values() for t in ts} for k, n in manifest["nodes"].items()}
    changed = True
    while changed:
        changed = False
        for k, cs in calls.items():
            if k not in out and cs & out:
                out.add(k)
                changed = True
    return out


def _join(a, b):
    return a if a == b else UNK


def build_program(manifest: dict, graph: dict, facts: Facts, *, vectors: Vectors, ram: Optional[Selection] = None,
                  hle_pcs: Iterable[int] = (), hook_pcs: Iterable[int] = (), root_e: Optional[Dict[int, Iterable[int]]] = None,
                  root_e_extra: Optional[Dict[int, Iterable[int]]] = None) -> Program:
    """root_e: the E values a root (by pc24) is entered with, when declared (a root outside bank 0 is otherwise native only).
    root_e_extra: E values added to a root's own (the capture's roots, which were entered with them at run time)."""
    if manifest.get("format_version") != 3 or graph.get("format_version") != 1:
        raise ValueError("needs a format-3 manifest and a format-1 decode graph")
    if set(graph["nodes"]) != set(manifest["nodes"]):
        raise ValueError("the decode graph and the manifest list different nodes")
    hle = {p & 0xFFFFFF for p in hle_pcs}
    hooks = {p & 0xFFFFFF for p in hook_pcs}
    e_changers = _changes_e(manifest, graph)
    emu_roots = {v for v in (vectors.reset, vectors.emu_nmi, vectors.emu_irq) if v}
    nat_roots = {v for v in (vectors.nmi, vectors.irq) if v}

    pending: List[Tuple[str, int]] = []
    for r in manifest["roots"]:
        name = _node_name(r["pc24"], r["m"], r["x"])
        bank0 = r["pc24"] >> 16 == 0
        es = set()
        if bank0 and (r["pc24"] & 0xFFFF) in emu_roots:
            es.add(1)
        if not es or (bank0 and (r["pc24"] & 0xFFFF) in nat_roots):
            es.add(0)
        if root_e and r["pc24"] in root_e:
            es = set(root_e[r["pc24"]])
        if root_e_extra and r["pc24"] in root_e_extra:
            es |= set(root_e_extra[r["pc24"]])
        pending += [(name, e) for e in sorted(es)]

    prog = Program(ram=ram)
    done: Set[Tuple[str, int]] = set()
    calls_out: Dict[Tuple[str, int], List[Tuple[str, int]]] = {}

    def process(name: str, entry_e: int) -> None:
        node, gnode = manifest["nodes"][name], graph["nodes"][name]
        ins = {_dkey(i): i for i in gnode["insns"]}
        succ = {k: [_dkey(s) for s in i["successors"] if _dkey(s) in ins] for k, i in ins.items()}
        preds: Dict[tuple, List[tuple]] = {k: [] for k in ins}
        for k, ss in succ.items():
            for s in ss:
                preds[s].append(k)
        calls = _call_targets(node)
        ent = (node["key"]["pc24"], node["key"]["m"], node["key"]["x"], ())
        state: Dict[tuple, Tuple] = {}            # decode key -> (E, carry, DB) on entry
        work = []
        if ent in ins:
            state[ent] = (entry_e, UNK, UNK)
            work.append(ent)
        while work:
            k = work.pop()
            e, c, db = state[k]
            i = ins[k]
            op, raw = i["opcode"], bytes.fromhex(i["bytes"])
            after_db = db
            if op == ops65.XCE:
                e, c = (c if c is not None else UNK), e
            elif op == ops65.CLC:
                c = 0
            elif op == ops65.SEC:
                c = 1
            elif op in (0xC2, 0xE2) and raw[1] & 1:
                c = 0 if op == 0xC2 else 1
            elif ops65.writes_carry(op):
                c = UNK
            if op == 0xAB:                        # PLB
                after_db = _plb_value(k, ins, preds)
            elif op in ops65.MOVES:
                after_db = raw[1]
            call = op in ops65.CALLS or i.get("dispatch_call")
            for s in succ[k]:
                if call and s[0] == _fall_pc(i):
                    callee_names = [_node_name(*t) for t in calls.get(i["pc24"], [])]
                    se = e if not any(n in e_changers for n in callee_names) else UNK
                    new = (se, UNK, UNK)
                else:
                    new = (e, c, after_db)
                old = state.get(s)
                merged = new if old is None else tuple(_join(a, b) for a, b in zip(old, new))
                if merged != old:
                    state[s] = merged
                    work.append(s)
        # instructions
        vk = VKey(node["key"]["pc24"], node["key"]["m"], node["key"]["x"], entry_e)
        whole = "lle_only" if node["disposition"] == "lle_only" else ("hle_no_time_model" if vk.pc24 in hle else None)
        out: List[fb.Insn] = []
        keymap = {}
        for k, i in ins.items():
            e = state.get(k, (UNK,))[0]
            keymap[k] = fb.IKey(k[0], 1 if e == 1 else 0, k[1], k[2], k[3])
        for k, i in ins.items():
            e, _, db = state.get(k, (UNK, UNK, UNK))
            raw = bytes.fromhex(i["bytes"])
            op = i["opcode"]
            lle = whole
            if lle is None:
                if e is UNK:
                    lle = "e_unknown"
                elif e == 1 and not (k[1] and k[2]):
                    lle = "e_mode_width"
                elif op in ops65.INTERRUPTS:
                    falls = any(s[0] == _fall_pc(i) for s in succ[k])
                    if not (op == ops65.BRK and falls and vectors.brk):
                        lle = "brk_cop"
            fall = next((keymap[s] for s in succ[k] if s[0] == _fall_pc(i)), None)
            targets = tuple(sorted(keymap[s] for s in succ[k] if s[0] != _fall_pc(i)))
            fold = i.get("const_z_fold")
            image = ram.image_at(k[0]) if ram is not None else None
            if image is not None and not ram.images[image].compiled:
                image = None
            out.append(fb.Insn(keymap[k], op, raw[1:], fall=fall, targets=targets, db=db,
                               static_taken=(None if fold is None or op not in ops65.BRANCHES else fold == "jump"),
                               lle=lle, image=image,
                               brk_rti_vector=(vectors.brk if op == ops65.BRK and lle is None else None),
                               block_start=k[0] in hooks))
            # callees get this site's E
            if lle is None and e is not UNK and (op in ops65.CALLS or i.get("dispatch_call") or i.get("dispatch_entries")):
                for t in calls.get(i["pc24"], []):
                    n = _node_name(*t)
                    if n in manifest["nodes"]:
                        calls_out.setdefault((name, entry_e), []).append((n, e))
        prog.variants[vk] = Variant(vk, sorted(out), whole)

    while True:
        while pending:
            item = pending.pop(0)
            if item in done:
                continue
            done.add(item)
            process(*item)
            pending += calls_out.get(item, [])
        unreached = sorted(n for n in manifest["nodes"] if not any((n, e) in done for e in (0, 1)))
        if not unreached:
            break
        pending = [(unreached[0], 0)]        # reached only from interpreted code: an E=0 copy (entry checks E)

    for vk, v in sorted(prog.variants.items()):
        prog.blocks[vk] = fb.form_blocks(v.insns, facts)
        prog.wait_loops[vk] = wl.find_wait_loops(v.insns, facts)
    allins = [i for v in prog.variants.values() for i in v.insns]
    prog.reasons = fb.reason_counts(allins)
    prog.variant_reasons = dict(sorted(Counter(v.reason for v in prog.variants.values() if v.reason).items()))
    return prog


def _fall_pc(i: dict) -> int:
    pc = i["pc24"]
    return (pc & 0xFF0000) | ((pc + i["length"]) & 0xFFFF)


def _plb_value(k, ins, preds) -> Optional[int]:
    """PLB's pulled byte when its one predecessor pushes a known byte: PHK (the bank), or PHA after LDA #imm with an 8-bit A."""
    p = preds.get(k, [])
    if len(p) != 1:
        return UNK
    pi = ins[p[0]]
    if pi["opcode"] == 0x4B:                      # PHK
        return pi["pc24"] >> 16
    if pi["opcode"] == 0x48 and pi["m"] == 1:     # PHA, 8-bit A
        pp = preds.get(p[0], [])
        if len(pp) == 1 and ins[pp[0]]["opcode"] == 0xA9:
            return bytes.fromhex(ins[pp[0]]["bytes"])[1]
    return UNK
