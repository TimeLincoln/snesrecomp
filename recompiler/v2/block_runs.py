"""snesrecomp.recompiler.v2.block_runs

Runs of no-access instructions merged into one block (designs/central-queue.md, C; architecture.md Rule 7). Used only when the one
publish switch says "block" (v2/bus_pattern.PUBLISH_GRANULARITY): the region-paced emitter then puts a fast block head in front of
each run, which publishes the run's bus cycles as one block (runtime cpu_aot_blk_enter) and charges it once; every instruction keeps its
own per-instruction block behind it, which is the "insn" path and the fallback whenever anything is due inside the run.

A member is an instruction with no data, stack or pointer access (implied, accumulator, immediate: its cycles are the shape table's from
the fetch addresses alone), no flow change, no flag that the IRQ poll sees late, no hook, and a body that is straight-line code ending in
the fall-through goto. Runs partition the members: a run starts at a member that no member falls into, or that something jumps to, and
continues through fall-through members up to the next start.
"""
import re

import snes65816 as d

MAX_RUN = 24                 # instructions per block (runtime kBlkMaxInsns)
MIN_RUN = 2                  # a lone instruction gains nothing
_MODES = None
_EXCLUDE = {"RTS", "RTL", "RTI", "BRK", "COP", "WAI", "STP", "XCE", "WDM", "PLP", "CLI", "SEI"}
_GOTO = re.compile(r"goto (L_\w+);")
_FORBID = re.compile(r"\b(goto|return)\b|cpu_clock_charge|cpu_add_aot_master_cycles|cpu->cycles|cpu_trace|cpu_aot_")


def _modes():
    global _MODES
    if _MODES is None:
        _MODES = {d.IMP, d.ACC, d.IMM}
    return _MODES


def member_lines(insn, lines):
    """The body lines of a member without its fall-through goto, and that goto's label; None when it is not a member shape."""
    if insn is None or insn.mnem in _EXCLUDE or insn.mode not in _modes():
        return None
    body = [l for l in lines if l.strip()]
    if not body:
        return None
    m = re.fullmatch(r"\s*goto (L_\w+);.*", body[-1])
    if not m:
        return None
    rest = body[:-1]
    if any(_FORBID.search(l) for l in rest):
        return None
    return rest, m.group(1)


def build_runs(block_order, member, label_for, length, preds, entry=None):
    """Runs (lists of keys) over `block_order`. member(key) -> (rest_lines, goto_label) or None; length(key) -> the instruction's bytes; preds(key) -> the keys that can reach it. A run starts at a member that is not the sole fall-through successor of
    another member (something else enters it) and continues through fall-through members; a capped run is continued by a new one."""
    ok = {k: member(k) for k in block_order}
    by_label = {label_for(k): k for k in block_order}
    nxt = {}
    for k, m in ok.items():
        n = by_label.get(m[1]) if m is not None else None
        if n is not None and n.pc > k.pc and (n.pc & 0xFFFF) == ((k.pc + length(k)) & 0xFFFF) and (n.pc & 0xFFFF) > (k.pc & 0xFFFF) and ok.get(n) is not None:
            nxt[k] = n
    def entered_alone(k):   # reached only by the member before it, falling through
        ps = preds(k)
        return k != entry and len(ps) == 1 and nxt.get(ps[0]) == k
    runs, seen = [], set()
    for k in block_order:
        if k in seen or ok[k] is None or entered_alone(k):
            continue
        cur = k
        while cur is not None and cur not in seen:
            run = [cur]
            seen.add(cur)
            while len(run) < MAX_RUN and run[-1] in nxt and not (nxt[run[-1]] in seen):
                n = nxt[run[-1]]
                if not entered_alone(n):
                    break
                run.append(n)
                seen.add(n)
            if len(run) >= MIN_RUN:
                runs.append(run)
            n = nxt.get(run[-1])
            cur = n if n is not None and entered_alone(n) and n not in seen else None
    return runs
