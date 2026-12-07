#!/usr/bin/env python3
"""Compare two SA-1 instruction-edge traces (SNESRECOMP_SA1_EDGE_TRACE, designs/sa1-compile.md "Verification").

    python3 tools/sa1_edge_diff.py compiled.trace interpreted.trace [--context N]

The traces are written by sa1_step_end, which both tiers end every instruction with, one line per instruction:
    instr pc24 clock A X Y S D DB P e pending iram_hash bw_hash
Exit status 0: identical. 1: first differing line printed with the lines before it and the names of the fields that differ.
2: one trace is a prefix of the other (a run that stopped earlier), reported with the length of each.
"""
import argparse
import itertools
import sys

FIELDS = ("instr", "pc24", "clock", "A", "X", "Y", "S", "D", "DB", "P", "e", "pending", "iram_hash", "bw_hash")


def diff_fields(a: str, b: str):
    fa, fb = a.split(), b.split()
    return [FIELDS[i] if i < len(FIELDS) else f"f{i}" for i in range(max(len(fa), len(fb)))
            if i >= len(fa) or i >= len(fb) or fa[i] != fb[i]]


def compare(path_a, path_b, context=5):
    """Returns (status, report text)."""
    before = []
    with open(path_a) as fa, open(path_b) as fb:
        for n, (la, lb) in enumerate(itertools.zip_longest(fa, fb), 1):
            if la is None or lb is None:
                longer = path_b if la is None else path_a
                return 2, f"{path_a if la is None else path_b} ends after {n - 1} lines; {longer} goes on"
            la, lb = la.rstrip("\n"), lb.rstrip("\n")
            if la != lb:
                out = [f"first difference at line {n} (fields: {', '.join(diff_fields(la, lb))})"]
                out += [f"  common  {ln}" for ln in before]
                out += [f"  A       {la}", f"  B       {lb}"]
                return 1, "\n".join(out)
            before.append(la)
            if len(before) > context:
                before.pop(0)
    return 0, "identical"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("a")
    ap.add_argument("b")
    ap.add_argument("--context", type=int, default=5)
    args = ap.parse_args(argv)
    status, text = compare(args.a, args.b, args.context)
    print(text)
    return status


if __name__ == "__main__":
    sys.exit(main())
