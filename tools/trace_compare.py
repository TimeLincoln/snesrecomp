#!/usr/bin/env python3
"""Lockstep compare of two SNESRECOMP_BEAM_TRACE logs.

Usage: python3 -I tools/trace_compare.py [--context N] REF TRACE

Each line is `BB/XXXX A:.. X:.. Y:.. S:.. D:.. B:.. P:.. M:<master> V:.. H:..` (or a `frame H G` marker).
Interpreted instructions carry a trailing ` I` in a trace; it is not part of the state, so it is stripped
before comparing. Lines are otherwise compared byte for byte.

Prints `identical: N lines` (exit 0) or the first differing line of each file with N lines of context before
it (exit 1). A file that is a strict prefix of the other reports where it ends. Exit 2 on usage errors.
"""
import argparse
import sys

INTERP_SUFFIX = " I"


def load(path):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        raw = [line.rstrip("\r\n") for line in f]
    return raw


def canon(line):
    return line[: -len(INTERP_SUFFIX)] if line.endswith(INTERP_SUFFIX) else line


def first_divergence(ref, got):
    """Index of the first line where the canonical lists differ, or None when they are equal."""
    n = min(len(ref), len(got))
    for i in range(n):
        if canon(ref[i]) != canon(got[i]):
            return i
    if len(ref) != len(got):
        return n
    return None


def main(argv):
    ap = argparse.ArgumentParser(description="first divergence between two beam traces")
    ap.add_argument("--context", type=int, default=3, help="lines of context before the divergence (default 3)")
    ap.add_argument("ref", help="reference trace (e.g. the interpreter-only build)")
    ap.add_argument("trace", help="trace to check against the reference")
    args = ap.parse_args(argv)
    if args.context < 0:
        ap.error("--context must be >= 0")
    try:
        ref = load(args.ref)
        got = load(args.trace)
    except OSError as e:
        print(f"trace_compare: {e}", file=sys.stderr)
        return 2

    idx = first_divergence(ref, got)
    if idx is None:
        print(f"identical: {len(ref)} lines ({args.ref} == {args.trace})")
        return 0

    print(f"first divergence at line {idx + 1}: ref {len(ref)} lines, trace {len(got)} lines")
    for name, lines in (("ref  ", ref), ("trace", got)):
        for i in range(max(0, idx - args.context), idx):
            print(f"  {name} {i + 1:>9} | {lines[i]}")
        if idx < len(lines):
            print(f"  {name} {idx + 1:>9} > {lines[idx]}")
        else:
            print(f"  {name} {idx + 1:>9} > <end of file after {len(lines)} lines>")
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
