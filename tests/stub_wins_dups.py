"""The global symbols a STUB_WINS link would silently let the harness's own objects win over a library member.

usage: python3 -I stub_wins_dups.py LIBRARY.a OBJECT.o...

Reads nm only. The harness's objects come first on the link line, then the archive: the linker takes a member only for a symbol still undefined, again and
again until nothing new is wanted (before --gc-sections drops anything). A member taken that also defines a strong global symbol an object of the harness defines
is a duplicate the --allow-multiple-definition flag resolves for the harness. Prints those symbols, one per line, sorted."""
import subprocess, sys

def nm(args):
    out = subprocess.run(["nm", "-g", "-A", "--"] + args, check=True, capture_output=True, text=True).stdout
    return out.splitlines()

def parse(lines, member_of):
    """member_of(prefix) -> member key; returns {member: (defs_all, defs_strong, undefs)}"""
    res = {}
    for ln in lines:
        head, _, rest = ln.rpartition(":")      # "file:member:addr T sym" (addr may be blank)
        parts = rest.split()
        if len(parts) < 2: continue
        typ, sym = parts[-2], parts[-1]
        key = member_of(head)
        d = res.setdefault(key, (set(), set(), set()))
        if typ == "U": d[2].add(sym)
        elif typ in ("w", "v"): pass
        elif typ in ("W", "V"): d[0].add(sym)
        elif typ.isupper() and typ != "N": d[0].add(sym); d[1].add(sym)
    return res

def main():
    lib, objs = sys.argv[1], sys.argv[2:]
    own = parse(nm(objs), lambda h: h)
    own_all = set().union(*(v[0] for v in own.values())) if own else set()
    own_strong = set().union(*(v[1] for v in own.values())) if own else set()
    undef = set().union(*(v[2] for v in own.values())) if own else set()
    members = parse(nm([lib]), lambda h: h)
    defined = set(own_all)
    want = {s for s in undef if s not in defined}
    taken, dups = set(), set()
    changed = True
    while changed:
        changed = False
        for key, (da, ds, us) in sorted(members.items()):
            if key in taken or not (da & want): continue
            taken.add(key); changed = True
            dups |= ds & own_strong
            defined |= da
            want = {s for s in (want | us) if s not in defined}
    for s in sorted(dups): print(s)

main()
