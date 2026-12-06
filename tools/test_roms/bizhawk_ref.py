#!/usr/bin/env python3
"""Helper of bizhawk_ref.sh: `list` writes the Lua driver's list file and de-headered ROM copies; `config` writes a BizHawk
config with the settings the references need."""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import suite  # noqa: E402


def cmd_list(a):
    m = suite.load_manifest(a.manifest)
    os.makedirs(os.path.join(a.work, "roms"), exist_ok=True)
    n = 0
    with open(os.path.join(a.work, "list.tsv"), "w") as lst:
        for e in m["roms"]:
            if a.rom and not any(r.lower() in e["id"].lower() for r in a.rom):
                continue
            if e.get("excluded") and not a.include_excluded:
                continue
            if not a.force and os.path.exists(os.path.join(a.refs, e["id"], "wram_%06d.bin" % e["frames"][-1])):
                continue
            rom, err = suite.rom_file(e, a.cache)
            if err:
                print("%s: %s" % (e["id"], err), file=sys.stderr)
                continue
            data = open(rom, "rb").read()
            if len(data) % 1024 == 512:
                data = data[512:]
            path = os.path.join(a.work, "roms", e["id"] + ".sfc")
            open(path, "wb").write(data)
            script = "-"
            if e.get("input"):
                script = os.path.join(a.work, "roms", e["id"] + ".input.txt")
                open(script, "w").write("\n".join(e["input"]) + "\n")
            lst.write("%s\t%s\t%s\t%s\n" % (e["id"], path, ",".join(str(f) for f in e["frames"]), script))
            n += 1
    print(n)


def cmd_config(a):
    c = json.load(open(a.src))
    c["SoundEnabled"] = False
    c["SoundEnabledNormal"] = False
    c["SoundEnabledRWFF"] = False
    c.setdefault("PreferredCores", {})["SNES"] = "BSNESv115+"
    sync = c.setdefault("CoreSyncSettings", {}).setdefault("BizHawk.Emulation.Cores.Nintendo.BSNES.BsnesCore", {})
    sync.setdefault("Entropy", 0)
    for k in ("FastPPU", "FastDSP", "FastCoprocessors"):
        sync[k] = False
    sync["Entropy"] = 0
    json.dump(c, open(a.dst, "w"), indent=1)


ap = argparse.ArgumentParser()
sub = ap.add_subparsers(dest="cmd", required=True)
p = sub.add_parser("list")
p.add_argument("--manifest", default=os.path.join(HERE, "manifest.json"))
p.add_argument("--cache", required=True)
p.add_argument("--refs", required=True)
p.add_argument("--work", required=True)
p.add_argument("--rom", action="append")
p.add_argument("--include-excluded", action="store_true")
p.add_argument("--force", action="store_true")
p.set_defaults(fn=cmd_list)
p = sub.add_parser("config")
p.add_argument("src")
p.add_argument("dst")
p.set_defaults(fn=cmd_config)
a = ap.parse_args()
a.fn(a)
