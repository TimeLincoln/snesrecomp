#!/usr/bin/env python3
"""The capture-to-compile loop of the new core (designs/core-capture.md §2).

    newcore_capture.py --rom ROM --work DIR [--cfg-dir CFG] [--frames N] [--model M] [--max-iter K] [--analyzer-arg=OPT ...]
                       [--final-models bsnes,fpga,mesence] [--build-prefix CMD] [--run-prefix CMD]

Each round: build (tools/newcore_build.py: the cfg dir, the cfg dir's ram_images.cfg plus the images captured so far, the roots captured so far),
run the module compiled with the capture on (the core's --capture), compare the run with the interpreted run of the same model (per-field log
and WRAM hashes, the frame, clock and step counts, the log head), and merge what the capture found into DIR/capture/:
  roots.txt        PC24:M:X:E per line: interpreted ROM entries the module has no entry for (newcore_build --roots)
  ram_images.cfg   ram_routine v2 lines (and exec=<bank> for code run at a bank-$00 mirror): WRAM code ranges that ran interpreted, were not
                   changed while they ran, and were entered (native mode; an E=1 entry is reported, not imaged)
  report.txt       per round: compiled share, interpreted steps per class, what was added, what was left out and why
  rounds.json      the same, as data; each row records its capture's (behavior, timing) pair and table hashes, and a round whose pair (or
                   tables) differs from the rows' is refused: rounds of different pairs are never mixed (spec 6.14)
The loop stops when a round adds nothing (or after --max-iter rounds). With --final-models the final module is compared with the interpreter
under each model (the core's --model is a (behavior, timing) pair: the run's interpreter behavior is the model's). Everything is written under DIR: the files hold addresses, RAM bytes and counts from the ROM, so DIR is the caller's
(never a repo path). Exit 0: converged and every comparison equal; 1: a comparison differed or the build or a run failed; 3: not converged.
"""
import argparse
import json
import os
import re
import shlex
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "tools", "newcore_build.py")
CLASSES = ("interrupt", "wait", "ram", "no_entry", "entry_miss", "interp_reason", "other")
COMPARED = ("field ", "frames ", "frame ", "head ", "failed:")
MIN_IMAGE = 2


def fnv64(b: bytes) -> int:
    h = 0xCBF29CE484222325
    for x in b:
        h = ((h ^ x) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def wram_base(woff: int) -> int:
    return (0x7E0000 | woff) if woff < 0x10000 else (0x7F0000 | (woff & 0xFFFF))


def pair_text(p) -> str:
    return f"({p['behavior']}, {p['timing']})" if p else "no pair"


def pair_conflict(rounds, pair):
    """Why a capture of `pair` cannot join `rounds` (None: it can). Rounds of different (behavior, timing) pairs, or of the same pair under other
    tables, are never mixed (spec 6.14): what a capture finds depends on the pair (reached code, RAM contents)."""
    if not pair:
        return "the capture records no pair (a core from before format 2): its rounds cannot be checked"
    for r in rounds:
        q = r.get("pair")
        if q is None:
            return f"round {r.get('round')} has no pair (an older capture): rounds of different pairs are not mixed; use a new work dir"
        if (q["behavior"], q["timing"]) != (pair["behavior"], pair["timing"]):
            return (f"this round's capture is {pair_text(pair)}, round {r.get('round')} was {pair_text(q)}: rounds of different pairs are not mixed; "
                    f"use a work dir per pair")
        if (q["insn_hash"], q["tables_hash"]) != (pair["insn_hash"], pair["tables_hash"]):
            return (f"this round's capture is {pair_text(pair)} with tables {pair['insn_hash']}/{pair['tables_hash']}, round {r.get('round')} had tables "
                    f"{q['insn_hash']}/{q['tables_hash']}: rounds of other tables are not mixed")
    return None


# ---- the merged inputs ----

class Inputs:
    def __init__(self):
        self.roots = set()            # (pc24, m, x, e)
        self.images = {}              # (woff, exec_bank or None) -> {"bytes": bytes, "entries": {(pc24, m, x)}, "src": str}

    def load(self, d: str):
        p = os.path.join(d, "roots.txt")
        if os.path.isfile(p):
            for ln in open(p):
                t = ln.split("#", 1)[0].strip()
                if t:
                    pc, m, x, e = t.split(":")
                    self.roots.add((int(pc, 16), int(m), int(x), int(e)))
        p = os.path.join(d, "images.json")
        if os.path.isfile(p):
            for im in json.load(open(p)):
                self.images[(im["woff"], im["exec_bank"])] = {"bytes": bytes.fromhex(im["bytes"]), "entries": {tuple(e) for e in im["entries"]},
                                                             "src": im["src"]}

    def image_lines(self):
        out = []
        for (woff, xb), im in sorted(self.images.items(), key=lambda kv: (kv[0][0], -1 if kv[0][1] is None else kv[0][1])):
            b = im["bytes"]
            ents = sorted(im["entries"])
            mx = lambda m, x: f"M{m}X{x}"
            ent = ",".join(f"{pc:06X}:{mx(m, x)}" for pc, m, x in ents)
            line = f"ram_routine wram:{wram_base(woff):06X} {mx(ents[0][1], ents[0][2])} {fnv64(b):016x} {b.hex()} entries={ent}"
            if xb is not None:
                line += f" exec={xb:02X}"
            out.append(line)
        return out

    def save(self, d: str):
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "roots.txt"), "w") as fh:
            fh.write("".join(f"{pc:06X}:{m}:{x}:{e}\n" for pc, m, x, e in sorted(self.roots)))
        with open(os.path.join(d, "ram_images.cfg"), "w") as fh:
            fh.write("# newcore_capture: captured RAM code (game-derived: keep out of repositories)\n")
            fh.write("".join(ln + "\n" for ln in self.image_lines()))
        with open(os.path.join(d, "images.json"), "w") as fh:
            json.dump([{"woff": w, "exec_bank": xb, "bytes": im["bytes"].hex(), "entries": sorted(im["entries"]), "src": im["src"]}
                       for (w, xb), im in sorted(self.images.items(), key=lambda kv: (kv[0][0], -1 if kv[0][1] is None else kv[0][1]))], fh, indent=1)
            fh.write("\n")


def base_images(cfg_dir):
    """the cfg dir's own ram_images.cfg lines and their WRAM spans (woff, len, exec bank)"""
    lines, spans = [], []
    p = os.path.join(cfg_dir, "ram_images.cfg") if cfg_dir else None
    if p and os.path.isfile(p):
        for ln in open(p):
            t = ln.split("#", 1)[0].split()
            if len(t) >= 5 and t[0] == "ram_routine":
                lines.append(ln.rstrip("\n"))
                a = t[1].split(":", 1)[-1]
                base = int(a, 16)
                xb = next((int(z[5:], 16) for z in t[5:] if z.startswith("exec=")), None)
                spans.append((((base >> 16) & 1) << 16 | (base & 0xFFFF), len(t[4]) // 2, xb))
    return lines, spans


def merge(inp: Inputs, cap: dict, rom: bytes, spans, exclude=frozenset()) -> dict:
    """the capture's roots and RAM code into inp; what was added and left out"""
    new_roots, new_images, grown, left = [], [], [], []
    for r in cap["roots"]:
        k = (r["pc24"], r["m"], r["x"], r["e"])
        if k in exclude:
            left.append((r["pc24"], f"root ${r['pc24']:06X} M{r['m']}X{r['x']}E{r['e']}: excluded (--exclude-root)"))
        elif k not in inp.roots:
            inp.roots.add(k)
            new_roots.append(k)
    for rg in cap["ram_code"]:
        woff, b = rg["woff"], bytes.fromhex(rg["bytes"])
        bank = rg["exec_pc24"] >> 16
        xb = None if bank in (0x7E, 0x7F) else bank
        if xb is not None and woff >= 0x2000:
            left.append((rg["exec_pc24"], "not WRAM"))
            continue
        ents = {(e["pc24"], e["m"], e["x"]) for e in rg["entries"] if not e["e"]}
        where = f"${rg['exec_pc24']:06X}+{len(b)}"
        if rg["modified"]:
            left.append((rg["exec_pc24"], f"{where}: changed while it ran (the interpreter keeps it)"))
            continue
        if any(e["e"] for e in rg["entries"]):
            left.append((rg["exec_pc24"], f"{where}: entered in emulation mode"))
        covered = any(k[1] == xb and k[0] < woff + len(b) and woff < k[0] + len(inp.images[k]["bytes"]) for k in inp.images)   # an image of this bank already holds the range
        if not ents or (len(b) < MIN_IMAGE and not covered):   # a short range (a lone WAI) joins the image that covers it: its entry is the image's
            left.append((rg["exec_pc24"], f"{where}: no native-mode entry" if not ents else f"{where}: shorter than {MIN_IMAGE} bytes"))
            continue
        if any(w < woff + len(b) and woff < w + n and (x == xb or x is None or xb is None) for w, n, x in spans):
            left.append((rg["exec_pc24"], f"{where}: overlaps an image of the cfg dir"))
            continue
        at = rom.find(b) if len(b) >= 8 else -1
        src = f"{rg['writer']['kind']} from ${rg['writer']['pc24']:06X}" + (f", a copy of ROM offset {at:#x}" if at >= 0 else ", generated")
        key = (woff, xb)
        old = [k for k in inp.images if k[1] == xb and k[0] < woff + len(b) and woff < k[0] + len(inp.images[k]["bytes"])]
        if not old:
            inp.images[key] = {"bytes": b, "entries": ents, "src": src}
            new_images.append(key)
            continue
        # one image already overlaps: grow it when the bytes agree; otherwise the first one stays (the other version runs interpreted)
        lo = min([woff] + [k[0] for k in old])
        hi = max([woff + len(b)] + [k[0] + len(inp.images[k]["bytes"]) for k in old])
        merged = bytearray(hi - lo)
        have = bytearray(hi - lo)
        agree = True
        allent = set(ents)
        for k in old + [None]:
            o, bb = (k[0], inp.images[k]["bytes"]) if k else (woff, b)
            for i, v in enumerate(bb):
                j = o - lo + i
                if have[j] and merged[j] != v:
                    agree = False
                merged[j], have[j] = v, 1
            if k:
                allent |= inp.images[k]["entries"]
        if not agree or not all(have):
            left.append((rg["exec_pc24"], f"{where}: other bytes than the image already taken"))
            continue
        if len(merged) == sum(len(inp.images[k]["bytes"]) for k in old) and len(old) == 1 and allent == inp.images[old[0]]["entries"]:
            continue
        for k in old:
            del inp.images[k]
        inp.images[(lo, xb)] = {"bytes": bytes(merged), "entries": allent, "src": src}
        grown.append((lo, xb))
    return {"roots": new_roots, "images": new_images, "grown": grown, "left": left}


# ---- runs ----

def run_cmd(cmd, log, prefix=(), env=None):
    with open(log, "w") as fh:
        return subprocess.run(list(prefix) + cmd, stdout=fh, stderr=subprocess.STDOUT, env=env).returncode


def compared(path):
    return [ln.rstrip("\n") for ln in open(path, errors="replace") if ln.startswith(COMPARED)]


def stat(path):
    s = {}
    for ln in open(path, errors="replace"):
        t = ln.split()
        if ln.startswith("compiled steps "):
            s["compiled"], s["interpreted"] = int(t[2]), int(t[4])
        elif ln.startswith("exits "):
            s["exits"] = {k.strip(): int(v) for k, v in re.findall(r"([^=]+?)=(\d+)", ln[6:])}
    return s


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="the capture-to-compile loop of the new core")
    ap.add_argument("--rom", required=True)
    ap.add_argument("--work", required=True, help="the work dir (everything is written under it)")
    ap.add_argument("--cfg-dir", default=None)
    ap.add_argument("--frames", type=int, default=2000)
    ap.add_argument("--model", default="bsnes")
    ap.add_argument("--max-iter", type=int, default=6)
    ap.add_argument("--analyzer-arg", action="append", default=[])
    ap.add_argument("--final-models", default="", help="comma-separated models the final module is compared under (and the loop's model)")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--build-prefix", default="", help="a command line the builds run under (a lock, a memory scope)")
    ap.add_argument("--run-prefix", default="", help="a command line the runs run under")
    ap.add_argument("--exclude-root", action="append", default=[], help="a root (PC24:M:X:E) never added: it stays interpreted (repeatable)")
    ap.add_argument("--runner-lib", default=None, help="dir of the runner lib for the CLI (default WORK/runner-lib; built when missing)")
    a = ap.parse_args(argv)
    rom_path, work = os.path.abspath(a.rom), os.path.abspath(a.work)
    capd = os.path.join(work, "capture")
    os.makedirs(capd, exist_ok=True)
    rom = open(rom_path, "rb").read()
    base_lines, spans = base_images(a.cfg_dir)
    inp = Inputs()
    inp.load(capd)
    rounds = []
    rp = os.path.join(capd, "rounds.json")
    if os.path.isfile(rp):
        rounds = json.load(open(rp))
    bpre, rpre = shlex.split(a.build_prefix), shlex.split(a.run_prefix)
    exclude = set()
    for t in a.exclude_root:
        pc, m, x, e = t.split(":")
        exclude.add((int(pc, 16), int(m), int(x), int(e)))
    renv0 = dict(os.environ, SDL_AUDIODRIVER="dummy", SDL_VIDEODRIVER="offscreen")
    for k in ("DISPLAY", "WAYLAND_DISPLAY", "SNESRECOMP_CAPTURE"):
        renv0.pop(k, None)

    def renv(model):   # the core's --model pairs the model's behavior with its timing table
        return renv0
    report = open(os.path.join(capd, "report.txt"), "a")

    def say(s):
        print(s)
        report.write(s + "\n")
        report.flush()

    cli = None
    interp = {}

    def interpreted(model):
        if model not in interp:
            out = os.path.join(work, f"interp-{model}-{a.frames}.txt")
            if not os.path.isfile(out) or not compared(out):
                rc = run_cmd([cli, "--frames", str(a.frames), "--log-head", "64", "--model", model, "--trace", rom_path], out, rpre, renv(model))
                if rc != 0:
                    raise RuntimeError(f"the interpreted run ({model}) failed: see {out}")
            interp[model] = out
        return interp[model]

    converged, ok = False, True
    start = len(rounds) + 1
    for it in range(start, start + a.max_iter):
        rd = os.path.join(work, f"round{it}")
        bdir = os.path.join(rd, "build")
        os.makedirs(rd, exist_ok=True)
        inp.save(rd)
        images = os.path.join(rd, "ram_images.all.cfg")
        with open(images, "w") as fh:
            fh.write("".join(ln + "\n" for ln in base_lines + inp.image_lines()))
        cmd = [sys.executable, "-I", BUILD, "--rom", rom_path, "--out-dir", bdir, "--jobs", str(a.jobs), "--roots", os.path.join(rd, "roots.txt")]
        cmd += ["--cfg-dir", a.cfg_dir] if a.cfg_dir else []
        cmd += [f"--analyzer-arg={x}" for x in a.analyzer_arg]
        if cli is None:
            cmd += ["--cli", "--runner-lib", a.runner_lib or os.path.join(work, "runner-lib")]
        t0 = time.monotonic()
        rc = run_cmd(cmd, os.path.join(rd, "build.log"), bpre, dict(os.environ, SNESRECOMP_RAM_IMAGES_CFG=images))
        bsecs = time.monotonic() - t0
        if rc != 0:
            say(f"round {it}: the build failed (exit {rc}): see {rd}/build.log")
            return 1
        if cli is None:
            cli = os.path.join(bdir, "core_run_cli")
        capf = os.path.join(rd, "capture.json")
        out = os.path.join(rd, f"run-{a.model}.txt")
        t0 = time.monotonic()
        rc = run_cmd([cli, "--frames", str(a.frames), "--log-head", "64", "--model", a.model, "--trace", "--module", os.path.join(bdir, "ce_module.so"),
                      "--capture", capf, rom_path], out, rpre, renv(a.model))
        rsecs = time.monotonic() - t0
        if rc != 0 or not os.path.isfile(capf):
            say(f"round {it}: the compiled run failed (exit {rc}): see {out}")
            return 1
        equal = compared(out) == compared(interpreted(a.model))
        ok &= equal
        cap = json.load(open(capf))
        why = pair_conflict(rounds, cap.get("pair"))
        if why:
            say(f"round {it}: refused: {why}")
            return 1
        st = stat(out)
        n = st.get("compiled", 0) + st.get("interpreted", 0)
        share = 100.0 * st.get("compiled", 0) / n if n else 0.0
        got = merge(inp, cap, rom, spans, exclude)
        inp.save(capd)
        row = {"round": it, "share": round(share, 4), "compiled": st.get("compiled", 0), "interpreted": st.get("interpreted", 0),
               "classes": cap["classes"], "equal": equal, "roots_in": len(inp.roots) - len(got["roots"]),
               "images_in": len(inp.images) - len(got["images"]), "new_roots": len(got["roots"]), "new_images": len(got["images"]),
               "grown_images": len(got["grown"]), "left_out": len(got["left"]), "exits": st.get("exits", {}), "overflow": cap["overflow"],
               "build_seconds": round(bsecs, 1), "run_seconds": round(rsecs, 1), "pair": cap["pair"]}
        rounds.append(row)
        with open(rp, "w") as fh:
            json.dump(rounds, fh, indent=1, sort_keys=True)
            fh.write("\n")
        cls = " ".join(f"{c}={cap['classes'].get(c, 0)}" for c in CLASSES)
        say(f"round {it}: compiled share {share:.2f}% ({row['compiled']} of {n} steps), {'equal' if equal else 'DIFFERENT'} to the interpreted "
            f"run; interpreted by class: {cls}; added {len(got['roots'])} roots, {len(got['images'])} images ({len(got['grown'])} grown); "
            f"build {bsecs:.0f}s run {rsecs:.0f}s")
        for pc, why in sorted(set(got["left"]))[:40]:
            say(f"  left out: {why}")
        if not equal:
            say(f"  compiled != interpreted: compare {out} with {interpreted(a.model)}")
        if not got["roots"] and not got["images"] and not got["grown"]:
            converged = True
            break
    final = {}
    if converged:
        last = rounds[-1]["round"]
        bdir = os.path.join(work, f"round{last}", "build")
        for model in [m for m in a.final_models.split(",") if m]:
            out = os.path.join(work, f"final-{model}.txt")
            if model == a.model:
                eq = rounds[-1]["equal"]
            else:
                rc = run_cmd([cli, "--frames", str(a.frames), "--log-head", "64", "--model", model, "--trace", "--module",
                              os.path.join(bdir, "ce_module.so"), rom_path], out, rpre, renv(model))
                eq = rc == 0 and compared(out) == compared(interpreted(model))
            final[model] = eq
            ok &= eq
            say(f"final ({model}): compiled {'==' if eq else '!='} interpreted")
        with open(os.path.join(capd, "final.json"), "w") as fh:
            json.dump({"round": last, "models": final}, fh, indent=1, sort_keys=True)
            fh.write("\n")
    say(f"newcore_capture: {'converged' if converged else 'not converged'} after {len(rounds)} rounds; {len(inp.roots)} roots, "
        f"{len(inp.images)} images; {'all runs equal' if ok else 'a run DIFFERED'}")
    return 0 if converged and ok else 1 if not ok else 3


if __name__ == "__main__":
    raise SystemExit(main())
