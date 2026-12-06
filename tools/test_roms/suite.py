#!/usr/bin/env python3
"""The test-ROM regression suite driver (standard library only). Use tools/test_roms/run.sh, which calls this.

Builds each ROM through tools/build_rom/build_rom.sh (interpreted and compiled) in a work dir per ROM and mode outside
the repository, runs it headless and silent with SNESRECOMP_HOST_FRAME_DUMP, applies the ROM's verdict reader
(tools/test_roms/verdict.py) and compares the status with the manifest's expected one: a ratchet.
"""
import argparse
import concurrent.futures
import glob
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import verdict  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
MODES = {"interp": ["--interpreted"], "compiled": []}
TAGS = ("cpu", "math", "ppu", "irq", "dma", "hdma", "smp", "dsp", "input", "cart", "sa1", "gsu", "cx4", "recompiler")
STATUSES = ("pass", "fail", "build-fail")
SOURCES = {"higan": "higan-snes-test-roms", "gilyon": "gilyon-snes-tests-v1.4"}
ENV_SOURCES = {"factory": "SNESRECOMP_TEST_ROM_FACTORY", "retroregen": "SNESRECOMP_TEST_ROM_RETROREGEN"}
LOCK = threading.Lock()


def log(msg):
    with LOCK:
        print(msg, file=sys.stderr, flush=True)


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_manifest(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def save_manifest(path, m):
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(m, indent=1, ensure_ascii=False) + "\n")


def expectation(entry, mode):
    """(status, tag, reason) the manifest expects, or (None, tag, '') when not baselined."""
    e = (entry.get("expect") or {}).get(mode)
    tag, reason = entry["tag"], entry.get("reason", "")
    if isinstance(e, dict):
        return e["status"], e.get("tag", tag), e.get("reason", reason)
    return e, tag, reason


def entry_tags(entry):
    t = {entry["tag"]}
    for e in (entry.get("expect") or {}).values():
        if isinstance(e, dict) and e.get("tag"):
            t.add(e["tag"])
    return t


def rom_file(entry, cache):
    """(path, error): the ROM's file in the cache, or the environment variable's path."""
    src = entry["source"]
    if src in ENV_SOURCES:
        p = os.environ.get(ENV_SOURCES[src])
        if not p or not os.path.isfile(p):
            return None, "skip: %s not set or not a file" % ENV_SOURCES[src]
        path = p
    else:
        path = os.path.join(cache, SOURCES[src], entry["path"])
        if not os.path.isfile(path):
            return None, "skip: %s not fetched (tools/test_roms/fetch.sh)" % entry["path"]
    want = entry.get("sha256")
    if want and sha256(path) != want:
        return None, "error: SHA-256 of %s differs from the manifest" % path
    return path, None


def select(manifest, args):
    out = []
    for e in manifest["roms"]:
        if args.tag and args.tag not in entry_tags(e):
            continue
        if args.rom and not any(r.lower() in e["id"].lower() for r in args.rom):
            continue
        if e.get("excluded") and not args.include_excluded:
            continue
        out.append(e)
    return out


def project_name(entry):
    base = re.sub(r"[^a-z0-9]+", "", entry["id"].lower())[:20] or "rom"
    return "t%s%s" % (base, hashlib.md5(entry["id"].encode()).hexdigest()[:6])


def run_cmd(cmd, log_path, env=None, cwd=None, timeout=None):
    if env is None:
        env = dict(os.environ)
    tmp = os.path.join(os.path.dirname(os.path.dirname(log_path)), "tmp")   # CACHE/work/tmp: nothing goes to /tmp
    os.makedirs(tmp, exist_ok=True)
    env["TMPDIR"] = tmp
    with open(log_path, "ab") as lf:
        lf.write(("\n$ " + " ".join(cmd) + "\n").encode())
        lf.flush()
        try:
            p = subprocess.run(cmd, stdout=lf, stderr=subprocess.STDOUT, env=env, cwd=cwd, timeout=timeout)
            return p.returncode
        except subprocess.TimeoutExpired:
            lf.write(b"\nTIMEOUT\n")
            return 124


def build_failure_reason(log_path):
    try:
        text = open(log_path, errors="replace").read()
    except OSError:
        return "no build log"
    for pat in (r"[^\n]*maximum recursion depth[^\n]*", r"(?m)^regen_project:[^\n]*", r"(?m)^[^\n]*\berror\b[^\n]*"):
        hits = [h for h in re.findall(pat, text) if "expected submodule path" not in h]
        if hits:
            return hits[-1].strip()[:160]
    lines = [ln for ln in text.splitlines() if ln.strip()]
    if lines:
        return lines[-1].strip()[:160]
    return "build failed"


def find_exe(jobdir):
    exes = [p for p in glob.glob(os.path.join(jobdir, "projects", "*", "build", "*SNESRecomp")) if os.access(p, os.X_OK)]
    return exes[0] if exes else None


def framework_unchanged(fw, old, new):
    """True when nothing a build reads differs between two framework commits (tests, docs and the suite itself excepted)."""
    if not old:
        return False
    r = subprocess.run(["git", "-C", fw, "diff", "--quiet", old, new, "--", ".", ":(exclude)tests", ":(exclude)docs",
                        ":(exclude)tools/test_roms"], capture_output=True)
    return r.returncode == 0


def ensure_build(entry, mode, rom, args, fw_sha, jobdir, logp):
    """The built exe and the ROM it was built for, rebuilding only when the framework commit or the ROM changed."""
    stamp_path = os.path.join(jobdir, "stamp.json")
    want = {"framework": fw_sha, "rom": sha256(rom), "mode": mode}
    try:
        have = json.load(open(stamp_path))
    except (OSError, ValueError):
        have = None
    exe = find_exe(jobdir)
    if have == want and exe:
        return exe, None
    if have and exe and have.get("rom") == want["rom"] and have.get("mode") == mode and have.get("framework") != fw_sha \
            and framework_unchanged(args.framework, have.get("framework", ""), fw_sha):
        with open(stamp_path, "w") as f:   # only the suite's own files, tests or docs changed: the build is current
            json.dump(want, f)
        return exe, None
    name = project_name(entry)
    base = [args.build_rom, "--framework", args.framework]
    rc = None
    if have and exe and have.get("rom") == want["rom"] and not args.no_incremental:
        rc = run_cmd(base + ["--rebuild", "--work", jobdir], logp)
        if rc != 0:
            rc = None   # scaffold changed or the incremental build failed: build from scratch
    if rc is None:
        shutil.rmtree(jobdir, ignore_errors=True)
        os.makedirs(jobdir)
        rc = run_cmd(base + ["--rom", rom, "--name", name, "--work", jobdir] + MODES[mode], logp, timeout=args.build_timeout)
    exe = find_exe(jobdir) if rc == 0 else None
    if not exe:
        reason = build_failure_reason(logp)
        shutil.rmtree(os.path.join(jobdir, "projects"), ignore_errors=True)   # keep the disk for builds that work
        try:
            os.remove(stamp_path)
        except OSError:
            pass
        return None, reason
    with open(stamp_path, "w") as f:
        json.dump(want, f)
    return exe, None


def run_rom(entry, mode, exe, jobdir, args, logp):
    out = os.path.join(jobdir, "out")
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(os.path.join(out, "cap"))
    os.makedirs(os.path.join(jobdir, "run"), exist_ok=True)
    frames = entry["frames"]
    roms = glob.glob(os.path.join(jobdir, "*.sfc"))
    if not roms:
        return "no ROM in the work dir"
    cmd = [exe, "--no-launcher", "--rom", roms[0], "--capture-out", os.path.join(out, "cap"), "--capture-every", "100000000",
           "--capture-size", "256x224", "--config", os.path.join(HERE, "ppu.ini"), "--exit-at-frame", str(frames[-1] + 10)]
    if entry.get("input"):
        script = os.path.join(jobdir, "input.txt")
        with open(script, "w") as f:
            f.write("\n".join(entry["input"]) + "\n")
        cmd += ["--input-script", script]
    env = {k: v for k, v in os.environ.items() if not k.startswith("SNESRECOMP_")}
    env.update({"SDL_AUDIODRIVER": "dummy", "SDL_VIDEODRIVER": "dummy",
                "SNESRECOMP_HOST_FRAME_DUMP": ",".join(str(f) for f in frames),
                "SNESRECOMP_HOST_FRAME_DUMP_DIR": out,
                "SNESRECOMP_SAVE_DIR": os.path.join(jobdir, "sv")})
    os.makedirs(env["SNESRECOMP_SAVE_DIR"], exist_ok=True)
    open(logp, "wb").close()
    rc = run_cmd(cmd, logp, env=env, cwd=os.path.join(jobdir, "run"), timeout=args.run_timeout)
    shutil.rmtree(os.path.join(out, "cap"), ignore_errors=True)
    missing = [f for f in frames if not os.path.exists("%s/wram_%06d.bin" % (out, f))]
    if missing:
        return "run exit %d, no dump at host frame %d" % (rc, missing[0])
    return None


def digest(out, frames):
    h = hashlib.sha256()
    for f in frames:
        for k in ("wram", "vram", "cgram", "oam", "sram"):
            try:
                h.update(open("%s/%s_%06d.bin" % (out, k, f), "rb").read())
            except OSError:
                pass
    return h.hexdigest()[:16]


def do_job(entry, mode, args, fw_sha):
    t0 = time.time()
    res = {"id": entry["id"], "mode": mode, "tag": entry["tag"]}
    rom, err = rom_file(entry, args.cache)
    if err:
        res.update(status="skip" if err.startswith("skip") else "error", detail=err.split(": ", 1)[1], secs=0)
        return res
    jobdir = os.path.join(args.work, "%s-%s" % (entry["id"], mode))
    logdir = os.path.join(args.work, "logs")
    os.makedirs(logdir, exist_ok=True)
    os.makedirs(jobdir, exist_ok=True)
    blog = os.path.join(logdir, "%s-%s.build.log" % (entry["id"], mode))
    rlog = os.path.join(logdir, "%s-%s.run.log" % (entry["id"], mode))
    exe, reason = ensure_build(entry, mode, rom, args, fw_sha, jobdir, blog)
    if not exe:
        res.update(status="build-fail", detail=reason)
    else:
        err = run_rom(entry, mode, exe, jobdir, args, rlog)
        if err:
            res.update(status="error", detail=err)
        else:
            out = os.path.join(jobdir, "out")
            tree = os.path.join(args.cache, SOURCES.get(entry["source"], ""))
            try:
                v = verdict.check(entry, out, args.cache, args.refs, tree)
            except Exception as ex:   # a verdict reader must not take the suite down
                v = {"status": "error", "detail": "verdict: %r" % ex, "ref": "none", "refdetail": ""}
            res.update(v)
            res["digest"] = digest(out, entry["frames"])
    res["secs"] = round(time.time() - t0, 1)
    if args.clean:
        shutil.rmtree(jobdir, ignore_errors=True)
    return res


def outcome(entry, res):
    """ok | FIXED (a known failure passes) | REGRESSED (a pass fails) | CHANGED | NEW (no expectation) | ERROR | skip."""
    st = res["status"]
    if st == "skip":
        return "skip"
    if st == "error":
        return "ERROR"
    want, _, _ = expectation(entry, res["mode"])
    if entry.get("excluded"):
        return "info"
    if want is None:
        return "NEW"
    if st == want:
        return "ok"
    if st == "pass":
        return "FIXED"
    if want == "pass":
        return "REGRESSED"
    return "CHANGED"


def table(entries, results, args):
    rows = []
    for r in results:
        e = entries[r["id"]]
        want, tag, reason = expectation(e, r["mode"])
        o = outcome(e, r)
        rows.append((e["id"], tag, r["mode"], r["status"], want or "-", o, r.get("ref", "-"), r.get("detail", "")))
    rows.sort(key=lambda x: (x[0], x[2]))
    w = max([len(x[0]) for x in rows] + [3])
    lines = ["%-*s  %-9s %-8s %-10s %-10s %-9s %-6s %s" % (w, "ROM", "tag", "mode", "status", "expected", "outcome", "ref", "detail")]
    for x in rows:
        lines.append("%-*s  %-9s %-8s %-10s %-10s %-9s %-6s %s" % (w, x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7][:100]))
    return lines


def summarize(entries, results):
    from collections import Counter
    c = Counter()
    per_tag = {}
    for r in results:
        e = entries[r["id"]]
        o = outcome(e, r)
        c[o] += 1
        c["st:" + r["status"]] += 1
        if o not in ("skip", "info"):
            t = per_tag.setdefault(expectation(e, r["mode"])[1], Counter())
            t[r["status"]] += 1
    return c, per_tag


def accept(manifest_path, manifest, results):
    byid = {e["id"]: e for e in manifest["roms"]}
    n = 0
    for r in results:
        e = byid[r["id"]]
        if r["status"] in ("skip", "error") or e.get("excluded"):
            continue
        cur, tag, reason = expectation(e, r["mode"])
        if cur == r["status"]:
            continue
        exp = e.setdefault("expect", {})
        if r["status"] == "pass":
            exp[r["mode"]] = "pass"
        elif r["status"] == "build-fail":
            exp[r["mode"]] = {"status": "build-fail", "tag": "recompiler", "reason": r.get("detail", "")[:160]}
        else:
            exp[r["mode"]] = "fail"
            if not e.get("reason"):
                e["reason"] = "unclassified: " + r.get("detail", "")[:120]
        n += 1
    save_manifest(manifest_path, manifest)
    return n


def main(argv):
    ap = argparse.ArgumentParser(prog="run.sh", description=__doc__.split("\n\n")[0])
    ap.add_argument("--tag", help="only ROMs whose subsystem tag (or an expected failure's tag) is this: " + ", ".join(TAGS))
    ap.add_argument("--rom", action="append", help="only ROMs whose id contains this (case-insensitive; repeatable)")
    ap.add_argument("--mode", choices=("interp", "compiled", "both"), default="both")
    ap.add_argument("-j", "--jobs", type=int, default=4, help="parallel builds/runs (default 4, at most 8)")
    ap.add_argument("--cache", default=os.environ.get("SNESRECOMP_TEST_ROMS") or os.path.expanduser("~/.cache/snesrecomp-test-roms"))
    ap.add_argument("--work", help="work dir (default CACHE/work): one build per ROM and mode")
    ap.add_argument("--refs", help="BizHawk references (default CACHE/refs; made by bizhawk_ref.sh)")
    ap.add_argument("--manifest", default=os.path.join(HERE, "manifest.json"))
    ap.add_argument("--framework", default=ROOT, help="framework checkout to build (default: this one, at its committed HEAD)")
    ap.add_argument("--build-rom", default=os.path.join(ROOT, "tools", "build_rom", "build_rom.sh"))
    ap.add_argument("--include-excluded", action="store_true", help="also run the excluded (nondeterministic) ROMs, informational only")
    ap.add_argument("--accept", action="store_true", help="after the run, write the observed statuses into the manifest as expected")
    ap.add_argument("--clean", action="store_true", help="delete each ROM's work dir after its run (no build cache)")
    ap.add_argument("--no-incremental", action="store_true", help="never use build_rom.sh --rebuild; rebuild from scratch when stale")
    ap.add_argument("--list", action="store_true", help="list the selected ROMs and their expected statuses, run nothing")
    ap.add_argument("--json", help="write the results as JSON here")
    ap.add_argument("--build-timeout", type=int, default=1500)
    ap.add_argument("--run-timeout", type=int, default=300)
    args = ap.parse_args(argv)
    if args.tag and args.tag not in TAGS:
        ap.error("unknown tag %r (one of %s)" % (args.tag, ", ".join(TAGS)))
    args.jobs = max(1, min(args.jobs, 8))
    args.cache = os.path.abspath(args.cache)
    args.work = os.path.abspath(args.work or os.path.join(args.cache, "work"))
    args.refs = os.path.abspath(args.refs or os.path.join(args.cache, "refs"))
    args.framework = os.path.abspath(args.framework)
    manifest = load_manifest(args.manifest)
    sel = select(manifest, args)
    modes = ["interp", "compiled"] if args.mode == "both" else [args.mode]
    jobs = [(e, m) for e in sel for m in modes]
    if args.list:
        for e, m in jobs:
            want, tag, reason = expectation(e, m)
            print("%-70s %-9s %-8s %-10s %s" % (e["id"], tag, m, want or "-", ("[excluded] " if e.get("excluded") else "") + reason))
        print("%d job(s)" % len(jobs))
        return 0
    if not jobs:
        print("nothing selected")
        return 0
    if not os.path.isdir(args.cache):
        print("test-ROM cache %s missing: run tools/test_roms/fetch.sh" % args.cache, file=sys.stderr)
        return 2
    fw = subprocess.run(["git", "-C", args.framework, "rev-parse", "HEAD"], capture_output=True, text=True)
    if fw.returncode != 0:
        print("--framework %s is not a git checkout" % args.framework, file=sys.stderr)
        return 2
    fw_sha = fw.stdout.strip()
    os.makedirs(args.work, exist_ok=True)
    t0 = time.time()
    results = []
    done = [0]
    entries = {e["id"]: e for e in manifest["roms"]}

    def work(job):
        e, m = job
        r = do_job(e, m, args, fw_sha)
        with LOCK:
            done[0] += 1
            n = done[0]
        log("[%d/%d] %-60s %-8s %-10s %-9s %5.0fs" % (n, len(jobs), e["id"][:60], m, r["status"], outcome(e, r), r["secs"]))
        return r

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        results = list(ex.map(work, jobs))
    elapsed = time.time() - t0
    print("\n".join(table(entries, results, args)))
    c, per_tag = summarize(entries, results)
    print()
    for t in sorted(per_tag):
        print("tag %-10s %s" % (t, ", ".join("%d %s" % (v, k) for k, v in sorted(per_tag[t].items()))))
    ref = [r.get("ref") for r in results if r["mode"] == "interp" and not r["status"] in ("skip", "error")]
    refs_line = "; reference (interp): %d match, %d differ, %d none" % (ref.count("match"), ref.count("differ"), ref.count("none")) if ref else ""
    changes = c["FIXED"] + c["REGRESSED"] + c["CHANGED"] + c["NEW"] + c["ERROR"]
    print("SUMMARY: %d job(s) in %.0fs: %d pass, %d fail, %d build-fail, %d skipped, %d error; "
          "%d as expected, %d FIXED, %d REGRESSED, %d CHANGED, %d NEW%s%s" % (
              len(results), elapsed, c["st:pass"], c["st:fail"], c["st:build-fail"], c["st:skip"], c["st:error"],
              c["ok"], c["FIXED"], c["REGRESSED"], c["CHANGED"], c["NEW"], refs_line,
              ("; %d informational (excluded)" % c["info"]) if c["info"] else ""))
    if args.json:
        with open(args.json, "w") as f:
            json.dump({"framework": fw_sha, "seconds": round(elapsed), "results": results}, f, indent=1)
    if args.accept:
        n = accept(args.manifest, manifest, results)
        print("accepted: %d expectation(s) written to %s" % (n, args.manifest))
        return 0
    return 1 if changes else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
