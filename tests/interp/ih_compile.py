"""The interp harness's compile step (tests/interp/ih_compiled.c runs it): one harness program, as the bytes the S-CPU sees at $80:8000-$80:FFBF,
through the real analyzer (--decode-graph), the front end and the new emitter (recompiler/newcore/emit.py) to a C module. The whole window is a
tracked range, so code outside it is handed back and a write into it is seen (spec 8.2).

usage: python3 -I ih_compile.py ROOT OUTDIR NAME PC24 E M X [--ram RAMCFG] [--live PC24,...] [--part N]
(OUTDIR/rom.bin holds the window's 0x7FC0 bytes; writes OUTDIR/NAME.c)
--ram: a ram_images.cfg (ram_routine lines): the RAM images the program declares, compiled and tracked by generation.
--live: live_operand sites (C42): the immediate is read at run time and its bytes are not tracked as code.
--part: labels per C function (emit.EmitOptions.part_labels); default $IH_PART, else 1: each block its own function (cross-function transfers
everywhere).
Facts are built once per OUTDIR's parent (shape65_facts.txt) and reused."""
import os
import sys

root, out, name, pc24, e, m, x = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4], 16), int(sys.argv[5]), int(sys.argv[6]), int(sys.argv[7])
sys.path[:0] = [os.path.join(root, "recompiler"), os.path.join(root, "tests", "newcore")]
from newcore import emit, program as fp, ram_images as ri, shape_facts as sf   # noqa: E402
import synth                                                    # noqa: E402

WINDOW = 0x808000
fdir = os.path.join(os.path.dirname(os.path.abspath(out)), "facts")
ftxt = os.path.join(fdir, "shape65_facts.txt")
import hashlib                                                  # noqa: E402
# the cache is keyed on the sources of the rows (the unit's instruction-behavior rows, the tool that dumps them): a changed row builds the facts again
_key = hashlib.sha256(b"".join(open(os.path.join(root, p), "rb").read() for p in (
    "runner/src/snes/insn_rules.h", "runner/src/snes/insn_rules_data.h", "runner/src/snes/em_engines.h", "runner/src/snes/em_cite.h", "runner/src/snes/dev_scpu.h", "runner/src/snes/cost_scpu.h", "runner/src/snes/em_bsnes.h", "runner/src/snes/em_fpga.h", "runner/src/snes/em_mesence.h", "runner/src/snes/em_model.h", "recompiler/newcore/shape65_facts.c"))).hexdigest()
fkey = os.path.join(fdir, "rows.key")
try:
    facts = sf.parse(open(ftxt).read()) if os.path.isfile(ftxt) and os.path.isfile(fkey) and open(fkey).read() == _key else None
except ValueError:      # facts from an older tool (no PAIR rows): built again
    facts = None
if facts is None:
    facts = sf.build(out_dir=fdir, root=root)
    with open(fkey, "w") as fh:
        fh.write(_key)
with open(os.path.join(out, "rom.bin"), "rb") as fh:
    win = fh.read()
rom = synth.lorom({0x8000: win}, reset=pc24 & 0xFFFF if (pc24 >> 16) == 0 else 0x8000)
opt = dict(zip(sys.argv[8::2], sys.argv[9::2]))
ramcfg = open(opt["--ram"]).read() if "--ram" in opt else ""
live = frozenset(int(v, 16) for v in opt.get("--live", "").split(",") if v)
sel = ri.select([ri.parse_line(ln) for ln in ramcfg.splitlines() if ln.strip()]) if ramcfg else None
man, graph = synth.analyze_with_graph(out, rom, roots=[f"{pc24:06X}:{m}:{x}"], files={"ram_images.cfg": ramcfg} if ramcfg else None)
prog = fp.build_program(man, graph, facts, vectors=fp.Vectors(reset=0), root_e={pc24: [e]}, ram=sel)
# part_labels=1: every block is its own C function, so every static transfer between blocks is a cross-function tail call (the split, tested)
mod = emit.emit_module(prog, facts, emit.EmitOptions(name=name, rom_ranges=[(WINDOW, win)], live_pcs=live, part_labels=int(opt.get("--part", os.environ.get("IH_PART", "1")))))
with open(os.path.join(out, name + ".c"), "w") as fh:
    fh.write(mod.c)
print(f"{name}: {mod.labels} labels, {mod.entries} entries, {mod.blocks} blocks in {mod.parts} functions ({mod.cross} cross-function transfers), "
      f"{mod.flagged} with per-model bodies")
