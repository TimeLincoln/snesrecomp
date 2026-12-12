"""Probe sdd1_map (case of the row sdd1_map, dev_sdd1.h): an S-DD1 cart (map $22, type $43, 2 MiB of the probe's own filler bytes).
Reads the bank registers $4804-$4807 at power-on (0, 1, 2, 3), banks $C0 and $D0 (windows 0 and 1: pages 0 and 1 at power-on), then writes the registers with junk in the bits that are not kept (bits 4-6), with the
pages swapped and with bit 7 set, and reads the registers back and the windows again; the LoROM window ($00-$3F / $80-$BF:$8000-$FFFF) at banks $00, $1F, $20, $3F, $80, $A0, $BF with bit 7 of $4805 and of
$4807 clear and set (the 2 MiB image: banks $20-$3F alias banks $00-$1F when the bit is set); banks $40 and $7D at $0000 and $8000 and bank $00 $7000 (unmapped: the open bus).
Results: WRAM $0500 on.
Our own program (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser("~"), "Projects/snesrecomp-ci/refs/bsnes-probes/tools"))
from snesasm import Asm, build_rom, init_native

def filler(n, seed):
    """n bytes of a fixed linear-congruential stream: the probe's own data (the decompressor decodes any bytes to something deterministic)."""
    x, out = seed, bytearray()
    for _ in range(n):
        x = (x * 1103515245 + 12345) & 0x7fffffff
        out.append((x >> 16) & 0xff)
    return bytes(out)

def board(prog, title):
    """An S-DD1 cart (map mode $22, type $43: the SDD1 board, no RAM), 2 MiB: the program at $00:8000 (file offset 0), the filler from file offset $1000 to $7000 and from $8000 on (the header at $7FB0 is the builder's; the register window's offsets $4800-$480f read the image's bytes at $4800)."""
    s = prog
    rom_kb = 2048
    return build_rom({0: s, 0x1000: filler(0x6000, 0x2a7f3), 0x8000: filler(rom_kb * 1024 - 0x8000, 0x5d0d1)}, {"reset": s.labels["reset"], "nmi": s.labels["vec"], "irq": s.labels["vec"]},
                     title=title, map_mode=0x22, cart_type=0x43, rom_kb=rom_kb, ram_kb=0)

s = Asm(org=0x8000)
s.label("reset"); init_native(s)
out = [0x0500]
def rd(a24):
    s.lda_long(a24); s.sta_abs(out[0]); out[0] += 1
def regs():
    for r in (0x4804, 0x4805, 0x4806, 0x4807):
        s.lda_abs(r); s.sta_abs(out[0]); out[0] += 1
def wr(r, v):
    s.lda_imm(v); s.sta_abs(r)
def windows():
    for a in (0xc01234, 0xd01234, 0xc0ffff, 0xdf0000):
        rd(a)
def lorom():
    for a in (0x008000, 0x1f8123, 0x208000, 0x3fffff, 0x808000, 0xa08123, 0xbffffe):
        rd(a)
regs(); windows(); lorom()
wr(0x4804, 0x71); wr(0x4805, 0x00); wr(0x4806, 0x00); wr(0x4807, 0x10)   # junk in bits 4-6; every window page 0 or 1
regs(); windows()
wr(0x4804, 0x01); wr(0x4805, 0x00)                                          # the pages swapped
regs(); windows()
wr(0x4804, 0x00); wr(0x4805, 0x81); wr(0x4807, 0x80)                         # bit 7 of $4805 / $4807: the aliasing of banks $20-$3F / $A0-$BF
regs(); windows(); lorom()
wr(0x4805, 0x01); wr(0x4807, 0x01)
lorom()
for a in (0x408000, 0x400000, 0x7d8000, 0x7dffff, 0x007000, 0x806000):
    rd(a)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
open(os.path.join(here, "probe.sfc"), "wb").write(board(s, "SDD1 MAP"))
