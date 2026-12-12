"""Probe sdd1_io_window (case of the row sdd1_io_window, dev_sdd1.h): an S-DD1 cart (map $22, type $43, 2 MiB of the probe's own filler bytes).
Reads the register window $4800-$480f of banks $00 and $80 at power-on, writes every offset ($4800 and $4801 with values that do not start a transfer (no channel is set up), the bank registers, the offsets
that are no register: $4802, $4803, $4808-$480f), and reads the window again: the registers read back as stored, the other offsets read the ROM's own byte at the same offset of the image ($48xx).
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
def rdwin(bank):
    for n in range(16):
        s.lda_long((bank << 16) | (0x4800 + n)); s.sta_abs(out[0]); out[0] += 1
rdwin(0x00); rdwin(0x80)
for n in range(16):
    s.lda_imm(0x40 + 0x11 * n); s.sta_abs(0x4800 + n)
rdwin(0x00); rdwin(0x80)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
open(os.path.join(here, "probe.sfc"), "wb").write(board(s, "SDD1 IO WINDOW"))
