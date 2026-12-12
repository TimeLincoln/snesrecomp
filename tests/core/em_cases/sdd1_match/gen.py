"""Probe sdd1_match (case of the row sdd1_match, dev_sdd1.h): an S-DD1 cart (map $22, type $43, 2 MiB of the probe's own filler bytes as the compressed data).
The chip recognizes a stream by the source address and size it saw written to $4302-$4306 of a channel enabled in both $4800 and $4801, whoever reads (no DMA is started here: the S-CPU reads).
A: channel 5 (bit 5 of both registers), source $D0:3000, size 3: three reads return stream bytes, then bit 5 of $4801 is clear (read back) and a fourth read of the address is the ROM's own byte; the size
register is not consulted again. B: channel 2, size 0 (65536 reads: after three reads $4801 still has its bit); C: a channel enabled in $4801 only (not $4800) does not match; D: a read of the address
plus one is the ROM's; E: the source address written byte by byte (the low byte alone changes the match).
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
def chan(n, addr, size):
    b = 0x4300 + 0x10 * n
    s.lda_imm(addr & 0xff); s.sta_abs(b + 2); s.lda_imm((addr >> 8) & 0xff); s.sta_abs(b + 3); s.lda_imm((addr >> 16) & 0xff); s.sta_abs(b + 4)
    s.lda_imm(size & 0xff); s.sta_abs(b + 5); s.lda_imm((size >> 8) & 0xff); s.sta_abs(b + 6)
out = [0x0500]
def rd(a24, n=1):
    for _ in range(n):
        s.lda_long(a24); s.sta_abs(out[0]); out[0] += 1
def rd_reg(r):
    s.lda_abs(r); s.sta_abs(out[0]); out[0] += 1
# A: channel 5, size 3
chan(5, 0xd03000, 3)
s.lda_imm(0x20); s.sta_abs(0x4800); s.sta_abs(0x4801)
rd(0xd03000, 3); rd_reg(0x4801); rd(0xd03000, 2)
# B: channel 2, size 0
chan(2, 0xc14000, 0)
s.lda_imm(0x24); s.sta_abs(0x4800); s.lda_imm(0x04); s.sta_abs(0x4801)
rd(0xc14000, 3); rd_reg(0x4801)
# C: a channel enabled in $4801 only
chan(3, 0xd05000, 4)
s.lda_imm(0x00); s.sta_abs(0x4800); s.lda_imm(0x08); s.sta_abs(0x4801)
rd(0xd05000, 2); rd_reg(0x4801)
# D: the address plus one while channel 3 is enabled in both
s.lda_imm(0x08); s.sta_abs(0x4800); s.sta_abs(0x4801)
rd(0xd05001, 2); rd(0xd05000, 1); rd_reg(0x4801)
# E: the source address written byte by byte
s.lda_imm(0x00); s.sta_abs(0x4800); s.sta_abs(0x4801)
chan(0, 0xc16000, 4)
s.lda_imm(0x01); s.sta_abs(0x4800); s.sta_abs(0x4801)
s.lda_imm(0x01); s.sta_abs(0x4302)      # the low byte now $01: $C1:6001 is the stream, $C1:6000 is not
rd(0xc16000, 1); rd(0xc16001, 2); rd_reg(0x4801)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
open(os.path.join(here, "probe.sfc"), "wb").write(board(s, "SDD1 MATCH"))
