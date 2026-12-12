"""Probe sdd1_decode_read (case of the row sdd1_decode_at, dev_sdd1.h): an S-DD1 cart (map $22, type $43, 2 MiB of the probe's own filler bytes as the compressed data).
Part 1: a general DMA of channel 0 (fixed source, mode 0, to the WRAM data port $2180) whose source is a stream of the decompressor (hard and soft enable bits of channel 0, the source and size written to $4302-$4306);
the decompressed bytes land in WRAM and the DMA's bus cycles are those of any ROM source: the byte is made inside the read (the first byte has no latency, a byte costs no clock).
Part 2: channel 1's stream read byte by byte by the S-CPU (LDA long from the source address) into WRAM $0500 on. The WRAM hash and the cycle records compare both.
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
# WRAM write address $7E:0200 (the DMA's destination)
s.lda_imm(0x00); s.sta_abs(0x2181); s.lda_imm(0x02); s.sta_abs(0x2182); s.lda_imm(0x00); s.sta_abs(0x2183)
# channel 0: A -> B, fixed A address, one register ($2180), source $D0:1000 (window 1), 0x180 bytes
s.lda_imm(0x08); s.sta_abs(0x4300); s.lda_imm(0x80); s.sta_abs(0x4301)
s.lda_imm(0x00); s.sta_abs(0x4302); s.lda_imm(0x10); s.sta_abs(0x4303); s.lda_imm(0xd0); s.sta_abs(0x4304)
s.lda_imm(0x80); s.sta_abs(0x4305); s.lda_imm(0x01); s.sta_abs(0x4306)
s.lda_imm(0x01); s.sta_abs(0x4800); s.sta_abs(0x4801)
s.lda_imm(0x01); s.sta_abs(0x420b)
s.nop(); s.nop(); s.nop()
# part 2: channel 1's stream read by the S-CPU: source $C1:2000, size 0x60 bytes, read 0x60 times
s.lda_imm(0x00); s.sta_abs(0x4312); s.lda_imm(0x20); s.sta_abs(0x4313); s.lda_imm(0xc1); s.sta_abs(0x4314)
s.lda_imm(0x60); s.sta_abs(0x4315); s.lda_imm(0x00); s.sta_abs(0x4316)
s.lda_imm(0x03); s.sta_abs(0x4800); s.sta_abs(0x4801)
s.ldx_imm(0)
s.label("rd"); s.lda_long(0xc12000); s.sta_absx(0x0500); s.inx(); s.cpx_imm(0x60); s.bne("rd")
s.lda_abs(0x4801); s.sta_abs(0x04f0)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
open(os.path.join(here, "probe.sfc"), "wb").write(board(s, "SDD1 DECODE READ"))
