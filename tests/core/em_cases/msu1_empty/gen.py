"""Probe msu1_empty (case of the row msu1_data_empty, dev_msu1.h): a plain LoROM cart with a data file of 0 bytes (probe.msu: the chip is present, the file is open and has nothing) and track 1 (3 frames).
Reads $2000-$2007 and the data port after seeks (to 0, to a high address), a DMA from the port, then plays track 1 (the data file's emptiness does not touch the audio).
Results: WRAM $0500 on (the reads), $1000 on (the DMA).
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-1.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *
s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def sel(n): o.wr(0x2004, n & 0xff); o.wr(0x2005, n >> 8)
for n in range(8): o.rd(0x2000 + n)
for a in (0, 0x01000000):
    for i in range(4): o.wr(0x2000 + i, (a >> (8 * i)) & 0xff)
    o.rd(0x2001); o.rd(0x2001); o.rd(0x2000)
def dma(src, size, dst):
    s.lda_imm(dst & 0xff); s.sta_abs(0x2181); s.lda_imm((dst >> 8) & 0xff); s.sta_abs(0x2182); s.lda_imm(0); s.sta_abs(0x2183)
    s.lda_imm(0x08); s.sta_abs(0x4300); s.lda_imm(0x80); s.sta_abs(0x4301)
    s.lda_imm(src & 0xff); s.sta_abs(0x4302); s.lda_imm(src >> 8); s.sta_abs(0x4303); s.lda_imm(0); s.sta_abs(0x4304)
    s.lda_imm(size & 0xff); s.sta_abs(0x4305); s.lda_imm(size >> 8); s.sta_abs(0x4306)
    s.lda_imm(1); s.sta_abs(0x420b)
dma(0x2001, 6, 0x1000)
sel(1); o.wr(0x2007, 1); o.poll_play("p"); o.rd(0x2000)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 EMPTY"), b"", {1: pcm(3, 0, 101)})
