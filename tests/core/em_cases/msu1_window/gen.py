"""Probe msu1_window (case of the row msu1_window, dev_msu1.h): a plain LoROM cart with a data file of 16 bytes and track 1 (3 frames).
Where the register window is: $2000-$2007 read in banks $3f, $bf, $40, $7f, $c0, $ff (outside the window: banks $40-$7f and $c0-$ff), $2008-$200f and $20ff of bank $00 (outside it), the seek registers written through
banks $3f / $bf / $40 / $c0 and the data read back through the other banks (a write outside the window does not reach the chip), a write to $2008 and a read of $2000, and the status of $2000 in a long read of bank $00.
Results: WRAM $0500 on.
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-1.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *
s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def wrl(bank, addr, v): s.lda_imm(v); s.sta_long((bank << 16) | addr)
for b in (0x3f, 0xbf, 0x40, 0x7f, 0xc0, 0xff):
    for n in (0, 1, 2, 3, 4, 5, 6, 7): o.rd(0x2000 + n, b)
for a in (0x2008, 0x2009, 0x200f, 0x20ff, 0x1fff): o.rd(a)
for i, b in enumerate((0x3f, 0xbf)):   # in the window
    for k in range(4): wrl(b, 0x2000 + k, 3 + k + 4 * i)
    o.rd(0x2001, 0x80 if i == 0 else 0x00); o.rd(0x2001, 0x3f)
for b in (0x40, 0xc0, 0x7f):           # outside it: the seek address stays
    for k in range(4): wrl(b, 0x2000 + k, 9)
    o.rd(0x2001); o.rd(0x2001)
for k in range(4): s.lda_imm(2); s.sta_abs(0x2000 + k)
s.lda_imm(0x0c); s.sta_abs(0x2008); s.lda_imm(0x0d); s.sta_abs(0x200f); o.rd(0x2001); o.rd(0x2000)
for k in range(4): wrl(0x40, 0x2000 + k, 1)
wrl(0x7e, 0x2003, 4); wrl(0x7f, 0x2007, 1); o.rd(0x2000); o.rd(0x2001)
wrl(0xc0, 0x2004, 1); wrl(0xc0, 0x2005, 0); o.rd(0x2000)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 WINDOW"), lcg(16, 0xeee), {1: pcm(3, 0, 111)})
