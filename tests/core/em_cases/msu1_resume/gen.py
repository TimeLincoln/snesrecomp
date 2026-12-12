"""Probe msu1_resume (case of the row msu1_resume, dev_msu1.h): a plain LoROM cart with a data file and tracks 1 (40 frames) and 2 (10 frames).
Plays track 1 for a while, stops it with the resume bit (control $2007 = 4), plays track 2 to its end (the polls of the playing flag counted), selects track 1 again (the saved offset: it plays shorter by the
frames already played), then again (the point was erased: the whole track), and plays track 1 stopped without the resume bit and reselected (no point).
Results: WRAM $0500 on (the poll counts, 16 bits each).
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-<n>.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *

s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def sel(n): o.wr(0x2004, n & 0xff); o.wr(0x2005, n >> 8)
sel(1); o.wr(0x2007, 1); o.delay("a", 300); o.wr(0x2007, 4); o.rd(0x2000)   # stopped with the resume point
sel(2); o.wr(0x2007, 1); o.poll_play("t2")
sel(1); o.wr(0x2007, 1); o.poll_play("t1r")    # resumed: shorter
sel(1); o.wr(0x2007, 1); o.poll_play("t1f")    # the point is gone: the whole track
sel(1); o.wr(0x2007, 1); o.delay("b", 300); o.wr(0x2007, 0); sel(1); o.wr(0x2007, 1); o.poll_play("t1n")   # stopped without the bit: no point
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 RESUME"), lcg(16, 0x888), {1: pcm(40, 0, 31), 2: pcm(10, 0, 32)})
