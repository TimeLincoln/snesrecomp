"""Probe msu1_volume (case of the row msu1_volume, dev_msu1.h): a plain LoROM cart with a data file and tracks 0 (5 frames: the first five hold the extreme sample values) and 1 (12 frames).
Plays track 0 at power-on without selecting it (the volume is 0, the play offset 0: the header's bytes are the first frames), then selects each track and plays it at volumes 255, 128, 127, 1 and 0 ($2006),
each to its end. The stream's frames are compared as a hash (golden.msu, from the probe build's MLOG).
Results: WRAM $0500 on (the poll counts).
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-<n>.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *

s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def sel(n): o.wr(0x2004, n & 0xff); o.wr(0x2005, n >> 8)
o.wr(0x2007, 1); o.poll_play("z")                 # track 0 as power-on left it (offset 0, volume 0)
for i, v in enumerate((255, 128, 127, 1, 0)):
    o.wr(0x2006, v)
    sel(0); o.wr(0x2007, 1); o.poll_play("a%d" % i)
    sel(1); o.wr(0x2007, 1); o.poll_play("b%d" % i)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 VOLUME"), lcg(16, 0xaaa), {0: pcm(5, 0, 51), 1: pcm(12, 0, 52)})
