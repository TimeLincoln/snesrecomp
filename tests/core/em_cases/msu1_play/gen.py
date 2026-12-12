"""Probe msu1_play (case of the rows msu1_sample_clock and msu1_end, dev_msu1.h): a plain LoROM cart with a data file and tracks 1 (20 frames), 2 (12 frames, loop point 5) and 3 (a header, no frames).
Plays track 1 from several alignments against the 44,100 Hz clock (0 to 4 NOPs before the control write) and counts the polls of the playing flag until it clears (the end tick acts one tick after the last
frame), replays it without reselecting (the stop rewound it), plays track 3, plays track 2 with repeat past its end and reads the flag while it loops, stops it, and reads the flag at a fixed delay after a play of track 1.
Results: WRAM $0500 on (poll counts 16 bits each, flag bytes).
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-<n>.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *

s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def sel(n): o.wr(0x2004, n & 0xff); o.wr(0x2005, n >> 8)
for k in range(5):
    sel(1); s.lda_imm(1)
    for _ in range(k): s.nop()
    s.sta_abs(0x2007); o.poll_play("p%d" % k)
s.lda_imm(1); s.sta_abs(0x2007); o.poll_play("rp")     # again, no reselect
sel(3); o.wr(0x2007, 1); o.poll_play("e0")             # no frames
sel(2); o.wr(0x2007, 3); o.delay("l", 700); o.rd(0x2000); o.rd(0x2000)   # looping past its end
o.wr(0x2007, 2); o.rd(0x2000)                          # play off, repeat kept
o.delay("m", 50)
sel(1); o.wr(0x2007, 1)
for i in range(6): o.delay("q%d" % i, 40); o.rd(0x2000)   # the flag at fixed delays
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 PLAY"), lcg(16, 0x999), {1: pcm(20, 0, 41), 2: pcm(12, 5, 42), 3: pcm(0, 0, 43)})
