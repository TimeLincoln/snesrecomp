"""Probe msu1_ctl (case of the rows msu1_play_control and msu1_resume_slot, dev_msu1.h): a plain LoROM cart with a data file and tracks 1 (30 frames, loop point 3) and 2 (8 frames); track 3 is missing.
Control writes while a track plays and stops: stop and continue from where it stopped (the polls of the playing flag until it clears show the frames left), a repeated play write, repeat switched on and off while it plays,
a track select (the same track, a missing one) while it plays (playing and repeat clear, the position restarts), only the track's low byte written while it plays, the volume changed while it plays (the stream's frames
compared as a hash, golden.msu), control writes with the unused bits 3-7 set; the single resume slot (a resume point saved while playing is not saved, the point of one track replaced by another's, a point saved with repeat,
a point saved when the track had stopped at its end).
Results: WRAM $0500 on (status bytes, poll counts 16 bits each).
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-<n>.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *
s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def sel(n): o.wr(0x2004, n & 0xff); o.wr(0x2005, n >> 8)
# a) stop, continue
sel(1); o.wr(0x2007, 1); o.delay("a1", 100); o.wr(0x2007, 0); o.rd(0x2000); o.delay("a2", 60); o.rd(0x2000); o.wr(0x2007, 1); o.poll_play("a")
# b) a repeated play write, repeat switched on and off while playing
sel(1); o.wr(0x2007, 1); o.delay("b1", 40); o.wr(0x2007, 1); o.delay("b2", 40); o.rd(0x2000)
o.wr(0x2007, 3); o.rd(0x2000); o.delay("b3", 600); o.rd(0x2000); o.wr(0x2007, 1); o.rd(0x2000); o.poll_play("b")
# c) the same track selected while it plays
sel(1); o.wr(0x2007, 3); o.delay("c1", 60); sel(1); o.rd(0x2000); o.delay("c2", 60); o.rd(0x2000); o.wr(0x2007, 1); o.poll_play("c")
# d) a missing track selected while it plays
sel(1); o.wr(0x2007, 3); o.delay("d1", 60); sel(3); o.rd(0x2000); o.delay("d2", 100); o.wr(0x2007, 1); o.rd(0x2000); sel(1); o.rd(0x2000)
# e) only the low byte written while it plays
sel(1); o.wr(0x2007, 1); o.delay("e1", 60); o.wr(0x2004, 2); o.delay("e2", 40); o.rd(0x2000); o.poll_play("e")
# f) the volume changed while it plays
o.wr(0x2006, 255); sel(1); o.wr(0x2007, 1); o.delay("f1", 40); o.wr(0x2006, 100); o.delay("f2", 40); o.wr(0x2006, 7); o.poll_play("f")
# g) control writes with the unused bits set
sel(1); o.wr(0x2007, 0xfa); o.rd(0x2000); o.wr(0x2007, 0xf9); o.rd(0x2000); o.delay("g1", 40); o.wr(0x2007, 0x08); o.rd(0x2000); o.delay("g2", 40); o.rd(0x2000)
o.wr(0x2007, 0xf1); o.poll_play("g"); o.wr(0x2007, 0xf8); o.rd(0x2000)
# h) the resume slot
sel(1); o.wr(0x2007, 1); o.delay("h1", 100); o.wr(0x2007, 5); o.rd(0x2000); o.wr(0x2007, 4)       # play + resume bit saves nothing; then stop + resume saves
sel(2); o.wr(0x2007, 1); o.delay("h2", 40); o.wr(0x2007, 4)                                        # track 2's point replaces track 1's
sel(1); o.wr(0x2007, 1); o.poll_play("h3")                                                         # no point for track 1: the whole track
sel(2); o.wr(0x2007, 1); o.poll_play("h4")                                                         # track 2 resumes: shorter
sel(2); o.wr(0x2007, 1); o.poll_play("h5")                                                         # the point is gone
sel(1); o.wr(0x2007, 1); o.delay("h6", 80); o.wr(0x2007, 6); o.rd(0x2000)                          # stop + repeat + resume
sel(1); o.rd(0x2000); o.wr(0x2007, 1); o.poll_play("h7")                                           # resumed, repeat cleared by the select
sel(2); o.wr(0x2007, 1); o.poll_play("h8"); o.wr(0x2007, 4); sel(2); o.wr(0x2007, 1); o.poll_play("h9")   # saved at the end (offset 8): the whole track
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 CTL"), lcg(16, 0xccc), {1: pcm(30, 3, 81), 2: pcm(8, 0, 82)})
