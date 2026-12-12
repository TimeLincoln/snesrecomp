"""Probe msu1_track (case of the rows msu1_track_open, msu1_select and msu1_control, dev_msu1.h): a plain LoROM cart with a data file and these tracks: 0 (valid, 4 frames: opened at power-on),
1 (6 frames, loop point 2), 2 (a wrong header), 3 (5 bytes), 4 (none), 5 (4 frames, a loop point past the file's end), 6 (a header and no frames), 1025 (valid, 2 frames: a track number above 255).
Selects each and reads the status (the error flag, play and repeat), writes the control register with and without the error flag, play and repeat in every combination, writes only the track's low byte
without committing, and reselects a playing, repeating track.
Results: WRAM $0500 on.
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-<n>.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *

s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def sel(n): o.wr(0x2004, n & 0xff); o.wr(0x2005, n >> 8)
o.rd(0x2000)                       # power-on: track 0 opened (a valid file: no error)
sel(1); o.rd(0x2000)
o.wr(0x2007, 3); o.rd(0x2000)      # play + repeat
sel(1); o.rd(0x2000)               # reselect: playing and repeat cleared
o.wr(0x2007, 2); o.rd(0x2000)      # repeat without play: stored
o.wr(0x2007, 0); o.rd(0x2000)
o.wr(0x2007, 1); o.rd(0x2000)
sel(2); o.rd(0x2000); o.wr(0x2007, 1); o.rd(0x2000)   # a wrong header: error, the control write ignored
sel(3); o.rd(0x2000)               # shorter than the header
sel(4); o.rd(0x2000)               # missing
sel(5); o.rd(0x2000); o.wr(0x2007, 3); o.rd(0x2000)   # a loop point past the end
sel(6); o.rd(0x2000); o.wr(0x2007, 1); o.rd(0x2000)   # no frames: the first tick stops it
o.delay("d1", 200); o.rd(0x2000)
sel(1025); o.rd(0x2000)
o.wr(0x2004, 1); o.rd(0x2000)      # the low byte alone: nothing commits
o.wr(0x2005, 0); o.rd(0x2000)      # commit track 1
sel(0); o.rd(0x2000)
o.wr(0x2007, 5); o.rd(0x2000)      # play with a stray bit 2: play only
sel(0); o.wr(0x2007, 4); o.rd(0x2000)   # bit 2 alone: nothing playing
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 TRACK"), lcg(16, 0x777), {0: pcm(4, 0, 21), 1: pcm(6, 2, 22), 2: pcm(3, 0, 23, magic=b"MSU2"), 3: b"MSU1\x00", 5: pcm(4, 100, 24), 6: pcm(0, 0, 25), 1025: pcm(2, 0, 26)})
