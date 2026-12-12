"""Probe msu1_loop (case of the rows msu1_loop_offset and msu1_partial_frame, dev_msu1.h): a plain LoROM cart with a data file and tracks of 6 frames whose loop point field is 6 (the offset lies at the end of the file),
5 (the last frame), 7 (past the end), 0x40000000, 0x3fffffff, 0x3ffffffe and 0xffffffff (the offset 8 + 4 * field kept in 32 bits: 8, 4, 0, 4), 0 and 1; and tracks of 3 frames with 2, 3 and 1 bytes after them (a partial last frame),
and of 3 frames with 2 bytes and a loop point of 1.
Each looping track plays with repeat for a fixed delay, the status is read, the track is stopped and the status read again (the stream's frames compared as a hash, golden.msu); each partial track plays without repeat and the
polls of the playing flag until it clears are counted.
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
loops = [1, 2, 3, 4, 5, 6, 7, 12, 13]
for n in loops:
    sel(n); o.wr(0x2007, 3); o.delay("l%d" % n, 300); o.rd(0x2000); o.wr(0x2007, 0); o.rd(0x2000)
for n in (8, 9, 10):
    sel(n); o.wr(0x2007, 1); o.poll_play("q%d" % n); o.rd(0x2000)
sel(11); o.wr(0x2007, 3); o.delay("l11", 300); o.rd(0x2000); o.wr(0x2007, 0)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
tracks = {1: pcm(6, 6, 61), 2: pcm(6, 5, 62), 3: pcm(6, 7, 63), 4: pcm(6, 0x40000000, 64), 5: pcm(6, 0x3fffffff, 65), 6: pcm(6, 0x3ffffffe, 66), 7: pcm(6, 0xffffffff, 67),
          8: pcm(3, 0, 68) + b"\x11\x22", 9: pcm(3, 0, 69) + b"\x33\x44\x55", 10: pcm(3, 0, 70) + b"\x66", 11: pcm(3, 1, 71) + b"\x77\x88", 12: pcm(6, 0, 72), 13: pcm(6, 1, 73)}
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 LOOP"), lcg(16, 0xbbb), tracks)
