"""Probe msu1_regs (case of the rows msu1_id_status and msu1_busy, dev_msu1.h): a plain LoROM cart with a data file (probe.msu, 16 bytes) and one track (probe-1.pcm, 3 frames), no track 0.
Reads $2000-$2007 of banks $00 and $80 at power-on (no track 0: the error flag), selects the missing track 3 and writes the control register (ignored with the error flag), writes the seek registers and
the volume and reads the status again, selects track 1 and plays it (status right after each write: no busy flag, the state is the access's).
Results: WRAM $0500 on.
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-1.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *

s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
for n in range(8): o.rd(0x2000 + n)
for n in range(8): o.rd(0x2000 + n, 0x80)
o.wr(0x2004, 3); o.wr(0x2005, 0)      # a missing track
o.rd(0x2000); o.wr(0x2007, 1); o.rd(0x2000); o.wr(0x2007, 3); o.rd(0x2000)   # the control register with the error flag set
for n in range(4): o.wr(0x2000 + n, 0x10 + n)   # the seek registers
o.rd(0x2000); o.rd(0x2001)
o.wr(0x2006, 0x55); o.rd(0x2000)
o.wr(0x2004, 1); o.wr(0x2005, 0); o.rd(0x2000)   # a valid track: the error flag clears, nothing busy
o.wr(0x2007, 3); o.rd(0x2000); o.rd(0x2000)     # play and repeat
o.wr(0x2007, 0); o.rd(0x2000)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 REGS"), lcg(16, 0x1234), {1: pcm(3, 0, 11)})
