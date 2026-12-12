"""Probe msu1_reset (case of the row msu1_reset, dev_msu1.h): a plain LoROM cart with a data file and tracks 1 (20 frames), 2 (10 frames) and 3 (1 frame); no track 0.
The first boot (WRAM $0010 clear) sets the volume, seeks the data port and reads one byte, plays track 1 and stops it with the resume bit, selects track 2 and plays it with repeat, and spins. The console is reset
after field 3 (bsnes: System::power(reset = true), the reset button; the case's runner resets after field 3: FE2_RESET_AFTER=3 for the probe build, a soft reset for the core). WRAM stays, so the second boot (WRAM $0010 set)
finds out what the chip kept: the status (track 0 missing: the error flag; nothing playing, no repeat), a control write (ignored), the data port from offset 0, track 1 played to its end (the resume point is gone: the
whole track; the volume is 0 again), track 2 played, and the phase of the audio clock: track 3 played with k NOPs (k = 0 to 15) before the status read, as msu1_phase.
Golden: FE2_RESET_AFTER=3 refs/bsnes-probes/tools/msu1golden.sh tests/core/em_cases/msu1_reset 12 (the stream summary counts the frames since the reset).
Results: WRAM $0600 on (the second boot's reads, poll counts 16 bits each).
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-<n>.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *
s = Asm(org=0x8000)
s.label("reset"); init_native(s)
s.lda_abs(0x0010); s.beq("boot1"); s.jmp("boot2")
s.label("boot1")
o = Out(s, 0x0500)
def sel(o, n): o.wr(0x2004, n & 0xff); o.wr(0x2005, n >> 8)
s.lda_imm(1); s.sta_abs(0x0010)
o.wr(0x2006, 0x77)
for i, v in enumerate((5, 0, 0, 0)): o.wr(0x2000 + i, v)
o.rd(0x2001)
sel(o, 1); o.wr(0x2007, 1); o.delay("a", 100); o.wr(0x2007, 4)
sel(o, 2); o.wr(0x2007, 3)
s.label("spin1"); s.bra("spin1")
s.label("boot2")
o = Out(s, 0x0600)
o.rd(0x2000); o.wr(0x2007, 1); o.rd(0x2000)
for _ in range(3): o.rd(0x2001)
sel(o, 1); o.wr(0x2007, 1); o.poll_play("x1"); o.rd(0x2000)
sel(o, 2); o.wr(0x2007, 1); o.poll_play("x2")
def wait(tag):
    s.label(tag + "_w"); s.lda_abs(0x2000); s.and_imm(0x10); s.bne(tag + "_w")
sel(o, 3)
for k in range(16):
    s.lda_imm(1); s.sta_abs(0x2007)
    for _ in range(k): s.nop()
    o.rd(0x2000)
    wait("c%d" % k)
s.label("spin2"); s.bra("spin2")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 RESET"), lcg(16, 0xfff), {1: pcm(20, 0, 121), 2: pcm(10, 0, 122), 3: pcm(1, 0, 123)})
