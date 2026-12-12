"""Probe msu1_phase (case of the row msu1_tick_phase, dev_msu1.h): a plain LoROM cart with a data file and track 1 (one frame) and track 2 (two frames).
Plays track 1 and reads the status after k NOPs (k = 0 to 63), each play started after the previous one's flag cleared (the first right after power-on): the playing flag clears at the end tick, two ticks of the 44,100 Hz
clock after the play write at the earliest, so the k at which it reads clear gives the tick's phase against the S-CPU's clock to the NOP's 16 master clocks; then the same with track 2 (three ticks) and k = 0 to 63 step 3
and with the play written one instruction after a status read.
Results: WRAM $0500 on (the status bytes).
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-<n>.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *
s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def sel(n): o.wr(0x2004, n & 0xff); o.wr(0x2005, n >> 8)
def wait(tag):
    s.ldx_imm(0); s.label(tag + "_w"); s.lda_abs(0x2000); s.and_imm(0x10); s.bne(tag + "_w")
sel(1)
for k in range(64):
    s.lda_imm(1); s.sta_abs(0x2007)
    for _ in range(k): s.nop()
    o.rd(0x2000)
    wait("a%d" % k)
sel(2)
for k in range(0, 64, 3):
    s.lda_imm(1); s.sta_abs(0x2007)
    for _ in range(k): s.nop()
    o.rd(0x2000)
    wait("b%d" % k)
sel(1)
for k in range(0, 24):
    s.lda_abs(0x2000)
    s.lda_imm(1); s.sta_abs(0x2007)
    for _ in range(k): s.nop()
    o.rd(0x2000)
    wait("c%d" % k)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 PHASE"), lcg(16, 0xddd), {1: pcm(1, 0, 91), 2: pcm(2, 0, 92)})
