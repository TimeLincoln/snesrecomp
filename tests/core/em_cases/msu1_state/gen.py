"""Probe msu1_state (case of the row msu1_state, dev_msu1.h): a plain LoROM cart with a data file and tracks 1 (30 frames, loop point 3) and 2 (12 frames).
Stage 1: volume $80, track 1 played for a while and stopped with repeat and the resume bit (control $06), the data port seeked to 5 and read three times; then the program reads the status and the data port in a loop
and folds them into WRAM $0500 / $0501 (about 4000 iterations). Stage 2 first plays on the stopped track from where it stopped (polls counted at WRAM $0530), then changes the registers: track 2 selected and played (12 frames), volume $30, the data port seeked to 9. Stage 3 selects track 1 again (the saved
resume point: it plays the frames left), counts the polls of the playing flag (WRAM $0520, 16 bits) and goes on folding.
The probe build saves its state after field 2 (FE2_SAVE_AFTER; the chip is stopped then, so the reference's save point inside the field, at the V-blank, and the core's at the field end see the same chip) and restores it after
field 7 (FE2_LOAD_AFTER): the registers, the files' positions and the clock come back to stage 1, so the fields after field 7 repeat the fields after field 2. The case's runner does the same with the core's save state.
Golden: MSU1G_ALL=1 FE2_SAVE_AFTER=2 FE2_LOAD_AFTER=7 refs/bsnes-probes/tools/msu1golden.sh tests/core/em_cases/msu1_state 14.
Results: WRAM $0500, $0501 (the folds), $0510 (the stage), $0520 and $0530 (the poll counts).
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc, probe.msu and probe-<n>.pcm beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *
s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def sel(n): o.wr(0x2004, n & 0xff); o.wr(0x2005, n >> 8)
def fold():
    s.lda_abs(0x2001); s.clc(); s.adc_abs(0x0500); s.sta_abs(0x0500)
    s.lda_abs(0x2000); s.eor_abs(0x0501); s.asl_a(); s.adc_imm(0); s.sta_abs(0x0501)
o.wr(0x2006, 0x80); sel(1); o.wr(0x2007, 1); o.delay("p", 200); o.wr(0x2007, 6)
for i, v in enumerate((5, 0, 0, 0)): o.wr(0x2000 + i, v)
for _ in range(3): s.lda_abs(0x2001)
s.ldx_imm(0)
s.label("st1"); fold(); s.inx(); s.cpx_imm(4000); s.bne("st1")
o.wr(0x0510, 2)
o.wr(0x2007, 1); o.at = 0x0530; o.poll_play("z")   # stage 2 first goes on with the stopped track 1 from its play offset (not restored: it would play from the first frame)
sel(2); o.wr(0x2006, 0x30); o.wr(0x2007, 1)
for i, v in enumerate((9, 0, 0, 0)): o.wr(0x2000 + i, v)
o.delay("q", 200)
o.wr(0x0510, 3)
sel(1); o.wr(0x2007, 1); o.at = 0x0520; o.poll_play("r")
s.label("st3"); fold(); s.bra("st3")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 STATE"), lcg(64, 0x123), {1: pcm(30, 3, 131), 2: pcm(12, 0, 132)})
