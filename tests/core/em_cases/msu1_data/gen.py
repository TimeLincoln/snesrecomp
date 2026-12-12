"""Probe msu1_data (case of the row msu1_data_port, dev_msu1.h): a plain LoROM cart with a data file of 64 bytes (probe.msu) and no track.
Seeks and reads the data port: the start, inside, the last bytes and past them (a read at the end returns 0 and does not advance, a seek past the end stops at the end), a partial seek address
written without the committing $2003 (the next read continues where it was), a read right after the commit, and DMAs from the port (A-bus $2001, fixed) into WRAM, one across the end of the file.
Results: WRAM $0500 on (the reads), $1000 on (the DMAs).
Our own program and data (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc and probe.msu beside this file."""
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, ".."))
from msu1lib import *

s = Asm(org=0x8000)
s.label("reset"); init_native(s)
o = Out(s)
def seek(a):
    for i in range(4): o.wr(0x2000 + i, (a >> (8 * i)) & 0xff)
def reads(n):
    for _ in range(n): o.rd(0x2001)
seek(0); reads(6); o.rd(0x2000)
seek(10); reads(3)
seek(61); reads(6)       # the last three bytes, then the end: 0 each, no advance
seek(64); reads(2)       # exactly the end
seek(0x01000000); reads(2); o.rd(0x2000)   # far past the end: stops at the end
seek(3); reads(2)
o.wr(0x2000, 20)         # only the low byte of a new address: no commit
reads(2)
o.wr(0x2003, 0)          # the commit: the address is now 20 (the high bytes were 3's: 0)
reads(3)
seek(0x00010000 | 7); reads(1)   # a seek address with a byte above the file's size, then back
seek(5); o.rd(0x2001); o.wr(0x2003, 0); o.rd(0x2001)   # recommit the same address
def dma(src, size, dst):
    s.lda_imm(dst & 0xff); s.sta_abs(0x2181); s.lda_imm((dst >> 8) & 0xff); s.sta_abs(0x2182); s.lda_imm(0); s.sta_abs(0x2183)
    s.lda_imm(0x08); s.sta_abs(0x4300); s.lda_imm(0x80); s.sta_abs(0x4301)
    s.lda_imm(0x01); s.sta_abs(0x4302); s.lda_imm(0x20); s.sta_abs(0x4303); s.lda_imm(0); s.sta_abs(0x4304)
    s.lda_imm(size & 0xff); s.sta_abs(0x4305); s.lda_imm(size >> 8); s.sta_abs(0x4306)
    s.lda_imm(1); s.sta_abs(0x420b)
seek(0); dma(0x2001, 8, 0x1000)
seek(56); dma(0x2001, 16, 0x1010)
o.rd(0x2001)
s.label("done"); s.bra("done")
s.label("vec"); s.rti()
finish(os.path.dirname(os.path.abspath(__file__)), rom(s, "MSU1 DATA"), lcg(64, 0x4321), {})
