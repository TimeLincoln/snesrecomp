"""Probe sa1_dma_mar (case of the execution-model row dma.sets_mar): the SA-1 reads ROM in a loop and counts its loop in I-RAM ($3000, word) while the S-CPU runs
general DMAs of 1024 bytes from different A-bus addresses; the S-CPU stores the counter before and after each DMA in WRAM ($7E:0200..). bsnes v115 sets cpu.r.mar = addressA
at every DMA transfer (cpu/dma.cpp:97) and the SA-1's ROM conflict test reads it (sa1/rom.cpp:1-7): the loop is slowed while the DMA's A-bus address is ROM ($00:8000, $C0:0000)
and not while it is WRAM ($7F:8000, $7E:2000) or $40:8000. Our own program (no game content). Usage: python3 gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
# the SA-1: reset vector -> its program at $00:9000, then released
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)
s.lda_imm(0x00); s.sta_abs(0x2200)
s.ldx_imm(0x2000); s.label('settle'); s.dex(); s.bne('settle')   # the SA-1 gets going
tests = [(0x7f, 0x8000), (0x00, 0x8000), (0xc0, 0x0000), (0x7e, 0x2000), (0x40, 0x8000)]
for i, (bank, addr) in enumerate(tests):
    s.rep(0x20); s.lda_abs(0x3000); s.sta_long(0x7e0200 + 4 * i); s.sep(0x20)
    s.lda_imm(0x00); s.sta_abs(0x2102); s.sta_abs(0x2103)
    s.lda_imm(0x00); s.sta_abs(0x4300); s.lda_imm(0x04); s.sta_abs(0x4301)
    s.lda_imm(addr & 0xff); s.sta_abs(0x4302); s.lda_imm(addr >> 8); s.sta_abs(0x4303); s.lda_imm(bank); s.sta_abs(0x4304)
    s.lda_imm(0x00); s.sta_abs(0x4305); s.lda_imm(0x04); s.sta_abs(0x4306)
    s.lda_imm(0x01); s.sta_abs(0x420b)
    s.rep(0x20); s.lda_abs(0x3000); s.sta_long(0x7e0202 + 4 * i); s.sep(0x20)
s.label('done'); s.bra('done')
s.label('vec'); s.rti()

a1 = Asm(org=0x9000)   # the SA-1's program: loop { 2 ROM reads; counter++ }
a1.sei(); a1.clc(); a1.xce(); a1.rep(0x20)
a1.label('lp'); a1.lda_abs(0x8000); a1.lda_abs(0x8002); a1.inc_abs(0x3000); a1.bra('lp')
rom = build_rom({0: s, 0x1000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 DMA MAR', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
