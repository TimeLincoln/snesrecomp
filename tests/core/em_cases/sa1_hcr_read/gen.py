"""Probe sa1_hcr_read (structural case of the row sa1_hcr_at_read, no row of its own): the SA-1 reads its latched H-counter ($2302, HCR) at 64 phases (t NOPs, t = 0..7, then LDA $2302 -- the read
latches the counters -- and STA to I-RAM $0200 + t; 8 times through) and the S-CPU copies the bytes to WRAM ($7E:0300..). bsnes v115 sa1/memory.cpp read(): the cycle's step() runs before
readIOSA1, and sa1/io.cpp:44-49 latches status.hcounter >> 2 then: the dot count at the end of the read's cycle, inside the instruction. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
N = 64
s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)      # CRV = $9000
s.lda_imm(0x00); s.sta_abs(0x2200)                                          # release the SA-1
s.ldx_imm(0x600); s.label('dly'); s.dex(); s.bne('dly')
s.ldx_imm(0); s.label('cp'); s.lda_absx(0x3200); s.sta_longx(0x7e0300); s.inx(); s.cpx_imm(N); s.bne('cp')
s.label('done'); s.bra('done')
s.label('vec'); s.rti()
a1 = Asm(org=0x9000)
a1.sei(); a1.clc(); a1.xce(); a1.sep(0x30)
for i in range(N):
    for _ in range(i % 8): a1.nop()
    a1.lda_abs(0x2302); a1.sta_abs(0x0200 + i)
a1.label('lp'); a1.bra('lp')
rom = build_rom({0: s, 0x1000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 HCR READ', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
