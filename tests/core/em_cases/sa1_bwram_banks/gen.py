"""Probe sa1_bwram_banks (case of the row sa1_bwram_banks): the SA-1 writes $55 to BW-RAM through $40:0000, reads $50:0000 (a bank past the $40-$4F linear window), writes $77 to $50:0001 and
reads $40:0001, storing what it read in I-RAM ($50, $51); it times a run of reads of $50:0000 and $40:0000 against the S-CPU's code (the S-CPU stores the I-RAM bytes and a counter
the SA-1 increments after each pair in WRAM). bsnes v115 sa1/memory.cpp:30-31 and :80-81 decode BW-RAM as (address & 0xf00000) == 0x400000: a read of $50:0000 returns the bus value (the
last byte read: the operand's bank byte $50) in one cycle, a write to $50:0001 is dropped. An engine that maps $40-$5F reads $55 and stores $77. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)      # CRV = $9000
s.lda_imm(0x00); s.sta_abs(0x2200)                                          # release the SA-1
s.label('poll')                                                             # one copy of the SA-1's counter and bytes per pass: the SA-1's progress against the S-CPU's clock
s.lda_abs(0x3052); s.sta_long(0x7e0302)
s.lda_abs(0x3050); s.sta_long(0x7e0300); s.lda_abs(0x3051); s.sta_long(0x7e0301)
s.bra('poll')
s.label('vec'); s.rti()
a1 = Asm(org=0x9000)
a1.sei(); a1.clc(); a1.xce(); a1.sep(0x30)
a1.lda_imm(0x55); a1.sta_long(0x400000)
a1.lda_long(0x500000); a1.sta_abs(0x0050)
a1.lda_imm(0x77); a1.sta_long(0x500001)
a1.lda_long(0x400001); a1.sta_abs(0x0051)
a1.label('lp')
for _ in range(8):
    a1.lda_long(0x500000); a1.lda_long(0x400000)
a1.inc_abs(0x0052)
a1.bra('lp')
rom = build_rom({0: s, 0x1000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 BWRAM BANKS', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
