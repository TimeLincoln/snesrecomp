"""Probe sa1_vector_override_bank (case of the row sa1_vector_override_bank0_only): the S-CPU sets the SA-1's S-CPU NMI / IRQ vector registers (the SA-1 writes SNV $220C-D, SIV $220E-F and
selects them in SCNT $2209 bits 4 and 6), then reads the vector bytes ($FFEA/B, $FFEE/F) through banks $00 and $80 and stores them in WRAM ($7E:0300..).
bsnes v115 sa1/rom.cpp:20-26 readCPU overrides only the translated address $7FEA-$7FEF (bank $00; the bus mask 0x408000 keeps banks $80-$BF apart at $2xxxxx): a bank $80 read is
ROM. Our own program (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)      # the SA-1's reset vector $00:9000; it writes the registers (SCNT, SNV, SIV are its own)
s.lda_imm(0x00); s.sta_abs(0x2200)
s.ldx_imm(0x100); s.label('dly'); s.dex(); s.bne('dly')
n = 0
for bank in (0x00, 0x80, 0x01, 0x81):
    for off in (0xffea, 0xffeb, 0xffee, 0xffef, 0xffe0):
        s.lda_long((bank << 16) | off); s.sta_long(0x7e0300 + n); n += 1
s.label('done'); s.bra('done')
s.label('vec'); s.rti()
a1 = Asm(org=0x9000)
a1.sei(); a1.clc(); a1.xce(); a1.sep(0x20)
for reg, v in ((0x220c, 0x34), (0x220d, 0x12), (0x220e, 0x78), (0x220f, 0x56), (0x2209, 0x50)):
    a1.lda_imm(v); a1.sta_abs(reg)
a1.label('lp'); a1.bra('lp')
rom = build_rom({0: s, 0x1000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 VEC BANK', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
