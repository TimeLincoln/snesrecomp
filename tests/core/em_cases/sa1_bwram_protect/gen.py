"""Probe sa1_bwram_protect (case of the row sa1_bwram_protect): the S-CPU writes distinct bytes to BW-RAM through bank $40 ($40:0000, $40:0100, $40:0200) while the write-protected
area register BWPA ($2228) is 0 (the first $100 bytes protected) and the S-CPU write enable SWEN ($2226) is clear, and stores the bytes read back in WRAM ($7E:0300..).
bsnes v115 sa1/bwram.cpp (write / writeCPU store at once) and sa1/io.cpp:215,221 (swen, bwp are stored, never read): every write lands, all three read back what was written.
An engine that gates the writes with BWPA drops the write to $40:0000. Our own program (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.stz_abs(0x2226)                                                  # SWEN clear
s.stz_abs(0x2228)                                                  # BWPA 0: the area below $100 is protected
for n, off in enumerate((0x0000, 0x0100, 0x0200)):
    s.lda_imm(0x11 * (n + 1)); s.sta_long(0x400000 | off)
for n, off in enumerate((0x0000, 0x0100, 0x0200)):
    s.lda_long(0x400000 | off); s.sta_long(0x7e0300 + n)
s.label('done'); s.bra('done')
s.label('vec'); s.rti()
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 BWRAM PROT', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
