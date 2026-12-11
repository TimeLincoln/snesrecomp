"""Probe port_live_b (case of the execution-model row live_b): the automatic read is off; each NMI writes the latch line high and reads $4016 (B as it is now while the line is high: bsnes v115 gamepad.cpp:8), lowers the line (the buttons are taken) and reads $4016 twice (B as taken, then Y). input.txt toggles B and Y from field to field, so a read with the line high differs from the buttons taken at the previous field's latch.
Our own program (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.rep(0x10); s.ldx_imm(0); s.stx_abs(0x0200)
s.lda_imm(0x80); s.sta_abs(0x4200); s.cli()
s.label('done'); s.bra('done')
s.label('nmi'); s.sep(0x20)
s.label('bw'); s.lda_abs(0x4212); s.lsr_a(); s.bcs('bw')
s.ldx_abs(0x0200)
def store(addr):
    s.lda_abs(addr); s.sta_absx(0x0300); s.inx()
def strobe(v):
    s.lda_imm(v); s.sta_abs(0x4016)
strobe(1); store(0x4016)
store(0x4016)
strobe(0); store(0x4016); store(0x4016)
s.stx_abs(0x0200); s.rti()
s.label('vec'); s.rti()
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['nmi'], 'irq': s.labels['vec']}, title='PORT LIVE B', map_mode=0x20, cart_type=0x00, rom_kb=32)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
