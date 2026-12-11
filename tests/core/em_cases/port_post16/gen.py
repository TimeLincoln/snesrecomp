"""Probe port_post16 (case of the execution-model row post_data): each NMI waits for the auto-joypad read, stores $4218 / $4219, latches the ports and stores 20 reads of $4016 (16 bits, then the reads past them: bsnes v115 gamepad.cpp:7 returns 1).
Our own program (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.rep(0x10); s.ldx_imm(0); s.stx_abs(0x0200)
s.lda_imm(0x81); s.sta_abs(0x4200); s.cli()
s.label('done'); s.bra('done')
s.label('nmi'); s.sep(0x20)
s.label('bw'); s.lda_abs(0x4212); s.lsr_a(); s.bcs('bw')
s.ldx_abs(0x0200)
def store(addr):
    s.lda_abs(addr); s.sta_absx(0x0300); s.inx()
def strobe(v):
    s.lda_imm(v); s.sta_abs(0x4016)
store(0x4218); store(0x4219)
strobe(1); strobe(0)
for i in range(20): store(0x4016)
s.stx_abs(0x0200); s.rti()
s.label('vec'); s.rti()
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['nmi'], 'irq': s.labels['vec']}, title='PORT POST16', map_mode=0x20, cart_type=0x00, rom_kb=32)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
