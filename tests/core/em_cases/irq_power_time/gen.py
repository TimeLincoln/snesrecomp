"""Probe irq_power_time (case of the row irq_power_time, dev_scpu.h): the S-CPU enables the V-IRQ, the H-IRQ and both ($4200 = $20, $10, $30) one after the other, each for
about seven fields, never writing $4207-$420A. The IRQ handler reads $4211 and counts into WRAM $0400; the main code copies the count after each phase to $0402 / $0404 / $0406.
The compare registers' power-on values decide whether an IRQ ever occurs (bsnes v115 sfc/cpu/cpu.hpp:149-150: none does). Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.stz_abs(0x0400)
s.lda_imm(0x0f); s.sta_abs(0x2100)
s.cli()
for i, mode in enumerate((0x20, 0x10, 0x30)):
    s.lda_imm(mode); s.sta_abs(0x4200)
    s.ldx_imm(0xffff); s.label('d%d' % i); s.dex(); s.bne('d%d' % i)
    s.stz_abs(0x4200)
    s.lda_abs(0x0400); s.sta_abs(0x0402 + 2 * i)
s.label('done'); s.bra('done')
s.label('irq'); s.pha(); s.lda_abs(0x4211); s.inc_abs(0x0400); s.pla(); s.rti()
s.label('vec'); s.rti()
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['irq']}, title='IRQ POWER TIME', map_mode=0x20, cart_type=0x00, rom_kb=32, ram_kb=0)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
