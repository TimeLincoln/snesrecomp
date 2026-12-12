"""Probe scpu_state (structural case of the S-CPU state load: the first cycle after a load has gap 0; the program is the pad_dpad probe with its input script): each NMI waits for the auto-joypad read to finish ($4212 bit 0) and stores $4218 / $4219 (the
pad in port 1) in WRAM $0300 + 2 * n. input.txt presses opposite D-pad directions together in some fields (LEFT+RIGHT, UP+DOWN, all four with other buttons).
bsnes v115 Gamepad::data() (sfc/controller/gamepad/gamepad.cpp:11-30) reads up & !down, down & !up, left & !right, right & !left: opposite directions pressed together
both read 0 (the D-pad physically prevents it). Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.rep(0x30); s.ldx_imm(0); s.stx_abs(0x0200); s.sep(0x20)
s.lda_imm(0x81); s.sta_abs(0x4200); s.cli()
s.label('done'); s.bra('done')
s.label('nmi'); s.sep(0x20); s.label('bw'); s.lda_abs(0x4212); s.lsr_a(); s.bcs('bw')
s.rep(0x30); s.ldx_abs(0x0200); s.lda_abs(0x4218); s.sta_absx(0x0300); s.inx(); s.inx(); s.stx_abs(0x0200); s.sep(0x20); s.rti()
s.label('vec'); s.rti()
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['nmi'], 'irq': s.labels['vec']}, title='SCPU STATE', map_mode=0x20, cart_type=0x00, rom_kb=32)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
