"""Probe ppu_field_sync (row ppu_field_at_sync): the S-CPU reads $213F in a tight loop (LDA $213F ; BRA) for six fields. bsnes v115 ppu-fast/io.cpp:177 ORs the PPU
counter's field() into bit 7; the PPU thread runs whole steps (ppu-fast/ppu.cpp main) and a register read synchronizes it first (cpu/memory.cpp), so the reads after the
start of a field's last line see the next field's flag. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
tools = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools')
sys.path.insert(0, tools)
from snesasm import Asm, build_rom, init_native
a = Asm()
a.label('reset'); init_native(a)
a.label('loop'); a.lda_abs(0x213f); a.bra('loop')
a.label('vec'); a.rti()
open(os.path.join(here, 'probe.sfc'), 'wb').write(build_rom({0: a}, {'reset': a.labels['reset'], 'nmi': a.labels['vec'], 'irq': a.labels['vec']}, title='PPU FIELD SYNC'))
