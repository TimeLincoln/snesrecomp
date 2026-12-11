"""Probe ppu_obj_layer (case of the row ppu_obj_over_layer): 40 sprites on one line (more than the 32 a line holds: sprite range-over) with the display on, and the S-CPU reading
$213E (STAT77: bit 6 range over, bit 7 time over) in a tight loop (LDA $213E ; BRA) for six fields. bsnes v115 ppu-fast/object.cpp:2 renderObject returns at once when the object layer is enabled on neither screen ($212C / $212D bit 4), before the range / time-over
evaluation (object.cpp:95-96): with both clear the flags never set and $213E reads $01 all the time; an engine that evaluates every displayed line reads bit 6 set.
Our own program (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
tools = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools')
sys.path.insert(0, tools)
from snesasm import Asm, build_rom, init_native
a = Asm()
a.label('reset'); init_native(a)
a.stz_abs(0x2102); a.stz_abs(0x2103)                               # OAM address 0
a.stz_abs(0x2101)                                                  # 8x8 / 16x16 sprites, tile base 0
a.lda_imm(0x00); a.sta_abs(0x0000)
a.ldx_imm(40)
a.label('l1')                                                      # sprites 0..39: X = 6 n, Y = $40 (one scanline band)
a.lda_abs(0x0000); a.sta_abs(0x2104); a.lda_imm(0x40); a.sta_abs(0x2104); a.stz_abs(0x2104); a.stz_abs(0x2104)
a.lda_abs(0x0000); a.clc(); a.adc_imm(6); a.sta_abs(0x0000)
a.dex(); a.bne('l1')
a.ldx_imm(88)
a.label('l2')                                                      # sprites 40..127: below the picture (Y = $F8)
a.stz_abs(0x2104); a.lda_imm(0xf8); a.sta_abs(0x2104); a.stz_abs(0x2104); a.stz_abs(0x2104)
a.dex(); a.bne('l2')
a.ldx_imm(32)
a.label('l3'); a.stz_abs(0x2104); a.dex(); a.bne('l3')             # the high table: all small, X bit 8 clear
a.stz_abs(0x212c); a.stz_abs(0x212d)                               # the object layer on neither screen
a.lda_imm(0x0f); a.sta_abs(0x2100)                                 # display on, full brightness
a.label('loop'); a.lda_abs(0x213e); a.bra('loop')
a.label('vec'); a.rti()
open(os.path.join(here, 'probe.sfc'), 'wb').write(build_rom({0: a}, {'reset': a.labels['reset'], 'nmi': a.labels['vec'], 'irq': a.labels['vec']}, title='PPU OBJ LAYER'))
