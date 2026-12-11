"""Probe ppu_obj_over (case of the row ppu_obj_over_vblank): 40 sprites on one line (more than the 32 a line holds: sprite range-over) with the display on, and the S-CPU reading
$213E (STAT77: bit 6 range over, bit 7 time over) in a tight loop (LDA $213E ; BRA) for six fields. bsnes v115 ppu-fast/ppu.cpp caches each line (Line::cache) and renders the
cached lines when the V-blank line starts (cpu/timing.cpp step: vcounter == vdisp; Line::flush; object.cpp:95 sets io.obj.rangeOver), io.cpp:169 reads it, ppu.cpp:119 clears it at vcounter 0: the flag reads 0 from line 0 to the line before it
and set from the V-blank line; an engine that sets it as each line is evaluated reads it set from the first line that has the sprites.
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
a.lda_imm(0x10); a.sta_abs(0x212c)                                 # objects on the main screen
a.lda_imm(0x0f); a.sta_abs(0x2100)                                 # display on, full brightness
a.label('loop'); a.lda_abs(0x213e); a.bra('loop')
a.label('vec'); a.rti()
open(os.path.join(here, 'probe.sfc'), 'wb').write(build_rom({0: a}, {'reset': a.labels['reset'], 'nmi': a.labels['vec'], 'irq': a.labels['vec']}, title='PPU OBJ OVER'))
