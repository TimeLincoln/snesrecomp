"""Probe mosaic_counter (case of the PPU behavior: bsnes ppu-fast's vertical mosaic counter, sfc/ppu-fast/ppu.cpp:90-96, io.cpp:251-260, background.cpp:31).
BG1 (mode 0, 2bpp, pseudo-random tiles) with the mosaic register written in each NMI (the frame's initial value) and by up to two V-IRQs per frame (line, value):
  e0  size 6 on from the start            e1  off, then on at line 40 (mid-frame enable reloads the counter)
  e2  size 6 on, size 4 at line 50, size 10 at line 100 (size changes keep the counter)
  e3  size 6 on, off at line 60, size 8 on at line 110       e4  off, size 8 on at line 20       e5  size 8 on
The block rows start at line 1 (the counter is reloaded to size + 1 at line 1 and stepped at every line's render point), not at multiples of the size.
The pic of each field is the golden. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x80); s.sta_abs(0x2115)
# CGRAM: 8 colors
s.stz_abs(0x2121); s.ldx_imm(0)
s.label('cg'); s.lda_absx('cgtab'); s.sta_abs(0x2122); s.inx(); s.cpx_imm(8); s.bne('cg')
# tilemap at VRAM 0: entry n = tile n & 255
s.stz_abs(0x2116); s.stz_abs(0x2117); s.ldx_imm(0)
s.label('tm'); s.txa(); s.sta_abs(0x2118); s.stz_abs(0x2119); s.inx(); s.cpx_imm(1024); s.bne('tm')
# tile data at VRAM $2000: 2048 words of an LCG
s.stz_abs(0x2116); s.lda_imm(0x20); s.sta_abs(0x2117)
s.rep(0x20); s.lda_imm(0x1234); s.ldx_imm(0)
s.label('td'); s.sta_dp(0x20); s.asl_a(); s.asl_a(); s.clc(); s.adc_dp(0x20); s.clc(); s.adc_imm(0x3711); s.sta_abs(0x2118); s.inx(); s.cpx_imm(2048); s.bne('td')
s.sep(0x20)
s.stz_abs(0x2105); s.stz_abs(0x2107); s.lda_imm(0x02); s.sta_abs(0x210b); s.lda_imm(0x01); s.sta_abs(0x212c); s.stz_abs(0x2106)
s.rep(0x10); s.ldx_imm(0); s.stx_abs(0x0201)
s.lda_imm(0x0f); s.sta_abs(0x2100); s.lda_imm(0x80); s.sta_abs(0x4200); s.cli()
s.label('main'); s.bra('main')
s.label('nmi'); s.sep(0x20); s.rep(0x10); s.lda_abs(0x4210)
s.ldx_abs(0x0201)
s.lda_absx('ev'); s.sta_abs(0x2106); s.inx()
s.lda_absx('ev'); s.sta_abs(0x0210); s.inx()
s.lda_absx('ev'); s.sta_abs(0x0211); s.inx()
s.lda_absx('ev'); s.sta_abs(0x0212); s.inx()
s.lda_absx('ev'); s.sta_abs(0x0213); s.inx(); s.stx_abs(0x0201)
s.lda_abs(0x0210); s.beq('nirq')
s.sta_abs(0x4209); s.stz_abs(0x420a); s.lda_imm(0xa0); s.sta_abs(0x4200); s.rti()
s.label('nirq'); s.lda_imm(0x80); s.sta_abs(0x4200); s.rti()
s.label('irq'); s.sep(0x20); s.lda_abs(0x4211)
s.lda_abs(0x0211); s.sta_abs(0x2106)
s.lda_abs(0x0212); s.beq('off')
s.sta_abs(0x4209); s.stz_abs(0x420a); s.lda_abs(0x0213); s.sta_abs(0x0211); s.stz_abs(0x0212); s.rti()
s.label('off'); s.lda_imm(0x80); s.sta_abs(0x4200); s.rti()
s.label('cgtab'); s.db(0x00, 0x00, 0x00, 0x7c, 0xe0, 0x03, 0x1f, 0x00, 0xff, 0x7f)
s.label('ev')
for e in [(0x51, 0, 0, 0, 0),             # entry n is written by the NMI that ends field n + 1 and shows in field n + 2
          (0x50, 40, 0x51, 0, 0),
          (0x51, 50, 0x31, 100, 0x91),
          (0x51, 60, 0x50, 110, 0x71),
          (0x50, 20, 0x71, 0, 0),
          (0x71, 0, 0, 0, 0),
          (0x71, 0, 0, 0, 0), (0x71, 0, 0, 0, 0)]:
    s.db(*e)
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['nmi'], 'irq': s.labels['irq']}, title='MOSAIC COUNTER', map_mode=0x20, cart_type=0x00, rom_kb=32)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
