"""Probe dma_wait_cycle (case of the execution-model row dma.preempts_wait_cycle): the S-CPU sleeps in WAI at a slow ROM address ($00:8xxx, 8-clock bus cycles) and wakes at
each vblank's NMI, while HDMA channel 0 (mode 0, to $2104, 127 lines) runs every line. Every HDMA halt lands in a WAI wait cycle. bsnes v115 CPU::instructionWait runs idle()
(clockCount 6) for each wait cycle and the HDMA's tail rounds the halt to a multiple of that cycle (cpu/timing.cpp:178-181 step(clockCount - counter.dma % clockCount)); the
wait cycles' gaps are 42 / 36 clocks where a tail rounded to the instruction fetch (8 clocks) gives 40. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x00); s.sta_abs(0x4300); s.lda_imm(0x04); s.sta_abs(0x4301)
s.lda_imm(0x00); s.sta_abs(0x4302); s.lda_imm(0xa0); s.sta_abs(0x4303); s.lda_imm(0x00); s.sta_abs(0x4304)
s.lda_imm(0x01); s.sta_abs(0x420c)
s.lda_imm(0x80); s.sta_abs(0x4200)
s.cli()
s.label('lp'); s.db(0xcb); s.inc_abs(0x0300); s.bra('lp')      # WAI; INC $0300
s.label('nmi'); s.rti()
table = bytes([0xff]) + bytes([0x55] * 127) + bytes([0x00])
rom = build_rom({0: s, 0x2000: table}, {'reset': s.labels['reset'], 'nmi': s.labels['nmi'], 'irq': s.labels['nmi']}, title='DMA WAIT CYCLE', map_mode=0x20, cart_type=0x00, rom_kb=32)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
