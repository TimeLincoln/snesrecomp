"""Probe halt_age_prefix (case of the execution-model row scpu.halt_age_from_due): the S-CPU (D = $3000) loops `STA $8A; BCC +2; INC $8B; INX; DEY; BNE` in ROM
(bus cycles 8 clocks, the INC's read and write in I-RAM, which the SA-1 shares) while HDMA channel 0 (mode 0, to $2104, 127 lines) requests a halt every line; the SA-1 loops
reading ROM and counting in I-RAM. The loop is 198-238 clocks long, so over the lines the request falls at every phase of every cycle, among them the first step of the
cycle before the INC's read of I-RAM. bsnes v115 sets hdmaPending at the step end where hcounter >= 1104 (cpu/timing.cpp:76-85), dmaEdge sets dmaActive at the next cycle's start and
the DMA runs at the one after (:161-193), whatever the SA-1 synchronization does with the S-CPU's accesses. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x00); s.sta_abs(0x4300); s.lda_imm(0x04); s.sta_abs(0x4301)
s.lda_imm(0x00); s.sta_abs(0x4302); s.lda_imm(0xa0); s.sta_abs(0x4303); s.lda_imm(0x00); s.sta_abs(0x4304)
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)      # the SA-1's reset vector $00:9000
s.lda_imm(0x00); s.sta_abs(0x2200)                                           # released
s.ldx_imm(0x2000); s.label('settle'); s.dex(); s.bne('settle')
s.lda_imm(0x01); s.sta_abs(0x420c)
s.rep(0x20); s.lda_imm(0x3000); s.tcd(); s.sep(0x20)                         # D = $3000
s.sec(); s.ldx_imm(0x0000); s.ldy_imm(0xffff)
s.label('lp'); s.sta_dp(0x8a); s.db(0x90, 0x02); s.db(0xe6, 0x8b); s.inx(); s.dey(); s.bne('lp')
s.label('done'); s.bra('done')
s.label('vec'); s.rti()

a1 = Asm(org=0x9000)
a1.sei(); a1.clc(); a1.xce(); a1.rep(0x20)
a1.label('lp'); a1.lda_abs(0x8000); a1.inc_abs(0x3010); a1.bra('lp')
table = bytes([0xff]) + bytes([0x55] * 127) + bytes([0x00])
rom = build_rom({0: s, 0x1000: a1, 0x2000: table}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='HALT AGE PREFIX', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
