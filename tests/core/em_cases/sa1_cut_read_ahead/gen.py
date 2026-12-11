"""Probe sa1_cut_read_ahead (case of the row sa1_catchup_edge, em_model.h, and of the SA-1 cut): the SA-1 loops `INC $3020; MVN $00,$00; BRA` in ROM (X=$3050, Y=$3060, A=0: the MVN reads
$3050 in its 4th cycle, writes $3060 in its 5th, and has two internal cycles after them). The S-CPU (running from WRAM) makes 128 trials: trial i waits for the SA-1's counter $3020
to move, runs a filler (i % 16 NOPs, i // 16 reads of $2100), writes the value i + 1 to $3050 (a write into the SA-1's space: a catch-up of the SA-1 at the write's clock), waits for the
counter to move twice more and stores $3060 (the byte the MVN copied) into WRAM ($0400 + i). A write that lands after the MVN's read cycle but before the MVN's end must not reach
that read: the SA-1's instruction cut at the write's clock keeps the value its prefix read. bsnes v115 (sa1/memory.cpp: a cycle's step() runs before its access; sa1/sa1.cpp SA1::step
yields to the S-CPU when its clock >= 0) states which reads see the write. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 128

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
for t in range(NTRIAL):
    w.lda_abs(0x3020)
    w.label('w%d' % t); w.cmp_abs(0x3020); w.beq('w%d' % t)                  # the SA-1's loop counter moved: the loop's phase is known
    for _ in range(t % 16): w.nop()
    for _ in range(t // 16): w.lda_abs(0x2100)
    w.lda_imm(t + 1); w.sta_abs(0x3050)
    for k in range(2):
        w.lda_abs(0x3020)
        w.label('x%d_%d' % (t, k)); w.cmp_abs(0x3020); w.beq('x%d_%d' % (t, k))
    w.lda_abs(0x3060); w.sta_abs(0x0400 + t)
w.label('done'); w.bra('done')
wcode = w.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0xb0); s.sta_abs(0x2204)      # the SA-1's reset vector $00:B000
s.lda_imm(0x00); s.sta_abs(0x2200)                                           # released
s.ldx_imm(0x2000); s.label('settle'); s.dex(); s.bne('settle')
s.jml(0x7e1000)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode)

a1 = Asm(org=0xb000)
a1.sei(); a1.clc(); a1.xce(); a1.rep(0x30); a1.ldx_imm(0x37ff); a1.txs()
a1.label('lp'); a1.sep(0x20); a1.inc_abs(0x3020); a1.rep(0x30); a1.ldx_imm(0x3050); a1.ldy_imm(0x3060); a1.lda_imm(0x0000); a1.mvn(0x00, 0x00); a1.bra('lp')
rom = build_rom({0: s, 0x3000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 CUT READ AHEAD', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
