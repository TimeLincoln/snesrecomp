"""Probe sa1_cut_write (case of the row sa1_catchup_edge, em_model.h, and of the SA-1 cut): the SA-1 loops `INC $3020; MVN $00,$00; STA $3040; STA $3040; BRA` in ROM: the MVN (X=$3020,
Y=$3030, A=0) copies one byte, its write is the 5th of its 7 cycles with two internal cycles after it; the 16-bit STAs ($ffff, then $0000) end in the write of the high byte.
The S-CPU (running from WRAM, so its fetches do not slow the SA-1's ROM fetches) makes 256 trials: trial i waits for the SA-1's counter $3020 to move (the loop's phase is then
known), runs a filler of NOPs and reads of $2100 (i % 16 NOPs, (i % 128) // 16 reads: a different S-CPU phase against the SA-1's loop), then reads $3030 (trials 0-127: the MVN's
byte) or $3041 (trials 128-255: the high byte of the STA) into WRAM ($0400 + i). Each read is a catch-up of the SA-1 at the read's clock, inside an SA-1 instruction; the field-end
digest samples I-RAM at the S-CPU's field end, also inside an instruction. bsnes v115 (sa1/sa1.cpp SA1::step: the SA-1 yields to the S-CPU when its clock >= 0; sa1/memory.cpp: a
cycle's step() runs before its access) states which cycles' writes the S-CPU sees. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 256

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
for t in range(NTRIAL):
    w.lda_abs(0x3020)
    w.label('w%d' % t); w.cmp_abs(0x3020); w.beq('w%d' % t)                  # the SA-1's loop counter moved: the loop's phase is known
    u = t % 128
    for _ in range(u % 16): w.nop()
    for _ in range(u // 16): w.lda_abs(0x2100)
    w.lda_abs(0x3030 if t < 128 else 0x3041); w.sta_abs(0x0400 + t)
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
a1.label('lp'); a1.sep(0x20); a1.inc_abs(0x3020); a1.rep(0x30); a1.ldx_imm(0x3020); a1.ldy_imm(0x3030); a1.lda_imm(0x0000); a1.mvn(0x00, 0x00)
a1.lda_imm(0xffff); a1.sta_abs(0x3040); a1.lda_imm(0x0000); a1.sta_abs(0x3040); a1.bra('lp')
rom = build_rom({0: s, 0x3000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 CUT WRITE', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
