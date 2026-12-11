"""Probe sa1_cut_irq_poll (case of the row sa1_catchup_edge, em_model.h, and of the SA-1 cut): the SA-1 loops `INC $3020; MVN $00,$00; BRA` in ROM (X=$3020, Y=$3030, A=0) and takes an
interrupt from the S-CPU (CCNT $2200 bit 7); its handler stores the loop counter into I-RAM ($3100 + trial) and clears the request (CIC). The S-CPU (running from WRAM) makes 128 trials:
trial i waits for the SA-1's counter $3020 to move, runs a filler (i % 16 NOPs, i // 16 reads of $2100), reads $3030 into WRAM ($0400 + i) (a catch-up of the SA-1 at the read's clock,
inside an instruction), then writes CCNT $80 a few S-CPU cycles later (i % 3 NOPs after the read) and, after a delay, clears it. The write lands at all phases of the SA-1's last cycles:
an instruction cut by the read's catch-up is followed by the poll of the interrupt registers at its last cycle (bsnes v115 sa1/sa1.cpp:57-82 lastCycle()), and the counter the handler stores
shows after which instruction the SA-1 took the interrupt. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 128

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
for t in range(NTRIAL):
    w.lda_imm(t); w.sta_abs(0x3004)                                          # the trial's slot for the handler
    w.lda_abs(0x3020)
    w.label('w%d' % t); w.cmp_abs(0x3020); w.beq('w%d' % t)                  # the SA-1's loop counter moved: the loop's phase is known
    for _ in range(t % 16): w.nop()
    for _ in range(t // 16): w.lda_abs(0x2100)
    w.lda_abs(0x3030); w.sta_abs(0x0400 + t)
    for _ in range(t % 3): w.nop()
    w.lda_imm(0x80); w.sta_abs(0x2200)
    w.ldx_imm(0x40); w.label('d%d' % t); w.dex(); w.bne('d%d' % t)
    w.lda_imm(0x00); w.sta_abs(0x2200)
w.label('done'); w.bra('done')
wcode = w.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0xb0); s.sta_abs(0x2204)      # the SA-1's reset vector $00:B000
s.lda_imm(0x00); s.sta_abs(0x2207); s.lda_imm(0xb2); s.sta_abs(0x2208)      # its IRQ vector $00:B200
s.lda_imm(0x00); s.sta_abs(0x2200)                                           # released
s.ldx_imm(0x2000); s.label('settle'); s.dex(); s.bne('settle')
s.jml(0x7e1000)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode)

a1 = Asm(org=0xb000)
a1.sei(); a1.clc(); a1.xce(); a1.sep(0x20); a1.lda_imm(0x80); a1.sta_abs(0x220a); a1.rep(0x30); a1.ldx_imm(0x37ff); a1.txs(); a1.cli()   # CIE: the S-CPU's request enabled
a1.label('lp'); a1.sep(0x20); a1.inc_abs(0x3020); a1.rep(0x30); a1.ldx_imm(0x3020); a1.ldy_imm(0x3030); a1.lda_imm(0x0000); a1.mvn(0x00, 0x00); a1.bra('lp')
h = Asm(org=0xb200)
h.rep(0x30); h.ldx_abs(0x3004); h.lda_abs(0x3020); h.sta_absx(0x3100)
h.sep(0x20); h.lda_imm(0x80); h.sta_abs(0x220b); h.rep(0x20); h.rti()   # CIC: the request cleared
rom = build_rom({0: s, 0x3000: a1, 0x3200: h}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 CUT IRQ POLL', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
