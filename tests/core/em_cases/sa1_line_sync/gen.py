"""Probe sa1_line_sync (case of the row sa1_line_sync_lag, em_model.h): the SA-1 raises its line to the S-CPU (SCNT $2209 bit 7) at all phases against the S-CPU's instruction
boundaries. The S-CPU (running from WRAM, IRQ enabled) makes 96 trials: trial i sets the SA-1's go flag (I-RAM $3000 = i + 1) and runs 64 `INC $0500`; the SA-1 waits for the flag, runs
i % 16 NOPs and i // 16 reads of $2300 after its dispatch and writes SCNT $80. The S-CPU's IRQ handler (ROM) stores the INC count reached into WRAM ($0600 + i) and clears the request
(CIC $2202): the count shows after which instruction the S-CPU took the interrupt (bsnes v115 cpu/irq.cpp irqTest at lastCycle, sa1/sa1.cpp step() / sa1/io.cpp $2209, cpu/timing.cpp
step<N,1> synchronization). Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 96

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
w.lda_imm(0x80); w.sta_abs(0x2201)                                           # CIE: the SA-1's interrupt enabled
w.lda_imm(0x00); w.sta_abs(0x0510); w.sta_abs(0x0511)
w.label('trial')
w.lda_imm(0x00); w.sta_abs(0x0500)
w.cli()
w.lda_abs(0x0510); w.inc_a(); w.sta_abs(0x3000)                              # go: trial + 1
for _ in range(64): w.inc_abs(0x0500)
w.sei()
w.lda_imm(0x00); w.sta_abs(0x3000)
w.ldx_imm(0x180); w.label('dl'); w.dex(); w.bne('dl')                        # the SA-1's request settles, the handler has run
w.lda_abs(0x0510); w.inc_a(); w.sta_abs(0x0510); w.cmp_imm(NTRIAL); w.beq('done'); w.jmp('trial')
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
s.label('irq')                                                               # the S-CPU's IRQ: count the trial, clear the request
s.sep(0x20); s.rep(0x10); s.ldx_abs(0x0510); s.lda_abs(0x0500); s.sta_absx(0x0600); s.lda_imm(0x80); s.sta_abs(0x2202); s.rti()
s.label('wdata'); s.db(wcode)

a1 = Asm(org=0xb000)
a1.sei(); a1.clc(); a1.xce(); a1.rep(0x30); a1.ldx_imm(0x37ff); a1.txs(); a1.sep(0x20)
a1.label('lp'); a1.lda_abs(0x3000); a1.beq('lp')
for t in range(NTRIAL):
    a1.cmp_imm(t + 1); a1.bne('n%d' % t)
    for _ in range(t % 16): a1.nop()
    for _ in range(t // 16): a1.lda_abs(0x2300)
    a1.lda_imm(0x80); a1.sta_abs(0x2209)                                     # SCNT: the S-CPU's request
    a1.jmp('wt')
    a1.label('n%d' % t)
a1.label('wt'); a1.lda_abs(0x3000); a1.bne('wt'); a1.jmp('lp')
rom = build_rom({0: s, 0x3000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['irq']}, title='SA1 LINE SYNC', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
