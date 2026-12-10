"""Probe sa1_irq_poll (case of the execution-model row sa1_irq_poll_at_last_cycle): the SA-1 loops `INC $3000; BRA` in ROM and takes an interrupt from the S-CPU
(CCNT $2200 bit 7); its handler stores the loop counter into I-RAM ($3010 + 2 * trial) and clears the request. The S-CPU makes 16 trials, trial t writing $2200 t NOPs after the
start of a vblank, so the write lands at 16 different phases of the SA-1's instruction cycles; the counter stored shows after which instruction the SA-1 took the interrupt.
bsnes v115 SA1::lastCycle() (sa1/sa1.cpp:57-82) polls the interrupt before the last cycle of an instruction, so a write that lands after that cycle's start is taken one
instruction later. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)      # the SA-1's reset vector $00:9000
s.lda_imm(0x00); s.sta_abs(0x2207); s.lda_imm(0x91); s.sta_abs(0x2208)      # its IRQ vector $00:9100
s.lda_imm(0x00); s.sta_abs(0x2200)                                           # released
s.ldx_imm(0x2000); s.label('settle'); s.dex(); s.bne('settle')
for t in range(16):
    s.lda_imm(2 * t); s.sta_abs(0x3004)
    s.label('a%d' % t); s.lda_abs(0x4212); s.bmi('a%d' % t)
    s.label('b%d' % t); s.lda_abs(0x4212); s.bpl('b%d' % t)
    for _ in range(t): s.nop()
    s.lda_imm(0x80); s.sta_abs(0x2200)
    s.ldx_imm(0x80); s.label('d%d' % t); s.dex(); s.bne('d%d' % t)
    s.lda_imm(0x00); s.sta_abs(0x2200)
s.label('done'); s.bra('done')
s.label('vec'); s.rti()

a1 = Asm(org=0x9000)
a1.sei(); a1.clc(); a1.xce(); a1.sep(0x20); a1.lda_imm(0x80); a1.sta_abs(0x220a); a1.rep(0x30); a1.ldx_imm(0x37ff); a1.txs(); a1.cli()   # CIE: the S-CPU's request enabled
a1.label('lp'); a1.inc_abs(0x3000); a1.bra('lp')
h = Asm(org=0x9100)
h.rep(0x30); h.ldx_abs(0x3004); h.lda_abs(0x3000); h.sta_absx(0x3010)
h.sep(0x20); h.lda_imm(0x80); h.sta_abs(0x220b); h.rep(0x20); h.rti()   # CIC: the request cleared
rom = build_rom({0: s, 0x1000: a1, 0x1100: h}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 IRQ POLL', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
