"""Probe sa1_reset_regs (case of the row sa1_reset_regs): the S-CPU releases the SA-1 from reset (CCNT $2200, reset vector $00:9000); the SA-1 stores the registers it starts with (A, X, Y, S,
D, P, DB) in I-RAM, then loads others (native mode, 16-bit, S = $01C3, D = $1234, DB = $80, decimal on, IRQ enabled) and spins. The S-CPU copies the I-RAM bytes to WRAM ($7E:0300..), asserts
reset and releases the SA-1 again, and copies them again ($7E:0310..).
bsnes v115 sa1/io.cpp:109-113: a CCNT write that releases the reset sets only the program counter (PC = CRV, bank 0): every other register keeps the value it had (SA1::power():
WDC65816::power(), S = $01FF, P = $34, e = 1, so the first run starts with S = $01FF and the second with the first run's end state). An engine that resets the registers (S = $0100,
P = $34, all else 0) at the release differs in both runs. Our own program (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
N = 9
s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)      # CRV = $9000
for run in range(2):
    if run:
        s.lda_imm(0x20); s.sta_abs(0x2200)                                  # hold the SA-1 in reset
    s.lda_imm(0x00); s.sta_abs(0x2200)                                      # release
    s.ldx_imm(0x200); s.label('dly%d' % run); s.dex(); s.bne('dly%d' % run)
    for n in range(N):
        s.lda_abs(0x3040 + n); s.sta_long(0x7e0300 + 16 * run + n)
s.label('done'); s.bra('done')
s.label('vec'); s.rti()
a1 = Asm(org=0x9000)
a1.sep(0x30)
a1.sta_abs(0x0040); a1.stx_abs(0x0041); a1.sty_abs(0x0042)               # A, X, Y at the start
a1.tsc(); a1.sta_abs(0x0043); a1.xba(); a1.sta_abs(0x0044)                # S
a1.tdc(); a1.sta_abs(0x0045); a1.xba(); a1.sta_abs(0x0046)                # D
a1.php(); a1.pla(); a1.sta_abs(0x0047)                                    # P
a1.phb(); a1.pla(); a1.sta_abs(0x0048)                                    # DB
a1.clc(); a1.xce(); a1.rep(0x30)                                          # native, 16-bit
a1.ldx_imm(0x01c3); a1.txs()
a1.ldx_imm(0x5678); a1.ldy_imm(0x9abc)
a1.lda_imm(0x1234); a1.tcd()
a1.sep(0x20); a1.lda_imm(0x80); a1.pha(); a1.plb()                        # DB = $80 (I-RAM is mapped in bank $80 too)
a1.rep(0x20); a1.lda_imm(0x5a5a)
a1.sed(); a1.cli()
a1.label('lp'); a1.bra('lp')
rom = build_rom({0: s, 0x1000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 RESET REGS', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
