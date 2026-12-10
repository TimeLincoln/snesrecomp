"""Probe irq_read_sampled (case of the row timeup_withdraws_sampled): H-IRQ every line (HTIME 40) with the S-CPU polling $4211 in a loop (LDA $4211; BPL) and IRQs enabled.
In bsnes v115 the interrupt test of an instruction's last cycle (cpu/irq.cpp:89-94 lastCycle, called before the access) latches the IRQ transition into irqPending; the $4211
read of that same last cycle (timeup(), irq.cpp:63-68) clears irqLine / irqTransition only afterwards: an interrupt the cycle's start had seen is still taken. The handler counts
in WRAM ($7E:0210) and returns. The loop's phase moves against the lines, so the polls cover the read-after-sample case. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.rep(0x10); s.ldx_imm(40); s.stx_abs(0x4207); s.sep(0x10)   # HTIME = 40
s.lda_imm(0x10); s.sta_abs(0x4200)                             # H-IRQ every line
s.cli()
s.label('lp'); s.lda_abs(0x4211); s.bpl('lp')
s.inc_abs(0x0200)                                              # the polls that saw the flag
s.bra('lp')
s.label('irq'); s.inc_abs(0x0210); s.lda_abs(0x4211); s.rti()
s.label('vec'); s.rti()
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['irq']}, title='IRQ READ SAMPLED')
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
