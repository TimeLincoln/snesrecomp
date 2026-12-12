"""Probe irq_after_nmi (case of the row irq_after_nmi, dev_scpu.h): an IRQ storm. $4207 = $4209 = 0 (H/V IRQ at the line's start), a wait of X = 3000, then $4200 = $b1
(NMI + H/V IRQ + auto-joypad), CLI and a loop on a direct-page byte. The IRQ handler (counts into WRAM $0210, RTI) never reads $4211, so the line stays up and the IRQ is
entered again after every RTI; the NMI handler counts into $0212. When the vblank NMI poll falls in the same last cycle as the storm's IRQ poll (the RTI of the IRQ handler,
I restored to 0), bsnes enters the IRQ right after the NMI entry (cpu.cpp main(): irqPending survives interrupt()), before the first NMI-handler instruction; the first
such NMI is of field 11. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.rep(0x10); s.ldx_imm(0); s.stx_abs(0x4207); s.ldx_imm(0); s.stx_abs(0x4209); s.sep(0x10)
s.rep(0x30)
s.ldx_imm(3000)
s.label('w'); s.dex(); s.bne('w')
s.sep(0x20)
s.lda_imm(0xb1); s.sta_abs(0x4200)
s.rep(0x20)
s.cli()
s.label('lp'); s.lda_dp(0x44); s.beq('lp')
s.label('lp2'); s.bra('lp2')
s.label('irq'); s.inc_abs(0x0210); s.rti()
s.label('nmi'); s.inc_abs(0x0212); s.rti()
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['nmi'], 'irq': s.labels['irq']}, title='IRQ AFTER NMI')
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
