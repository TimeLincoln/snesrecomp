"""Probe gsu_irq_poll (case of the row gsu_line_sync, dev_gsu.h): where the S-CPU's poll for the Super FX's IRQ line lands against the chip's STOP.
The Super FX (CFGR: IRQ on) runs a few `INC R1` and a STOP from ROM; the S-CPU (running from WRAM, so the GSU owns the ROM) makes 256 trials. Trial i: a filler of NOPs and
reads (i % 8 NOPs, (i // 8) % 4 reads of $2100, (i // 32) % 8 reads of $4016: a different phase of the trial against the scanline start, the DRAM refresh and the processor's steps),
starts the GSU (R15 = $01:8000), then counts `INC A` (A = 0 at the start) in a loop that tests a flag; the IRQ handler (WRAM $010c: the vector the chip's ROM answers while it runs and the
cartridge's own vector point to it) stores A at $0400 + 2 * i, reads $3031 (the line goes down), sets the flag. A is how many INC the S-CPU finished before it entered the IRQ: which
instruction boundary took the line. The field-end digest samples WRAM. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 256

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
w.lda_imm(0x00); w.sta_abs(0x3037)          # CFGR: IRQ on
w.lda_imm(0x01); w.sta_abs(0x3034)          # PBR 1
w.lda_imm(0x18); w.sta_abs(0x303a)          # SCMR: the GSU owns ROM and RAM
w.lda_imm(0x00); w.sta_abs(0x3039)          # CLSR: 10.7 MHz
w.rep(0x20)
w.ldx_imm(0)
for t in range(NTRIAL):
    w.stz_abs(0x0500)
    for _ in range(t % 8): w.nop()
    for _ in range((t // 8) % 4): w.lda_abs(0x2100)
    for _ in range((t // 32) % 8): w.lda_abs(0x4016)
    w.sep(0x20); w.lda_imm(0x00); w.sta_abs(0x301e); w.lda_imm(0x80); w.sta_abs(0x301f); w.rep(0x20)   # R15 = $8000 (bank 1): the GSU starts
    w.lda_imm(0x0000)
    w.cli()
    w.label('l%d' % t)
    for _ in range(24): w.inc_a()
    w.ldy_abs(0x0500); w.beq('l%d' % t)
    w.sei(); w.inx(); w.inx()
w.label('done'); w.bra('done')
wcode = w.resolve()

h = Asm(org=0x010c, bank=0x00)
h.sta_absx(0x0400)
h.sep(0x20); h.lda_abs(0x3031); h.rep(0x20)
h.inc_abs(0x0500)
h.rti()
hcode = h.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.ldx_imm(0); s.label('ch'); s.lda_longx('hdata'); s.sta_longx(0x7e010c); s.inx(); s.cpx_imm(len(hcode)); s.bne('ch')
s.jml(0x7e1000)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode)
s.label('hdata'); s.db(hcode)

# GSU code at $01:8000 (file offset $8000): six INC R1, STOP, NOP
g = bytes([0xd1] * 6 + [0x00, 0x01])
rom = build_rom({0: s, 0x8000: g}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': 0x010c}, title='GSU IRQ POLL', map_mode=0x20, cart_type=0x13, rom_kb=64, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
