"""Probe cx4_irq_poll (case of the rows cx4_line_sync and cx4_line_at_poll, dev_cx4.h): where the S-CPU's poll for the Cx4's IRQ line lands against the chip's HALT.
The Cx4 ($7F51 = 0: IRQ enabled) runs a few NOPs and a HALT from ROM (its program page is cached); the S-CPU (running from WRAM) makes 256 trials. Trial i: a filler of NOPs and
reads (i % 8 NOPs, (i // 8) % 4 reads of $2100, (i // 32) % 8 reads of $4016: a different phase of the trial against the scanline start, the DRAM refresh and the chip's steps),
starts the chip ($7F4F), then counts `INC A` (A = 0 at the start) in a loop that tests a flag; the IRQ handler (WRAM $010c; the cartridge's vector points to it) stores A at $0400 + 2 * i,
writes $7F51 = 1 (the line goes down), sets the flag. A is how many INC the S-CPU finished before it entered the IRQ: which instruction boundary took the line. The field-end digest samples
WRAM. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os, struct
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 256

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
w.lda_imm(0x00); w.sta_abs(0x7f49); w.lda_imm(0x80); w.sta_abs(0x7f4a); w.lda_imm(0x01); w.sta_abs(0x7f4b)
w.lda_imm(0x00); w.sta_abs(0x7f4d); w.sta_abs(0x7f4e); w.sta_abs(0x7f48)                    # the program page loads
w.ldx_imm(0x1000); w.label('wl'); w.dex(); w.bne('wl')
w.rep(0x20)
w.ldx_imm(0)
for t in range(NTRIAL):
    w.stz_abs(0x0500)
    w.sep(0x20); w.lda_imm(0x00); w.sta_abs(0x7f51); w.rep(0x20)                             # IRQ enabled, the line down
    for _ in range(t % 8): w.nop()
    for _ in range((t // 8) % 4): w.lda_abs(0x2100)
    for _ in range((t // 32) % 8): w.lda_abs(0x4016)
    w.sep(0x20); w.lda_imm(0x00); w.sta_abs(0x7f4f); w.rep(0x20)                             # the chip starts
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
h.sep(0x20); h.lda_imm(0x01); h.sta_abs(0x7f51); h.rep(0x20)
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

# Cx4 code (words): 6 x NOP, HALT
words = [0xf400] * 6 + [0xfc00]
c = b''.join(struct.pack('<H', x) for x in words)
rom = build_rom({0: s, 0x8000: c}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': 0x010c}, title='CX4 IRQ POLL', map_mode=0x20, cart_type=0xf3, rom_kb=64, ram_kb=0, subtype=0x10)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
