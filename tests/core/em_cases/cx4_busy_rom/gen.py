"""Probe cx4_busy_rom (case of the row cx4_busy_rom_open, dev_cx4.h): the S-CPU's read of the program ROM while the Cx4 holds the bus (a page load in progress) is open bus.
The S-CPU (running from WRAM) makes 256 trials. Trial i writes a new block number to $7F4D (the page's address changes: the load is not skipped as cached), starts the load ($7F48 = 0),
waits a filler (i % 8 NOPs, (i // 8) % 32 reads of $4016 of 12 clocks: 0 to about 420 master clocks after the start, around the end of the 256-word load), then reads $01:8000 (a ROM byte, $5A) and
$00:FFC0 (the vector area: the chip's IO register $7F40 while it is busy, ROM after) into WRAM ($0400 + 2 * i). $5A: the load had ended before the read; $01 (the instruction's last operand byte, the open bus)
or the IO value: it had not. The field-end digest samples WRAM. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os, struct
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 256

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
w.lda_imm(0x00); w.sta_abs(0x7f49); w.lda_imm(0x80); w.sta_abs(0x7f4a); w.lda_imm(0x01); w.sta_abs(0x7f4b)
w.lda_imm(0x00); w.sta_abs(0x7f4e)
for t in range(NTRIAL):
    w.lda_imm(t & 0xff); w.sta_abs(0x7f4d)                                    # block t (a ROM address that has data or not: the load takes its 256 words either way)
    w.lda_imm(0x00)
    w.sta_abs(0x7f48)                                                         # the load starts
    for _ in range(t % 8): w.nop()
    for _ in range((t // 8) % 32): w.ldy_abs(0x4016)
    w.lda_long(0x018000); w.sta_abs(0x0400 + 2 * t)
    w.lda_long(0x00ffc0); w.sta_abs(0x0401 + 2 * t)
    w.ldx_imm(0x0400); w.label('d%d' % t); w.dex(); w.bne('d%d' % t)          # the load is done
w.label('done'); w.bra('done')
wcode = w.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.jml(0x7e1000)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode)

rom = build_rom({0: s, 0x8000: bytes([0x5a] * 0x800)}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='CX4 BUSY ROM', map_mode=0x20, cart_type=0xf3, rom_kb=64, ram_kb=0, subtype=0x10)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
