"""Probe cx4_step_cut (case of the row cx4_catchup_edge, dev_cx4.h): the Cx4 runs 240 `WRRAM 0,#i` (each stores the byte $AA in data RAM at i) and HALT from ROM.
The S-CPU (running from WRAM) makes 256 trials: trial i clears four data RAM bytes (16, 72, 128, 184), starts the chip ($7F4F, the program page is cached), waits a filler of NOPs and
reads of $2100 / $4016 (a different phase of the trial against the chip's steps), then reads the four bytes (about 56 master clocks apart) into WRAM ($0400 + 4 * i + j). A byte is $AA when the
chip's store of it ran before the read. Each read is a catch-up of the chip at the read's clock, inside an instruction; the field-end digest samples WRAM. The chip yields to the S-CPU after every step
(bsnes v115 sfc/coprocessor/hitachidsp/hitachidsp.cpp step()), so the read sees the effect of the last instruction whose fetch step ended before the read. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os, struct
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 256
IDX = (16, 72, 128, 184)

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
w.lda_imm(0x00); w.sta_abs(0x7f49); w.lda_imm(0x80); w.sta_abs(0x7f4a); w.lda_imm(0x01); w.sta_abs(0x7f4b)   # program at $01:8000 (file offset $8000)
w.lda_imm(0x00); w.sta_abs(0x7f4d); w.sta_abs(0x7f4e); w.sta_abs(0x7f48)                                    # page 0, block 0: the load starts
w.ldx_imm(0x1000); w.label('wl'); w.dex(); w.bne('wl')                                                        # the load ends
for t in range(NTRIAL):
    for i in IDX: w.stz_abs(0x6000 + i)
    w.lda_imm(0x00)
    for _ in range(t % 8): w.nop()
    for _ in range((t // 8) % 8): w.ldy_abs(0x2100)
    for _ in range((t // 64) % 4): w.ldy_abs(0x4016)
    w.sta_abs(0x7f4f)                                                       # the chip starts (the filler above is before the start; the one below after it)
    for _ in range((t // 4) % 8): w.nop()
    for _ in range((t // 32) % 8): w.ldy_abs(0x2100)
    for j, i in enumerate(IDX):
        w.lda_abs(0x6000 + i); w.sta_abs(0x0400 + 4 * t + j)
    w.ldx_imm(0x0300); w.label('d%d' % t); w.dex(); w.bne('d%d' % t)          # the chip is done
w.label('done'); w.bra('done')
wcode = w.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.jml(0x7e1000)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode)

# Cx4 code (words): LD A,#$AA; ST RAM,A; 240 x WRRAM 0,#i; HALT
words = [0x6400 | 0xaa, 0xe000 | 0x0c] + [0xec00 | i for i in range(240)] + [0xfc00]
c = b''.join(struct.pack('<H', x) for x in words)
rom = build_rom({0: s, 0x8000: c}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='CX4 STEP CUT', map_mode=0x20, cart_type=0xf3, rom_kb=64, ram_kb=0, subtype=0x10)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
