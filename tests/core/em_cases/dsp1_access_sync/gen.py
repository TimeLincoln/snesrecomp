"""Probe dsp1_access_sync (case of the row dsp1_access_sync, dev_dsp1.h): a LoROM+DSP-1 cart (map $20, type $03; DR at $30:8000, SR at $30:C000).
Each trial t sends the triangle command ($04: angle, radius in; sine and cosine out), then reads the first result word with a filler between its two byte reads
(an S-CPU read of DR or SR first brings the chip to the read's clock: bsnes v115 necdsp.cpp read() calls cpu.synchronizeCoprocessors()), counts the polls of SR
until RQM rises for the second word (X stored in WRAM at $0400 + 2 * t) and reads it. The reads' clocks (filler) shift against the chip's instruction clock.
Our own program (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 256
DR, SR = 0x308000, 0x30c000

def put(w, tag, b):
    w.label('w%s' % tag); w.lda_long(SR); w.bpl('w%s' % tag)
    w.lda_imm(b); w.sta_long(DR)

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
for t in range(NTRIAL):
    put(w, 'c%d' % t, 0x04)
    for j, b in enumerate((0x00, 0x20, 0x00, 0x10)):
        put(w, 'a%d_%d' % (t, j), b)
    for _ in range(t % 8): w.nop()
    w.lda_long(DR)                                           # first byte of sine
    for _ in range((t // 8) % 8): w.ldy_abs(0x2100)
    for _ in range((t // 64) % 4): w.nop()
    w.lda_long(DR)                                           # second byte
    w.ldx_imm(0)
    w.label('p%d' % t); w.inx(); w.lda_long(SR); w.bpl('p%d' % t)
    w.stx_abs(0x0400 + 2 * t)
    w.lda_long(DR); w.lda_long(DR)
    w.ldx_imm(0x0100); w.label('d%d' % t); w.dex(); w.bne('d%d' % t)
w.label('done'); w.bra('done')
wcode = w.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.jml(0x7e1000)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode)
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='DSP1 ACCESS SYNC', map_mode=0x20, cart_type=0x03, rom_kb=64, ram_kb=0)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
