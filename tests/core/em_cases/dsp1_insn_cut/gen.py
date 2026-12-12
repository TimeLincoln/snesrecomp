"""Probe dsp1_insn_cut (case of the row dsp1_catchup_edge, dev_dsp1.h): a LoROM+DSP-1 cart (map $20, type $03; DR at $30:8000, SR at $30:C000).
The S-CPU (running from WRAM) makes 256 trials: trial t sends the multiply command ($00) and its two operands (the last byte write starts the chip's work),
waits a filler of NOPs and reads of $2100 / $4016 (a different phase of the trial against the chip's instruction clock), then counts the polls of SR until RQM
rises (X, stored in WRAM at $0400 + 2 * t) and drains the result. The count depends on the instruction whose effect (RQM) the catch-up of each poll sees:
the chip runs whole instructions, each started when its clock is behind the S-CPU's (bsnes v115 necdsp.cpp main(), cpu.cpp synchronizeCoprocessors).
The firmware (dsp1b) is the reference's. Our own program (no game content). Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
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
    put(w, 'c%d' % t, 0x00)                                  # command: multiply (2 words in, 1 out)
    for j, b in enumerate((0x34, 0x12, 0x78, 0x56)):
        if j == 3: break
        put(w, 'a%d_%d' % (t, j), b)
    w.label('wl%d' % t); w.lda_long(SR); w.bpl('wl%d' % t)   # the last byte: the filler is after its write
    w.lda_imm(0x56)
    for _ in range(t % 8): w.nop()
    for _ in range((t // 8) % 8): w.ldy_abs(0x2100)
    for _ in range((t // 64) % 4): w.ldy_abs(0x4016)
    w.sta_long(DR)
    for _ in range((t // 4) % 8): w.nop()
    w.ldx_imm(0)
    w.label('p%d' % t); w.inx(); w.lda_long(SR); w.bpl('p%d' % t)
    w.stx_abs(0x0400 + 2 * t)
    w.lda_long(DR); w.lda_long(DR)                           # the result (2 bytes)
    w.ldx_imm(0x0100); w.label('d%d' % t); w.dex(); w.bne('d%d' % t)
w.label('done'); w.bra('done')
wcode = w.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.jml(0x7e1000)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode)
rom = build_rom({0: s}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='DSP1 INSN CUT', map_mode=0x20, cart_type=0x03, rom_kb=64, ram_kb=0)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
