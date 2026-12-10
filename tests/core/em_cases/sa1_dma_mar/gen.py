"""Probe sa1_dma_mar (case of the execution-model row dma.sets_mar): the SA-1 reads ROM in a loop and counts its loop in I-RAM ($3000, word) while the S-CPU runs
 - five general DMAs of 1024 bytes from different A-bus addresses ($7F:8000, $00:8000, $C0:0000, $7E:2000, $40:8000), and
 - two HDMA runs of one frame (channel 2, mode 0, 127 lines, to $2104), the table in ROM ($C0:2000) and in WRAM ($7F:0000),
and stores the counter before and after each in WRAM ($7E:0200 + 4 * test). The S-CPU waits for the frames from a routine in WRAM, so its own instruction fetches are not ROM.
bsnes v115 sets cpu.r.mar = addressA at every DMA / HDMA transfer (cpu/dma.cpp:97, 152, 162, 166) and the SA-1's ROM conflict test reads it (sa1/rom.cpp:1-7): the loop is slowed
while the A-bus address is ROM ($00:8000, $C0:xxxx) and not while it is WRAM ($7F:8000, $7E:2000) or $40:8000. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

# the wait routine (runs from WRAM $7E:1000): leaves a vblank, waits for the next one
w = Asm(org=0x1000, bank=0x7e)
w.label('w1'); w.lda_abs(0x4212); w.bmi('w1')
w.label('w2'); w.lda_abs(0x4212); w.bpl('w2')
w.rtl()
wcode = w.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
# the HDMA table in WRAM: a copy of the ROM table at $C0:2000 (129 bytes)
s.ldx_imm(0); s.label('cp'); s.lda_longx(0xc02000); s.sta_longx(0x7f0000); s.inx(); s.cpx_imm(129); s.bne('cp')
# the wait routine into WRAM
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.jmp('wskip'); s.label('wdata'); s.db(wcode); s.label('wskip')
# the SA-1: reset vector -> its program at $00:9000, then released
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)
s.lda_imm(0x00); s.sta_abs(0x2200)
s.ldx_imm(0x2000); s.label('settle'); s.dex(); s.bne('settle')   # the SA-1 gets going
def counter(i, which):
    s.rep(0x20); s.lda_abs(0x3000); s.sta_long(0x7e0200 + 4 * i + 2 * which); s.sep(0x20)
tests = [(0x7f, 0x8000), (0x00, 0x8000), (0xc0, 0x0000), (0x7e, 0x2000), (0x40, 0x8000)]
for i, (bank, addr) in enumerate(tests):
    counter(i, 0)
    s.lda_imm(0x00); s.sta_abs(0x2102); s.sta_abs(0x2103)
    s.lda_imm(0x00); s.sta_abs(0x4300); s.lda_imm(0x04); s.sta_abs(0x4301)
    s.lda_imm(addr & 0xff); s.sta_abs(0x4302); s.lda_imm(addr >> 8); s.sta_abs(0x4303); s.lda_imm(bank); s.sta_abs(0x4304)
    s.lda_imm(0x00); s.sta_abs(0x4305); s.lda_imm(0x04); s.sta_abs(0x4306)
    s.lda_imm(0x01); s.sta_abs(0x420b)
    counter(i, 1)
for j, (bank, addr) in enumerate([(0xc0, 0x2000), (0x7f, 0x0000)]):
    i = 5 + j
    s.lda_imm(0x00); s.sta_abs(0x2102); s.sta_abs(0x2103)
    s.lda_imm(0x00); s.sta_abs(0x4320); s.lda_imm(0x04); s.sta_abs(0x4321)
    s.lda_imm(addr & 0xff); s.sta_abs(0x4322); s.lda_imm(addr >> 8); s.sta_abs(0x4323); s.lda_imm(bank); s.sta_abs(0x4324)
    s.jsl(0x7e1000)
    counter(i, 0)
    s.lda_imm(0x04); s.sta_abs(0x420c)
    s.jsl(0x7e1000)
    s.lda_imm(0x00); s.sta_abs(0x420c)
    counter(i, 1)
s.label('done'); s.bra('done')
s.label('vec'); s.rti()

a1 = Asm(org=0x9000)   # the SA-1's program: loop { 2 ROM reads; counter++ }
a1.sei(); a1.clc(); a1.xce(); a1.rep(0x20)
a1.label('lp'); a1.lda_abs(0x8000); a1.lda_abs(0x8002); a1.inc_abs(0x3000); a1.bra('lp')
table = bytes([0xff]) + bytes([0x55] * 127) + bytes([0x00])   # 127 lines, repeat, one byte each; the end
rom = build_rom({0: s, 0x1000: a1, 0x2000: table}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 DMA MAR', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
