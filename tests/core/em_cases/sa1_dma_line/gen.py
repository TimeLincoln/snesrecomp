"""Probe sa1_dma_line (structural case, no row: the SA-1's conflict test at a scanline start inside a DMA's first steps): the SA-1 spins in a ROM loop (INC $0000 / BRA) counting in I-RAM; the S-CPU
(running from WRAM, so its own fetches are not ROM) makes 256 trials: trial i waits for the start of H-blank ($4212 bit 6), runs (i // 2) NOPs (i even) or `LDA #imm` (i odd) from a sled and starts a 4-byte general DMA from $C0:0000 (ROM)
to $2104, then stores the SA-1's counter in WRAM ($7E:0600 + 2 * i). The trials sweep the DMA's start across the next scanline start (about 268 clocks after H-blank starts), in steps of 14 and 16 clocks. bsnes v115
cpu/timing.cpp:96-100 scanline() synchronizes the coprocessors at the line start, from the tick that ends the line's last clock inside a step charged whole (:18-24); a line start inside the DMA's
unsynchronized steps before its first transfer (cpu/dma.cpp:15-20 dmaRun's step<8,0>, :95-100 the channel's) is synchronized with cpu.r.mar still the address before the transfer (cpu/dma.cpp:97
sets it after those steps), so the SA-1's ROM reads up to the end of that step see no ROM conflict. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NT = 128
SLED = 0x1400           # sled A: NT NOPs (14 clocks each from WRAM); sled B: NT `LDA #imm` (16 clocks each), entered i // 2 from its end
SLEDB = 0x1800
TAIL = 0x1a00

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
w.lda_imm(0x00); w.sta_abs(0x2102); w.sta_abs(0x2103)
w.rep(0x20); w.lda_imm(0x0000); w.sta_abs(0x0510); w.sep(0x20)
w.label('trial')
w.lda_imm(0x00); w.sta_abs(0x4300); w.lda_imm(0x04); w.sta_abs(0x4301)           # DMA channel 0: A -> $2104, mode 0
w.lda_imm(0x00); w.sta_abs(0x4302); w.sta_abs(0x4303); w.lda_imm(0xc0); w.sta_abs(0x4304)
w.lda_imm(0x04); w.sta_abs(0x4305); w.lda_imm(0x00); w.sta_abs(0x4306)
w.rep(0x20); w.lda_abs(0x0510); w.lsr_a(); w.eor_imm(0xffff); w.clc(); w.adc_imm(NT + 1); w.sta_abs(0x0522)       # NT - i // 2
w.lda_abs(0x0510); w.and_imm(1); w.beq('ea'); w.lda_abs(0x0522); w.asl_a(); w.clc(); w.adc_imm(SLEDB); w.bra('eb')          # B: SLEDB + 2 * (NT - i // 2)
w.label('ea'); w.lda_abs(0x0522); w.clc(); w.adc_imm(SLED)                                                                         # A: SLED + (NT - i // 2)
w.label('eb'); w.sta_abs(0x0520); w.sep(0x20)
w.label('w1'); w.lda_abs(0x4212); w.and_imm(0x40); w.bne('w1')
w.label('w2'); w.lda_abs(0x4212); w.and_imm(0x40); w.beq('w2')
w.jmp_ind(0x0520)
wcode = w.resolve()

def sled(org, fill):
    a = Asm(org=org, bank=0x7e)
    for _ in range(NT): fill(a)
    a.lda_imm(0x01); a.sta_abs(0x420b); a.jmp(TAIL)
    return a.resolve()
sa = sled(SLED, lambda a: a.nop())
sb = sled(SLEDB, lambda a: a.lda_imm(0x00))
tl = Asm(org=TAIL, bank=0x7e)
tl.rep(0x20); tl.lda_abs(0x3000); tl.sta_abs(0x0530)                                    # the SA-1's counter right after the DMA
tl.lda_abs(0x0510); tl.asl_a(); tl.tax(); tl.lda_abs(0x0530); tl.sta_absx(0x0600)
tl.lda_abs(0x0510); tl.inc_a(); tl.sta_abs(0x0510); tl.cmp_imm(2 * NT); tl.sep(0x20); tl.beq('done')
tl.jmp(w.labels['trial'])
tl.label('done'); tl.bra('done')
tcode = tl.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
for n, (base, code) in enumerate(((SLED, sa), (SLEDB, sb), (TAIL, tcode))):
    s.ldx_imm(0); s.label('cs%d' % n); s.lda_longx('sdata%d' % n); s.sta_longx(0x7e0000 + base); s.inx(); s.cpx_imm(len(code)); s.bne('cs%d' % n)
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)               # the SA-1's reset vector $00:9000
s.lda_imm(0x00); s.sta_abs(0x2200)                                                    # released
s.ldx_imm(0x2000); s.label('settle'); s.dex(); s.bne('settle')
s.jml(0x7e1000)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode); s.label('sdata0'); s.db(sa); s.label('sdata1'); s.db(sb); s.label('sdata2'); s.db(tcode)
a1 = Asm(org=0x9000)
a1.sei(); a1.clc(); a1.xce(); a1.rep(0x30)
a1.label('lp'); a1.inc_abs(0x0000); a1.bra('lp')
rom = build_rom({0: s, 0x1000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 DMA LINE', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
