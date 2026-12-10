"""Probe sa1_sync_points (case of the rows dma.sets_mar-independent SA-1 conflict walk: sa1_conflict_sync_points, em_model.h): the SA-1 loops `LDA $8000; INC $3010; BRA`
in ROM, so every SA-1 access is a ROM / I-RAM access the S-CPU can conflict with. The S-CPU runs from WRAM (its fetches are not ROM) 20 phases of a loop over one access pattern
(5 patterns x 0..3 leading NOPs, loop counts 300 + 17 * phase, so line starts and DRAM refreshes fall at different places of the pattern): WRAM write + read with internal cycles,
ROM reads, BW-RAM read + write, read-modify-write + ROM read + WRAM write, I-RAM read + write. After each phase it stores the SA-1's counter in WRAM ($0400 + 2 * phase).
bsnes v115 synchronizes the SA-1 with the S-CPU at the S-CPU's synchronized steps (cpu/timing.cpp:18-83), at scanline starts (:96-100) and after a refresh inside a write's step
(:45-52 then :80); the SA-1's ROM conflict test (sa1/rom.cpp:1-7) reads the r.mar the S-CPU has set when the synchronization is reached, so the counters show each rule.
Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

def pattern(a, p):
    if p == 0: a.sta_abs(0x0300); a.nop(); a.lda_abs(0x0301)
    elif p == 1: a.lda_abs(0x8000); a.nop(); a.nop(); a.lda_abs(0x8001)
    elif p == 2: a.lda_abs(0x6000); a.sta_abs(0x6001); a.nop()
    elif p == 3: a.inc_abs(0x0300); a.lda_abs(0x8002); a.sta_abs(0x0302)
    else: a.lda_abs(0x3001); a.sta_abs(0x3002); a.nop(); a.nop(); a.nop()

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
for ph in range(20):
    p, k = ph % 5, ph // 5
    w.ldx_imm(300 + 17 * ph)
    for _ in range(k): w.nop()
    w.label('l%d' % ph); pattern(w, p); w.dex(); w.bne('l%d' % ph)
    w.rep(0x20); w.lda_abs(0x3010); w.sta_abs(0x0400 + 2 * ph); w.sep(0x20)
w.rtl()
wcode = w.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.jmp('wskip'); s.label('wdata'); s.db(wcode); s.label('wskip')
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0x90); s.sta_abs(0x2204)
s.lda_imm(0x00); s.sta_abs(0x2200)
s.ldx_imm(0x2000); s.label('settle'); s.dex(); s.bne('settle')
s.jsl(0x7e1000)
s.label('done'); s.bra('done')
s.label('vec'); s.rti()

a1 = Asm(org=0x9000)
a1.sei(); a1.clc(); a1.xce(); a1.rep(0x20)
a1.label('lp'); a1.lda_abs(0x8000); a1.inc_abs(0x3010); a1.bra('lp')
rom = build_rom({0: s, 0x1000: a1}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='SA1 SYNC POINTS', map_mode=0x23, cart_type=0x34, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
