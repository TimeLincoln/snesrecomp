"""Probe gsu_step_cut (case of the row gsu_catchup_edge, dev_gsu.h): the Super FX loops sixteen `INC R1` and a `BRA` (with its delay slot) in ROM, its code cache cold at the first lap and warm after.
The S-CPU (running from WRAM, so its fetches do not hold the GSU's ROM access: SCMR RON is set and the GSU owns the ROM) makes 256 trials: trial i waits for R1's low byte ($3002) to move (the
loop's phase is then known), runs a filler of NOPs and reads of $2100 (i % 16 NOPs, (i % 128) // 16 reads: a different S-CPU phase against the GSU's loop), then reads $3002 (trials 0-127)
or the status flags $3030 (trials 128-255) into WRAM ($0400 + i). Each read is a catch-up of the GSU at the read's clock, inside an instruction; the field-end digest samples
RAM at the S-CPU's field end. The GSU yields to the S-CPU after every step (bsnes v115 sfc/coprocessor/superfx/timing.cpp:1-19 step()), so the read sees the effect of the last instruction whose
fetch step ended before the read. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 256

w = Asm(org=0x1000, bank=0x7e)
w.sep(0x20); w.rep(0x10)
w.lda_imm(0x80); w.sta_abs(0x3037)          # CFGR: no IRQ
w.lda_imm(0x00); w.sta_abs(0x3034)          # PBR 0
w.lda_imm(0x18); w.sta_abs(0x303a)          # SCMR: the GSU owns ROM and RAM
w.lda_imm(0x00); w.sta_abs(0x3039)          # CLSR: 10.7 MHz
w.lda_imm(0x00); w.sta_abs(0x301e); w.lda_imm(0xb0); w.sta_abs(0x301f)   # the code runs from WRAM: the GSU owns the ROM from here. R15 = $B000: the GSU starts
for t in range(NTRIAL):
    w.lda_abs(0x3002)
    w.label('w%d' % t); w.cmp_abs(0x3002); w.beq('w%d' % t)                  # the GSU's R1 moved: the loop's phase is known
    u = t % 128
    for _ in range(u % 16): w.nop()
    for _ in range(u // 16): w.lda_abs(0x2100)
    w.lda_abs(0x3002 if t < 128 else 0x3030); w.sta_abs(0x0400 + t)
w.label('done'); w.bra('done')
wcode = w.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e1000); s.inx(); s.cpx_imm(len(wcode)); s.bne('cw')
s.jml(0x7e1000)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode)

# GSU code at $B000 (file offset $3000): 16 x INC R1, BRA back (the displacement is relative to the byte after the delay slot), NOP in the delay slot
g = bytes([0xd1] * 16 + [0x05, (-19) & 0xff, 0x01])
rom = build_rom({0: s, 0x3000: g}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='GSU STEP CUT', map_mode=0x20, cart_type=0x13, rom_kb=32, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
