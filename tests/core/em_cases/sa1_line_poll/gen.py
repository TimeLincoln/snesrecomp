"""Probe sa1_line_poll (case of the row sa1_line_at_poll, dev_sa1.h): the SA-1's interrupt line against the S-CPU's poll of an instruction's own last cycle.
The SA-1 (a loop in ROM) takes an S-CPU request ($2200 bit 7) and in its handler raises the S-CPU's IRQ ($2209 bit 7); the S-CPU (from WRAM, I clear when the IRQ can be taken) counts `INC A` in a
loop until its IRQ handler (WRAM $010c: stores A at $0400 + 2 * trial, clears the line through $2202, sets a flag) runs. Two series of 256 trials, 16 trials after each NMI (a WAI at the start of vblank):
  open: CLI first, then the request ($2200 write), a load, NOPs (0..15): the line rises while the S-CPU runs INC A with I clear, so the poll of an INC A's last (idle) cycle sees it and that cycle
        becomes a read of PC (8 clocks, bsnes idleIRQ) instead of a 6-clock idle;
  cli:  SEI, the request, NOPs (0..15), a load, then CLI: the line is up when the S-CPU polls the CLI, which is tested with the I flag from before (the entry waits one instruction).
Trial i: a filler of 0..3 reads of $2100 and 0..3 reads of $0300 (a different phase against the scanline start, the refresh and the SA-1's steps). A is how many INC the S-CPU finished before it entered the IRQ.
The field-end digest samples WRAM. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 256
PER_FIELD = 16
WORG = 0x2000


def series(org, mode, first, tail):
    w = Asm(org=org, bank=0x7e)
    for n in range(NTRIAL):
        t = first + n
        a, b, m = n % 4, (n // 4) % 4, (n // 16) % 16
        w.sei()
        w.stz_abs(0x0300)
        if n % PER_FIELD == 0:
            w.wai()      # the NMI at the start of vblank: the phase of the next trials is the beam's, not the previous series'
        for _ in range(a): w.lda_abs(0x2100)
        for _ in range(b): w.lda_abs(0x0300)
        if mode == 'cli':
            w.sep(0x20); w.lda_imm(0x80); w.sta_abs(0x2200); w.rep(0x20)
            for _ in range(m): w.nop()
            w.lda_imm(0x0000)
            w.cli()
        else:
            w.cli()
            w.sep(0x20); w.lda_imm(0x80); w.sta_abs(0x2200); w.rep(0x20)
            w.lda_imm(0x0000)
            for _ in range(m): w.nop()
        w.label('l%d' % t)
        for _ in range(24): w.inc_a()
        w.ldy_abs(0x0300); w.beq('l%d' % t)
        w.sei()
        w.sep(0x20); w.lda_imm(0x00); w.sta_abs(0x2200); w.rep(0x20)
        w.inx(); w.inx()
    tail(w)
    return w.resolve()


def fin(w): w.label('done'); w.bra('done')
head = Asm(org=WORG, bank=0x7e)
head.sep(0x20); head.rep(0x10)
head.lda_imm(0x80); head.sta_abs(0x2201)          # SIE: the SA-1's IRQ to the S-CPU enabled
head.lda_imm(0x80); head.sta_abs(0x4200)
head.rep(0x20)
head.ldx_imm(0)
hcode_head = head.resolve()
open_len = len(series(WORG + len(hcode_head), 'open', 0, lambda w: w.jmp(0x0000)))
cli_org = WORG + len(hcode_head) + open_len
wcode_open = hcode_head + series(WORG + len(hcode_head), 'open', 0, lambda w: w.jmp(cli_org))
wcode_cli = series(cli_org, 'cli', NTRIAL, fin)
assert len(wcode_open) < 0x5e00

h = Asm(org=0x010c, bank=0x00)
h.sta_absx(0x0400)
h.sep(0x20); h.lda_imm(0x80); h.sta_abs(0x2202); h.rep(0x20)
h.inc_abs(0x0300)
h.rti()
while h.pc() < 0x0120: h.nop()
h.rti()
hcode = h.resolve()

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x00); s.sta_abs(0x2203); s.lda_imm(0xe0); s.sta_abs(0x2204)      # SA-1 reset vector $00:E000
s.lda_imm(0x00); s.sta_abs(0x2207); s.lda_imm(0xe1); s.sta_abs(0x2208)      # SA-1 IRQ vector $00:E100
s.lda_imm(0x00); s.sta_abs(0x2200)
s.ldx_imm(0x1000); s.label('settle'); s.dex(); s.bne('settle')
s.ldx_imm(0); s.label('cw'); s.lda_longx('wdata'); s.sta_longx(0x7e0000 + WORG); s.inx(); s.cpx_imm(len(wcode_open)); s.bne('cw')
s.ldx_imm(0); s.label('cc'); s.lda_longx(0x018000); s.sta_longx(0x7e0000 + cli_org); s.inx(); s.cpx_imm(len(wcode_cli)); s.bne('cc')
s.ldx_imm(0); s.label('ch'); s.lda_longx('hdata'); s.sta_longx(0x7e010c); s.inx(); s.cpx_imm(len(hcode)); s.bne('ch')
s.jml(0x7e0000 + WORG)
s.label('vec'); s.rti()
s.label('wdata'); s.db(wcode_open)
s.label('hdata'); s.db(hcode)

# SA-1 program: a loop in ROM; its IRQ handler (the S-CPU's request) raises the S-CPU's IRQ
a1 = Asm(org=0xe000)
a1.sei(); a1.clc(); a1.xce(); a1.sep(0x20); a1.lda_imm(0x80); a1.sta_abs(0x220a); a1.rep(0x30); a1.ldx_imm(0x37ff); a1.txs(); a1.cli()
a1.label('lp'); a1.inc_abs(0x3000); a1.bra('lp')
sh = Asm(org=0xe100)
sh.sep(0x20); sh.lda_imm(0x80); sh.sta_abs(0x2209); sh.sta_abs(0x220b); sh.rep(0x20); sh.rti()
rom = build_rom({0: s, 0x6000: a1, 0x6100: sh, 0x8000: wcode_cli}, {'reset': s.labels['reset'], 'nmi': 0x0120, 'irq': 0x010c}, title='SA1 LINE POLL', map_mode=0x23, cart_type=0x34, rom_kb=64, ram_kb=8)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
