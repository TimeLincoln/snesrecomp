"""Probe spc_echo_ram (row apu_dsp_ram_sync): the SMP enables the DSP echo (ESA=$10, EDL=1, FLG echo write on), fills $1000..$1003 with $FF and polls $1000
(INCW; MOV A,$1000; CMP A,#$FF; BEQ) counting iterations until the DSP's echo write clears it, then reports the count on $F4/$F5; a growing delay shifts the phase
each round. bsnes v115 smp/memory.cpp:11-35 + smp/timing.cpp:30-35: every SMP bus cycle first runs the DSP up to that cycle, so an SMP RAM access sees the
echo writes made earlier in the same opcode. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
tools = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools')
sys.path.insert(0, tools)
from snesasm import Asm, build_rom, init_native
from probelib import ipl_upload
base = 0x0400
setup = []
for reg, val in ((0x6d, 0x10), (0x7d, 0x01), (0x0d, 0x00), (0x6c, 0x00)):
    setup += [0x8f, reg, 0xf2, 0x8f, val, 0xf3]      # MOV $F2,#reg ; MOV $F3,#val
rnd = base + len(setup)
r = [0xe8, 0xff, 0xc5, 0x00, 0x10, 0xc5, 0x01, 0x10, 0xc5, 0x02, 0x10, 0xc5, 0x03, 0x10,   # MOV A,#$FF ; MOV $1000..$1003,A
     0x8f, 0x00, 0x00, 0x8f, 0x00, 0x01,                                                    # MOV $00,#0 ; MOV $01,#0
     0x3a, 0x00, 0xe5, 0x00, 0x10, 0x68, 0xff, 0xf0, 0xf7,                                  # poll: INCW $00 ; MOV A,$1000 ; CMP A,#$FF ; BEQ poll
     0xfa, 0x00, 0xf4, 0xfa, 0x01, 0xf5,                                                    # MOV $F4,$00 ; MOV $F5,$01
     0xe4, 0x02, 0xab, 0x02, 0x9c, 0xd0, 0xfd,                                              # MOV A,$02 ; INC $02 ; delay: DEC A ; BNE delay
     0x5f, rnd & 0xff, rnd >> 8]                                                            # JMP round
code = setup + r
a = Asm()
a.label('reset'); init_native(a)
ipl_upload(a, base, bytes(code), base, 'ipl')
a.label('loop'); a.lda_abs(0x2140); a.bra('loop')
a.label('vec'); a.rti()
open(os.path.join(here, 'probe.sfc'), 'wb').write(build_rom({0: a}, {'reset': a.labels['reset'], 'nmi': a.labels['vec'], 'irq': a.labels['vec']}, title='SPC ECHO RAM'))
