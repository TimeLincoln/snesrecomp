"""Probe spc_test_write (structural case, no row: the cost of an SPC opcode that selects wait states in the middle of its run): the SMP loops
MOV $F4,#n between TEST writes (MOV $F0,#$1A; MOV A,#$2A / MOV $F0,A; MOV $F0,#$0A) and the S-CPU polls $2140. bsnes v115 smp/memory.cpp:11-35 wait(address)
charges each bus cycle of an opcode with the TEST value of that moment (smp/timing.cpp:10-23 {2,4,10,20} clocks): the cycles of the opcode before the TEST
write (and the write's own cycle) at the old state, the following opcodes at the new one. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
tools = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools')
sys.path.insert(0, tools)
from snesasm import Asm, build_rom, init_native
from probelib import ipl_upload
code = [0x8f, 0x01, 0xf4,          # MOV $F4,#1
        0x8f, 0x1a, 0xf0,          # MOV $F0,#$1A   TEST: external wait 1
        0x8f, 0x02, 0xf4,          # MOV $F4,#2
        0xe8, 0x2a, 0xc4, 0xf0,    # MOV A,#$2A ; MOV $F0,A   external wait 2
        0x8f, 0x03, 0xf4,          # MOV $F4,#3
        0x8f, 0x0a, 0xf0,          # MOV $F0,#$0A   back to the default
        0x8f, 0x04, 0xf4,          # MOV $F4,#4
        0x5f, 0x00, 0x04]          # JMP $0400
a = Asm()
a.label('reset'); init_native(a)
ipl_upload(a, 0x0400, bytes(code), 0x0400, 'ipl')
a.label('loop'); a.lda_abs(0x2140); a.bra('loop')
a.label('vec'); a.rti()
open(os.path.join(here, 'probe.sfc'), 'wb').write(build_rom({0: a}, {'reset': a.labels['reset'], 'nmi': a.labels['vec'], 'irq': a.labels['vec']}, title='SPC TEST WRITE'))
