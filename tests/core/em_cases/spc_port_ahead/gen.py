"""Probe spc_port_ahead (row apu_port_write_ahead): the SMP loops INC A ; MOV Y,A ; MOVW $F6,YA (an opcode writing two ports, $F6 then $F7, one cycle apart) with a fixed delay,
and the S-CPU polls $2142/$2143 with one 16-bit LDA (the two reads 6 master clocks apart, the writes 21 apart). bsnes v115 smp/io.cpp:138-153 + smp/smp.cpp:11-13: the SMP thread stops only at the port access whose clock is not behind the S-CPU's, so a poll
that falls between the two writes' ends sees the new $F6 and the old $F7 (the opcode is not run whole or held whole). Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
tools = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools')
sys.path.insert(0, tools)
from snesasm import Asm, build_rom, init_native
from probelib import ipl_upload
nops = 24
code = [0x8d, 0x00, 0xe8, 0x00,                 # MOV Y,#0 ; MOV A,#0
        0xbc,                                   # loop: INC A
        0xfd,                                   # MOV Y,A
        0xda, 0xf6]                             # MOVW $F6,YA   ($F6 <- A, $F7 <- Y)
code += [0x00] * nops                           # NOP x24: a loop of 61 cycles
code += [0x2f, (0x100 - (len(code) - 4 + 2)) & 0xff]   # BRA loop
a = Asm()
a.label('reset'); init_native(a)
ipl_upload(a, 0x0400, bytes(code), 0x0400, 'ipl')
a.rep(0x20)                                      # 16-bit A: one LDA reads $2142 then $2143 six master clocks later
a.label('loop'); a.lda_abs(0x2142); a.bra('loop')
a.label('vec'); a.rti()
open(os.path.join(here, 'probe.sfc'), 'wb').write(build_rom({0: a}, {'reset': a.labels['reset'], 'nmi': a.labels['vec'], 'irq': a.labels['vec']}, title='SPC PORT AHEAD'))
