"""Probe dma_end_refresh (case of the row dma.native_general, landing end_lands, em_bsnes.h): a general DMA whose last step ends where a DRAM refresh comes due, and the internal cycle that follows.
256 trials of one general DMA each (channel 1, mode 0 to $2139, a read-only register: the writes are ignored; from WRAM $7E:0000, 232 + i % 32 bytes) with an HDMA channel running beside it. A trial starts
at the next H-blank start (the one after it for the upper half), so the DMA's end falls near the refresh of the following line; (i // 32) % 4 NOPs before the write of $420B move the DMA's start
(it aligns to the 8-clock counter) and the byte count its end (the tail rounds to the 6-clock cycle: step(clockCount - counter.dma % clockCount), cpu/timing.cpp:196-200), so the end sweeps through the refresh point.
Three NOPs follow (an opcode fetch, then the internal cycle: idle() = dmaEdge, then step<6,0>, cpu/memory.cpp:1-11). bsnes v115 runs the refresh inside step<> after the step that reaches the refresh position
(cpu/timing.cpp:66-77): a refresh the tail step's end reaches runs before the internal cycle; one that comes due inside the internal cycle runs after it. The cycle records compare the order.
Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native
NTRIAL = 256

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.lda_imm(0x00); s.sta_abs(0x4310); s.lda_imm(0x39); s.sta_abs(0x4311)
s.lda_imm(0x00); s.sta_abs(0x4312); s.sta_abs(0x4313); s.lda_imm(0x7e); s.sta_abs(0x4314)
s.lda_imm(0x00); s.sta_abs(0x4300); s.lda_imm(0x39); s.sta_abs(0x4301)                                     # HDMA channel 0 (direct, one byte a line, 226 lines) runs beside the DMA of channel 1
s.lda_imm(0x00); s.sta_abs(0x4302); s.lda_imm(0xe0); s.sta_abs(0x4303); s.lda_imm(0x00); s.sta_abs(0x4304)
s.lda_imm(0x01); s.sta_abs(0x420c)
for t in range(NTRIAL):
    n = 232 + t % 32
    s.lda_imm(n & 0xff); s.sta_abs(0x4315); s.lda_imm(n >> 8); s.sta_abs(0x4316)
    for k in range(1 + (t // 128) % 2):                                                  # one or two H-blanks (the line moves the refresh point against the DMA's clock grid)
        s.label('a%d_%d' % (t, k)); s.lda_abs(0x4212); s.and_imm(0x40); s.bne('a%d_%d' % (t, k))   # wait for the end of H-blank
        s.label('b%d_%d' % (t, k)); s.lda_abs(0x4212); s.and_imm(0x40); s.beq('b%d_%d' % (t, k))   # then for the start of the next one
    s.lda_imm(0x02)
    for _ in range((t // 32) % 4): s.nop()
    s.sta_abs(0x420b)
    s.nop(); s.nop(); s.nop()
s.label('done'); s.bra('done')
s.label('vec'); s.rti()
table = bytes([0xff]) + bytes([0x55] * 127) + bytes([0xe3]) + bytes([0x55] * 99) + bytes([0x00])
rom = build_rom({0: s, 0x6000: table}, {'reset': s.labels['reset'], 'nmi': s.labels['vec'], 'irq': s.labels['vec']}, title='DMA END REFRESH', map_mode=0x20, cart_type=0x00, rom_kb=32)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
