"""Probe scpu_reset (structural case of the S-CPU soft reset: the first full field after a reset has no entry records; the program is the lorom_low_half probe, which has no reset-dependent state): a 4 MiB LoROM image (board LOROM, ROM larger than 2 MiB) whose bank $4F upper half holds a
pattern; the S-CPU reads $4F:8000 (ROM), $4F:0000, $CF:0000, $40:0000, $C0:0000, $7D:0000 and $7D:8000 and keeps the values in WRAM. bsnes v115 boards.bml `LOROM` maps ROM
only at 00-7d,80-ff:8000-ffff, so the lower halves read open bus (the data bus's last value = the operand's bank byte read just before). Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
s.label('lp')
for i, ad in enumerate((0x4f8000, 0x4f0000, 0xcf0000, 0x400000, 0xc00000, 0x7d0000, 0x7d8000)):
    s.lda_long(ad); s.sta_abs(0x0300 + i)
s.bra('lp')
pat = bytes([(0x53 + i) & 0xff for i in range(0x100)]) * 0x80
rom = build_rom({0: s, 0x4f << 15: pat[:0x8000], 0x7d << 15: bytes([0x99] * 0x8000)}, {'reset': s.labels['reset'], 'nmi': s.labels['reset'], 'irq': s.labels['reset']}, title='SCPU RESET', map_mode=0x20, cart_type=0x00, rom_kb=4096)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
