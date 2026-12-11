"""Probe cart_ram_header (case of the execution-model row scpu.cart_ram_header): a 32 KiB LoROM image whose header declares no RAM ($FFD8 = 0) but holds $FF in the unused
extended-header byte $FFBD (with $FFDA = $33), so bsnes v115 heuristics/super-famicom.cpp expansionRamSize() = 1024 << min($FF & 15, 8) = 256 KiB of cartridge RAM (boards LOROM-RAM, RAM
at 70-7d,f0-ff:0000-7fff). The S-CPU reads RAM it was not declared (the power-on fill), writes it in banks $70, $77 (the last of 8 banks) and $7D (a mirror), and reads it back
(also the mirror at $F0 and past the end, bank $78 = bank $70) into WRAM $0300-$030F. Our own program (no game content).
Usage: python3 -I gen.py [snesasm tools dir]; writes probe.sfc beside this file."""
import sys, os
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser('~'), 'Projects/snesrecomp-ci/refs/bsnes-probes/tools'))
from snesasm import Asm, build_rom, init_native

s = Asm(org=0x8000)
s.label('reset'); init_native(s)
n = 0
def rd(ad):
    global n
    s.lda_long(ad); s.sta_abs(0x0300 + n); n += 1
def wr(ad, v):
    s.lda_imm(v); s.sta_long(ad)
for ad in (0x700000, 0x717fff, 0x777fff):          # the power-on fill
    rd(ad)
wr(0x700000, 0x55); wr(0x777fff, 0x66); wr(0x7d0000, 0x77); wr(0x7d7fff, 0x88)
for ad in (0x700000, 0x777fff, 0x7d0000, 0x7d7fff, 0xf00000, 0x780000, 0x750000, 0x757fff, 0x717fff):   # read back (banks $78-$7D mirror 8 banks)
    rd(ad)
s.label('lp'); s.bra('lp')
rom = build_rom({0: s, 0x7fbd: bytes([0xff])}, {'reset': s.labels['reset'], 'nmi': s.labels['reset'], 'irq': s.labels['reset']}, title='CART RAM HEADER', map_mode=0x20, cart_type=0x00, rom_kb=32)
open(os.path.join(here, 'probe.sfc'), 'wb').write(rom)
