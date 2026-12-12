"""msu1lib: shared pieces of the MSU-1 cases (tests/core/em_cases/msu1_*/gen.py). Our own synthetic data (no game content, no audio or data taken from anywhere): a plain LoROM cart, the data file
"<rom>.msu" and the tracks "<rom>-<n>.pcm" written beside the ROM (probe.sfc, probe.msu, probe-<n>.pcm: the names bsnes v115 derives from the ROM's path, target-libretro/program.cpp:349-360)."""
import os, struct, sys
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.expanduser("~"), "Projects/snesrecomp-ci/refs/bsnes-probes/tools"))
from snesasm import Asm, build_rom, init_native   # noqa: E402,F401

def lcg(n, seed):
    """n bytes of a fixed linear-congruential stream"""
    x, out = seed, bytearray()
    for _ in range(n):
        x = (x * 1103515245 + 12345) & 0x7fffffff
        out.append((x >> 16) & 0xff)
    return bytes(out)

def frames(n, seed, extremes=True):
    """n stereo frames of signed 16-bit samples: the LCG's, the first frames the extreme values (-32768, 32767, 0, -1, 1)"""
    raw = bytearray(lcg(4 * n, seed))
    ext = [(-32768, 32767), (32767, -32768), (0, 0), (-1, 1), (1, -1)] if extremes else []
    for i, (l, r) in enumerate(ext[:n]):
        raw[4 * i:4 * i + 4] = struct.pack("<hh", l, r)
    return bytes(raw)

def pcm(nframes, loop=0, seed=1, magic=b"MSU1", extremes=True):
    """a track file: 'MSU1', the loop point (frames, little-endian), the frames"""
    return magic + struct.pack("<I", loop) + frames(nframes, seed, extremes)

def rom(prog, title):
    """a 32 KiB LoROM cart (map $20, no RAM): the program at $00:8000"""
    return build_rom({0: prog}, {"reset": prog.labels["reset"], "nmi": prog.labels["vec"], "irq": prog.labels["vec"]}, title=title, map_mode=0x20, cart_type=0x00, rom_kb=32, ram_kb=0)

class Out:
    """results: WRAM $0500 on, one byte per rd(), words by stx"""
    def __init__(self, s, at=0x0500): self.s, self.at = s, at
    def rd(self, addr, bank=None):
        if bank is None: self.s.lda_abs(addr)
        else: self.s.lda_long((bank << 16) | addr)
        self.s.sta_abs(self.at); self.at += 1
    def wr(self, addr, v): self.s.lda_imm(v); self.s.sta_abs(addr)
    def stx(self): self.s.stx_abs(self.at); self.at += 2
    def poll_play(self, tag, nops=0):
        """X = the number of polls of $2000 bit 4 until it clears (16 bits), stored"""
        s = self.s
        s.ldx_imm(0)
        s.label(tag + "_p"); s.lda_abs(0x2000); s.and_imm(0x10); s.beq(tag + "_d"); s.inx(); s.bra(tag + "_p")
        s.label(tag + "_d"); self.stx()
    def delay(self, tag, n):
        s = self.s
        s.ldx_imm(n); s.label(tag + "_w"); s.dex(); s.bne(tag + "_w")

def finish(here_dir, image, data, tracks):
    open(os.path.join(here_dir, "probe.sfc"), "wb").write(image)
    if data is not None: open(os.path.join(here_dir, "probe.msu"), "wb").write(data)
    for n, b in tracks.items(): open(os.path.join(here_dir, "probe-%d.pcm" % n), "wb").write(b)
