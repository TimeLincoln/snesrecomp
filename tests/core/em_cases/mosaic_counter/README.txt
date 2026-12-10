probe.sfc: built by gen.py (python3 -I gen.py [path of refs/bsnes-probes/tools]).
golden.dig: the F lines of fields 1-8 of the bsnes v115 probe build digest of probe.sfc (refs/bsnes-probes/tools/run.sh probe.sfc OUT 8; grep "^F "). Only the picture varies (pic=).
Structural case (no execution-model row): the PPU leaf's vertical mosaic counter (bsnes sfc/ppu-fast/ppu.cpp:90-96, io.cpp:251-260, background.cpp:31, mode7.cpp:8).
