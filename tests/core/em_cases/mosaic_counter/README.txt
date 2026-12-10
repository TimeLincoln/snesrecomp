probe.sfc: built by gen.py (python3 -I gen.py [path of refs/bsnes-probes/tools]).
golden.dig: the F lines of fields 1-8 of the bsnes v115 reference digest of probe.sfc (the gate's reference build, refs/bsnes/build.sh: BSNES_REF=dig BSNES_REF_FIELDS=8 fe2; grep "^F ").
The probe build of refs/bsnes-probes (refs/bsnes-probes/tools/run.sh) hashes the picture with the channels swapped (ref.cpp refPicture: r_ << 10 | g_ << 5 | b_; the gate's build and refs/bsnes/ref.patch hash the libretro output as is),
so a colored picture's golden comes from the gate's build. Only the picture varies (pic=).
Structural case (no execution-model row): the PPU leaf's vertical mosaic counter (bsnes sfc/ppu-fast/ppu.cpp:90-96, io.cpp:251-260, background.cpp:31, mode7.cpp:8).
