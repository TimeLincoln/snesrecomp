probe.sfc: built by gen.py (python3 -I gen.py [path of refs/bsnes-probes/tools]). golden.dig: the F lines of fields 1-14 of the bsnes v115 probe build's digest of probe.sfc
(refs/bsnes-probes/tools/run.sh probe.sfc OUT 14; grep '^F ' OUT/dig.txt). Case of an IRQ pending at the same poll as an NMI entry (IRQ storm; the first such NMI is of field 11).
