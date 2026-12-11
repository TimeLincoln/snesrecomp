probe.sfc: built by gen.py (python3 -I gen.py [path of refs/bsnes-probes/tools]). golden.dig: the F lines of fields 1-12 of the bsnes v115 probe build's digest of probe.sfc
(refs/bsnes-probes/tools/run.sh probe.sfc OUT 12; grep '^F ' OUT/dig.txt). Guard of the SA-1 cut (row sa1_catchup_edge): no row of its own.
