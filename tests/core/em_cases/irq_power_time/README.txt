probe.sfc: built by gen.py (python3 -I gen.py [path of refs/bsnes-probes/tools]). golden.dig: the F lines of fields 1-24 of the bsnes v115 probe build's digest of probe.sfc
(refs/bsnes-probes/tools/run.sh probe.sfc OUT 24; grep '^F ' OUT/dig.txt). Case of the S-CPU power-on values of the H/V-IRQ compare registers ($4207-$420A).
