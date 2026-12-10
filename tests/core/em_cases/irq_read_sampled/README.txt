probe.sfc: built by gen.py (python3 -I gen.py [path of refs/bsnes-probes/tools]). golden.dig: the F lines of fields 1-6 of the bsnes v115 probe build's digest of probe.sfc
(refs/bsnes-probes/tools/run.sh probe.sfc OUT 6; grep '^F [1-6] ' OUT/dig.txt). Case of the row timeup_withdraws_sampled (em_model.h).
