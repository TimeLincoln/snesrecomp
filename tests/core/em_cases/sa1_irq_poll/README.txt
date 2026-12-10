probe.sfc: built by gen.py (python3 -I gen.py [path of refs/bsnes-probes/tools]). golden.dig: the F lines of fields 1-20 of the bsnes v115 probe build's digest of probe.sfc
(refs/bsnes-probes/tools/run.sh probe.sfc OUT 20; grep '^F ' OUT/dig.txt). Case of the row sa1_irq_poll_at_last_cycle (em_model.h).
