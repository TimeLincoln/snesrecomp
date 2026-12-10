probe.sfc: built by gen.py (python3 -I gen.py [path of refs/bsnes-probes/tools]). golden.dig: the F lines of fields 1-4 of the bsnes v115 probe build digest of probe.sfc
(refs/bsnes-probes/tools/run.sh probe.sfc OUT 4; grep "^F " OUT/dig.txt). Case of the row dma.preempts_wait_cycle (em_model.h).
