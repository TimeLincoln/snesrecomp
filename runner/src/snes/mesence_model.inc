/* The mesence timing model (experimental; referee: MesenCE): a FULL execution model built from MesenCE's source (nesdev-org/MesenCE 7756516, Core/SNES/, behavior
 * only, nothing copied), user decision 2026-12-08. Every rule below carries its MesenCE file:line; every difference from the bsnes model is labeled behavior (what
 * accesses happen) or timing (how long, where events land) per spec 6.2a, and listed in designs/facts/mesence-conformance.md.
 * The S-CPU side is here (bus rows, cut rules, 65816 overrides); the DMA/HDMA/refresh, PPU counter and joypad rows are in shapes/scpu_*.c under SHAPE_REF_MESENCE. */
/* included by shape_models_builtin.c (so every link that has the registry has the model) */

static ShapeModel k_mesence = { "mesence", NULL, 0, 0, NULL, 0,
                         "experimental; referee: MesenCE (nesdev-org/MesenCE 7756516, Core/SNES/, behavior only, never copied). Built from MesenCE's source, not verified against hardware, "
                         "bsnes or the fpga core; every difference from bsnes is a behavior override or timing data, listed in facts/mesence-conformance.md",
                         0, SHM_F_EXPERIMENTAL, "MesenCE", NULL, 0, 0 /* dummy_write_starts */, 0 /* stop_clocks */, 0 /* stop_blocked: all from the S-CPU cost table and unit (em_scpu.h) */,
                         NULL /* reset */,
                         0, NULL /* halts_in_cycle */, NULL /* scpu */, 0, NULL /* halts_after_sample */ };
