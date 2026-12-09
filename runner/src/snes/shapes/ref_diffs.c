/* Every bsnes/fpga difference in the DMA, halt and bus tables, labeled by axis (spec 6.2a): TIMING = the same accesses with different lengths or
 * landing (table data); BEHAVIOR = a different access sequence or effect (a named override owned by the model). in_old_core: the old core
 * models it (the two reference sets differ in that field); 0: the reference differs but the old core does not read snes_timing_ref() there,
 * so the table columns are equal and the difference is reported only (halt_shapes.h "native" columns carry the reference value where known). */
#include "dma_shape.h"
static const RefDiff s_diffs[] = {
  /* in the tables */
  { "cx4", "cx4.dma", "src_adjust_dst_ram", REF_DIFF_TIMING, 1, "0", "-1",
    "cx4.c cx4_dma src_wait-1 (docs/TIMING_REFERENCE.md 'DMA byte into data RAM'; MiSTer DMA_WAIT_CNT): same accesses, one cycle fewer" },
  { "scpu", "scpu.halt", "native_seen_read_lead", REF_DIFF_TIMING, 1, "4", "0",
    "bsnes step<speed-4>+step<4>: an HDMA/refresh is seen 4 clocks before a read's end; fpga only at cycle ends (spec 5.3)" },
  { "scpu", "scpu.halt", "native_publish_rule", REF_DIFF_TIMING, 1, "MID_READ", "CYCLE_END",
    "bsnes lands the refresh stall 4 before a read's end; fpga at the end of the cycle holding the point" },
  /* reported, not modeled by the old core (it never reads the reference for these) */
  { "scpu", "scpu.general", "setup_clocks", REF_DIFF_TIMING, 0, "8", "2", "docs/TIMING_REFERENCE.md: fpga DMA set-up 2 vs bsnes 8 (simulation)" },
  { "scpu", "scpu.halt", "pos_base (refresh)", REF_DIFF_TIMING, 0, "538 - (line&7)", "521..537, slot quantized", "MiSTer simulation, docs/TIMING_REFERENCE.md" },
  { "scpu", "scpu.hdma", "channel_clocks (fixed part)", REF_DIFF_TIMING, 0, "8", "9", "MiSTer simulation, facts/dma-fpga-sim.md" },
  { "scpu", "scpu.halt", "pos_base (HDMA init)", REF_DIFF_TIMING, 0, "12 + (line0&7)", "differs (measured position)", "facts/dma-fpga-sim.md" },
  { "scpu", "scpu.halt", "refresh in CPU resume rounding", REF_DIFF_TIMING, 0, "separate", "counted in the rounding", "facts/dma-halt-refresh.md" },
  /* behavior differences that live in the chips agent's tables (listed so one place has all of them) */
  { "cx4", "cx4 page load", "reads per page load", REF_DIFF_BEHAVIOR, 0, "256", "512", "cx4.c / MiSTer (chips table, feat/shapes-chips; not in this branch)" },
  { "cx4", "cx4 bus", "$2E/$2F read cost", REF_DIFF_TIMING, 0, "1 + wait", "wait", "cx4.c (chips table; not in this branch)" },
};
unsigned ref_diffs(const RefDiff **out) { if (out) *out = s_diffs; return (unsigned)(sizeof s_diffs / sizeof *s_diffs); }
