/* Every bsnes/fpga difference in the DMA, halt and bus tables and in the model's cut rules, labeled by axis (spec 6.2a): TIMING = the same accesses with
 * different lengths or landing (table data); BEHAVIOR = a different access sequence or effect (a named override owned by the model). in_old_core 1: the
 * two reference sets (or the model rules) differ in that field, the fpga set carrying the fpga core's value and the old core charging the bsnes one;
 * 0: reported only (the reference differs, the tables are equal). */
#include "dma_shape.h"
static const RefDiff s_diffs[] = {
  /* in the tables */
  { "cx4", "cx4.dma", "src_adjust_dst_ram", REF_DIFF_TIMING, 1, "0", "-1",
    "cx4.c cx4_dma src_wait-1 (docs/TIMING_REFERENCE.md 'DMA byte into data RAM'; MiSTer DMA_WAIT_CNT): same accesses, one cycle fewer" },
  { "scpu", "scpu.halt", "native_seen_read_lead", REF_DIFF_TIMING, 1, "4", "0",
    "bsnes step<speed-4>+step<4>: an HDMA/refresh is seen 4 clocks before a read's end; fpga only at cycle ends (spec 5.3)" },
  { "scpu", "scpu.halt", "native_publish_rule", REF_DIFF_TIMING, 1, "MID_READ", "CYCLE_END",
    "bsnes lands the refresh stall 4 before a read's end; fpga at the end of the cycle holding the point" },
  /* the fpga set takes the fpga core's values where the old core never modeled them (spec 1.3a, D6): the tables differ, the old core charges the bsnes value */
  { "scpu", "scpu.general", "setup_clocks", REF_DIFF_TIMING, 1, "8", "2", "facts/dma-fpga-sim.md 'General DMA' (112 microtests, exact fit): D = 2 + 8 nch + 8 N" },
  { "scpu", "scpu.general", "setup_unplaced", REF_DIFF_TIMING, 1, "12", "6", "derived: the old core's stand-in is the set-up plus 4 (alignment average); not measured" },
  { "scpu", "scpu.general", "align_offset", REF_DIFF_TIMING, 1, "0", "1", "facts/dma-fpga-sim.md: the body starts at the first t = 7 mod 8 strictly after the preempted cycle's start (bsnes: t = 0 mod 8)" },
  { "scpu", "scpu.general", "refresh_in_resume_rounding", REF_DIFF_TIMING, 1, "0 (excluded)", "1 (counted)", "facts/dma-fpga-sim.md 'Refresh': the 40 clocks count in the CPU resume-grid rounding (halt +36/+42, not +40)" },
  { "scpu", "scpu.hdma", "setup_clocks", REF_DIFF_TIMING, 1, "8", "9", "facts/dma-fpga-sim.md 'HDMA': fixed part 9 (init 9 + 8 nch direct, line 9 + sum(8 + 8 bytes))" },
  { "scpu", "scpu.hdma", "setup_unplaced", REF_DIFF_TIMING, 1, "18", "19", "derived with the fixed part; not measured" },
  { "scpu", "scpu.hdma", "halt_overhead_unplaced", REF_DIFF_TIMING, 1, "18", "19", "derived with the fixed part; not measured" },
  { "scpu", "scpu.halt", "pos_base (refresh)", REF_DIFF_TIMING, 1, "538 - (line_start & 7)", "526 + (line_start & 7)", "facts/dma-fpga-sim.md 'Within-instruction landing' (14823 halts): REFRESH_EN3 rises at line clock 526 + (line_start & 7); the halt starts at the first cycle end at or after it" },
  { "scpu", "scpu.halt", "pos_base (HDMA line)", REF_DIFF_TIMING, 1, "1104", "1092", "facts/dma-fpga-sim.md: the request is the HBLANK rise at line clock 1092 (the halt starts 1104..1118 through the start + 3 rule)" },
  { "scpu", "scpu.halt", "pos_base (HDMA init)", REF_DIFF_TIMING, 1, "12 + (line_start & 7)", "24 + (line_start & 7), assumed", "facts/dma-fpga-sim.md 'HDMA': init around hclk 24-32; the init edge itself was not measured" },
  { "scpu", "model scpu cut rules", "HDMA seen point", REF_DIFF_TIMING, 1, "every cycle end and a read's end - 4, lag 1", "one point: cycle start + 3 (SHP_CHK_START_PLUS(3)), lag 1, no end check", "facts/dma-fpga-sim.md 'Within-instruction landing' (5130 + 1215 halts, every cycle kind and length)" },
  { "scpu", "scpu.halt", "publish_rule (refresh)", REF_DIFF_TIMING, 1, "MID_READ", "CYCLE_END", "bsnes cpu/timing.cpp:53-61 (the refresh runs after step<speed-4>); the old core publishes at the cycle end under both references (D7: the bsnes table is 4 clocks earlier than the old core's entry for a point in a read's first part)" },
  { "scpu", "scpu.halt", "init_event_cycles (HDMA init)", REF_DIFF_TIMING, 1, "0", "2 (6 clocks each)", "bsnes cpu/timing.cpp:179-202 has no delay of a DMA start by the HDMA init event (HDMA first, then DMA, in one dmaEdge); the rule is the old core's MesenCE measurement (snes.c $420B handler), kept in the fpga row" },
  { "scpu", "model scpu cut rules", "refresh publication (D7)", REF_DIFF_TIMING, 1, "mid-read: 4 clocks before a read's end (step<speed-4>)", "at the cycle end", "bsnes cpu/timing.cpp step(); facts/dma-fpga-sim.md (the new core's bsnes rows are 4 clocks earlier than the old core's published entry)" },
  /* native columns (this branch): the bsnes values come from the complete bsnes source, the fpga values from facts/dma-fpga-sim.md where measured; in_old_core 1: the old core
   * has no such rule (it cuts at its own clock and charges one length per unit shape), so only the new core's tables carry them */
  { "scpu", "scpu.general", "native.landing", REF_DIFF_TIMING, 1, "HDMA: set-up end (age != 0), slot ends (age >= 16), never in the tail; refresh: every step end (align, set-up, channel 8, byte 4+4, tail)",
    "HDMA: set-up end, slot ends, never in the tail (slots measured, the rest assumed); refresh: slot boundaries (measured), part ends otherwise (assumed); no age rule (assumed)",
    "bsnes cpu/timing.cpp:53,179-216, dma.cpp:19,111,117 (complete source); facts/dma-fpga-sim.md 'HDMA' (hdmadma: H block at the next slot boundary) and 'Refresh' (slot boundary inside long DMA)" },
  { "scpu", "scpu.hdma", "native.landing", REF_DIFF_TIMING, 1, "a refresh cuts an HDMA at any 4-clock step end (also nested); no HDMA cuts an HDMA", "atomic (no cut), assumed: refresh inside an HDMA H block was not measured",
    "bsnes cpu/timing.cpp:53, dma.cpp:64-69; facts/dma-fpga-sim.md (not measured)" },
  { "scpu", "scpu.hdma", "native.nested", REF_DIFF_TIMING, 1, "an HDMA inside a DMA: align step 8 - dmaCounter() (not counted), 8 + work counted, no tail", "H block 9 + work at the slot boundary: no alignment (measured), counted in the resume rounding (assumed), no tail",
    "bsnes cpu/timing.cpp:173-190, dma.cpp:35-41 (the partial copy had no align step); facts/dma-fpga-sim.md 'HDMA during general DMA' (24-25 clocks, 1 channel mode 0)" },
  { "sa1", "sa1.dma", "lead_by_kind", REF_DIFF_TIMING, 1, "0 (the ROM read is inside the slot's step)", "2 SA-1 clocks before the first ROM-sourced byte (the old core)", "bsnes sa1/dma.cpp:20,28 (rom.readSA1 after the steps, no word fetch); sa1.c dma_slot rom_ready" },
  { "sa1", "sa1.dma", "native.device", REF_DIFF_TIMING, 1, "conflict tests after each byte's steps: ROM->BW-RAM BW, BW; ROM->I-RAM I-RAM|ROM, I-RAM; BW<->I-RAM BW|I-RAM, BW (+1 clock each)", "none (the old core's arbitration with the S-CPU log, the hold windows of the bus table)", "bsnes sa1/dma.cpp:8-45" },
  { "cx4", "cx4.dma", "native.device", REF_DIFF_TIMING, 1, "an access outside ROM and cartridge RAM costs 0 Cx4 clocks (access_other_adjust -1)", "1 (as the old core; not measured separately)", "bsnes processor/hg51b/hg51b.cpp:19-23; cx4.c cx4_wait returns 1" },
  /* behavior differences that live in the chips agent's tables (listed so one place has all of them) */
  { "cx4", "cx4 page load", "reads per page load", REF_DIFF_BEHAVIOR, 0, "256", "512", "cx4.c / MiSTer (chips table, feat/shapes-chips; not in this branch)" },
  { "cx4", "cx4 bus", "$2E/$2F read cost", REF_DIFF_TIMING, 0, "1 + wait", "wait", "cx4.c (chips table; not in this branch)" },
};
unsigned ref_diffs(const RefDiff **out) { if (out) *out = s_diffs; return (unsigned)(sizeof s_diffs / sizeof *s_diffs); }
