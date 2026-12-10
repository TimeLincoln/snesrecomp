#include "scpu_timing.h"
#include "device_shapes.h"
#include <string.h>

#define ALL QM_ANY_EVENT
#define SRC_SNES "constant: runner/src/snes/snes.c"

static const QmEdge s_mul_edges[8] = {
  {6, ALL, 0, 0}, {12, ALL, 0, 0}, {18, ALL, 0, 0}, {24, ALL, 0, 0}, {30, ALL, 0, 0}, {36, ALL, 0, 0}, {42, ALL, 0, 0}, {48, ALL, 0, 0} };
static const QmEdge s_div_edges[16] = {
  {6, ALL, 0, 0}, {12, ALL, 0, 0}, {18, ALL, 0, 0}, {24, ALL, 0, 0}, {30, ALL, 0, 0}, {36, ALL, 0, 0}, {42, ALL, 0, 0}, {48, ALL, 0, 0},
  {54, ALL, 0, 0}, {60, ALL, 0, 0}, {66, ALL, 0, 0}, {72, ALL, 0, 0}, {78, ALL, 0, 0}, {84, ALL, 0, 0}, {90, ALL, 0, 0}, {96, ALL, 0, 0} };
static QmEdge s_joy_edges[17];   /* every 256 clocks: filled once (bit boundaries of the 17 x 256 read) */

#define E(i, nm, anc, un, kind, fl, due_, len_, vis_, per_, ph_, cnt_, src) \
  [i] = { (i), (anc), (un), (kind), (fl), 0, (due_), (len_), (vis_), (per_), (ph_), (cnt_), 0, 0, (nm), (src) }

/* Values: the probe (tests/shapes/scpu_timing_test.c) measures each from the old core at both references; where a row says
 * "constant" the old core holds it as a literal and the row cites it. */
static DevEntry s_events[SCPU_E_COUNT] = {
  E(SCPU_E_RDNMI_SET, "rdnmi_set", DEV_A_VBLANK_LINE, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test (first clock a $4210 read sees bit 7 = vblank line start); snes.c:snes_line_start_events:802"),
  E(SCPU_E_RDNMI_CLEAR_FIELD, "rdnmi_clear_field", DEV_A_FIELD_START, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test; snes.c:snes_advance_beam:987,1059"),
  E(SCPU_E_RDNMI_CLEAR_READ, "rdnmi_clear_read", DEV_A_ACCESS, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test (second read 0); snes.c:snes_readReg case 0x4210:1652"),
  E(SCPU_E_NMI_LINE, "nmi_line", DEV_A_VBLANK_LINE, DEV_U_MASTER, QM_EVENT_NMI, 0, 6, 0, 0, 0, 0, 0,
    "constant: beam_frame_driver.c:BFD_NMI_LINE_CLOCKS:296 (6 clocks into line 225; the RDNMI flag above is set at H=0: two copies)"),
  E(SCPU_E_NMI_SEEN, "nmi_seen", DEV_A_VBLANK_LINE, DEV_U_MASTER, QM_EVENT_NMI, 0, 12, 0, 0, 0, 0, 0,
    "MOVED to the execution model (ShapeModel.scpu->nmi_seen, shape_models_builtin.c; bsnes v115: 6): this row is no longer read; kept until step (b) removes it. "
    "Was: constant: beam_frame_driver.c:BFD_NMI_SEEN_CLOCKS:297"),
  E(SCPU_E_IRQ_TARGET_H, "irq_target_h", DEV_A_LINE_START, DEV_U_MASTER, QM_EVENT_IRQ, 0, 4, 0, 0, 4, 0, 0,
    "measured: scpu_timing_test (irqMatchMaster - line start = (HTIME+1)*4); snes.h:SNES_IRQ_TARGET_H:260"),
  E(SCPU_E_IRQ_TARGET_VONLY, "irq_target_vonly", DEV_A_LINE_START, DEV_U_MASTER, QM_EVENT_IRQ, 0, 0, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test; snes.h:SNES_IRQ_TARGET_H:260 (0 with H disabled)"),
  E(SCPU_E_IRQ_LINE, "irq_line", DEV_A_IRQ_MATCH, DEV_U_MASTER, QM_EVENT_IRQ, 0, 10, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test (first clock snes_irq_line_up / a $4211 read); snes.h:SNES_IRQ_LINE_DELAY:257"),
  E(SCPU_E_IRQ_SEEN, "irq_seen", DEV_A_IRQ_MATCH, DEV_U_MASTER, QM_EVENT_IRQ, 0, 14, 0, 0, 0, 0, 0,
    "constant: snes.h:SNES_IRQ_SEEN_DELAY:258 (used by interp_bridge.c bridge_hdma_place via irqMatchMaster + SNES_IRQ_SEEN_DELAY, snes.c:942)"),
  E(SCPU_E_IRQ_WRITE_POLL, "irq_write_poll", DEV_A_WRITE, DEV_U_MASTER, QM_EVENT_IRQ, 0, 1, 0, 0, 4, 2, 4,
    "measured: scpu_timing_test (wait 1..4 by H phase); snes.c:snes_irq_reevaluate:1833 ($4200 only; due = first poll at H = 2 mod 4 strictly after the write... 4 when already on it)"),
  E(SCPU_E_IRQ_WRITE_EVAL, "irq_write_eval", DEV_A_WRITE, DEV_U_MASTER, QM_EVENT_IRQ, 0, 0, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test ($4207-$420A write: the line is up at the write's own clock); snes.c:snes_irq_reevaluate:1830"),
  E(SCPU_E_TIMEUP_CLEAR_READ, "timeup_clear_read", DEV_A_ACCESS, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test; snes.c:snes_readReg case 0x4211:1656"),
  E(SCPU_E_IRQ_BLOCK_LAST_DOT, "irq_block_last_dot", DEV_A_LINE_START, DEV_U_MASTER, QM_EVENT_IRQ, 0, 1360, 0, 0, 0, 0, 261,
    "constant: snes.c:snes_irq_match_blocked:229 (V=261, match + 4 == line length)"),
  E(SCPU_E_IRQ_SHORT_END, "irq_short_end", DEV_A_LINE_START, DEV_U_MASTER, QM_EVENT_IRQ, 0, 0, 0, 0, 0, 0, 241,
    "constant: snes.c:snes_irq_short_end_match:236 (HTIME 339 on the short line 240: match at line 241 H=0)"),
  E(SCPU_E_HBLANK_ON, "hblank_on", DEV_A_LINE_START, DEV_U_MASTER, 0, DEV_F_EXACT_ONLY, 1096, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test; snes.c:snes_hblank_at:1672 (dot 274, bsnes). Non-exact model: hPos >= 1024 at the last sync"),
  E(SCPU_E_HBLANK_OFF, "hblank_off", DEV_A_LINE_START, DEV_U_MASTER, 0, DEV_F_EXACT_ONLY, 4, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test; snes.c:snes_hblank_at:1672"),
  E(SCPU_E_VBLANK_ON, "vblank_on", DEV_A_VBLANK_LINE, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test; snes.c:snes_hvbjoy_exact_bits:2229"),
  E(SCPU_E_VBLANK_OFF, "vblank_off", DEV_A_FIELD_START, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test; snes.c:snes_hvbjoy_exact_bits:2229"),
  E(SCPU_E_AUTOJOY_BUSY, "autojoy_busy", DEV_A_VBLANK_LINE, DEV_U_MASTER, 0, DEV_F_EXACT_ONLY, 3, 4352, 0, 256, 128, 6,
    "measured: scpu_timing_test (start, length at several line alignments); snes.c:snes_autojoy_start:1676 (MesenCE autoReadClockStart; lines vbl..vbl+5)"),
  E(SCPU_E_AUTOJOY_BUSY_LEGACY, "autojoy_busy_legacy", DEV_A_VBLANK_LINE, DEV_U_MASTER, 0, 0, 0, 4224, 0, 0, 0, 0,
    "constant: snes.c:snes_advance_beam:932 (autoJoyTimer = 4224), the $4212 read path when HVBJOY_EXACT is off"),
  E(SCPU_E_AUTOJOY_DATA, "autojoy_data", DEV_A_VBLANK_LINE, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0,
    "constant: snes.c:snes_advance_beam:934 joypad_auto_read at vblank line H=0 (hardware: valid at the end of the read, 4352 later: gap)"),
  E(SCPU_E_ACCESS_SAMPLE, "access_sample", DEV_A_ACCESS, DEV_U_MASTER, 0, 0, 2, 0, 0, 0, 0, 0,
    "constant: snes.c:snes_beam_at:~308 comment (2 clocks into the bus cycle, MesenCE's sample point); the lead itself is interp_bridge_access_lead"),
  E(SCPU_E_SLHV_LATCH, "slhv_latch", DEV_A_ACCESS, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0,
    "measured: scpu_timing_test (latched dot/line = beam at the access clock); snes.c:snes_latch_position:~345, ppu.c case 0x37"),
  E(SCPU_E_LATCH_DOT_LONG1, "latch_dot_long1", DEV_A_LINE_START, DEV_U_MASTER, 0, 0, 1292, 0, 0, 0, 0, 2,
    "measured: scpu_timing_test; snes.c:snes_latch_position (h <= 1292 ? h>>2 : h <= 1310 ? (h-2)>>2 : (h-4)>>2); count = the shift"),
  E(SCPU_E_LATCH_DOT_LONG2, "latch_dot_long2", DEV_A_LINE_START, DEV_U_MASTER, 0, 0, 1310, 0, 0, 0, 0, 4,
    "measured: scpu_timing_test; snes.c:snes_latch_position"),
  E(SCPU_E_LATCH_FLIP_RESET, "latch_flip_reset", DEV_A_ACCESS, DEV_U_MASTER, 0, 0, 0, 0, 0, 0, 0, 0,
    "constant: ppu.c case 0x3f (a $213F read resets hCountSecond/vCountSecond and countersLatched); a latch does not (case 0x37)"),
  E(SCPU_E_WRAM_PORT, "wram_port", DEV_A_ACCESS, DEV_U_MASTER, 0, DEV_F_NOT_MODELED, 0, 0, 0, 0, 0, 0,
    "constant: common_rtl.c:2256,2321 ($2180 goes straight to snes_writeBBus/readBBus; no timing beyond the bus cycle)"),
  E(SCPU_E_LINE_CLOCKS, "line_clocks", DEV_A_LINE_START, DEV_U_MASTER, 0, 0, 0, 1364, 0, 0, 0, 262,
    "measured: scpu_timing_test (line starts); snes.c:snes_line_clocks:51"),
  E(SCPU_E_LINE_CLOCKS_SHORT, "line_clocks_short", DEV_A_LINE_START, DEV_U_MASTER, 0, DEV_F_EXACT_ONLY, 0, 1360, 0, 0, 0, 240,
    "measured: scpu_timing_test (short-line field); snes.c:snes_line_clocks:51 (line 240 of every other field, non-interlace)"),
  E(SCPU_E_LINE_RENDER, "line_render", DEV_A_LINE_START, DEV_U_MASTER, 0, DEV_F_APPROX, 75, 0, 0, 0, 0, 0,
    "fpga: not in facts/*fpga-sim*.md (no PPU render measurement). MiSTer rtl/PPU_PKG.vhd:67-79, PPU.vhd:901-935: the PPU works per dot (BG fetch from dot 0, first pixel out at "
    "BG_OUT_START dot 19); the whole-line leaf takes the line at the first pixel out: dot 19 = clock 76, a write at 75 precedes it. H_CNT's alignment to the line clock is not measured"),
  E(SCPU_E_AUTOJOY_SAMPLE, "autojoy_sample", DEV_A_AUTOJOY_START, DEV_U_MASTER, 0, DEV_F_EXACT_ONLY, 128, 0, 0, 0, 0, 0,
    "fpga: not in facts/dma-fpga-sim.md (it gives the busy window, not the pad sample). MiSTer rtl/CPU.vhd:1263-1316: AUTO_JOY_STRB rises with JOYRD_BUSY and falls at the next "
    "128-clock slot (JOY_POLL_CLK, 32 x 4 clocks); the pad holds its buttons from that falling edge. = bsnes"),
};

#define U(i, nm, un, fl, due_, len_, vis_, cnt_, ed, ned, src) \
  [i] = { (i), DEV_A_START_CYCLE, (un), 0, (fl), 0, (due_), (len_), (vis_), 0, 0, (cnt_), (ed), (ned), (nm), (src) }
static DevEntry s_units[SCPU_U_COUNT] = {
  U(SCPU_U_MUL, "mul", DEV_U_SCPU_CYCLE, DEV_F_VARIABLE, 1, 8, 0, 8, s_mul_edges, 8,
    "measured: scpu_timing_test (read at k cycles sees k steps; final at 8); snes.c:snes_alu_step:1531 (bsnes cpu-io.cpp:163, timing.cpp:143)"),
  U(SCPU_U_DIV, "div", DEV_U_SCPU_CYCLE, DEV_F_VARIABLE, 1, 16, 0, 16, s_div_edges, 16,
    "measured: scpu_timing_test (final at 16); snes.c:snes_alu_start:1593"),
  U(SCPU_U_MATH_REFRESH_CREDIT, "math_refresh_credit", DEV_U_COUNT, DEV_F_EXACT_ONLY, 0, 0, 0, 5, 0, 0,
    "constant: snes.c:snes_alu_sync:~1584 (n += 5 per DRAM refresh point reached, bsnes steps the unit five more times each line); tests/dma/refresh_access_settle_test.c"),
  U(SCPU_U_AUTOJOY_READ, "autojoy_read", DEV_U_MASTER, DEV_F_EXACT_ONLY, 0, 4352, 0, 17, s_joy_edges, 17,
    "constant: snes.c:snes_autojoy_busy_at:1681 (17 x 256, MesenCE); the bit edges are hardware structure, the old core is atomic"),
};

/* The bsnes row's own copies (spec 1.3a: the model's source is its truth; the fpga row keeps the old core's MesenCE values). Auto-joypad, bsnes cpu/timing.cpp:212-264: joypadEdge() runs
 * every 128 clocks of counter.cpu; on the V-blank line, at a multiple of 256 with hcounter in 130..384 the counter becomes 0, and $4212 bit 0 is set while it is below 33 (io.cpp:41,
 * cpu.hpp:123): 33 x 128 = 4224 clocks, on that line only. hcounter is even, so a start always exists. The joy registers change at counter 0 (cleared, if polling) and at the odd counters 3..33
 * (a bit shifted in every 256 clocks, read on the even counter before it). */
static DevEntry s_events_bsnes[SCPU_E_COUNT], s_units_bsnes[SCPU_U_COUNT];
static QmEdge s_joy_edges_bsnes[17];
static DevTable s_ev[DEV_REFS], s_un[DEV_REFS];
/* The mesence rows (MesenCE, behavior only). Starting point: the bsnes rows (so an entry not listed below is the bsnes value and says so in its source); the rows below are re-derived from
 * MesenCE's own mechanism. Counters tick in 2-clock steps (SnesMemoryManager.cpp:206-222); InternalRegisters::ProcessIrqCounters runs at hClock = 2 mod 4 (:103-170).
 *  $4210 flag: set at hClock 2 of the NMI line (:166-170), cleared at hClock 2 of line 0; a read clears it unless it is the NMI line before clock 6 (InternalRegisters.cpp:231-243: SCPU_E_M_RDNMI_KEEP, the row
 *   keeps the flag for clocks 2..5); the CPU's NMI input is SetNmiFlag(1) at hClock 6 (:147-149), seen at the first cycle start after it (SnesCpu.Shared.h:317-337): both at 6.
 *  IRQ: hCounter = (hClock - 10) / 4 from hClock 10, so the H match is at 10 + 4*HTIME; the flag ($4211) rises two ticks later (+4 visible to a read), the CPU line one tick after that (+8)
 *   (_needIrq 2, :89-100, :110-122); V-only: vCounter increments at hClock 6 (:147): match at 6. HTIME 0 (match at 6, three ticks), V = 0, HTIME 337-339 and the $4211 read
 *   rule that keeps the flag 4 clocks (:253-260).
 *  $4212: hblank bit when hClock < 4 or > 1096 (InternalRegisters.cpp:263): on from 1098 (even clocks), off at 4. Auto-joypad: busy flag from step 1 (start + 128) to step 34 (start + 4352) =
 *   4224 clocks from the first multiple of 256 at or after the vblank line start + 130 (InternalRegisters.cpp:53-150): the bsnes numbers; the old core's 4352 is the whole read including the
 *   128-clock strobe step. ALU: one step per CPU CYCLE counted from the write's cycle, a read sees the steps of the cycles before its own (AluMulDiv.cpp:15-52, SnesCpu.cpp:123-132):
 *   first step visible one cycle later than bsnes, a refresh adds no steps. Re-derived, equal to bsnes (cited per row): the counter latch rows ($2137/$213C/$213D/$213F), the WRAM port. */
static DevEntry s_events_mesence[SCPU_E_M_COUNT], s_units_mesence[SCPU_U_COUNT];
static QmEdge s_mul_edges_m[8], s_div_edges_m[16], s_joy_edges_m[17];
static DevTable s_ev_m, s_un_m;
static int s_ready;
static void scpu_init(void) {
  if (s_ready) return;
  for (unsigned i = 0; i < 17; i++) { s_joy_edges[i].offset = 256u * (i + 1u); s_joy_edges[i].cut_mask = ALL; }
  s_units[SCPU_U_MATH_REFRESH_CREDIT].anchor = DEV_A_NONE;
  s_units[SCPU_U_AUTOJOY_READ].anchor = DEV_A_VBLANK_LINE;
  /* the old core has no other S-CPU-side difference between bsnes and fpga: shared entries, own descriptors, except the bsnes auto-joypad. */
  memcpy(s_events_bsnes, s_events, sizeof s_events); memcpy(s_units_bsnes, s_units, sizeof s_units);
  /* fpga (s_events is its row; spec 1.3a: the fpga core's values): the CPU sees an interrupt at its flag's rise, and the model's cut rule samples that rise
   * (SHP_SAMPLE(4) IRQ, SHP_SAMPLE(-1) NMI, shape_models_builtin.c) */
  s_events[SCPU_E_IRQ_SEEN].due = 10;
  s_events[SCPU_E_IRQ_SEEN].source = "fpga: facts/dma-fpga-sim.md \"IRQ\": the IRQ flag rises at line clock 4*(HTIME+1)+10 on lines >= 1 (the match + 10; the pin 1 clock later); \"idleIRQ\": "
                                     "taken when the flag's rise <= the last cycle's start + 4 (the model's sample rule). Not settled by the facts: line 0 (+8 there) and V-only";
  s_events[SCPU_E_NMI_SEEN].due = 5;
  s_events[SCPU_E_NMI_SEEN].source = "MOVED to the execution model (ShapeModel.scpu->nmi_seen); not read. Was: fpga: facts/dma-fpga-sim.md \"NMI / $4212 / joypad\": the NMI flag rises 5 clocks after VBLANK rises (the V-blank line start); \"idleIRQ\": "
                                     "taken when the flag's rise <= the last cycle's start - 1 (the model's sample rule)";
  DevEntry *aj = &s_events_bsnes[SCPU_E_AUTOJOY_BUSY];
  aj->due = 130; aj->length = 4224; aj->period = 256; aj->phase = 0; aj->count = 1;
  aj->source = "bsnes cpu/timing.cpp:212-264 (joypadEdge: start at a counter.cpu multiple of 256 with hcounter 130..384 on vcounter == vdisp; 33 edges of 128 clocks), cpu/io.cpp:41 ($4212 bit 0 while the counter < 33)";
  s_joy_edges_bsnes[0].offset = 0; s_joy_edges_bsnes[0].cut_mask = ALL;
  for (unsigned i = 1; i < 17; i++) { s_joy_edges_bsnes[i].offset = 128u * (3u + 2u * (i - 1u)); s_joy_edges_bsnes[i].cut_mask = ALL; }
  s_units_bsnes[SCPU_U_AUTOJOY_READ].length = 4224; s_units_bsnes[SCPU_U_AUTOJOY_READ].edges = s_joy_edges_bsnes;
  s_units_bsnes[SCPU_U_AUTOJOY_READ].source = "bsnes cpu/timing.cpp:231-264: cleared at counter 0, a bit shifted in at each odd counter 3..33 (every 256 clocks)";
  s_events_bsnes[SCPU_E_AUTOJOY_SAMPLE].source = "bsnes cpu/timing.cpp:228-240 (joypadEdge: counter 0 latches 1 at the read's start, counter 1, 128 clocks later, latches 0), "
                                                 "controller/gamepad/gamepad.cpp Gamepad::latch (the buttons are sampled on the falling edge)";
  DevEntry *lr = &s_events_bsnes[SCPU_E_LINE_RENDER];
  lr->due = 512; lr->flags = 0;
  lr->source = "bsnes sfc/ppu-fast/ppu.cpp:81-99 (the default PPU, configuration.hpp:38 hacks.ppu.fast = true): main() runs scanline() at the line start, step(renderCycle()), then "
               "lines[y].cache() copies the registers for y 1..239 (line.cpp:28-38); renderCycle = 512 (configuration.hpp:42; bsnes's per-title list in target-bsnes/program/hacks.cpp is "
               "not modeled). A register write first syncs the PPU (io.cpp:193 cpu.synchronizePPU) and the PPU yields at equal clocks (ppu.cpp:63-79), so a write at 512 still reaches the line";
  /* mesence */
  memcpy(s_events_mesence, s_events_bsnes, sizeof s_events_bsnes); memcpy(s_units_mesence, s_units_bsnes, sizeof s_units_bsnes);
  /* the mesence-only rows (SCPU_E_M_*) */
#define MX(ix, nm, anc, kind, due_, len_, cnt_, src_) do { DevEntry *x = &s_events_mesence[ix]; memset(x, 0, sizeof *x); x->id = (ix); x->anchor = (anc); x->unit = DEV_U_MASTER; x->qm_kind = (kind); \
    x->due = (due_); x->length = (len_); x->count = (cnt_); x->name = (nm); x->source = (src_); } while (0)
  MX(SCPU_E_M_IRQ_TARGET_H0, "irq_target_h0", DEV_A_LINE_START, QM_EVENT_IRQ, 6, 0, 0, "MesenCE InternalRegisters.h:103-170: HTIME 0 matches at hClock 6 (_hCounter = 0 there) and the level rise at 6 takes three ticks (:84-86 _needIrq = 3)");
  MX(SCPU_E_M_IRQ_LINE_H0, "irq_line_h0", DEV_A_IRQ_MATCH, QM_EVENT_IRQ, 8, 0, 0, "MesenCE InternalRegisters.h:84-86,110-122: _needIrq 3: SetIrqFlag at the third call after the rise: $4211 sees it 8 clocks after the match");
  MX(SCPU_E_M_IRQ_SEEN_H0, "irq_seen_h0", DEV_A_IRQ_MATCH, QM_EVENT_IRQ, 12, 0, 0, "MesenCE InternalRegisters.h:110-122: SetIrqSource(Ppu) at the fourth call: the CPU line is up 12 clocks after the match");
  MX(SCPU_E_M_IRQ_TARGET_V0, "irq_target_v0", DEV_A_LINE_START, QM_EVENT_IRQ, 2, 0, 0, "MesenCE InternalRegisters.h:158-165: the V counter is reset to 0 at hClock 2 of line 0, where VTIME 0 (H disabled) matches (V >= 1 matches at 6, :145-149)");
  MX(SCPU_E_M_IRQ_V0_H339, "irq_v0_h339", DEV_A_FIELD_START, QM_EVENT_IRQ, 2, 0, 0, "MesenCE InternalRegisters.h:155-165: at hClock 2 of line 0 the H counter reaches 339 and the V counter is reset to 0 in the same call: HTIME 339 with VTIME 0 matches there (and again at clock 2 of line 1, while the V counter is still 0)");
  MX(SCPU_E_M_RDNMI_KEEP, "rdnmi_keep", DEV_A_VBLANK_LINE, 0, 2, 4, 0, "MesenCE InternalRegisters.cpp:231-243: a $4210 read clears the flag unless hClock < 6 on the NMI line (the flag is set at clock 2): clocks 2..5 keep it");
  MX(SCPU_E_M_TIMEUP_KEEP, "timeup_keep", DEV_A_IRQ_MATCH, 0, 4, 4, 0, "MesenCE InternalRegisters.cpp:253-260: a $4211 read clears the flag only when _needIrq is 0: from the flag (match + 4) until the CPU line comes up (4 clocks later; with HTIME 0 from match + 8)");
#define MEV(id, due_, src_) do { s_events_mesence[id].due = (due_); s_events_mesence[id].source = (src_); } while (0)
  MEV(SCPU_E_RDNMI_SET, 2, "MesenCE InternalRegisters.h:166-170: _nmiFlag set in ProcessIrqCounters at hClock 2 of the NMI line; a read sees it from clock 2");
  MEV(SCPU_E_RDNMI_CLEAR_FIELD, 2, "MesenCE InternalRegisters.h:166-172: cleared at hClock 2 of line 0");
  MEV(SCPU_E_NMI_LINE, 6, "MesenCE InternalRegisters.h:147-149: SetNmiFlag(1) at hClock 6 of the NMI line (when $4200.7)");
  MEV(SCPU_E_NMI_SEEN, 6, "MOVED to the execution model (ShapeModel.scpu->nmi_seen); not read. Was: MesenCE SnesCpu.Shared.h:317-337: NeedNmi at the first cycle start after SetNmiFlag(1) (counter 1): the cut rule samples at the start of the last cycle");
  MEV(SCPU_E_IRQ_TARGET_H, 10, "MesenCE InternalRegisters.h:103-170: hCounter == HTIME at hClock 10 + 4 * HTIME (HTIME 0: SCPU_E_M_IRQ_TARGET_H0)");
  s_events_mesence[SCPU_E_IRQ_TARGET_H].period = 4;
  MEV(SCPU_E_IRQ_TARGET_VONLY, 6, "MesenCE InternalRegisters.h:145-149: vCounter increments at hClock 6; with H disabled the level rises there (V = 0: SCPU_E_M_IRQ_TARGET_V0)");
  MEV(SCPU_E_IRQ_LINE, 4, "MesenCE InternalRegisters.h:89-122: _needIrq 2, SetIrqFlag at the second ProcessIrqCounters after the match: $4211 sees it 4 clocks after the match");
  MEV(SCPU_E_IRQ_SEEN, 8, "MesenCE InternalRegisters.h:110-122: SetIrqSource(Ppu) at the third call: the CPU line is up 8 clocks after the match");
  MEV(SCPU_E_LINE_RENDER, 87, "MesenCE SnesPpu.cpp:931-985 RenderScanline: the PPU draws per dot, pixel x once GetCycle() >= x + 22 (:953-954); a register access first renders up to "
      "the current dot (Write :1985-1989, Read :1814-1818). The whole-line leaf takes the line at pixel 0: drawn by the first render at hClock 88 (GetCycle :93-104), so a write at 87 reaches it");
  s_events_mesence[SCPU_E_LINE_RENDER].flags = DEV_F_APPROX;
  MEV(SCPU_E_HBLANK_ON, 1098, "MesenCE InternalRegisters.cpp:263: bit 6 when hClock < 4 or > 274 * 4 (hClock is even)");
  s_events_mesence[SCPU_E_AUTOJOY_BUSY].source = "MesenCE InternalRegisters.cpp:53-150: busy (step 1 to step 34) 33 x 128 = 4224 clocks from the first multiple of 256 at or after the vblank line start + 130 (= bsnes)";
  s_events_mesence[SCPU_E_AUTOJOY_BUSY_LEGACY].source = "not used by the mesence model (the exact status model applies); bsnes row kept";
  s_events_mesence[SCPU_E_AUTOJOY_DATA].source = "MesenCE InternalRegisters.cpp:100-125: the joy registers are cleared at busy start and shifted at steps 4,6..34; valid at busy end (= bsnes). bsnes row kept";
  for (unsigned i = 0; i < SCPU_E_COUNT; i++) if (!strncmp(s_events_mesence[i].source, "measured", 8) || !strncmp(s_events_mesence[i].source, "constant", 8) || !strncmp(s_events_mesence[i].source, "bsnes", 5))
    if (i != SCPU_E_AUTOJOY_BUSY) s_events_mesence[i].source = "not re-derived: the bsnes row's value kept (not read from MesenCE; no known difference)";
#define MSRC(id, src_) s_events_mesence[id].source = (src_)
  MSRC(SCPU_E_AUTOJOY_SAMPLE, "MesenCE InternalRegisters.cpp:82-108: strobe up at step 0, busy at step 1 (the read's start), strobe down at step 2 (start + 128); "
       "BaseControlDevice.cpp:67-75: the pad refreshes its state on the falling edge (= bsnes)");
  MSRC(SCPU_E_ACCESS_SAMPLE, "MesenCE SnesMemoryManager.cpp:267-288 Read: speed - 4 clocks run, then the handler reads, then 4 more: a 6-clock register read samples 2 clocks into its cycle (the joypad ports, 12 clocks: 8); = the old core's value");
  MSRC(SCPU_E_SLHV_LATCH, "MesenCE SnesPpu.cpp:1833-1840,1769-1774: a $2137 read latches the beam at the access's own sample clock (only when $4201 bit 7 is set); $213C/$213D read the latched counters (:1905-1935)");
  MSRC(SCPU_E_LATCH_DOT_LONG1, "MesenCE SnesPpu.cpp:93-104 GetCycle: hClock <= 1292 -> hClock >> 2; shift 2 above (= the bsnes thresholds, transcribed in tests/shapes/mesence_events_test.c)");
  MSRC(SCPU_E_LATCH_DOT_LONG2, "MesenCE SnesPpu.cpp:93-104 GetCycle: hClock <= 1310 -> (hClock - 2) >> 2; (hClock - 4) >> 2 above");
  MSRC(SCPU_E_LATCH_FLIP_RESET, "MesenCE SnesPpu.cpp:1949-1966: a $213F read resets both toggles (:1965-1966) and clears the latched flag only when $4201 bit 7 is set (:1960-1962); a $2137 latch does not reset the toggles");
  MSRC(SCPU_E_WRAM_PORT, "MesenCE RegisterHandlerB.cpp:31-36,65-74: $2180 reads and writes the work RAM at the access with no timing beyond the bus cycle (the position register increments on a write); not modeled, as bsnes");
  MSRC(SCPU_E_LINE_CLOCKS, "MesenCE SnesPpu.cpp:407-409 ProcessEndOfScanline: a line ends at hClock 1364");
  MSRC(SCPU_E_LINE_CLOCKS_SHORT, "MesenCE SnesPpu.cpp:409: hClock 1360 ends line 240 of the odd frame in non-interlace");
  MSRC(SCPU_E_RDNMI_CLEAR_READ, "MesenCE InternalRegisters.cpp:231-243: a $4210 read clears the flag, except at clocks 2..5 of the NMI line (SCPU_E_M_RDNMI_KEEP)");
  MSRC(SCPU_E_TIMEUP_CLEAR_READ, "MesenCE InternalRegisters.cpp:253-260: a $4211 read returns the flag and clears it unless _needIrq is still up (SCPU_E_M_TIMEUP_KEEP); before the flag it returns 0");
  s_units_mesence[SCPU_U_MUL].due = 2; s_units_mesence[SCPU_U_MUL].length = 9;
  s_units_mesence[SCPU_U_MUL].source = "MesenCE AluMulDiv.cpp:15-52,76-95: 8 steps, one per CPU cycle counted from the write's cycle; a read runs to its cycle - 1: step k is visible at the k+1th cycle after the write";
  s_units_mesence[SCPU_U_DIV].due = 2; s_units_mesence[SCPU_U_DIV].length = 17;
  s_units_mesence[SCPU_U_DIV].source = "MesenCE AluMulDiv.cpp:15-52,98-107: 16 steps, one per CPU cycle, visible one cycle later than bsnes";
  for (unsigned i = 0; i < 8; i++) s_mul_edges_m[i] = (QmEdge){ 6u * (i + 2u), ALL, 0, 0 };
  for (unsigned i = 0; i < 16; i++) s_div_edges_m[i] = (QmEdge){ 6u * (i + 2u), ALL, 0, 0 };
  s_units_mesence[SCPU_U_MUL].edges = s_mul_edges_m; s_units_mesence[SCPU_U_DIV].edges = s_div_edges_m;
  s_units_mesence[SCPU_U_MATH_REFRESH_CREDIT].count = 0;
  s_units_mesence[SCPU_U_MATH_REFRESH_CREDIT].source = "MesenCE AluMulDiv.cpp:15-52: steps are counted in CPU cycles (SnesCpu.cpp:125); a refresh stall adds none (bsnes steps its ALU five more times a line)";
  for (unsigned i = 0; i < 17; i++) s_joy_edges_m[i] = s_joy_edges_bsnes[i];
  s_units_mesence[SCPU_U_AUTOJOY_READ].edges = s_joy_edges_m;
  s_units_mesence[SCPU_U_AUTOJOY_READ].source = "MesenCE InternalRegisters.cpp:100-125: cleared at busy start, shifted at steps 4,6..34 (offsets 384 + 256 i from busy start) = bsnes";
  s_events_mesence[SCPU_E_IRQ_BLOCK_LAST_DOT].due = 1366; s_events_mesence[SCPU_E_IRQ_BLOCK_LAST_DOT].length = 1;
  s_events_mesence[SCPU_E_IRQ_BLOCK_LAST_DOT].source = "MesenCE InternalRegisters.h:155-165,92-94: HTIME 339 reaches its match at clock 2 of the NEXT line, in the call that resets the V counter on line 0: with H and V both enabled the last line (261, or 262 in the long field; length 1 = the field's last line) has no match";
  s_events_mesence[SCPU_E_IRQ_SHORT_END].due = -1; s_events_mesence[SCPU_E_IRQ_SHORT_END].count = 241;
  s_events_mesence[SCPU_E_IRQ_SHORT_END].source = "MesenCE InternalRegisters.h:151-170, SnesPpu.cpp:409: no match: on the 1360-clock line 240 the H counter reaches only 338 at clock 2 of line 241 (HTIME 338 matches there, the linear formula), HTIME 339 does not exist (due < 0)";
  /* rows moved to the execution model (ShapeModel.scpu, fix/bsnes-exec): no longer read, kept (values unchanged, so the hashes too) until step (b) removes them */
  { DevEntry *evs[3] = { s_events, s_events_bsnes, s_events_mesence }, *uns[3] = { s_units, s_units_bsnes, s_units_mesence };
    for (unsigned k = 0; k < 3; k++) {
      evs[k][SCPU_E_AUTOJOY_BUSY].source = "MOVED to the execution model (ShapeModel.scpu->joy: start, busy; bsnes v115 first 256-multiple at or after the vblank line, 4096): not read";
      evs[k][SCPU_E_AUTOJOY_SAMPLE].source = "MOVED to the execution model (ShapeModel.scpu->joy.sample; bsnes v115 0): not read";
      evs[k][SCPU_E_ACCESS_SAMPLE].source = "MOVED to the execution model (ShapeModel.scpu->read_sample / read_sample_end; bsnes v115 the cycle's length - 4): not read by the core "
                                            "(tests of 6-clock reads still take its 2, equal to every model's rule there)";
      evs[k][SCPU_E_RDNMI_SET].source = "MOVED to the execution model (ShapeModel.scpu->rdnmi_set; bsnes v115 2): not read by the core";
      evs[k][SCPU_E_RDNMI_CLEAR_FIELD].source = "MOVED to the execution model (ShapeModel.scpu->rdnmi_clear; bsnes v115 2): not read by the core";
      evs[k][SCPU_E_IRQ_SHORT_END].source = k == 2 ? "MOVED to the execution model (ShapeModel.scpu->irq_short_end_*): not read by the core. Was: MesenCE InternalRegisters.h:151-170, "
                                                     "SnesPpu.cpp:409: no match on the 1360-clock line (due < 0)"
                                                   : "MOVED to the execution model (ShapeModel.scpu->irq_short_end_*; bsnes v115 none): not read by the core";
      if (k == 2) {
        evs[k][SCPU_E_RDNMI_SET].source = "MOVED to the execution model (ShapeModel.scpu->rdnmi_set): not read by the core. Was: MesenCE InternalRegisters.h:166-170: _nmiFlag set in "
                                          "ProcessIrqCounters at hClock 2 of the NMI line; a read sees it from clock 2";
        evs[k][SCPU_E_RDNMI_CLEAR_FIELD].source = "MOVED to the execution model (ShapeModel.scpu->rdnmi_clear): not read by the core. Was: MesenCE InternalRegisters.h:166-172: cleared at hClock 2 of line 0";
      }
      if (k == 2) evs[k][SCPU_E_ACCESS_SAMPLE].source = "MOVED to the execution model (ShapeModel.scpu->read_sample): not read by the core. Was: MesenCE SnesMemoryManager.cpp:267-288 "
                                                        "Read: speed - 4 clocks run, then the handler reads: a 6-clock register read samples 2 clocks into its cycle; = the old core's value";
      uns[k][SCPU_U_AUTOJOY_READ].source = "MOVED to the execution model (ShapeModel.scpu->joy.edges; bsnes v115 clear and bit 0 at the start, one bit per 256): not read";
    } }
  dev_table_init(&s_ev_m, "scpu-events/mesence", DEV_REF_BSNES, QM_SHAPE_EVENT, s_events_mesence, SCPU_E_M_COUNT);
  dev_table_init(&s_un_m, "scpu-units/mesence", DEV_REF_BSNES, QM_SHAPE_UNIT, s_units_mesence, SCPU_U_COUNT);
  dev_table_init(&s_ev[DEV_REF_BSNES], "scpu-events/bsnes", DEV_REF_BSNES, QM_SHAPE_EVENT, s_events_bsnes, SCPU_E_COUNT);
  dev_table_init(&s_ev[DEV_REF_FPGA], "scpu-events/fpga", DEV_REF_FPGA, QM_SHAPE_EVENT, s_events, SCPU_E_COUNT);
  dev_table_init(&s_un[DEV_REF_BSNES], "scpu-units/bsnes", DEV_REF_BSNES, QM_SHAPE_UNIT, s_units_bsnes, SCPU_U_COUNT);
  dev_table_init(&s_un[DEV_REF_FPGA], "scpu-units/fpga", DEV_REF_FPGA, QM_SHAPE_UNIT, s_units, SCPU_U_COUNT);
  s_ready = 1;
}
/* The table of a model (SHAPE_REF_*, = DevRef): the one resolution every evaluator goes through. The mesence rows live outside the per-DevRef arrays (their
 * count differs); a value no model registers falls back to the default model, bsnes (spec 6.1: unknown -> bsnes). */
const DevTable *scpu_event_table_model(ShapeRef m) { scpu_init(); return m == SHAPE_REF_MESENCE ? &s_ev_m : &s_ev[m == SHAPE_REF_FPGA ? DEV_REF_FPGA : DEV_REF_BSNES]; }
const DevTable *scpu_unit_table_model(ShapeRef m) { scpu_init(); return m == SHAPE_REF_MESENCE ? &s_un_m : &s_un[m == SHAPE_REF_FPGA ? DEV_REF_FPGA : DEV_REF_BSNES]; }
const DevTable *scpu_event_table(DevRef r) { return scpu_event_table_model((ShapeRef)r); }
const DevTable *scpu_unit_table(DevRef r) { return scpu_unit_table_model((ShapeRef)r); }
const QmShapeTable *scpu_event_shapes(DevRef r) { return &scpu_event_table(r)->qm; }
const QmShapeTable *scpu_unit_shapes(DevRef r) { return &scpu_unit_table(r)->qm; }

uint64_t scpu_irq_match_clock(DevRef r, uint64_t ls, int h_enabled, unsigned htime) {
  const DevEntry *e = dev_entry(scpu_event_table(r), h_enabled ? SCPU_E_IRQ_TARGET_H : SCPU_E_IRQ_TARGET_VONLY);
  return ls + (uint64_t)e->due + (h_enabled ? (uint64_t)htime * e->period : 0u);
}
uint64_t scpu_irq_line_clock(DevRef r, uint64_t m) { return m + (uint64_t)dev_entry(scpu_event_table(r), SCPU_E_IRQ_LINE)->due; }
uint64_t scpu_irq_seen_clock(DevRef r, uint64_t m) { return m + (uint64_t)dev_entry(scpu_event_table(r), SCPU_E_IRQ_SEEN)->due; }
unsigned scpu_irq_poll_wait(DevRef r, unsigned h) {
  const DevEntry *e = dev_entry(scpu_event_table(r), SCPU_E_IRQ_WRITE_POLL);
  const unsigned w = (e->phase + e->period - (h % e->period)) % e->period;
  return w ? w : e->period;
}
uint64_t scpu_autojoy_start(DevRef r, uint64_t vbl) {
  const DevEntry *e = dev_entry(scpu_event_table(r), SCPU_E_AUTOJOY_BUSY);
  const uint64_t from = vbl + (uint64_t)e->due;
  return from + (e->phase + e->period - from % e->period) % e->period;
}
uint64_t scpu_autojoy_sample(DevRef r, uint64_t vbl) { return scpu_autojoy_start(r, vbl) + (uint64_t)dev_entry(scpu_event_table(r), SCPU_E_AUTOJOY_SAMPLE)->due; }
uint64_t scpu_autojoy_end(DevRef r, uint64_t vbl) { return scpu_autojoy_start(r, vbl) + dev_entry(scpu_event_table(r), SCPU_E_AUTOJOY_BUSY)->length; }
int scpu_hblank(DevRef r, unsigned h) {
  const DevTable *t = scpu_event_table(r);
  return h >= (unsigned)dev_entry(t, SCPU_E_HBLANK_ON)->due || h < (unsigned)dev_entry(t, SCPU_E_HBLANK_OFF)->due;
}
unsigned scpu_latch_dot(DevRef r, unsigned h, int short_line) {
  const DevTable *t = scpu_event_table(r);
  const DevEntry *a = dev_entry(t, SCPU_E_LATCH_DOT_LONG1), *b = dev_entry(t, SCPU_E_LATCH_DOT_LONG2);
  if (short_line || h <= (unsigned)a->due) return h >> 2;
  return h <= (unsigned)b->due ? (h - a->count) >> 2 : (h - b->count) >> 2;
}
unsigned scpu_math_steps(DevRef r, int divide) { return dev_entry(scpu_unit_table(r), divide ? SCPU_U_DIV : SCPU_U_MUL)->count; }
unsigned scpu_math_first_step_cycle(DevRef r, int divide) { return (unsigned)dev_entry(scpu_unit_table(r), divide ? SCPU_U_DIV : SCPU_U_MUL)->due; }

/* Registers the table(s) in the device's set (device_shapes.h): the EVENT class and the UNIT class. */
int scpu_timing_register(void) {
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    bad |= device_shape_register("scpu", (ShapeRef)r, scpu_event_shapes((DevRef)r));
    bad |= device_shape_register("scpu", (ShapeRef)r, scpu_unit_shapes((DevRef)r));
  }
  bad |= device_shape_register("scpu", SHAPE_REF_MESENCE, &scpu_event_table_model(SHAPE_REF_MESENCE)->qm);
  bad |= device_shape_register("scpu", SHAPE_REF_MESENCE, &scpu_unit_table_model(SHAPE_REF_MESENCE)->qm);
  return bad;
}
