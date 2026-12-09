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
    "constant: beam_frame_driver.c:BFD_NMI_SEEN_CLOCKS:297"),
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
static int s_ready;
static void scpu_init(void) {
  if (s_ready) return;
  for (unsigned i = 0; i < 17; i++) { s_joy_edges[i].offset = 256u * (i + 1u); s_joy_edges[i].cut_mask = ALL; }
  s_units[SCPU_U_MATH_REFRESH_CREDIT].anchor = DEV_A_NONE;
  s_units[SCPU_U_AUTOJOY_READ].anchor = DEV_A_VBLANK_LINE;
  /* the old core has no other S-CPU-side difference between bsnes and fpga: shared entries, own descriptors, except the bsnes auto-joypad. */
  memcpy(s_events_bsnes, s_events, sizeof s_events); memcpy(s_units_bsnes, s_units, sizeof s_units);
  DevEntry *aj = &s_events_bsnes[SCPU_E_AUTOJOY_BUSY];
  aj->due = 130; aj->length = 4224; aj->period = 256; aj->phase = 0; aj->count = 1;
  aj->source = "bsnes cpu/timing.cpp:212-264 (joypadEdge: start at a counter.cpu multiple of 256 with hcounter 130..384 on vcounter == vdisp; 33 edges of 128 clocks), cpu/io.cpp:41 ($4212 bit 0 while the counter < 33)";
  s_joy_edges_bsnes[0].offset = 0; s_joy_edges_bsnes[0].cut_mask = ALL;
  for (unsigned i = 1; i < 17; i++) { s_joy_edges_bsnes[i].offset = 128u * (3u + 2u * (i - 1u)); s_joy_edges_bsnes[i].cut_mask = ALL; }
  s_units_bsnes[SCPU_U_AUTOJOY_READ].length = 4224; s_units_bsnes[SCPU_U_AUTOJOY_READ].edges = s_joy_edges_bsnes;
  s_units_bsnes[SCPU_U_AUTOJOY_READ].source = "bsnes cpu/timing.cpp:231-264: cleared at counter 0, a bit shifted in at each odd counter 3..33 (every 256 clocks)";
  dev_table_init(&s_ev[DEV_REF_BSNES], "scpu-events/bsnes", DEV_REF_BSNES, QM_SHAPE_EVENT, s_events_bsnes, SCPU_E_COUNT);
  dev_table_init(&s_ev[DEV_REF_FPGA], "scpu-events/fpga", DEV_REF_FPGA, QM_SHAPE_EVENT, s_events, SCPU_E_COUNT);
  dev_table_init(&s_un[DEV_REF_BSNES], "scpu-units/bsnes", DEV_REF_BSNES, QM_SHAPE_UNIT, s_units_bsnes, SCPU_U_COUNT);
  dev_table_init(&s_un[DEV_REF_FPGA], "scpu-units/fpga", DEV_REF_FPGA, QM_SHAPE_UNIT, s_units, SCPU_U_COUNT);
  s_ready = 1;
}
const DevTable *scpu_event_table(DevRef r) { scpu_init(); return &s_ev[r]; }
const DevTable *scpu_unit_table(DevRef r) { scpu_init(); return &s_un[r]; }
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
unsigned scpu_math_steps(DevRef r, int divide) { return scpu_unit_table(r)->e[divide ? SCPU_U_DIV : SCPU_U_MUL].count; }
unsigned scpu_math_first_step_cycle(DevRef r, int divide) { return (unsigned)scpu_unit_table(r)->e[divide ? SCPU_U_DIV : SCPU_U_MUL].due; }

/* Registers the table(s) in the device's set (device_shapes.h): the EVENT class and the UNIT class. */
int scpu_timing_register(void) {
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    bad |= device_shape_register("scpu", (ShapeRef)r, scpu_event_shapes((DevRef)r));
    bad |= device_shape_register("scpu", (ShapeRef)r, scpu_unit_shapes((DevRef)r));
  }
  return bad;
}
