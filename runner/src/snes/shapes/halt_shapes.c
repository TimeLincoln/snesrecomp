/* The S-CPU's halt shapes: refresh, HDMA init, HDMA line, general DMA start (device "scpu"); see halt_shapes.h.
 * Old-core columns, with the place they are hard-coded and the probe that pins them (tests/shapes/halt_shapes_test.c):
 *   refresh 40 clocks ................... snes.c SNES_DRAM_REFRESH_CLOCKS (and 7 more copies: report)
 *   point = line + 538 - (line & 7) ..... snes.c snes_next_refresh (MesenCE dramRefreshPosition: 538 or 534 as lines alternate)
 *   line 1364, 1360 on V=240 short field . snes.c snes_line_clocks
 *   HDMA line request at H=1104 ......... snes.c snes_advance_beam (h == 1104u) and snes_next_beam_stall
 *   HDMA init at line 0, H = 12 + (line & 7) .. snes.c s_hdma_setup_h (bsnes CPU::scanline hdmaSetupPosition, per the comment)
 *   init event delays a pending DMA start: 2 CPU cycles of 6 clocks ... snes.c $420B handler (MesenCE measurement, comment there). Not a bsnes
 *     rule: the bsnes row has none (cpu/timing.cpp:179-202 serves a pending HDMA and a pending DMA in one dmaEdge, HDMA first); the fpga row keeps it.
 *   seen at read end - 4 and at cycle ends .. interp_bridge.c bridge_hdma_place
 *   refresh published at the end of the cycle holding its point ... interp_bridge.c bridge_sa1_publish_cycle, desync.h DESYNC_LONGEST_CYCLE
 * Native columns: bsnes sees the refresh/HDMA request at the end of each step (a read is step<speed-4> + step<4>), i.e. 4 before a read's end;
 * the MiSTer core takes a refresh at the first CPU cycle boundary after its trigger (facts/dma-fpga-sim.md). The old core uses one rule for
 * both references, so under bsnes its publication is 4 clocks late for a refresh in the first part of a read, and under fpga its placement
 * walk checks 4 early (the walk's outputs do not depend on it: see the 4-clock probe). */
#include "halt_shapes.h"
#include "device_shapes.h"
#include "../em_engines.h"   /* the execution model's halt and counter rows (native columns): em_bsnes.h, em_fpga.h, em_mesence.h */
#include <stdlib.h>
#include <string.h>

uint64_t halt_shape_hash(uint64_t h, const HaltShape *s) {
  h = shape_hash_str(h, s->name);
  /* The native columns (native_seen_read_lead, native_publish_rule, HaltNative) are the execution model's rows (dma.halt_triggers, ppu_counter); the table is hashed without them. */
  const uint64_t v[] = { s->role, s->kind, s->length_rule, s->length_unit_kind, s->length_clocks, s->pos_base, s->pos_align_mask,
                         (uint64_t)(int64_t)s->pos_align_sign, s->on_line_first, s->line_clocks, s->short_line_clocks, s->short_line_v, s->every_line,
                         s->seen_check_read_lead, s->publish_rule, s->publish_lookback, s->takes_bus_after_seen, s->waits_for_refresh,
                         s->init_event_cycles, s->init_event_cycle_clocks };
  for (unsigned i = 0; i < sizeof v / sizeof *v; i++) h = shape_hash_mix(h, v[i]);
  return h;
}
uint64_t halt_shape_set_hash(const HaltShape *s, unsigned n) {
  uint64_t h = shape_hash_mix(SHAPE_HASH_INIT, n);
  for (unsigned i = 0; i < n; i++) h = halt_shape_hash(h, &s[i]);
  return h;
}
const HaltShape *halt_shape_find(const HaltShape *s, unsigned n, HaltRole role) {
  for (unsigned i = 0; i < n; i++) if (s[i].role == role) return &s[i];
  return NULL;
}

#define COMMON_LINE .line_clocks = 1364, .short_line_clocks = 1360, .short_line_v = 240
/* The native PPU-counter, trigger, seen and publish columns are the execution model's rows (em_bsnes.h, em_fpga.h, em_mesence.h: dma.halt_triggers per halt role, ppu_counter), filled
 * into the rows below as a view when a set is first asked for (fill_native); this table holds the old-core columns and the lengths and positions (the cost). */
#define ROWS(RPUB, REFBASE, REFSIGN, INITBASE, LINEBASE, INITEV, INITEVCLK) \
  { .name = "scpu.refresh", .role = HALT_ROLE_REFRESH, .kind = QM_EVENT_HALT_REFRESH, .length_rule = HALT_LEN_FIXED, .length_clocks = 40, \
    .pos_base = REFBASE, .pos_align_mask = 7, .pos_align_sign = REFSIGN, .on_line_first = 0, COMMON_LINE, .every_line = 1, \
    .seen_check_read_lead = 4, .publish_rule = RPUB, .publish_lookback = 12, .takes_bus_after_seen = 0, .waits_for_refresh = 0 }, \
  { .name = "scpu.hdma_init", .role = HALT_ROLE_HDMA_INIT, .kind = QM_EVENT_HALT_HDMA, .length_rule = HALT_LEN_FROM_DMA_UNIT, .length_unit_kind = QM_UNIT_DMA_HDMA, \
    .pos_base = INITBASE, .pos_align_mask = 7, .pos_align_sign = 1, .on_line_first = 0, COMMON_LINE, .every_line = 0, \
    .seen_check_read_lead = 4, .publish_rule = HALT_PUBLISH_CYCLE_END, .takes_bus_after_seen = 1, .waits_for_refresh = 1, \
    .init_event_cycles = INITEV, .init_event_cycle_clocks = INITEVCLK }, \
  { .name = "scpu.hdma_line", .role = HALT_ROLE_HDMA_LINE, .kind = QM_EVENT_HALT_HDMA, .length_rule = HALT_LEN_FROM_DMA_UNIT, .length_unit_kind = QM_UNIT_DMA_HDMA, \
    .pos_base = LINEBASE, .pos_align_mask = 0, .pos_align_sign = 0, .on_line_first = 0, COMMON_LINE, .every_line = 1, \
    .seen_check_read_lead = 4, .publish_rule = HALT_PUBLISH_CYCLE_END, .takes_bus_after_seen = 1, .waits_for_refresh = 1 }, \
  { .name = "scpu.dma_start", .role = HALT_ROLE_DMA_START, .kind = QM_EVENT_HALT_DMA, .length_rule = HALT_LEN_FROM_DMA_UNIT, .length_unit_kind = QM_UNIT_DMA_GENERAL, \
    COMMON_LINE, .seen_check_read_lead = 0, .publish_rule = HALT_PUBLISH_CYCLE_END, .takes_bus_after_seen = 1 }

/* fpga positions (facts/dma-fpga-sim.md): the refresh request is REFRESH_EN3 at line clock 526 + (line_start & 7) (bsnes 538 - (line_start & 7)); the HDMA
 * line request is the HBLANK rise at 1092 (bsnes 1104; the halt then starts 1104..1118 through the seen-at-cycle-start+3 rule of the model); the HDMA init
 * position is "around hclk 24-32" in the simulation and is taken as 24 + (line_start & 7): ASSUMED, the init edge was not measured.
 * bsnes: refresh and requests are seen at step ends, a read's last 4 clocks being a step of their own; the entry starts mid-read.
 * fpga: at the first CPU cycle boundary. The old core places by one convention for both (halt_shape_native_modeled tells where it differs). */
static HaltShape s_bsnes[4] = { ROWS(HALT_PUBLISH_MID_READ, 538, -1, 12, 1104, 0, 0) };
static HaltShape s_fpga[4] = { ROWS(HALT_PUBLISH_CYCLE_END, 526, 1, 24, 1092, 2, 6) };

/* mesence (MesenCE, behavior only). Old columns as bsnes (the old core's), the init event delaying a pending general DMA start: it sets _dmaStartDelay, consumed by one
 * ProcessPendingTransfers call: the old core's 2 x 6 rule (measured from MesenCE per the old core's note) is kept: init_event_cycles 2 x 6. The native columns (refresh point and
 * publication, request seen leads, the PPU counter) are the mesence rows of the execution model (em_mesence.h). */
static HaltShape s_mesence[4];
static int s_built;
/* The native columns of one set: the view of the engine's rows dma.halt_triggers (per role) and ppu_counter (the engine named like the reference). */
static void fill_native(HaltShape *s, const char *engine) {
  const DevEmRule *rh = NULL, *rc = NULL;
  const DevExecUnit *dm = em_dev_unit_for(EM_DEV_DMA, engine), *pp = em_dev_unit_for(EM_DEV_PPU, engine);
  if (!dm || !pp || !emr_unit_find(dm, DMA_R_HALT_TRIGGERS, &rh, NULL) || !emr_unit_find(pp, PPU_R_COUNTER, &rc, NULL) ||
      rh->nrows != 4 || rh->rowsize != sizeof(EmHaltRec) || rc->nrows != 1 || rc->rowsize != sizeof(EmCounterRec)) abort();
  const EmHaltRec *h = rh->rows; const EmCounterRec *c = rc->rows;
  for (unsigned i = 0; i < 4; i++) {
    s[i].native_seen_read_lead = h[i].seen_read_lead; s[i].native_publish_rule = h[i].publish_rule;
    s[i].native = (HaltNative){ .vdisp_normal = c->vdisp_normal, .vdisp_overscan = c->vdisp_overscan, .vdisp_live = c->vdisp_live, .field_lines = c->field_lines,
                                .interlace_extra_line = c->interlace_extra_line, .short_line_field = c->short_line_field, .hdma_below_vdisp = h[i].hdma_below_vdisp,
                                .needs_active = h[i].needs_active, .needs_enabled = h[i].needs_enabled, .vdisp_latch_line0 = c->vdisp_latch_line0 };
  }
}
static void build_all(void) {
  if (s_built) return;
  memcpy(s_mesence, s_bsnes, sizeof s_bsnes);
  s_mesence[1].init_event_cycles = 2; s_mesence[1].init_event_cycle_clocks = 6;
  fill_native(s_bsnes, "bsnes"); fill_native(s_fpga, "fpga"); fill_native(s_mesence, "mesence");
  s_built = 1;
}
const HaltShape *scpu_halt_shapes(ShapeRef ref, unsigned *n) { if (n) *n = 4; build_all(); return ref == SHAPE_REF_FPGA ? s_fpga : ref == SHAPE_REF_MESENCE ? s_mesence : s_bsnes; }
uint64_t scpu_halt_shapes_hash(ShapeRef ref) { return halt_shape_set_hash(scpu_halt_shapes(ref, NULL), 4); }
/* The QmShapeTable view of a halt set: key = HaltRole, lookup returns the HaltShape; length(key, extras) is the halt's length in master clocks:
 * a fixed one (refresh) from the row, or, for the roles that take their work from a DMA unit shape (HDMA init, HDMA line, a general DMA start),
 * the UNPLACED length of that unit: extras = the work in master clocks (HDMA: dma_shape_hdma_*_work; DMA: the body), the unit's own overhead on top.
 * The placed length (alignment to the set-up grid, the tail) depends on the landing clock and belongs to the DMA unit (dma_shape_halt_clocks). */
typedef struct { const HaltShape *s; unsigned n; const DmaShape *dma; unsigned ndma; } HaltView;
static HaltView s_view[SHAPE_REF_COUNT];
static const void *halt_lookup(const void *table, uint32_t key, unsigned extras) {
  (void)extras;
  const HaltView *v = table;
  return key < HALT_ROLE_COUNT ? halt_shape_find(v->s, v->n, (HaltRole)key) : NULL;
}
static uint32_t halt_length(const void *table, uint32_t key, unsigned extras) {
  const HaltView *v = table;
  const HaltShape *s = key < HALT_ROLE_COUNT ? halt_shape_find(v->s, v->n, (HaltRole)key) : NULL;
  if (!s) return 0;
  if (s->length_rule == HALT_LEN_FIXED) return s->length_clocks;
  const DmaShape *d = dma_shape_find(v->dma, v->ndma, s->length_unit_kind);
  if (!d) return 0;
  return s->role == HALT_ROLE_DMA_START ? (uint32_t)dma_shape_halt_unplaced(d, extras) : dma_shape_hdma_halt_unplaced(d, extras);
}
int scpu_halt_shapes_register(void) {
  static QmShapeTable tab[SHAPE_REF_COUNT];
  static char name[SHAPE_REF_COUNT][24];
  int bad = 0;
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    if (!tab[r].name) {
      strcpy(name[r], r == SHAPE_REF_FPGA ? "scpu.halt.fpga" : "scpu.halt.bsnes");
      s_view[r].s = scpu_halt_shapes((ShapeRef)r, &s_view[r].n);
      s_view[r].dma = scpu_dma_shapes((ShapeRef)r, &s_view[r].ndma);
      tab[r] = (QmShapeTable){ name[r], QM_SHAPE_HALT, s_view[r].n, scpu_halt_shapes_hash((ShapeRef)r), &s_view[r], halt_lookup, NULL, halt_length, NULL };
    }
    bad |= device_shape_register("scpu", (ShapeRef)r, &tab[r]);
  }
  static QmShapeTable mtab; static HaltView mview; static char mname[] = "scpu.halt.mesence";
  if (!mtab.name) {
    mview.s = scpu_halt_shapes(SHAPE_REF_MESENCE, &mview.n); mview.dma = scpu_dma_shapes(SHAPE_REF_MESENCE, &mview.ndma);
    mtab = (QmShapeTable){ mname, QM_SHAPE_HALT, mview.n, scpu_halt_shapes_hash(SHAPE_REF_MESENCE), &mview, halt_lookup, NULL, halt_length, NULL };
  }
  bad |= device_shape_register("scpu", SHAPE_REF_MESENCE, &mtab);
  return bad;
}

uint64_t halt_shape_point_on_line(const HaltShape *s, uint64_t line_start) {
  if (!s->every_line && s->role != HALT_ROLE_HDMA_INIT) return UINT64_MAX;
  const int64_t adj = (int64_t)s->pos_align_sign * (int64_t)(line_start & s->pos_align_mask);
  return (uint64_t)((int64_t)line_start + (int64_t)s->pos_base + adj);
}
uint64_t halt_shape_next_point(const HaltShape *s, uint64_t line_start, uint32_t line_len, uint64_t after) {
  uint64_t p = halt_shape_point_on_line(s, line_start);
  if (p != UINT64_MAX && p > after) return p;
  return halt_shape_point_on_line(s, line_start + line_len);
}
uint32_t halt_shape_line_clocks(const HaltShape *s, uint32_t v, int short_parity, int interlace, int short_rule) {
  return v == s->short_line_v && short_parity && short_rule && !interlace ? s->short_line_clocks : s->line_clocks;
}
uint32_t halt_shape_dma_start_delay(const HaltShape *init, uint64_t ev, uint64_t write_cycle, uint64_t next_fetch, uint64_t start) {
  const uint32_t c = init->init_event_cycle_clocks;
  if (ev > write_cycle - c && ev <= next_fetch) return c;          /* the event's cycle starts before the next fetch ends: one cycle of delay */
  if (ev > next_fetch && ev <= start) return init->init_event_cycles * c;   /* later: both cycles */
  return 0;
}
uint64_t halt_shape_seen_check(const HaltShape *s, uint64_t cycle_end, unsigned cycle_len, int is_read, uint64_t point) {
  const uint64_t early = cycle_end - s->seen_check_read_lead;
  if (is_read && s->seen_check_read_lead && cycle_len > s->seen_check_read_lead && point <= early) return early;
  return cycle_end;
}
uint64_t halt_shape_publish_at(const HaltShape *s, uint64_t cycle_end, unsigned cycle_len, int is_read, uint64_t point) {
  if (s->publish_rule == HALT_PUBLISH_MID_READ && is_read && cycle_len > 4 && point <= cycle_end - 4) return cycle_end - 4;
  return cycle_end;
}

uint32_t halt_shape_native_line_clocks(const HaltShape *s, uint32_t v, int field, int interlace) {
  return v == s->short_line_v && field == s->native.short_line_field && !interlace ? s->short_line_clocks : s->line_clocks;
}
uint32_t halt_shape_native_field_lines(const HaltShape *s, int field, int interlace) {
  return s->native.field_lines + (interlace && !field ? s->native.interlace_extra_line : 0u);
}
uint32_t halt_shape_vdisp_for(const HaltShape *s, int live, int at_line0_end, int at_start) {
  return halt_shape_vdisp(s, s->native.vdisp_latch_line0 ? at_line0_end : s->native.vdisp_live ? live : at_start);
}
uint32_t halt_shape_vdisp(const HaltShape *s, int overscan) { return overscan ? s->native.vdisp_overscan : s->native.vdisp_normal; }
int halt_shape_hdma_line_on(const HaltShape *s, uint32_t v, int overscan, int active) {
  if (s->native.hdma_below_vdisp && v >= halt_shape_vdisp(s, overscan)) return 0;
  return s->native.needs_active ? active != 0 : 1;
}
int halt_shape_hdma_init_on(const HaltShape *s, uint32_t v, int enabled) {
  if (v != s->on_line_first) return 0;
  return s->native.needs_enabled ? enabled != 0 : 1;
}
