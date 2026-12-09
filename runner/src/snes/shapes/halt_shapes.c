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
#include <string.h>

uint64_t halt_shape_hash(uint64_t h, const HaltShape *s) {
  h = shape_hash_str(h, s->name);
  const uint64_t v[] = { s->role, s->kind, s->length_rule, s->length_unit_kind, s->length_clocks, s->pos_base, s->pos_align_mask,
                         (uint64_t)(int64_t)s->pos_align_sign, s->on_line_first, s->line_clocks, s->short_line_clocks, s->short_line_v, s->every_line,
                         s->seen_check_read_lead, s->publish_rule, s->publish_lookback, s->takes_bus_after_seen, s->waits_for_refresh,
                         s->init_event_cycles, s->init_event_cycle_clocks, s->native_seen_read_lead, s->native_publish_rule };
  for (unsigned i = 0; i < sizeof v / sizeof *v; i++) h = shape_hash_mix(h, v[i]);
  static const HaltNative zero;
  if (memcmp(&s->native, &zero, sizeof zero)) {   /* only when set: a row without native columns keeps its hash */
    const HaltNative *n = &s->native;
    const uint64_t w[] = { n->vdisp_normal, n->vdisp_overscan, n->vdisp_live, n->field_lines, n->interlace_extra_line, n->short_line_field, n->hdma_below_vdisp, n->needs_active, n->needs_enabled };
    for (unsigned i = 0; i < sizeof w / sizeof *w; i++) h = shape_hash_mix(h, w[i]);
    if (n->vdisp_latch_line0) h = shape_hash_mix(h, 0x1a7c800000ull + n->vdisp_latch_line0);   /* only when set: the other models keep their hash */
  }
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
/* Native PPU-counter and trigger columns, bsnes: counter-inline.hpp tickScanline (262 lines; 263 on the interlaced field whose flag is 0, vperiod += interlace && !field at V=128; NTSC non-interlace
 * V=240 of field 1 is 1360), ppu/io.cpp:654 (vdisp from the register as written), cpu/timing.cpp:64-75,116-119 (init only if hdmaEnable() when the setup position is reached; line only if
 * hdmaActive() at 1104 and only on lines < vdisp). fpga: ASSUMED equal (the PPU is the same hardware; facts/dma-fpga-sim.md: "Enabling HDMA mid-frame inits next frame" supports the init rule),
 * except vdisp_live 0 (the old core's latch at line 225; the fpga core's behavior is not measured). */
#define NATIVE(LIVE, BELOW, ACTIVE, ENABLED) .native = { 225, 240, LIVE, 262, 1, 1, BELOW, ACTIVE, ENABLED }
#define ROWS(NSEEN, RPUB, REFBASE, REFSIGN, INITBASE, LINEBASE, INITEV, INITEVCLK, LIVE) \
  { .name = "scpu.refresh", .role = HALT_ROLE_REFRESH, .kind = QM_EVENT_HALT_REFRESH, .length_rule = HALT_LEN_FIXED, .length_clocks = 40, \
    .pos_base = REFBASE, .pos_align_mask = 7, .pos_align_sign = REFSIGN, .on_line_first = 0, COMMON_LINE, .every_line = 1, \
    .seen_check_read_lead = 4, .publish_rule = RPUB, .publish_lookback = 12, .takes_bus_after_seen = 0, .waits_for_refresh = 0, \
    .native_seen_read_lead = NSEEN, .native_publish_rule = RPUB, NATIVE(LIVE, 0, 0, 0) }, \
  { .name = "scpu.hdma_init", .role = HALT_ROLE_HDMA_INIT, .kind = QM_EVENT_HALT_HDMA, .length_rule = HALT_LEN_FROM_DMA_UNIT, .length_unit_kind = QM_UNIT_DMA_HDMA, \
    .pos_base = INITBASE, .pos_align_mask = 7, .pos_align_sign = 1, .on_line_first = 0, COMMON_LINE, .every_line = 0, \
    .seen_check_read_lead = 4, .publish_rule = HALT_PUBLISH_CYCLE_END, .takes_bus_after_seen = 1, .waits_for_refresh = 1, \
    .init_event_cycles = INITEV, .init_event_cycle_clocks = INITEVCLK, \
    .native_seen_read_lead = NSEEN, .native_publish_rule = HALT_PUBLISH_CYCLE_END, NATIVE(LIVE, 0, 0, 1) }, \
  { .name = "scpu.hdma_line", .role = HALT_ROLE_HDMA_LINE, .kind = QM_EVENT_HALT_HDMA, .length_rule = HALT_LEN_FROM_DMA_UNIT, .length_unit_kind = QM_UNIT_DMA_HDMA, \
    .pos_base = LINEBASE, .pos_align_mask = 0, .pos_align_sign = 0, .on_line_first = 0, COMMON_LINE, .every_line = 1, \
    .seen_check_read_lead = 4, .publish_rule = HALT_PUBLISH_CYCLE_END, .takes_bus_after_seen = 1, .waits_for_refresh = 1, \
    .native_seen_read_lead = NSEEN, .native_publish_rule = HALT_PUBLISH_CYCLE_END, NATIVE(LIVE, 1, 1, 0) }, \
  { .name = "scpu.dma_start", .role = HALT_ROLE_DMA_START, .kind = QM_EVENT_HALT_DMA, .length_rule = HALT_LEN_FROM_DMA_UNIT, .length_unit_kind = QM_UNIT_DMA_GENERAL, \
    COMMON_LINE, .seen_check_read_lead = 0, .publish_rule = HALT_PUBLISH_CYCLE_END, .takes_bus_after_seen = 1, \
    .native_seen_read_lead = 0, .native_publish_rule = HALT_PUBLISH_CYCLE_END, NATIVE(LIVE, 0, 0, 0) }

/* fpga positions (facts/dma-fpga-sim.md): the refresh request is REFRESH_EN3 at line clock 526 + (line_start & 7) (bsnes 538 - (line_start & 7)); the HDMA
 * line request is the HBLANK rise at 1092 (bsnes 1104; the halt then starts 1104..1118 through the seen-at-cycle-start+3 rule of the model); the HDMA init
 * position is "around hclk 24-32" in the simulation and is taken as 24 + (line_start & 7): ASSUMED, the init edge was not measured.
 * bsnes: refresh and requests are seen at step ends, a read's last 4 clocks being a step of their own; the entry starts mid-read.
 * fpga: at the first CPU cycle boundary. The old core places by one convention for both (halt_shape_native_modeled tells where it differs). */
static const HaltShape s_bsnes[4] = { ROWS(4, HALT_PUBLISH_MID_READ, 538, -1, 12, 1104, 0, 0, 1) };
static const HaltShape s_fpga[4] = { ROWS(0, HALT_PUBLISH_CYCLE_END, 526, 1, 24, 1092, 2, 6, 0) };

/* mesence (MesenCE, behavior only). Old columns as bsnes (the old core's). Native columns:
 *  refresh: point 538 - (clock & 7) (SnesMemoryManager.cpp:251-253), 40 clocks (IncMasterClock40, :233-242); fired by the 2-clock step reaching the point and stalling THERE, inside the access in
 *   progress: seen at no lead (0), published at the point itself (HALT_PUBLISH_AT_POINT). bsnes: 4 before a read's end, mid-read.
 *  HDMA line: event at 276*4 = 1104 on lines before vblank (:236-242, :261), only when a channel is active (BeginHdmaTransfer, SnesDmaController.cpp:364-371); seen at cycle starts (lead 0), taken one
 *   cycle later (the start delay): cut rules. HDMA init: event at line 0, 12 + (clock & 7) (:252-256); BeginHdmaInit (:373-378) sets the start delay even with no channel, but the halt only runs when a
 *   channel is enabled (InitHdmaChannels :109-178). The init event delays a pending general DMA start: it sets _dmaStartDelay, consumed by one ProcessPendingTransfers call: the old core's 2 x 6 rule
 *   (measured from MesenCE per the old core's note) is kept: init_event_cycles 2 x 6.
 *  PPU counter: 262 lines, 263 on the interlaced field whose odd-frame flag is 0 (SnesPpu.cpp:558-574, evaluated at line 0); line 240 of the odd frame is 1360 in non-interlace (:409); vdisp 225/240 from
 *   $2133.2 as latched at the end of line 0 (:412-421, :587), not as written (bsnes) and not at the V-blank line (the old core): vdisp_live 0, vdisp_latch_line0 1. */
static HaltShape s_mesence[4];
static int s_mesence_built;
static void build_mesence(void) {
  if (s_mesence_built) return;
  memcpy(s_mesence, s_bsnes, sizeof s_bsnes);
  for (unsigned i = 0; i < 4; i++) { s_mesence[i].native_seen_read_lead = 0; s_mesence[i].native.vdisp_live = 0; s_mesence[i].native.vdisp_latch_line0 = 1; }   /* gap 8: SnesPpu.cpp:412-421,587 */
  s_mesence[0].native_publish_rule = HALT_PUBLISH_AT_POINT;
  s_mesence[1].init_event_cycles = 2; s_mesence[1].init_event_cycle_clocks = 6;
  s_mesence_built = 1;
}
const HaltShape *scpu_halt_shapes(ShapeRef ref, unsigned *n) { if (n) *n = 4; build_mesence(); return ref == SHAPE_REF_FPGA ? s_fpga : ref == SHAPE_REF_MESENCE ? s_mesence : s_bsnes; }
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
