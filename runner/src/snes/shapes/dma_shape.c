#include "dma_shape.h"
#include <string.h>

uint64_t dma_shape_hash(uint64_t h, const DmaShape *s) {
  h = shape_hash_str(h, s->name);
  h = shape_hash_mix(h, s->unit_kind); h = shape_hash_mix(h, s->edge_granularity);
  h = shape_hash_mix(h, s->flags); h = shape_hash_mix(h, s->overrides);
  h = shape_hash_mix(h, s->clock_num); h = shape_hash_mix(h, s->clock_den);
  h = shape_hash_mix(h, s->align_offset); h = shape_hash_mix(h, s->refresh_in_resume_rounding); h = shape_hash_mix(h, s->align_grid); h = shape_hash_mix(h, s->setup_clocks); h = shape_hash_mix(h, s->setup_unplaced);
  h = shape_hash_mix(h, s->edge_write_end); h = shape_hash_mix(h, s->edge_next); h = shape_hash_mix(h, s->edge_preempted);
  h = shape_hash_mix(h, s->channel_clocks); h = shape_hash_mix(h, s->slot_clocks);
  for (unsigned i = 0; i < 5; i++) { h = shape_hash_mix(h, s->slot_by_kind[i]); h = shape_hash_mix(h, s->lead_by_kind[i]); }
  h = shape_hash_mix(h, s->access_base); h = shape_hash_mix(h, (uint64_t)(int64_t)s->src_adjust_dst_ram); h = shape_hash_mix(h, s->src_adjust_min_wait);
  h = shape_hash_mix(h, s->reload_indirect_clocks); h = shape_hash_mix(h, s->terminated_reads_alone); h = shape_hash_mix(h, s->terminated_reads_later);
  h = shape_hash_mix(h, s->halt_overhead_unplaced);
  if (s->init_terminated_reads_later != s->terminated_reads_later) h = shape_hash_mix(h, 0x1417000000ull + s->init_terminated_reads_later);   /* only when it differs: a model with the shared formula keeps its hash */
  for (unsigned m = 0; m < 8; m++) { h = shape_hash_mix(h, s->unit_bytes[m]); for (unsigned k = 0; k < 4; k++) h = shape_hash_mix(h, s->b_offset[m][k]); }
  h = shape_hash_mix(h, s->end_grid_preempted); h = shape_hash_mix(h, s->end_clocks);
  h = shape_hash_mix(h, s->cut_setup); h = shape_hash_mix(h, s->cut_slot); h = shape_hash_mix(h, s->cut_end);
  /* the native columns enter only when set, so a table that has none keeps its hash */
  const DmaNative *n = &s->native;
  static const DmaNative zero;
  if (memcmp(&n->landing, &zero.landing, sizeof n->landing) || memcmp(&n->nested, &zero.nested, sizeof n->nested) || memcmp(&n->same_edge, &zero.same_edge, sizeof n->same_edge) ||
      memcmp(&n->device, &zero.device, sizeof n->device)) {
    for (unsigned k = 0; k < DMA_LK_COUNT; k++) for (unsigned i = 0; i < DMA_PARTS; i++) { h = shape_hash_mix(h, n->landing.land[k][i]); h = shape_hash_mix(h, n->landing.min_age[k][i]); }
    h = shape_hash_mix(h, n->landing.slot_step); h = shape_hash_mix(h, n->landing.channel_step);
    for (unsigned k = 0; k < DMA_LK_COUNT; k++) if (n->landing.end_lands[k]) h = shape_hash_mix(h, 0xe2d000ull + k);   /* only when set: the other models keep their hash */
    h = shape_hash_mix(h, n->nested.defined); h = shape_hash_mix(h, n->nested.align_grid); h = shape_hash_mix(h, n->nested.align_counts); h = shape_hash_mix(h, n->nested.setup_counts); h = shape_hash_mix(h, n->nested.tail);
    h = shape_hash_mix(h, n->same_edge.defined); h = shape_hash_mix(h, n->same_edge.rank); h = shape_hash_mix(h, n->same_edge.unaligned); h = shape_hash_mix(h, n->same_edge.realign);
    if (n->same_edge.shared_delay) h = shape_hash_mix(h, 0x5d00 + n->same_edge.shared_delay);   /* only when set: the other models keep their hash */
    for (unsigned k = 0; k < 5; k++) { h = shape_hash_mix(h, n->device.conflict_tests[k][0]); h = shape_hash_mix(h, n->device.conflict_tests[k][1]); }
    h = shape_hash_mix(h, n->device.conflict_step); h = shape_hash_mix(h, (uint64_t)(int64_t)n->device.access_other_adjust);
  }
  if (n->family.defined) {   /* the family rules enter only when defined: the tables without them keep their hash */
    const DmaFamily *f = &n->family;
    h = shape_hash_mix(h, 0xfa3100ull);
    h = shape_hash_mix(h, f->cancel_init); h = shape_hash_mix(h, f->cancel_line); h = shape_hash_mix(h, f->keep_one_byte); h = shape_hash_mix(h, f->das_residue);
    h = shape_hash_mix(h, f->cut_hdma_tail); h = shape_hash_mix(h, f->empty_halts); h = shape_hash_mix(h, f->join); h = shape_hash_mix(h, f->join_lead);
    h = shape_hash_mix(h, f->carried_counter); h = shape_hash_mix(h, f->stale_accept);
  }
  if (n->steps.n) {   /* the slot's step rows enter only when present: the tables without them keep their hash */
    h = shape_hash_mix(h, n->steps.n);
    for (unsigned i = 0; i < n->steps.n && i < DMA_STEP_ROWS; i++) { h = shape_hash_mix(h, n->steps.row[i].after_step); h = shape_hash_mix(h, n->steps.row[i].cut_mask); }
  }
  return h;
}
uint64_t dma_shape_set_hash(const DmaShape *s, unsigned n) {
  uint64_t h = shape_hash_mix(SHAPE_HASH_INIT, n);
  for (unsigned i = 0; i < n; i++) h = dma_shape_hash(h, &s[i]);
  return h;
}
const DmaShape *dma_shape_find(const DmaShape *s, unsigned n, uint8_t unit_kind) {
  for (unsigned i = 0; i < n; i++) if (s[i].unit_kind == unit_kind) return &s[i];
  return NULL;
}

uint64_t dma_shape_body_clocks(const DmaShape *s, unsigned channels, const uint32_t *bytes) {
  uint64_t t = 0;
  for (unsigned c = 0; c < channels; c++) t += s->channel_clocks + (uint64_t)(bytes[c] ? bytes[c] : 0x10000u) * s->slot_clocks;
  return t;
}
uint64_t dma_shape_halt_clocks(const DmaShape *s, uint64_t start, uint64_t body, uint32_t preempted, uint64_t *setup_out, uint64_t *tail_out) {
  const uint64_t align = s->align_grid ? s->align_grid - ((start + s->align_offset) & (s->align_grid - 1u)) : 0u;
  const uint64_t setup = align + s->setup_clocks;
  const uint64_t t = setup + body;
  const uint64_t tail = s->end_grid_preempted ? (preempted ? preempted - t % preempted : 0u) : s->end_clocks;
  if (setup_out) *setup_out = setup;
  if (tail_out) *tail_out = tail;
  return t + tail;
}
uint64_t dma_shape_halt_unplaced(const DmaShape *s, uint64_t body) { return s->setup_unplaced + body; }

uint32_t dma_shape_hdma_line_work(const DmaShape *s, unsigned mode, int indirect, int transfer, int reload, int terminated, int later_live) {
  uint32_t c = 0;
  if (transfer) c += s->slot_clocks * s->unit_bytes[mode & 7];
  if (!reload) return c + s->channel_clocks;
  c += s->channel_clocks;
  if (indirect) c += terminated ? 8u * (later_live ? s->terminated_reads_later : s->terminated_reads_alone) : s->reload_indirect_clocks;
  return c;
}
uint32_t dma_shape_hdma_init_work(const DmaShape *s, int indirect, int terminated, int later_live) {
  uint32_t c = s->channel_clocks;
  if (indirect) c += terminated ? 8u * (later_live ? s->init_terminated_reads_later : s->terminated_reads_alone) : s->reload_indirect_clocks;
  return c;
}
uint32_t dma_shape_hdma_halt_unplaced(const DmaShape *s, uint32_t work) { return work ? work + s->halt_overhead_unplaced : 0u; }

uint64_t dma_shape_find_edge(const DmaShape *s, uint64_t p, uint64_t setup_end, uint64_t end_start, uint64_t body, QmKind event_kind) {
  const uint64_t bit = QM_EVENT_BIT(event_kind);
  if (s->edge_granularity == DMA_EDGE_NONE) return UINT64_MAX;
  /* walk the three parts; a part whose mask lacks the kind has no edge inside it */
  const uint64_t lo[3] = { 0, setup_end, end_start }, hi[3] = { setup_end, end_start, body };
  const uint64_t mask[3] = { s->cut_setup, s->cut_slot, s->cut_end };
  for (unsigned part = 0; part < 3; part++) {
    if (!(mask[part] & bit) || hi[part] <= lo[part] || p >= hi[part]) continue;
    const uint64_t from = p > lo[part] ? p : lo[part];
    if (s->edge_granularity == DMA_EDGE_ANY_CLOCK || part != 1 || !s->slot_clocks) return from;
    const uint64_t k = (from - lo[part] + s->slot_clocks - 1u) / s->slot_clocks;   /* the next slot boundary at or after from */
    const uint64_t e = lo[part] + k * s->slot_clocks;
    if (e < hi[part]) return e;
  }
  return UINT64_MAX;
}
/* ---- native landing ---- */
void dma_shape_layout_general(const DmaShape *s, uint64_t align, unsigned nch, const uint32_t *bytes, uint64_t tail, DmaLayout *out) {
  memset(out, 0, sizeof *out);
  out->align = align; out->setup = s->setup_clocks; out->tail = tail;
  const uint32_t cs = s->native.landing.channel_step ? s->native.landing.channel_step : s->channel_clocks, ss = s->native.landing.slot_step ? s->native.landing.slot_step : s->slot_clocks;
  for (unsigned c = 0; c < nch && out->nruns + 2 <= DMA_LAYOUT_RUNS; c++) {
    out->run[out->nruns++] = (DmaRun){ s->channel_clocks, s->channel_clocks, cs };
    out->run[out->nruns++] = (DmaRun){ (bytes[c] ? bytes[c] : 0x10000u) * s->slot_clocks, s->slot_clocks, ss };
  }
}
void dma_shape_layout_hdma(const DmaShape *s, uint64_t align, uint64_t work, uint64_t tail, DmaLayout *out) {
  memset(out, 0, sizeof *out);
  out->align = align; out->setup = s->setup_clocks; out->tail = tail;
  const uint32_t cs = s->native.landing.channel_step ? s->native.landing.channel_step : s->channel_clocks;
  out->run[out->nruns++] = (DmaRun){ (uint32_t)work, s->slot_clocks, cs };
}
static int kind_index(QmKind k) { return k == QM_EVENT_HALT_HDMA ? DMA_LK_HDMA : k == QM_EVENT_HALT_REFRESH ? DMA_LK_REFRESH : -1; }
/* the first boundary of a grid of `g` clocks inside (lo, hi] at or after `from`, or UINT64_MAX */
static uint64_t grid_edge(uint64_t lo, uint64_t hi, uint64_t from, uint64_t g) {
  if (!g || hi <= lo) return UINT64_MAX;
  uint64_t k = from > lo ? (from - lo + g - 1u) / g : 1u;
  if (!k) k = 1;
  const uint64_t e = lo + k * g;
  return e <= hi ? e : UINT64_MAX;
}
uint64_t dma_shape_land(const DmaShape *s, const DmaLayout *L, int64_t p, QmKind kind) {
  const int ki = kind_index(kind);
  if (ki < 0) return UINT64_MAX;
  const DmaLanding *ln = &s->native.landing;
  uint64_t slots = 0; for (unsigned i = 0; i < L->nruns; i++) slots += L->run[i].clocks;
  const uint64_t setup_end = L->align + L->setup, slots_end = setup_end + slots, end = slots_end + L->tail;
  const uint64_t lo[DMA_PARTS] = { 0, setup_end, slots_end }, hi[DMA_PARTS] = { setup_end, slots_end, end };
  const uint64_t mask[DMA_PARTS] = { s->cut_setup, s->cut_slot, s->cut_end };
  for (unsigned part = 0; part < DMA_PARTS; part++) {
    unsigned mode = ln->land[ki][part];
    if (mode == DMA_LAND_DEFAULT) mode = (mask[part] & QM_EVENT_BIT(kind)) ? (s->edge_granularity == DMA_EDGE_ANY_CLOCK ? DMA_LAND_ANY : s->edge_granularity == DMA_EDGE_SLOT ? DMA_LAND_SLOT : DMA_LAND_NONE) : DMA_LAND_NONE;
    if (mode == DMA_LAND_NONE || hi[part] < lo[part] || (part && hi[part] == lo[part])) continue;
    const int64_t floor_s = p + (int64_t)ln->min_age[ki][part];
    const uint64_t floor_u = floor_s < 0 ? 0u : (uint64_t)floor_s;
    uint64_t e = UINT64_MAX;
    if (mode == DMA_LAND_ANY) {
      e = floor_u > lo[part] ? floor_u : lo[part];
      if (e > hi[part]) e = UINT64_MAX;
    } else if (mode == DMA_LAND_PART_END || (mode == DMA_LAND_SLOT && part != DMA_PART_SLOTS)) {
      if (hi[part] >= floor_u) e = hi[part];
    } else if (part == DMA_PART_SETUP) {   /* STEP: the align step end, then the set-up step end */
      if (L->align && L->align >= floor_u) e = L->align; else if (setup_end >= floor_u) e = setup_end;
    } else if (part == DMA_PART_END) {     /* STEP: the tail is one step */
      if (hi[part] >= floor_u) e = hi[part];
    } else {                               /* the slot part: the grid of each run */
      uint64_t pos = setup_end;
      for (unsigned i = 0; i < L->nruns && e == UINT64_MAX; i++) {
        const uint64_t rend = pos + L->run[i].clocks;
        if (rend >= floor_u && rend > pos) e = grid_edge(pos, rend, floor_u, mode == DMA_LAND_SLOT ? L->run[i].unit : L->run[i].step);
        pos = rend;
      }
    }
    if (e != UINT64_MAX) return e;
  }
  return UINT64_MAX;
}
uint64_t dma_shape_nested_clocks(const DmaShape *s, uint64_t at, uint64_t work, uint64_t *counted) {
  const DmaNested *n = &s->native.nested;
  if (!n->defined) { if (counted) *counted = 0; return dma_shape_halt_clocks(s, at, work, 8, NULL, NULL); }
  const uint64_t align = n->align_grid ? n->align_grid - (at & (n->align_grid - 1u)) : 0u;
  const uint64_t body = s->setup_clocks + work;
  if (counted) *counted = (n->align_counts ? align : 0u) + (n->setup_counts ? body : 0u);
  return align + body;
}
uint64_t dma_shape_halt_clocks_nested(const DmaShape *s, uint64_t start, uint64_t body, uint32_t preempted, uint64_t nested_total, uint64_t nested_counted, uint64_t *setup_out, uint64_t *tail_out) {
  const uint64_t align = s->align_grid ? s->align_grid - ((start + s->align_offset) & (s->align_grid - 1u)) : 0u;
  const uint64_t setup = align + s->setup_clocks;
  const uint64_t rounded = setup + body + nested_counted;
  const uint64_t tail = s->end_grid_preempted ? (preempted ? preempted - rounded % preempted : 0u) : s->end_clocks;
  if (setup_out) *setup_out = setup;
  if (tail_out) *tail_out = tail;
  return setup + body + nested_total + tail;
}
unsigned dma_shape_sa1_slot_clocks(const DmaShape *s, unsigned kind, DmaConflictFn conflict, void *ctx) {
  if (kind >= 5) return 0;
  unsigned clocks = s->slot_by_kind[kind];
  if (!conflict) return clocks;
  for (unsigned i = 0; i < 2; i++) {
    const unsigned mask = s->native.device.conflict_tests[kind][i];
    if (mask && conflict(ctx, clocks, mask)) clocks += s->native.device.conflict_step;
  }
  return clocks;
}
unsigned dma_shape_cx4_byte_clocks(const DmaShape *s, unsigned src, unsigned dst, unsigned wait_rom, unsigned wait_ram) {
  const int other = (int)s->access_base + s->native.device.access_other_adjust;
  int sw = src == DMA_SPACE_ROM ? (int)(s->access_base + wait_rom) : src == DMA_SPACE_RAM ? (int)(s->access_base + wait_ram) : other;
  const int dw = dst == DMA_SPACE_ROM ? (int)(s->access_base + wait_rom) : dst == DMA_SPACE_RAM ? (int)(s->access_base + wait_ram) : other;
  if (dst == DMA_SPACE_OTHER && s->src_adjust_dst_ram && sw > (int)s->src_adjust_min_wait) sw += s->src_adjust_dst_ram;
  return (unsigned)(sw + dw);
}
uint64_t dma_shape_same_edge_halt(const DmaShape *first, uint64_t first_work, const DmaShape *host, uint64_t start, uint64_t body, uint32_t preempted) {
  const uint64_t t1 = dma_shape_nested_clocks(first, start, first_work, NULL);
  return t1 + dma_shape_halt_clocks(host, start + t1, body, preempted, NULL, NULL);
}

int dma_shape_shared_start(const DmaShape *host, const uint64_t *start, unsigned n, int64_t hdma_fire, int64_t dma_set, uint64_t *hdma_at, uint64_t *dma_at, int *hdma_nested) {
  *hdma_at = *dma_at = UINT64_MAX; *hdma_nested = 0;
  if (!host->native.same_edge.shared_delay) return 0;
  int hp = 0, dp = 0, delay = 0, hdone = 0, ddone = 0, dflag = 0;
  for (unsigned i = 0; i < n; i++) {
    if (!hp && !hdone && hdma_fire <= (int64_t)start[i]) { hp = 1; delay = 1; }
    if (!dp && !ddone && dma_set <= (int64_t)start[i]) { dp = 1; dflag = 1; delay = 1; }
    if (delay) delay = 0;
    else if (hp) { hp = 0; hdone = 1; *hdma_at = start[i]; *hdma_nested = dflag; }
    else if (dp) { dp = 0; ddone = 1; *dma_at = start[i]; }
  }
  return 1;
}

unsigned dma_shape_slot_edges(const DmaShape *s, uint64_t setup_end, unsigned slots, uint32_t slot, QmEdge *out, unsigned cap) {
  unsigned n = 0;
  for (unsigned i = 0; i <= slots && n < cap; i++) out[n++] = (QmEdge){ (uint32_t)(setup_end + (uint64_t)i * slot), s->cut_slot, 0, 0 };
  return n;
}

static const void *dma_lookup(const void *table, uint32_t key, unsigned extras) {
  (void)extras;
  const struct { const DmaShape *s; unsigned n; } *t = table;
  return dma_shape_find(t->s, t->n, (uint8_t)key);
}
void dma_shape_table(QmShapeTable *out, const char *name, const DmaShape *s, unsigned n, uint64_t hash) {
  static struct { const DmaShape *s; unsigned n; } view[16];
  static unsigned used;
  memset(out, 0, sizeof *out);
  out->name = name; out->cls = QM_SHAPE_DMA; out->count = n; out->hash = hash;
  if (used < 16) { view[used].s = s; view[used].n = n; out->table = &view[used++]; out->lookup = dma_lookup; }
}

void dma_shape_compose(const DmaShape *behavior, const DmaShape *timing, DmaShape *out) {
  *out = *timing;
  out->flags = behavior->flags;
  out->overrides = behavior->overrides;
}
